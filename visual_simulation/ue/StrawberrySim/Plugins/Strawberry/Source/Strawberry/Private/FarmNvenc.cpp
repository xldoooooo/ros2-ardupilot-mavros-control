// Linux UE research cameras export their final BGRA image to a device-local
// buffer. Rendering and optics stay inside UE. No CUDA SDK is needed by UBT.
#include "FarmNvenc.h"

#if PLATFORM_LINUX
#include "DynamicRHI.h"
#include "FarmProfile.h"
#include "HAL/PlatformProcess.h"
#include "IVulkanDynamicRHI.h"
#include "FarmNvencApi.h"
#include "ImageUtils.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "RHICommandList.h"

void FFarmNvencLens::ConfigureVulkan()
{
    // Device extensions must be requested before VulkanRHI creates the device.
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FParse::Param(Cmd, TEXT("FarmNvenc")) || !FParse::Param(Cmd, TEXT("Research"))) return;
    static const ANSICHAR* const Extensions[] = {"VK_KHR_external_memory_fd"};
    IVulkanDynamicRHI::AddEnabledDeviceExtensionsAndLayers(MakeArrayView(Extensions), {});
}

bool FFarmNvencLens::Open(const FFarmCamera& Camera)
{
    if (!GDynamicRHI || GDynamicRHI->GetInterfaceType() != ERHIInterfaceType::Vulkan) return false;
    // Load once for the process, never from the rig or a remote request.
    static const FFarmNvencApi* Library = []() -> const FFarmNvencApi*
    {
        FString Path;
        if (!FParse::Value(FCommandLine::Get(), TEXT("FarmNvencLib="), Path) ||
            FPaths::IsRelative(Path) || !FParse::Param(FarmArguments(), TEXT("Research"))) return nullptr;
        void* Handle = FPlatformProcess::GetDllHandle(*Path);
        if (!Handle) return nullptr;
        auto Load = reinterpret_cast<decltype(&FarmNvencV1)>(FPlatformProcess::GetDllExport(Handle, TEXT("FarmNvencV1")));
        return Load ? Load() : nullptr;
    }();
    if (!Library)
    {
        UE_LOG(LogFarm, Error, TEXT("Cannot load Linux FarmNvencV1 for %s"), *Camera.Id);
        return false;
    }
    auto* Rhi = static_cast<IVulkanDynamicRHI*>(GDynamicRHI);
    Api = Library;
    Lens = Api->Open(Rhi->RHIGetVkPhysicalDevice(), Rhi->RHIGetVkDevice(), Rhi->RHIGetGraphicsQueueFamilyIndex(),
                     Camera.Width, Camera.Height, Camera.VideoFps, Camera.VideoBitrate);
    if (!Lens) UE_LOG(LogFarm, Error, TEXT("NVENC %s: %s"), *Camera.Id, UTF8_TO_TCHAR(Api->Error()));
    return Lens != nullptr;
}

FFarmNvencLens::~FFarmNvencLens()
{
    if (Lens) Api->Close(Lens);
}

bool FFarmNvencLens::Full() const
{
    return Submitted - Retired >= FFarmNvencApi::Slots;
}

bool FFarmNvencLens::Copy(FRHICommandListBase& Cmd, FRHITexture* Texture, uint32 Ticket)
{
    if (Texture->GetFormat() != PF_B8G8R8A8) return false;
    auto* Rhi = static_cast<IVulkanDynamicRHI*>(GDynamicRHI);
    return Api->Copy(Lens, Ticket % FFarmNvencApi::Slots, Rhi->RHIGetVkCommandBuffer(Cmd), Rhi->RHIGetVkImage(Texture));
}

// A successful call retains at most one JPEG for the consumers of this exposure.
bool FFarmNvencLens::Deliver(const FFarmCapture& C, FReceiver& Peer, uint32 Ticket, int64& Bytes, double& Encoded)
{
    const int32 Count = C.Camera.Width * C.Camera.Height;
    TArray<uint8> Gray;
    TArray<FColor> Pixels;
    if (C.bGray) Gray.SetNumUninitialized(Count);
    if (C.bJpeg) Pixels.SetNumUninitialized(Count);
    const uint8* Packet = nullptr;
    int32 PacketSize = 0;
    bool Key = false;
    if (!Api->Encode(Lens, Ticket % FFarmNvencApi::Slots, C.bRecord, C.bFirst, Gray.GetData(),
                     reinterpret_cast<uint8*>(Pixels.GetData()), &Packet, &PacketSize, &Key))
    {
        UE_LOG(LogFarm, Error, TEXT("NVENC %s seq=%lld: %s"), *C.Camera.Id, C.Seq, UTF8_TO_TCHAR(Api->Error()));
        Peer.Send(C, {}, TEXT("nvenc_failed"));
        return false;
    }
    TArray64<uint8> Jpeg;
    if (C.bJpeg)
    {
        for (FColor& Pixel : Pixels) Pixel.A = 255;
        FImageView Image(Pixels.GetData(), C.Camera.Width, C.Camera.Height);
        if (!FImageUtils::CompressImage(Jpeg, TEXT("jpg"), Image, C.Camera.Quality))
        {
            Peer.Send(C, {}, TEXT("encode_failed"));
            return false;
        }
    }
    Bytes = int64(PacketSize) + Gray.Num() + Jpeg.Num();
    Encoded = FPlatformTime::Seconds();
    return Peer.SendVideo(C, MakeArrayView(Packet, PacketSize), Gray, MakeArrayView(Jpeg.GetData(), int32(Jpeg.Num())), Key);
}
#endif
