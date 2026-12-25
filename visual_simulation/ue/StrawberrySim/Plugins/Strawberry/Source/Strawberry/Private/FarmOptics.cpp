// Rectified sensors, GPU staging and asynchronous delivery of source-numbered images.
#include "FarmOptics.h"
#include "FarmProfile.h"
#include "Async/Async.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "ImageUtils.h"
#include "Components/StaticMeshComponent.h"
#include "RHIGPUReadback.h"
#include "RenderingThread.h"
#include "UnrealClient.h"

struct FReadout
{
    FRHIGPUTextureReadback Staging{TEXT("FarmReadback")};
    TAtomic<bool> Enqueued{false};
    bool Mapping = false;
    TAtomic<bool> Mapped{false};
    FIntPoint Size;
    EPixelFormat Format = PF_B8G8R8A8;
    FString Sensor;
    int32 Frame;
    bool Save;
    double Source, Start, Copy, Done, Encoded;
    TSharedPtr<FReceiver> Peer;
    TFuture<bool> Worker;
};

FOptics::FOptics(AFarmMode* Game, const FString& Output) : Owner(Game), Folder(Output)
{
    Results = TEXT("sensor,frame,t,request_s,readback_ms,encode_ms,deliver_ms,done_s\n");
    // A temporal observer must not silently change the native research stream.
    const TCHAR* Cmd = FarmArguments();
    Temporal = FParse::Param(Cmd, TEXT("SensorTemporal")) ||
               (FParse::Param(Cmd, TEXT("Research")) && FParse::Param(Cmd, TEXT("Temporal")));
}

// Off-centre reversed-Z projection. OpenCV pixel centres start at (0,0), UE at (.5,.5).
void FOptics::Add(bool Down, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body)
{
    constexpr int32 W = 1920;
    const int32 H = Down ? 1200 : 1080;
    const double Fx = Down ? 2259.150232686555 : 1371.02208647243;
    const double Fy = Down ? 2259.4920794374293 : Fx;
    const double Cx = Down ? 948.3535790818033 : 960.;
    const double Cy = Down ? 596.3627214345703 : 540.;
    auto* Lens = NewObject<USceneCaptureComponent2D>(Owner);
    Lens->bCaptureEveryFrame = false;
    Lens->bCaptureOnMovement = false;
    Lens->bAlwaysPersistRenderingState = true;
    Lens->bUseCustomProjectionMatrix = true;
    Lens->CustomProjectionMatrix = FMatrix(
        FPlane(2 * Fx / W, 0, 0, 0), FPlane(0, 2 * Fy / H, 0, 0),
        FPlane(2 * (Cx + .5) / W - 1, 1 - 2 * (Cy + .5) / H, 0, 1), FPlane(0, 0, 1, 0));
    Lens->FOVAngle = FMath::RadiansToDegrees(2 * FMath::Atan(W / (2 * Fx)));
    Lens->CaptureSource = SCS_FinalColorLDR;
    auto* Target = NewObject<UTextureRenderTarget2D>(Lens);
    Target->InitCustomFormat(W, H, PF_B8G8R8A8, false);
    Target->UpdateResourceImmediate(true);
    Lens->TextureTarget = Target;
    // Registration restores the archetype's show flags. Keep the overrides
    // with the component so a later re-registration preserves the optical path.
    Lens->SetShowFlagSettings({
        {TEXT("MotionBlur"), false}, {TEXT("DepthOfField"), false},
        {TEXT("TemporalAA"), Temporal}, {TEXT("AntiAliasing"), Temporal},
        {TEXT("Bloom"), false}, {TEXT("LensFlares"), false}, {TEXT("Vignette"), false}
    });
    Lens->LODDistanceFactor = Down ? 1.3f : 1.f;
    Lens->MaxViewDistanceOverride = Down ? 650.f : 400.f;
    const TCHAR* Cmd = FarmArguments();
    const bool Mega = FParse::Param(Cmd, TEXT("Mega"));
    // A capture without an RT scene receives the emitters but loses the leaf shadows.
    Lens->bUseRayTracingIfEnabled = Mega || FParse::Param(Cmd, TEXT("RayShadows")) ||
                                    FParse::Param(Cmd, TEXT("Lumen")) || FParse::Param(Cmd, TEXT("LumenReflections"));
    auto& Post = Lens->PostProcessSettings;
    Post.bOverride_bMegaLights = true;
    Post.bMegaLights = Mega;
    Post.bOverride_AutoExposureMethod = true;
    Post.AutoExposureMethod = AEM_Manual;
    Post.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Post.AutoExposureApplyPhysicalCameraExposure = false;
    Post.bOverride_AutoExposureBias = true;
    // The lateral lens faces the LEDs and white plate stock directly.
    Post.AutoExposureBias = Down ? -7.9f : -8.65f;
    FParse::Value(Cmd, Down ? TEXT("DownEV=") : TEXT("GimbalEV="), Post.AutoExposureBias);
    Lens->PostProcessBlendWeight = 1.f;
    for (auto& Pair : Body) Lens->HideComponent(Pair.Value);
    Lens->RegisterComponent();
    UE_LOG(LogFarm, Display, TEXT("Sensor %dx%d AA=%d TemporalAA=%d Bloom=%d RT=%d Mega=%d EV=%.2f"), W, H,
        int32(Lens->ShowFlags.AntiAliasing), int32(Lens->ShowFlags.TemporalAA), int32(Lens->ShowFlags.Bloom),
        int32(Lens->bUseRayTracingIfEnabled), int32(Mega), Post.AutoExposureBias);
    Lenses.Add(Down ? TEXT("down") : TEXT("gimbal"), Lens);
}

// Both lenses share the current actor transforms and motion texture, never pixels.
bool FOptics::Expose(const FFarmFrame& Frame, bool Warm, bool Save, TSharedPtr<FReceiver> Peer)
{
    if (!Frame.Sensor.IsEmpty() && !Lenses.Contains(Frame.Sensor)) return false;
    for (auto& Pair : Lenses)
    {
        if (!Frame.Sensor.IsEmpty() && Frame.Sensor != Pair.Key) continue;
        auto* Lens = Pair.Value;
        const bool Down = Pair.Key == TEXT("down");
        const FVector Offset = Down ? FVector(10.7, 0, -1.5) : FVector(0, -8.1, 1.6);
        const FQuat Base = Down ? FRotator(-90, 0, 0).Quaternion() :
            Frame.Gimbal * FRotator(0, -90, 0).Quaternion();
        Lens->SetWorldLocationAndRotation(Frame.Position + Frame.Rotation.RotateVector(Offset), Frame.Rotation * Base);
        const double Now = FPlatformTime::Seconds();
        // Discontinuous seeks must not contribute temporal history to another exposure.
        const double* Last = Previous.Find(Pair.Key);
        Lens->bCameraCutThisFrame = !Last || Frame.Time < *Last || Frame.Time - *Last > .1;
        Previous.Add(Pair.Key, Frame.Time);
        Lens->CaptureScene();
        if (Warm) continue;

        // Bound memory even when writing lossless PNGs. A dropped exposure is reported.
        if (Jobs.Num() >= Capacity)
        {
            ++Dropped;
            UE_LOG(LogFarm, Warning, TEXT("Readback queue full %s %d"), *Pair.Key, Frame.Index);
            if (Peer) return false;
            continue;
        }
        auto Job = MakeShared<FReadout>();
        Job->Size = FIntPoint(Lens->TextureTarget->SizeX, Lens->TextureTarget->SizeY);
        Job->Frame = Frame.Index;
        Job->Sensor = Pair.Key;
        Job->Start = Now;
        Job->Source = Frame.Time;
        Job->Peer = Peer;
        Job->Save = Save;
        Jobs.Add(Job);
        auto* Resource = Lens->TextureTarget->GameThread_GetRenderTargetResource();
        ENQUEUE_RENDER_COMMAND(FarmCapture)([Resource, Job](FRHICommandListImmediate& Cmd)
        {
            Job->Staging.EnqueueCopy(Cmd, Resource->GetRenderTargetTexture());
            Job->Enqueued.Store(true);
        });
    }
    return true;
}

// This runs after the main view's canvas flush, just before UE handles screenshots.
// Keep the original backbuffer and camera history. No second view is rendered.
void FOptics::SaveViewport(FViewport* Viewport, int32 Index, double Time)
{
    auto Job = MakeShared<FReadout>();
    Job->Size = Viewport->GetSizeXY();
    // Enough CPU encoders to absorb PNG latency without allocating more
    // staging memory than eight UHD frames (~256 MiB).
    ScreenCapacity = FMath::Clamp(8 * 3840 * 2160 / FMath::Max(Job->Size.X * Job->Size.Y, 1), 2, 18);
    Job->Frame = Index;
    Job->Sensor = TEXT("main");
    Job->Start = FPlatformTime::Seconds();
    Job->Source = Time;
    Job->Save = true;
    Jobs.Add(Job);
    ENQUEUE_RENDER_COMMAND(FarmViewportReadback)([Viewport, Job](FRHICommandListImmediate& Cmd)
    {
        FRHITexture* Buffer = Viewport->GetRenderTargetTexture();
        if (Buffer) Job->Format = Buffer->GetFormat();
        if (!Buffer || Buffer->GetSizeX() != uint32(Job->Size.X) || Buffer->GetSizeY() != uint32(Job->Size.Y) ||
            (Job->Format != PF_B8G8R8A8 && Job->Format != PF_R8G8B8A8 && Job->Format != PF_A2B10G10R10))
        {
            UE_LOG(LogFarm, Error, TEXT("Unexpected offscreen backbuffer. Use -SyncScreenshot for HDR or resizing."));
            Job->Mapped.Store(true);
            return;
        }
        Cmd.Transition(FRHITransitionInfo(Buffer, ERHIAccess::Unknown, ERHIAccess::CopySrc));
        Job->Staging.EnqueueCopy(Cmd, Buffer);
        Cmd.Transition(FRHITransitionInfo(Buffer, ERHIAccess::CopySrc, ERHIAccess::RTV));
        Job->Enqueued.Store(true);
    });
}

// Map only signalled staging buffers. Each encoder owns its tight 32-bit copy.
bool FOptics::Pump()
{
    for (int32 I = 0; I < Jobs.Num();)
    {
        auto Job = Jobs[I];
        if (Job->Mapped.Load())
        {
            if (!Job->Worker.IsValid()) return false;
            if (!Job->Worker.IsReady())
            {
                // A repeated engine tick advances TSR even on a held camera.
                // Only wait on an independent file encoder, never a GPU job or socket.
                if (Job->Sensor != TEXT("main") || !Backlogged()) {++I; continue;}
                Job->Worker.Wait();
            }
            if (!Job->Worker.Get()) return false;
            Results += FString::Printf(TEXT("%s,%d,%.9f,%.9f,%.5f,%.5f,%.5f,%.9f\n"),
                *Job->Sensor, Job->Frame, Job->Source, Job->Start, 1000 * (Job->Copy - Job->Start),
                1000 * (Job->Encoded - Job->Copy), 1000 * (Job->Done - Job->Encoded), Job->Done);
            Jobs.RemoveAt(I, 1, EAllowShrinking::No);
            continue;
        }
        ++I;
        if (Job->Mapping || !Job->Enqueued.Load() || !Job->Staging.IsReady()) continue;
        Job->Mapping = true;
        ENQUEUE_RENDER_COMMAND(FarmMap)([Job, Out = Folder](FRHICommandListImmediate&)
        {
            int32 Pitch = 0;
            const FColor* Src = static_cast<const FColor*>(Job->Staging.Lock(Pitch));
            if (!Src) {Job->Mapped.Store(true); return;}
            TArray<FColor> Pixels;
            Pixels.SetNumUninitialized(Job->Size.X * Job->Size.Y);
            for (int32 Y = 0; Y < Job->Size.Y; ++Y)
                FMemory::Memcpy(Pixels.GetData() + Y * Job->Size.X, Src + Pitch * Y, Job->Size.X * 4);
            Job->Staging.Unlock();
            Job->Copy = FPlatformTime::Seconds();
            Job->Worker = Async(EAsyncExecution::ThreadPool, [Job, Pixels = MoveTemp(Pixels), Out]() mutable
            {
                // Match ReadPixels' RHI conversion exactly, including 10-bit rounding.
                for (FColor& Pixel : Pixels)
                {
                    if (Job->Format == PF_A2B10G10R10)
                    {
                        const uint32 Word = Pixel.ToPackedARGB();
                        Pixel = FColor::MakeRequantizeFrom1010102(Word & 1023, (Word >> 10) & 1023,
                                                                   (Word >> 20) & 1023, 3);
                    }
                    else if (Job->Format == PF_R8G8B8A8)
                        Swap(Pixel.R, Pixel.B);
                    Pixel.A = 255;
                }
                FImageView Image(Pixels.GetData(), Job->Size.X, Job->Size.Y);
                TArray64<uint8> Bytes;
                const bool Png = Job->Save && !Job->Peer;
                const int32 Level = Job->Sensor == TEXT("main") ? -1 : 0; // UE uses negative PNG zlib levels.
                if (!FImageUtils::CompressImage(Bytes, Png ? TEXT("png") : TEXT("jpg"), Image, Png ? Level : 92))
                    return false;
                Job->Encoded = FPlatformTime::Seconds();
                if (Job->Save)
                {
                    FString Name = FString::Printf(TEXT("%s_%06d.%s"), *Job->Sensor, Job->Frame, Png ? TEXT("png") : TEXT("jpg"));
                    if (!FFileHelper::SaveArrayToFile(Bytes, *(Out / Name))) return false;
                }
                if (Job->Peer && !Job->Peer->Send(Job->Frame, MakeArrayView(Bytes.GetData(), int32(Bytes.Num()))))
                    return false;
                Job->Done = FPlatformTime::Seconds();
                return true;
            });
            Job->Mapped.Store(true);
        });
    }
    return true;
}

void FOptics::Finish()
{
    const bool Main = Lenses.IsEmpty();
    const auto* Name = Main ? TEXT("observer.csv") : TEXT("delivery.csv");
    FFileHelper::SaveStringToFile(Results, *(Folder / Name), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    UE_LOG(LogFarm, Display, TEXT("%s readback drops=%d pending=%d"), Main ? TEXT("Observer") : TEXT("Sensor"),
           Dropped, Jobs.Num());
}
