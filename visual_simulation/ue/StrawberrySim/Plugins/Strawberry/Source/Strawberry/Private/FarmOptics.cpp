// Per-instance sensors, GPU staging and asynchronous delivery of source-numbered images.
#include "FarmOptics.h"
#include "FarmNvenc.h"
#include "FarmProfile.h"
#include "FarmDistortion.h"
#include "UObject/StrongObjectPtr.h"
#include "RHIGlobals.h"
#include "Async/Async.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "ImageUtils.h"
#include "Math/QuatRotationTranslationMatrix.h"
#include "Components/StaticMeshComponent.h"
#include "RHICommandList.h"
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
    TOptional<FFarmCapture> Capture;
    int32 Depth = 0;
    int64 ByteCount = 0;
    TFuture<bool> Worker;
#if PLATFORM_LINUX
    TSharedPtr<FFarmNvencLens> Video;
    FGPUFenceRHIRef Fence;
    uint32 Ticket = 0;
    bool Copied = false;
#endif
};

// Only Pump on the game thread appends completed jobs. Each file has at
// most one writer. A delayed disk operation never stalls a live exposure.
bool FOptics::FDeliveryLog::Flush(const FString& Directory, const TCHAR* Name, bool Final)
{
    if (Writing.IsValid())
    {
        if (!Final && !Writing.IsReady()) return true;
        Failed = !Writing.Consume();
    }
    if (Failed) return false;
    if (!Final && Rows.Len() < 256 * 1024) return true;
    if (!Staged && Rows.IsEmpty()) return true;

    const FString Path = Directory / Name;
    const FString Temp = Path + TEXT(".partial");
    if (!Rows.IsEmpty())
    {
        auto Write = [Chunk = MoveTemp(Rows), Temp, Append = Staged]()
        {
            if (FFileHelper::SaveStringToFile(Chunk, *Temp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
                                            &IFileManager::Get(), Append ? FILEWRITE_Append : FILEWRITE_None))
                return true;
            UE_LOG(LogFarm, Error, TEXT("Cannot write delivery log %s"), *Temp);
            return false;
        };
        Staged = true;
        if (!Final)
        {
            Writing = Async(EAsyncExecution::ThreadPool, MoveTemp(Write));
            return true;
        }
        if (!Write()) return false;
    }
    if (Final && !IFileManager::Get().Move(*Path, *Temp))
    {
        UE_LOG(LogFarm, Error, TEXT("Cannot publish delivery log %s"), *Path);
        return false;
    }
    return true;
}

bool FOptics::FlushLogs(bool Final)
{
    // Drain both writers on shutdown, even if one file has failed.
    const bool Delivered = Results.Flush(Folder, Lenses.IsEmpty() ? TEXT("observer.csv") : TEXT("delivery.csv"), Final);
    const bool Captured = CaptureResults.Flush(Folder, TEXT("captures.csv"), Final);
    return Delivered && Captured;
}

FOptics::FOptics(AFarmMode* Game, const FString& Output) : Owner(Game), Folder(Output)
{
    Results.Rows = TEXT("sensor,frame,t,request_s,readback_ms,encode_ms,deliver_ms,done_s\n");
    // A temporal observer must not silently change the native research stream.
    const TCHAR* Cmd = FarmArguments();
    Temporal = FParse::Param(Cmd, TEXT("SensorTemporal")) ||
               (FParse::Param(Cmd, TEXT("Research")) && FParse::Param(Cmd, TEXT("Temporal")));
}

struct FFarmLens
{
    FFarmCamera Camera;
#if PLATFORM_LINUX
    TSharedPtr<FFarmNvencLens> Video;
#endif
    FFarmDistortion Distortion;
    USceneCaptureComponent2D* Component = nullptr;
    TStrongObjectPtr<UTextureRenderTarget2D> Raw;
    bool Legacy = false;
    double LastTime = -1;
    FString Session;

    UTextureRenderTarget2D* Capture(const FFarmCapture& Request, double Time, bool Cut, bool bLocalPreview = false)
    {
        const FFarmCamera& C = Request.Camera;
        if (Camera.Width != C.Width || Camera.Height != C.Height || C.Fx != Camera.Fx || C.Fy != Camera.Fy ||
            C.Cx != Camera.Cx || C.Cy != Camera.Cy || C.D != Camera.D || C.OutputMode != Camera.OutputMode ||
            Request.Position.ContainsNaN() || Request.Rotation.ContainsNaN() || !Request.Rotation.IsNormalized())
            return nullptr;
        if (!Legacy)
        {
            if (!(C.ExposureUs > 0 && C.Gain > 0 && C.WhiteBalanceK > 0 && C.FocusM > 0 && C.Aperture >= 0 &&
                  FMath::IsFinite(C.ExposureUs * C.Gain) && FMath::IsFinite(C.WhiteBalanceK) &&
                  FMath::IsFinite(C.Aperture) && FMath::IsFinite(C.FocusM) && C.Quality > 0 && C.Quality <= 100))
                return nullptr;
            auto& Post = Component->PostProcessSettings;
            Post.AutoExposureBias = float(C.ReferenceEV + FMath::Log2(C.ExposureUs * C.Gain / 8333.333));
            Post.bOverride_WhiteTemp = true;
            Post.WhiteTemp = float(C.WhiteBalanceK);
            Post.bOverride_DepthOfFieldFstop = true;
            Post.DepthOfFieldFstop = float(FMath::Max(1., C.Aperture));
            Post.bOverride_DepthOfFieldFocalDistance = true;
            Post.DepthOfFieldFocalDistance = C.Aperture > 0 ? float(100 * C.FocusM) : 0;
            Component->ShowFlags.SetDepthOfField(C.Aperture > 0);
        }
        // Unattached preview lenses can pass through nadir. FQuat::Rotator
        // snaps a band near the pole to 90 degrees. Resolve pitch from the
        // matrix axes and keep that rotator through the component update.
        if (bLocalPreview)
            Component->SetWorldLocationAndRotationNoPhysics(Request.Position, FQuatRotationMatrix(Request.Rotation).Rotator());
        else
            Component->SetWorldLocationAndRotation(Request.Position, Request.Rotation);
        Component->bCameraCutThisFrame = Cut || LastTime < 0 || Time < LastTime || Time - LastTime > .1 ||
                                         Session != Request.SessionId;
        Session = Request.SessionId;
        LastTime = Time;
        Component->CaptureScene();
        if (!Raw.IsValid()) return Component->TextureTarget;
        Distortion.Render(Component->TextureTarget->GameThread_GetRenderTargetResource(),
                          Raw->GameThread_GetRenderTargetResource());
        return Raw.Get();
    }
};

namespace
{
UTextureRenderTarget2D* SensorTarget(UObject* Outer, int32 Width, int32 Height)
{
    auto* Target = NewObject<UTextureRenderTarget2D>(Outer);
    Target->InitCustomFormat(Width, Height, PF_B8G8R8A8, false);
    Target->UpdateResourceImmediate(true);
    return Target;
}
}

// Keep the historical constants and attachment transforms confined to the original wire protocol.
void FOptics::Add(bool Down, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body)
{
    FFarmCamera C;
    C.Id = Down ? TEXT("down") : TEXT("gimbal");
    C.OutputMode = TEXT("rectified");
    C.Width = 1920;
    C.Height = Down ? 1200 : 1080;
    C.Fx = Down ? 2259.150232686555 : 1371.02208647243;
    C.Fy = Down ? 2259.4920794374293 : C.Fx;
    C.Cx = Down ? 948.3535790818033 : 960.;
    C.Cy = Down ? 596.3627214345703 : 540.;
    verify(Register(C, Body, true, Down));
}

bool FOptics::Add(const FFarmCamera& C, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body)
{
    return Register(C, Body, false, false);
}

bool FOptics::Register(const FFarmCamera& C, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                       bool Legacy, bool Down)
{
    const auto Entry = MakeShared<FFarmLens>();
    // The camera ID may become a file stem. Never map a protocol ID to a different file silently.
    if (C.Id.IsEmpty() || C.Id.Equals(TEXT("main"), ESearchCase::IgnoreCase) ||
        C.Id != FPaths::GetCleanFilename(C.Id) || C.Id.Contains(TEXT(",")) ||
        !FPaths::ValidatePath(C.Id) || Lenses.Contains(C.Id) ||
        C.Width < 1 || C.Height < 1 || C.Width > int32(GetMax2DTextureDimension()) || C.Height > int32(GetMax2DTextureDimension()) ||
        !(C.Fx > 0 && C.Fy > 0) || !FMath::IsFinite(C.Fx) || !FMath::IsFinite(C.Fy) ||
        !FMath::IsFinite(C.Cx) || !FMath::IsFinite(C.Cy) || !Entry->Distortion.Init(C))
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid, duplicate or unsupported camera '%s' (%dx%d %s)"),
               *C.Id, C.Width, C.Height, *C.OutputMode);
        return false;
    }
    const auto Pad = Entry->Distortion.Padding;
    const int32 W = C.Width + 2 * Pad.X, H = C.Height + 2 * Pad.Y;
    if (W > int32(GetMax2DTextureDimension()) || H > int32(GetMax2DTextureDimension()) || int64(W) * H > MAX_int32 / 4) return false;
    Entry->Camera = C;
    Entry->Legacy = Legacy;
#if PLATFORM_LINUX
    if (C.VideoFps > 0)
    {
        Entry->Video = MakeShared<FFarmNvencLens>();
        if (!Entry->Video->Open(C)) return false;
    }
#endif
    auto* Lens = NewObject<USceneCaptureComponent2D>(Owner);
    Entry->Component = Lens;
    Lens->bCaptureEveryFrame = false;
    Lens->bCaptureOnMovement = false;
    Lens->bAlwaysPersistRenderingState = true;
    // Off-centre reversed Z. OpenCV pixel centres start at (0,0), UE at (.5,.5).
    Lens->bUseCustomProjectionMatrix = true;
    Lens->CustomProjectionMatrix = FMatrix(
        FPlane(2 * C.Fx / W, 0, 0, 0), FPlane(0, 2 * C.Fy / H, 0, 0),
        FPlane(2 * (C.Cx + Pad.X + .5) / W - 1, 1 - 2 * (C.Cy + Pad.Y + .5) / H, 0, 1), FPlane(0, 0, 1, 0));
    Lens->FOVAngle = FMath::RadiansToDegrees(2 * FMath::Atan(W / (2 * C.Fx)));
    Lens->CaptureSource = SCS_FinalColorLDR;
    Lens->TextureTarget = SensorTarget(Lens, W, H);
    if (Entry->Distortion.Enabled()) Entry->Raw.Reset(SensorTarget(Lens, C.Width, C.Height));
    Lens->SetShowFlagSettings({
        {TEXT("MotionBlur"), false}, {TEXT("DepthOfField"), !Legacy && C.Aperture > 0},
        {TEXT("TemporalAA"), Temporal}, {TEXT("AntiAliasing"), Temporal},
        {TEXT("Bloom"), false}, {TEXT("LensFlares"), false}, {TEXT("Vignette"), false}
    });
    if (Legacy)
    {
        Lens->LODDistanceFactor = Down ? 1.3f : 1.f;
        Lens->MaxViewDistanceOverride = Down ? 650.f : 400.f;
    }
    const TCHAR* Cmd = FarmArguments();
    const bool Mega = FParse::Param(Cmd, TEXT("Mega"));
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
    Post.AutoExposureBias = Down ? -7.9f : float(C.ReferenceEV);
    if (Legacy) FParse::Value(Cmd, Down ? TEXT("DownEV=") : TEXT("GimbalEV="), Post.AutoExposureBias);
    Lens->PostProcessBlendWeight = 1.f;
    for (auto& Pair : Body) Lens->HideComponent(Pair.Value);
    Lens->RegisterComponent();
    UE_LOG(LogFarm, Display, TEXT("Sensor %dx%d AA=%d TemporalAA=%d Bloom=%d RT=%d Mega=%d EV=%.2f id=%s mode=%s pad=%d,%d K=%.6f,%.6f,%.6f,%.6f"),
        C.Width, C.Height, int32(Lens->ShowFlags.AntiAliasing), int32(Lens->ShowFlags.TemporalAA),
        int32(Lens->ShowFlags.Bloom), int32(Lens->bUseRayTracingIfEnabled), int32(Mega), Post.AutoExposureBias,
        *C.Id, *C.OutputMode, Pad.X, Pad.Y, C.Fx, C.Fy, C.Cx, C.Cy);
    Lenses.Add(C.Id, Entry);
    return true;
}

UTextureRenderTarget2D* FOptics::Preview(const FFarmCapture& Capture, bool bCut)
{
    const auto Lens = Lenses.FindRef(Capture.Camera.Id);
    return Lens ? Lens->Capture(Capture, Capture.ExposureNs * 1.e-9, bCut, true) : nullptr;
}

bool FOptics::Backlogged() const
{
#if PLATFORM_LINUX
    for (const auto& Pair : Lenses)
        if (Pair.Value->Video && Pair.Value->Video->Full()) return true;
#endif
    return Lenses.IsEmpty() ? Jobs.Num() >= ScreenCapacity : Jobs.Num() + Lenses.Num() > Capacity();
}

bool FOptics::Expose(const FFarmFrame& Frame, bool Warm, bool Save, TSharedPtr<FReceiver> Peer)
{
    if (Frame.bMulti)
    {
        TSet<FString> Seen;
        for (const auto& C : Frame.Captures)
        {
            if (C.Frame != Frame.Index || Seen.Contains(C.Camera.Id) || !Lenses.Contains(C.Camera.Id) ||
                Lenses[C.Camera.Id]->Legacy)
            {
                UE_LOG(LogFarm, Error, TEXT("Unexpected capture %s frame %d seq %lld"), *C.Camera.Id, C.Frame, C.Seq);
                if (Peer) Peer->Send(C, {}, TEXT("invalid_capture"));
                return false;
            }
            Seen.Add(C.Camera.Id);
        }
        for (const auto& C : Frame.Captures)
            if (!Request(C, C.ExposureNs * 1.e-9, Warm, Save, Peer)) return false;
        return true;
    }
    if (!Frame.Sensor.IsEmpty() && !Lenses.Contains(Frame.Sensor)) return false;
    for (auto& Pair : Lenses)
    {
        if (!Pair.Value->Legacy) continue; // Never synthesize a version 2 exposure for a legacy frame.
        if (!Frame.Sensor.IsEmpty() && Frame.Sensor != Pair.Key) continue;
        const bool Down = Pair.Key == TEXT("down");
        const FVector Offset = Down ? FVector(10.7, 0, -1.5) : FVector(0, -8.1, 1.6);
        const FQuat Base = Down ? FRotator(-90, 0, 0).Quaternion() : Frame.Gimbal * FRotator(0, -90, 0).Quaternion();
        FFarmCapture C;
        C.Camera = Pair.Value->Camera;
        C.Position = Frame.Position + Frame.Rotation.RotateVector(Offset);
        C.Rotation = Frame.Rotation * Base;
        C.Frame = Frame.Index;
        if (!Request(C, Frame.Time, Warm, Save, Peer)) return false;
    }
    return true;
}

bool FOptics::Request(const FFarmCapture& C, double Time, bool Warm, bool Save, const TSharedPtr<FReceiver>& Peer)
{
    const auto& Lens = Lenses.FindChecked(C.Camera.Id);
    if (!Warm && Jobs.Num() >= Capacity())
    {
        ++Dropped;
        UE_LOG(LogFarm, Warning, TEXT("Readback queue full %s %d seq=%lld"), *C.Camera.Id, C.Frame, C.Seq);
        if (!Peer || Lens->Legacy) return false;
        // A congested stream gets an identified failure without stalling the game thread on TCP.
        Async(EAsyncExecution::ThreadPool, [Peer, C] { return Peer->Send(C, {}, TEXT("queue_full")); });
        return true;
    }
    const double Now = FPlatformTime::Seconds();
    auto* Target = Lens->Capture(C, Time, false);
    if (!Target)
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid projection or pose for %s seq=%lld"), *C.Camera.Id, C.Seq);
        if (Peer && !Lens->Legacy) Peer->Send(C, {}, TEXT("invalid_projection_or_pose"));
        return false;
    }
    if (Warm) return true;
    auto Job = MakeShared<FReadout>();
    Job->Size = FIntPoint(Target->SizeX, Target->SizeY);
    Job->Frame = C.Frame;
    Job->Sensor = C.Camera.Id;
    Job->Start = Now;
    Job->Source = Time;
    Job->Peer = Peer;
    Job->Save = Save;
    if (!Lens->Legacy) Job->Capture = C;
    Job->Depth = Jobs.Num() + 1;
    Jobs.Add(Job);
    auto* Resource = Target->GameThread_GetRenderTargetResource();
#if PLATFORM_LINUX
    if (C.bGpuVideo)
    {
        if (!Peer || !Lens->Video || Lens->Video->Full() || Save) return false;
        Job->Video = Lens->Video;
        Job->Ticket = Job->Video->Submitted++;
        Job->Fence = RHICreateGPUFence(TEXT("FarmVideo"));
        ENQUEUE_RENDER_COMMAND(FarmVideoCopy)([Resource, Job](FRHICommandListImmediate& Cmd)
        {
            // Read the final optical output, including any lens remap. Keep the resource
            // alive until the RHI thread has recorded the copy into the correct list.
            FTextureRHIRef Texture = Resource->GetRenderTargetTexture();
            Cmd.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopySrc));
            Cmd.EnqueueLambda([Texture, Job](FRHICommandListBase& List)
            {
                Job->Copied = Job->Video->Copy(List, Texture.GetReference(), Job->Ticket);
            });
            Cmd.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopySrc, ERHIAccess::SRVMask));
            Cmd.WriteGPUFence(Job->Fence);
            Cmd.EnqueueLambda([Job](FRHICommandListBase&) { Job->Enqueued.Store(true); });
        });
        return true;
    }
#endif
    ENQUEUE_RENDER_COMMAND(FarmCapture)([Resource, Job](FRHICommandListImmediate& Cmd)
    {
        Job->Staging.EnqueueCopy(Cmd, Resource->GetRenderTargetTexture());
        Job->Enqueued.Store(true);
    });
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
            if (!Job->Worker.IsValid())
            {
                if (Job->Capture && Job->Peer)
                    Job->Peer->Send(Job->Capture.GetValue(), {}, TEXT("readback_failed"));
                return false;
            }
            if (!Job->Worker.IsReady())
            {
                // A repeated engine tick advances TSR even on a held camera.
                // Only wait on an independent file encoder, never a GPU job or socket.
                if (Job->Sensor != TEXT("main") || !Backlogged()) {++I; continue;}
                Job->Worker.Wait();
            }
            if (!Job->Worker.Get()) return false;
#if PLATFORM_LINUX
            if (Job->Video) ++Job->Video->Retired;
#endif
            Results.Rows += FString::Printf(TEXT("%s,%d,%.9f,%.9f,%.5f,%.5f,%.5f,%.9f\n"),
                *Job->Sensor, Job->Frame, Job->Source, Job->Start, 1000 * (Job->Copy - Job->Start),
                1000 * (Job->Encoded - Job->Copy), 1000 * (Job->Done - Job->Encoded), Job->Done);
            if (Job->Capture)
            {
                const FFarmCapture& C = Job->Capture.GetValue();
                if (!CaptureResults.Staged && CaptureResults.Rows.IsEmpty())
                    CaptureResults.Rows = TEXT("session_id,rig_hash,camera_id,seq,frame,exposure_ns,width,height,mode,queue,bytes,request_s,readback_s,encoded_s,done_s,x_cm,y_cm,z_cm,qx,qy,qz,qw\n");
                CaptureResults.Rows += FString::Printf(
                    TEXT("%s,%s,%s,%lld,%d,%lld,%d,%d,%s,%d,%lld,%.9f,%.9f,%.9f,%.9f,%.7f,%.7f,%.7f,%.10f,%.10f,%.10f,%.10f\n"),
                    *C.SessionId, *C.RigHash, *C.Camera.Id, C.Seq, C.Frame, C.ExposureNs, C.Camera.Width,
                    C.Camera.Height, *C.Camera.OutputMode, Job->Depth, Job->ByteCount, Job->Start,
                    Job->Copy, Job->Encoded, Job->Done, C.Position.X, C.Position.Y, C.Position.Z,
                    C.Rotation.X, C.Rotation.Y, C.Rotation.Z, C.Rotation.W);
            }
            Jobs.RemoveAt(I, 1, EAllowShrinking::No);
            continue;
        }
        ++I;
#if PLATFORM_LINUX
        if (Job->Video)
        {
            // Different lenses can encode in parallel. A lens must submit P frames
            // in source order, even if two fences complete in the same tick.
            if (Job->Ticket != Job->Video->Retired || !Job->Enqueued.Load() || !Job->Fence->Poll()) continue;
            if (!Job->Copied)
            {
                Job->Peer->Send(Job->Capture.GetValue(), {}, TEXT("vulkan_copy_failed"));
                return false;
            }
            Job->Copy = FPlatformTime::Seconds();
            Job->Worker = Async(EAsyncExecution::ThreadPool, [Job]
            {
                if (!Job->Video->Deliver(Job->Capture.GetValue(), *Job->Peer, Job->Ticket,
                                         Job->ByteCount, Job->Encoded)) return false;
                Job->Done = FPlatformTime::Seconds();
                return true;
            });
            Job->Mapped.Store(true);
            continue;
        }
#endif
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
                const int32 Quality = Job->Capture ? Job->Capture->Camera.Quality : 92;
                if (!FImageUtils::CompressImage(Bytes, Png ? TEXT("png") : TEXT("jpg"), Image, Png ? Level : Quality))
                {
                    if (Job->Capture && Job->Peer)
                        Job->Peer->Send(Job->Capture.GetValue(), {}, TEXT("encode_failed"));
                    return false;
                }
                Job->ByteCount = Bytes.Num();
                Job->Encoded = FPlatformTime::Seconds();
                if (Job->Save)
                {
                    FString Name = FString::Printf(TEXT("%s_%06d.%s"), *Job->Sensor, Job->Frame, Png ? TEXT("png") : TEXT("jpg"));
                    if (!FFileHelper::SaveArrayToFile(Bytes, *(Out / Name))) return false;
                }
                if (Job->Peer)
                {
                    const auto Data = MakeArrayView(Bytes.GetData(), int32(Bytes.Num()));
                    if (Job->Capture ? !Job->Peer->Send(Job->Capture.GetValue(), Data)
                                     : !Job->Peer->Send(Job->Frame, Data)) return false;
                }
                Job->Done = FPlatformTime::Seconds();
                return true;
            });
            Job->Mapped.Store(true);
        });
    }
    return FlushLogs(false);
}

void FOptics::Finish()
{
    const bool Main = Lenses.IsEmpty();
    if (!FlushLogs(true)) UE_LOG(LogFarm, Error, TEXT("Incomplete delivery logs in %s"), *Folder);
    UE_LOG(LogFarm, Display, TEXT("%s readback drops=%d pending=%d"), Main ? TEXT("Observer") : TEXT("Sensor"),
           Dropped, Jobs.Num());
    Release();
}

void FOptics::Release()
{
#if PLATFORM_LINUX
    // Only abnormal shutdown has in-flight slots. Finish device work before
    // unmapping shared allocations. A normal completed session never drains here.
    if (Jobs.ContainsByPredicate([](const auto& Job) { return Job->Video.IsValid(); }))
    {
        ENQUEUE_RENDER_COMMAND(FarmVideoDrain)([](FRHICommandListImmediate& Cmd) { Cmd.BlockUntilGPUIdle(); });
        FlushRenderingCommands();
        for (const auto& Job : Jobs)
            if (Job->Video && Job->Worker.IsValid()) Job->Worker.Wait();
    }
#endif
    for (auto& Pair : Lenses)
    {
        auto* Lens = Pair.Value->Component;
        if (IsValid(Lens))
        {
            Lens->TextureTarget = nullptr;
            Lens->DestroyComponent();
        }
        Pair.Value->Raw.Reset();
    }
    Lenses.Reset();
}
