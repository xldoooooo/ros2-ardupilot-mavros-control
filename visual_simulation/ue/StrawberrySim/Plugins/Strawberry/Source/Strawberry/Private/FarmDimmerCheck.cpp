// Opt-in test of the public viewer dimmers. No changes to the source clock,
// scene captures or normal timing path. A separate control omits every GPU copy.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmSite.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "RenderUtils.h"
#include "RenderingThread.h"
#include "RHIGPUReadback.h"
#include "UnrealClient.h"

namespace FarmDimmerProof
{
enum class EDrive { Hold, Rack, Top, All, Reset, Drag };
struct FPhase
{
    const TCHAR* Id;
    EDrive Drive;
    float Value = 0;
    int32 Count = 48;
};
constexpr FPhase Steps[] = {
    {TEXT("warmup"), EDrive::Hold}, {TEXT("patrol"), EDrive::Hold},
    {TEXT("zero"), EDrive::Rack}, {TEXT("half"), EDrive::Rack, .5f}, {TEXT("full"), EDrive::Rack, 1.f},
    {TEXT("top_off"), EDrive::Top}, {TEXT("top_full"), EDrive::Top, 1.f},
    {TEXT("blackout"), EDrive::All}, {TEXT("single_only"), EDrive::Rack, 1.f},
    {TEXT("off_again"), EDrive::Rack}, {TEXT("top_only"), EDrive::Top, 1.f},
    {TEXT("all_full"), EDrive::All, 1.f}, {TEXT("reset"), EDrive::Reset},
    {TEXT("drag"), EDrive::Drag, 0, 201}, {TEXT("restored"), EDrive::Reset}
};

// A vertical strip spans diffusers, leaves, adjacent layers and the floor.
// 64 four-byte pixels make one D3D12-aligned row. Preserve raw output codes.
constexpr int32 Width = 64, Height = 1024, Bytes = 4 * Width * Height;
struct FSignal
{
    uint64 Copy = 0, LastPending = 0, Ready = 0, Mapped = 0;
};

struct FStrip
{
    struct FSlot
    {
        FRHIGPUTextureReadback Fence{TEXT("FarmDimmerStrip")};
        int32 Frame = INDEX_NONE;
    };
    FSlot Ring[16];
    TArray<FSignal> Signals;
    TArray64<uint8> Pixels;
    TAtomic<bool> Failed{false}, Done{false};
    int32 Completed = 0;
    EPixelFormat Format = PF_Unknown;

    explicit FStrip(int32 Count)
    {
        Signals.SetNum(Count);
        Pixels.SetNumUninitialized(int64(Count) * Bytes);
    }

    // Runs entirely on the render thread. The game thread reads the completed
    // buffers only after Done. Never stall or quietly skip a response sample.
    void Poll(FRHICommandListImmediate& Cmd, FViewport* View, int32 Frame)
    {
        if (Failed.Load() || Done.Load()) return;
        for (auto& Slot : Ring)
        {
            if (Slot.Frame == INDEX_NONE) continue;
            auto& Stamp = Signals[Slot.Frame];
            const uint64 Now = FPlatformTime::Cycles64();
            if (!Slot.Fence.IsReady()) { Stamp.LastPending = Now; continue; }
            Stamp.Ready = FPlatformTime::Cycles64();
            int32 Pitch = 0, Rows = 0;
            const auto* Src = static_cast<const uint8*>(Slot.Fence.Lock(Pitch, &Rows));
            if (!Src) { Failed.Store(true); return; }
            if (Pitch >= Width && Rows >= Height)
            {
                auto* Dest = Pixels.GetData() + int64(Slot.Frame) * Bytes;
                if (Pitch == Width) FMemory::Memcpy(Dest, Src, Bytes);
                else for (int32 Y = 0; Y < Height; ++Y)
                    FMemory::Memcpy(Dest + Y * 4 * Width, Src + Y * 4 * Pitch, 4 * Width);
            }
            Slot.Fence.Unlock();
            if (Pitch < Width || Rows < Height) { Failed.Store(true); return; }
            Stamp.Mapped = FPlatformTime::Cycles64();
            Slot.Frame = INDEX_NONE;
            if (++Completed == Signals.Num()) { Done.Store(true); return; }
        }
        if (Frame == INDEX_NONE) return;
        auto& Slot = Ring[Frame % UE_ARRAY_COUNT(Ring)];
        FRHITexture* Buffer = View->GetRenderTargetTexture();
        if (Slot.Frame != INDEX_NONE || !Buffer || Buffer->GetSizeX() != 1920 || Buffer->GetSizeY() != 1080)
        {
            Failed.Store(true);
            return;
        }
        if (!Frame) Format = Buffer->GetFormat();
        if (Format != Buffer->GetFormat() ||
            (Format != PF_B8G8R8A8 && Format != PF_R8G8B8A8 && Format != PF_A2B10G10R10))
        {
            Failed.Store(true);
            return;
        }
        Slot.Frame = Frame;
        Signals[Frame].Copy = FPlatformTime::Cycles64();
        Cmd.Transition(FRHITransitionInfo(Buffer, ERHIAccess::Unknown, ERHIAccess::CopySrc));
        Slot.Fence.EnqueueCopy(Cmd, Buffer, FIntVector((1920 - Width) / 2, (1080 - Height) / 2, 0),
                               0, FIntVector(Width, Height, 1));
        Cmd.Transition(FRHITransitionInfo(Buffer, ERHIAccess::CopySrc, ERHIAccess::RTV));
    }
};

struct FSample
{
    uint64 QPC = 0, Request = 0, Applied = 0, Scene = 0, Viewport = 0;
    int32 Stage = 0, Tick = 0, Source = 0;
    double Plant = 0;
    float Rack = 0, Top = 0, Bias = 0, Fov = 0;
    FVector Eye = FVector::ZeroVector;
    FRotator Look = FRotator::ZeroRotator;
};
}

class FFarmDimmerCheck
{
public:
    FViewport* Viewport = nullptr;
    FDelegateHandle Handle;
    TSharedPtr<FarmDimmerProof::FStrip, ESPMode::ThreadSafe> Probe;
    TArray<FarmDimmerProof::FSample> Frames;
    TArray<FIntPoint> Channels;
    TArray<float> Initial, Expected;
    FString Levels = TEXT("frame,phase,tick,aisle,circuit,requested");
    int32 Frame = 0, Stage = 0, Tick = 0, Sweep = 0, Drain = 0;
    int32 Pending = INDEX_NONE, Target = 0, Roof = 0;
    float Bias = 0;
    bool bImages = false;

    ~FFarmDimmerCheck()
    {
        if (Handle.IsValid()) UGameViewportClient::OnViewportRendered().Remove(Handle);
    }

    void Draw(FViewport* View)
    {
        if (Viewport != View) return;
        const int32 Index = Pending;
        Pending = INDEX_NONE;
        if (Index != INDEX_NONE) Frames[Index].Viewport = FPlatformTime::Cycles64();
        if (Probe && !Probe->Done.Load())
        {
            ENQUEUE_RENDER_COMMAND(DimmerReadback)([Data=Probe, View, Index](FRHICommandListImmediate& Cmd)
            {
                Data->Poll(Cmd, View, Index);
            });
        }
    }

    bool CheckLevels(const FFarmSiteLights& Lights, const TCHAR* Phase, int32 Step, int32 Aisle, int32 Circuit, float V)
    {
        Levels.Appendf(TEXT("%d,%s,%d,%d,%d,%.6f"), Frame, Phase, Step, Aisle, Circuit, V);
        for (int32 I = 0; I < Channels.Num(); ++I)
        {
            const auto Key = Channels[I];
            const float Actual = Lights.Level(Key.X, Key.Y);
            Levels.Appendf(TEXT(",%.6f"), Actual);
            if (Actual != Expected[I])
            {
                UE_LOG(LogFarm, Error, TEXT("DimmerCheck %s aisle=%d circuit=%d got %.6f expected %.6f"),
                       Phase, Key.X, Key.Y, Actual, Expected[I]);
                return false;
            }
        }
        Levels += TEXT("\n");
        return true;
    }

    bool Save(const FString& Folder, const FString& Layout) const
    {
        const TCHAR* Kind = bImages ? TEXT("images") : !Probe ? TEXT("control") :
            Probe->Format == PF_B8G8R8A8 ? TEXT("bgra8") : Probe->Format == PF_R8G8B8A8 ? TEXT("rgba8") : TEXT("rgb10a2");
        FString Csv = TEXT("frame,phase,tick,qpc,request_qpc,applied_qpc,scene_qpc,viewport_qpc,copy_qpc,")
                      TEXT("pending_qpc,ready_qpc,mapped_qpc,qpc_hz,rack,top,target,roof,exposure_ev,source_frame,")
                      TEXT("plant_s,probe,mode,layout,eye_x_cm,eye_y_cm,eye_z_cm,pitch,yaw,roll,fov,rhi_rt\n");
        for (int32 I = 0; I < Frames.Num(); ++I)
        {
            const auto& F = Frames[I];
            if (!F.Viewport) return false;
            const auto S = Probe ? Probe->Signals[I] : FarmDimmerProof::FSignal{};
            Csv.Appendf(TEXT("%d,%s,%d,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%.0f,%.6f,%.6f,%d,%d,")
                        TEXT("%.6f,%d,%.9f,%s,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%d\n"),
                I, FarmDimmerProof::Steps[F.Stage].Id, F.Tick, F.QPC, F.Request, F.Applied, F.Scene, F.Viewport,
                S.Copy, S.LastPending, S.Ready, S.Mapped, 1. / FPlatformTime::GetSecondsPerCycle64(),
                F.Rack, F.Top, Target, Roof, F.Bias, F.Source, F.Plant, Kind, FarmRaster() ? TEXT("raster") : TEXT("hardware"),
                *Layout, F.Eye.X, F.Eye.Y, F.Eye.Z, F.Look.Pitch, F.Look.Yaw, F.Look.Roll, F.Fov, int32(IsRayTracingEnabled()));
        }
        auto Write = [&](const TCHAR* File, const FString& Text)
        {
            return FFileHelper::SaveStringToFile(Text, *(Folder / File), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
                                                &IFileManager::Get(), FILEWRITE_NoReplaceExisting);
        };
        return (!Probe || FFileHelper::SaveArrayToFile(Probe->Pixels, *(Folder / TEXT("dimmer-roi.bin")),
                &IFileManager::Get(), FILEWRITE_NoReplaceExisting)) &&
            Write(TEXT("dimmer-levels.csv"), Levels) && Write(TEXT("dimmer.csv"), Csv);
    }
};

void FFarmExplore::CheckDimmer()
{
    using namespace FarmDimmerProof;
    const uint64 Now = FPlatformTime::Cycles64();
    auto* Viewport = Farm.GetWorld()->GetGameViewport()->Viewport;
    if (!Site || Site->bExternal || Site->Map.Aisles.IsEmpty() || !bLoaded || !Farm.Replay.IsValidIndex(Farm.Step) ||
        Page != EFarmPage::World || !Farm.Observer ||
        !Viewport || Viewport->GetSizeXY() != FIntPoint(1920, 1080) || Spotlight.Active()) return Farm.Stop(false);
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    const auto& Post = Farm.Observer->GetCameraComponent()->PostProcessSettings;
    auto& Lights = Site->Lights;
    if (!Dimmer)
    {
        const TCHAR* Cmd = FCommandLine::Get();
        const bool Control = FParse::Param(Cmd, TEXT("DimmerControl"));
        Dimmer = MakeShared<FFarmDimmerCheck>();
        auto& D = *Dimmer;
        D.bImages = FParse::Param(Cmd, TEXT("DimmerImages"));
        if (!Lights.Valid() || (Control && D.bImages) || FParse::Param(Cmd, TEXT("SiteFullLights")) ||
            Applied.Value[FFarmSettings::Preset] != 2 || Applied.Value[FFarmSettings::Scale] != 4 ||
            !FParse::Param(Cmd, TEXT("RenderOffscreen")) || Farm.Output.IsEmpty() ||
            FPaths::FileExists(Farm.Output / TEXT("explore-check.txt")) ||
            FPaths::FileExists(Farm.Output / TEXT("dimmer.csv")) ||
            FPaths::FileExists(Farm.Output / TEXT("dimmer-levels.csv")) ||
            FPaths::FileExists(Farm.Output / TEXT("dimmer-roi.bin"))) return Farm.Stop(false);
        if (D.bImages)
            for (const auto& Part : Steps)
                if (FPaths::FileExists(Farm.Output / FString::Printf(TEXT("dimmer-%s.png"), Part.Id)))
                    return Farm.Stop(false);
        for (int32 A = 0; A < Site->Map.Aisles.Num(); ++A)
            for (int32 I = 0; I < Lights.Count(A); ++I)
            {
                D.Channels.Emplace(A, I);
                D.Initial.Add(Lights.Level(A, I));
                D.Levels.Appendf(TEXT(",a%d_c%d"), A, I);
            }
        D.Levels += TEXT("\n");
        D.Expected = D.Initial;
        D.Roof = Lights.Count(0) - 1;
        D.Target = FMath::Min(Lights.SouthCount(0) + 2, D.Roof - 1);
        const auto& A = Site->Map.Aisles[0];
        const int32 North = Site->Map.RackIndex(A.NorthRack);
        if (D.Target < Lights.SouthCount(0) || !Site->Map.Racks.IsValidIndex(North)) return Farm.Stop(false);
        const auto& Rack = Site->Map.Racks[North];
        Camera = EFarmCamera::Free;
        Farm.View = TEXT("free");
        Farm.SetLens();
        bPaused = true;
        bHUD = false;
        MessageTime = 0;
        Eye = 100. * FVector(A.West + FMath::Min(5.75, .25 * (A.East - A.West)), -A.Y,
                             Rack.FirstLip + (D.Target - Lights.SouthCount(0)) * Rack.Pitch + .205);
        Look = FRotator(-10, -13, 0);
        D.Bias = Post.AutoExposureBias;
        Applied.Value[FFarmSettings::Limit] = 5;
        Applied.Value[FFarmSettings::VSync] = Applied.Value[FFarmSettings::Stats] = 0;
        Applied.ApplyRendering();
        int32 Total = 0;
        for (const auto& Part : Steps) Total += Part.Count;
        D.Frames.SetNum(Total);
        if (!Control && !D.bImages) D.Probe = MakeShared<FStrip, ESPMode::ThreadSafe>(Total);
        D.Viewport = Viewport;
        D.Handle = UGameViewportClient::OnViewportRendered().AddSP(Dimmer.ToSharedRef(), &FFarmDimmerCheck::Draw);
        Farm.Timing.Begin(Farm.Output);
    }
    auto& D = *Dimmer;
    if (D.Pending != INDEX_NONE || Viewport != D.Viewport || (D.Probe && D.Probe->Failed.Load()) ||
        !Post.bOverride_AutoExposureMethod || Post.AutoExposureMethod != AEM_Manual ||
        !Post.bOverride_AutoExposureApplyPhysicalCameraExposure || Post.AutoExposureApplyPhysicalCameraExposure ||
        !Post.bOverride_AutoExposureBias || !FMath::IsFinite(D.Bias) || D.Bias != Post.AutoExposureBias)
        return Farm.Stop(false);
    if (D.Frame == D.Frames.Num())
    {
        if (D.Probe && !D.Probe->Done.Load())
        {
            if (++D.Drain > 240) Farm.Stop(false);
            return;
        }
        if (!Farm.Timing.Finished()) return;
        // The exhaustive addressing audit is outside the optically measured
        // sequence. Read every actual control after every individual edit.
        if (D.Sweep < D.Channels.Num())
        {
            const auto Id = D.Channels[D.Sweep];
            LightAisle = Id.X;
            int32 Step = 0;
            for (float V : {0.f, .5f, 1.f, D.Initial[D.Sweep]})
            {
                SetLevel(Id.Y, V);
                D.Expected[D.Sweep] = V;
                if (!D.CheckLevels(Lights, TEXT("sweep"), Step++, Id.X, Id.Y, V)) return Farm.Stop(false);
            }
            ++D.Sweep;
            return;
        }
        LightAisle = INDEX_NONE;
        if (!Lights.Valid() || !D.Save(Farm.Output, Site->Map.LayoutId)) return Farm.Stop(false);
        UE_LOG(LogFarm, Display, TEXT("DimmerCheck passed, %d frames and %d circuits"), D.Frame, D.Sweep);
        Dimmer.Reset();
        return FinishCheck();
    }

    const auto& Part = Steps[D.Stage];
    auto& F = D.Frames[D.Frame];
    F.QPC = Now;
    F.Stage = D.Stage;
    F.Tick = D.Tick;
    if (!D.Tick || Part.Drive == EDrive::Drag)
    {
        const int32 Circuit = Part.Drive == EDrive::Top ? D.Roof : D.Target;
        const float V = Part.Drive == EDrive::Drag ? FMath::Min(D.Tick, 200 - D.Tick) * .01f : Part.Value;
        const bool Local = Part.Drive == EDrive::Rack || Part.Drive == EDrive::Top || Part.Drive == EDrive::Drag;
        LightAisle = Local ? 0 : INDEX_NONE;
        if (Part.Drive != EDrive::Hold)
        {
            F.Request = FPlatformTime::Cycles64();
            if (Part.Drive == EDrive::All) Act(EFarmAction::LightAll, int32(V));
            else if (Part.Drive == EDrive::Reset) Act(EFarmAction::ResetLights);
            else SetLevel(Circuit, V);
            F.Applied = FPlatformTime::Cycles64();
            if (Part.Drive == EDrive::All) D.Expected.Init(V, D.Channels.Num());
            else if (Part.Drive == EDrive::Reset) D.Expected = D.Initial;
            else D.Expected[Circuit] = V; // The measured aisle is first in the flattened table.
        }
        const float Requested = Part.Drive == EDrive::Hold || Part.Drive == EDrive::Reset ? -1.f : V;
        if (!D.CheckLevels(Lights, Part.Id, D.Tick, LightAisle, Local ? Circuit : INDEX_NONE, Requested))
            return Farm.Stop(false);
    }
    if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
    Observe(0);
    if (Farm.bFinished) return;
    F.Scene = FPlatformTime::Cycles64();
    F.Rack = Lights.Level(0, D.Target);
    F.Top = Lights.Level(0, D.Roof);
    F.Source = SourceIndex();
    F.Plant = Farm.Replay[Farm.Step].Source;
    F.Eye = Farm.Observer->GetActorLocation();
    F.Look = Farm.Observer->GetActorRotation();
    F.Bias = Post.AutoExposureBias;
    F.Fov = Farm.Observer->GetCameraComponent()->FieldOfView;
    if (Events) Record(TEXT("frame"));
    D.Pending = D.Frame;
    Farm.Timing.Mark(D.Frame++);
    if (++D.Tick == Part.Count)
    {
        if (D.bImages) FScreenshotRequest::RequestScreenshot(
            Farm.Output / FString::Printf(TEXT("dimmer-%s.png"), Part.Id), false, false);
        ++D.Stage;
        D.Tick = 0;
    }
}
