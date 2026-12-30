// Opt-in local observer drive. Timed runs neither read back frames nor write per tick.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmOptics.h"
#include "FarmProfile.h"
#include "FarmSite.h"
#include "Algo/BinarySearch.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformApplicationMisc.h"
#include "Misc/FileHelper.h"
#include "RenderUtils.h"
#include "UnrealClient.h"

class FFarmBenchmark
{
public:
    // The first west cross-aisle transfer in each of the two distributed recordings.
    // Includes the high pass with downwash, the descent and entry at the next lane.
    static constexpr double Length = 64.;
    FString Scene, Route;
    double SourceStart = 0., From = 0., Duration = Length;
    double Vigor = .5;
    int32 Scale = 100, Limit = 0, CaptureFPS = 0, Images = 0;
    FIntPoint Size = FIntPoint(1920, 1080);
    bool bFull = false, bOffscreen = false, bPulse = false;
    bool bTimedPulse = false, bDark = false;
    bool bGuardAO = false;
    FQuat PreviousLook = FQuat::Identity;
    uint64 GuardUntil = 0;
    bool bStarted = false, bReady = false, bHot = false;
    enum class EStage { Warmup, Run, Drain, Finish };
    EStage Stage = EStage::Warmup;
    uint64 WindowQPC = 0, StartQPC = 0;
    int32 Tick = 0, Ordinal = 0;
    FString Csv;

    bool Matches(const FFarmSite& Site, TConstArrayView<FFarmFrame> Frames) const
    {
        const bool Jiande = Scene == TEXT("jiande");
        const TCHAR* Session = Jiande ? TEXT("34367d76-a448-4cdb-858c-6ad21e527242")
                                      : TEXT("145967bb-3e3e-4610-9069-90e0dd45ba32");
        return Site.bRecorded && Site.Recording && !Site.bExternal && Site.Map.Farm == Scene &&
            Site.Map.Seed == (Jiande ? 219 : 802) && Site.Map.PlantsPerM == 5. && Site.Map.Display.Vigor == Vigor &&
            Site.Lights.Valid() && (Site.Lights.Level(INDEX_NONE, INDEX_NONE) == 1.f) == bFull &&
            !Frames.IsEmpty() && Frames[0].SessionId == Session && Frames[0].Time <= SourceStart &&
            Frames.Last().Time >= SourceStart + FMath::Max(Length, From + Duration);
    }

    // Reuse the walk's collision-tested positions. The free camera looks into both
    // racks, checks the full depth of a lane and turns back quickly while moving.
    static const TCHAR* Free(const FFarmWalk& Walk, double T, FVector& Eye, FRotator& Look)
    {
        const auto Shot = Walk.Tour(.8 * T);
        Eye = Shot.Eye;
        Look = Shot.Look;
        auto Glance = [T](double Begin, double End, double Rise)
        {
            return FMath::SmoothStep(Begin, Begin + Rise, T) * FMath::SmoothStep(0., Rise, End - T);
        };
        const double Left = Glance(4., 9., .9);
        const double Right = Glance(10., 14., .8);
        const double Back = Glance(15., 17.6, .53) + Glance(51., 53.6, .53);
        const double Fruit = Glance(44., 49., .85);
        const double Side = Left + Right + Fruit;
        Eye.Z = FMath::Lerp(Eye.Z, 140., Side);
        Look.Pitch = FMath::Lerp(Look.Pitch, -9., Side);
        Look.Yaw += -76. * Left + 74. * Right + 171. * Back - 71. * Fruit;
        if (Back > 0) return TEXT("turn_back");
        if (Left > 0 || Fruit > 0) return TEXT("left_fruit");
        if (Right > 0) return TEXT("right_leaves");
        return Shot.Aisle.IsEmpty() ? TEXT("cross") : TEXT("long_view");
    }
};

bool FFarmExplore::PrepareBenchmark()
{
    const TCHAR* Cmd = FCommandLine::Get();
    FString Route;
    if (!FParse::Value(Cmd, TEXT("FarmBenchmark="), Route)) return !FParse::Param(Cmd, TEXT("FarmBenchmark"));
    FString Scene, AircraftId, Output, File;
    const bool Offscreen = FParse::Param(Cmd, TEXT("RenderOffscreen"));
    if ((Route != TEXT("free") && Route != TEXT("follow")) ||
        !FParse::Value(Cmd, TEXT("Site="), Scene) || (Scene != TEXT("fuyang") && Scene != TEXT("jiande")) ||
        (FParse::Value(Cmd, TEXT("Airframe="), AircraftId) && AircraftId != TEXT("04")) ||
        !FParse::Value(Cmd, TEXT("FarmOutput="), Output) || Output.IsEmpty() || Resume ||
        FParse::Param(Cmd, TEXT("Observe")) || FParse::Param(Cmd, TEXT("ExploreCheck")) ||
        FParse::Param(Cmd, TEXT("ExploreAisle")) || FParse::Value(Cmd, TEXT("LayoutFile="), File) ||
        FPaths::FileExists(Output / TEXT("benchmark.csv")) || FPaths::FileExists(Output / TEXT("explore-check.txt")))
    {
        UE_LOG(LogFarm, Error, TEXT("FarmBenchmark requires a local 04 full site and a new -FarmOutput folder."));
        return false;
    }
    Benchmark = MakeShared<FFarmBenchmark>();
    auto& B = *Benchmark;
    B.Route = Route;
    B.Scene = Scene;
    B.SourceStart = Scene == TEXT("jiande") ? 346. : 287.;
    B.bFull = FParse::Param(Cmd, TEXT("SiteFullLights"));
    B.bOffscreen = Offscreen;
    auto Number = [Cmd](const TCHAR* Option, double& Value)
    {
        FString Text;
        if (!FParse::Value(Cmd, Option, Text)) return true;
        if (!Text.IsNumeric()) return false;
        Value = FCString::Atod(*Text);
        return FMath::IsFinite(Value);
    };
    if (!Number(TEXT("BenchVigor="), B.Vigor) || B.Vigor < 0. || B.Vigor > 1.) return false;
    if (!Number(TEXT("BenchFrom="), B.From)) return false;
    B.Duration = B.Length - B.From;
    if (!Number(TEXT("BenchDuration="), B.Duration)) return false;
    FString Rate;
    if (FParse::Value(Cmd, TEXT("BenchCaptureFPS="), Rate))
    {
        B.CaptureFPS = FCString::Atoi(*Rate);
        if (!Offscreen || B.CaptureFPS < 1 || B.CaptureFPS > 240 ||
            Rate != FString::FromInt(B.CaptureFPS)) return false;
        TArray<FString> Prior;
        IFileManager::Get().FindFiles(Prior, *(Output / TEXT("main_*.png")), true, false);
        if (!Prior.IsEmpty() || FPaths::FileExists(Output / TEXT("observer.csv"))) return false;
    }
    // A separate offscreen clip can follow the free camera past the rewind
    // through the end of the turn. Timed passes always retain the 64 s limit.
    const double End = B.CaptureFPS && Route == TEXT("free") ? B.Length + 4. : B.Length;
    if (B.From < 0. || B.Duration < 0. || (!B.CaptureFPS && B.Duration == 0.) ||
        B.From + B.Duration > End) return false;
    if (B.CaptureFPS) B.Images = FMath::Max(1, FMath::CeilToInt(B.Duration * B.CaptureFPS - 1.e-9));
    B.bPulse = FParse::Param(Cmd, TEXT("BenchLightPulse"));
    if (B.bPulse && (B.Images < 18 || B.bFull)) return false;
    B.bTimedPulse = FParse::Param(Cmd, TEXT("BenchTimedPulse"));
    B.bGuardAO = FarmTraceTrial(TEXT("FarmGuardAO")) && FarmTraceTrial(TEXT("FarmAOReuse")) && !FarmTransferTrial();
    if (B.bTimedPulse && (B.CaptureFPS || B.bFull || B.Duration < 4.)) return false;
    CheckMode = TEXT("benchmark");
    Selected[0] = Scene == TEXT("jiande") ? 2 : 1;
    Selected[1] = 2;
    Selected[2] = 0;
    bRealtimeReplay = true;
    Applied.SelectPreset(FParse::Param(Cmd, TEXT("SiteMaximum")) ? 4 : 2);
    const bool UHD = FParse::Param(Cmd, TEXT("Bench4K"));
    if (UHD) B.Size = FIntPoint(3840, 2160);
    Applied.Value[FFarmSettings::Resolution] = UHD ? 4 : 2;
    Applied.Value[FFarmSettings::Display] = UHD ? 1 : 0;
    if (FParse::Param(Cmd, TEXT("BenchLimit60"))) B.Limit = 60;
    Applied.Value[FFarmSettings::Limit] = B.Limit ? 2 : 5;
    Applied.Value[FFarmSettings::VSync] = Applied.Value[FFarmSettings::Stats] = 0;
    FString Percentage;
    if (FParse::Value(Cmd, TEXT("BenchScale="), Percentage))
    {
        B.Scale = FCString::Atoi(*Percentage);
        if (Percentage != FString::FromInt(B.Scale)) return false;
    }
    const int32 Scales[] = {50, 67, 80, 90, 100};
    const int32 Index = MakeArrayView(Scales).IndexOfByKey(B.Scale);
    if (Index == INDEX_NONE) return false;
    Applied.Value[FFarmSettings::Scale] = Index;
    return true;
}

void FFarmExplore::ApplyBenchmarkVigor(FFarmSite& Next) const
{
    FString Value;
    if (FParse::Value(FCommandLine::Get(), TEXT("BenchVigor="), Value))
        Next.Map.Display.Vigor = Benchmark->Vigor;
}

void FFarmExplore::UpdateBenchmark()
{
    const uint64 QPC = FPlatformTime::Cycles64();
    using EStage = FFarmBenchmark::EStage;
    auto& B = *Benchmark;
    if (!B.bStarted)
    {
        if (Page != EFarmPage::Home) return Farm.Stop(false);
        if (!B.bOffscreen)
        {
            // Leave the original title bar in place for the guarded desktop
            // focus check, including before changing to a borderless 4K view.
            // Never change focus or suspend the clock during a measured pass.
            if (!B.WindowQPC) B.WindowQPC = QPC;
            const double Wait = FPlatformTime::ToSeconds64(QPC - B.WindowQPC);
            if (Wait < 2.5) return;
            if (!FPlatformApplicationMisc::IsThisApplicationForeground())
            {
                if (Wait < 15.) return;
                UE_LOG(LogFarm, Error, TEXT("FarmBenchmark timed out waiting for the foreground window."));
                return Farm.Stop(false);
            }
            UE_LOG(LogFarm, Display, TEXT("FarmBenchmark foreground verified before loading after %.3f s"), Wait);
            Applied.ApplyDisplay();
        }
        B.bStarted = true;
        return Start();
    }
    auto* Viewport = Farm.GetWorld()->GetGameViewport()->Viewport;
    if (Page != EFarmPage::World || !Viewport || Viewport->GetSizeXY() != B.Size ||
        !Site || !bLoaded || bFallback || Farm.AirframeId != TEXT("04"))
    {
        UE_LOG(LogFarm, Error, TEXT("FarmBenchmark requires the specified viewport, scene and aircraft."));
        return Farm.Stop(false);
    }
    if (!B.bReady)
    {
        if (!B.Matches(*Site, Farm.Replay) || Farm.ViewportWriter)
        {
            UE_LOG(LogFarm, Error, TEXT("FarmBenchmark expected the bundled Fuyang 08 or Jiande 03 recording."));
            return Farm.Stop(false);
        }
        Camera = B.Route == TEXT("free") ? EFarmCamera::Free : EFarmCamera::Follow;
        Farm.View = B.Route;
        Farm.SetLens();
        MessageTime = 0;
        bHUD = false;
        if (B.CaptureFPS) Farm.ViewportWriter = MakeShared<FOptics>(&Farm, Farm.Output);
        else Farm.Timing.Begin(Farm.Output);
        // The real window is paced by DXGI. The offscreen viewport has no
        // present, so honour the same two-frame limit as offline sample runs.
        Farm.bQueuePair = B.bOffscreen && !B.CaptureFPS && FParse::Param(FarmArguments(), TEXT("QueuePair"));
        if (Farm.ViewportWriter || Farm.bQueuePair)
            UGameViewportClient::OnViewportRendered().AddUObject(&Farm, &AFarmMode::CaptureObserver);
        B.Csv = TEXT("qpc,scene,route,lights,pass,elapsed_s,source_s,frame,phase,eye_x_cm,eye_y_cm,eye_z_cm,")
                TEXT("pitch_deg,yaw_deg,roll_deg,aisle,body_aisle,plant_s,active,stage,mode,rhi_rt,qpc_hz,")
                TEXT("session,seed,airframe,width,height,quality,scale,cap,ordinal,route_s,offscreen,capture_fps,")
                TEXT("body_x_cm,body_y_cm,body_z_cm,rpm1,phase1,hfov_deg,focus_cm,exposure_ev,shutter_s,spot,")
                TEXT("shown_x_cm,shown_y_cm,shown_z_cm,body_fraction");
        if (B.bTimedPulse || B.bPulse || B.bGuardAO)
            B.Csv += TEXT(",circuit_mean,direct_grid,probe_updates,ao_scale,direct_spp");
        B.Csv += TEXT("\n");
        B.Csv.Reserve(8 * 1024 * 1024);
        B.bReady = true;
    }
    auto Settle = [&]()
    {
        if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
    };
    auto* Writer = Farm.ViewportWriter.Get();
    if (Writer && !Writer->Pump()) return Farm.Stop(false);
    if (Farm.PendingShot != INDEX_NONE || (Writer && Writer->Backlogged()))
    {
        ++Farm.ReadbackWaitTicks;
        return Settle();
    }
    if (B.Stage == EStage::Finish)
    {
        if (Writer ? Writer->Pending() : !Farm.Timing.Finished()) return;
        if (!FFileHelper::SaveStringToFile(B.Csv, *(Farm.Output / TEXT("benchmark.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_NoReplaceExisting))
            return Farm.Stop(false);
        UE_LOG(LogFarm, Display, TEXT("FarmBenchmark passed, frames=%d"), B.Ordinal);
        return FinishCheck();
    }

    const bool Warm = B.Stage == EStage::Warmup;
    const bool Run = B.Stage == EStage::Run;
    if (Run && !B.Tick) B.StartQPC = QPC;
    const double Elapsed = Warm ? 0. : FPlatformTime::ToSeconds64(QPC - B.StartQPC);
    const double Cursor = Writer ? double(B.Ordinal) / B.CaptureFPS : Elapsed;
    const double Time = B.From + FMath::Min(Cursor, B.Duration);
    // Wall-clock tests use a separate switch. Repeat the same half-second
    // outage in both passes, independent of the number of rendered frames.
    const bool Dark = (B.bPulse && B.Ordinal >= 5 && B.Ordinal < 13) ||
                      (B.bTimedPulse && Elapsed >= 2. && Elapsed < 2.5);
    if (Run && Dark != B.bDark)
    {
        B.bDark = Dark;
        if (Dark) Site->Lights.Set(INDEX_NONE, INDEX_NONE, 0.f);
        else Site->Lights.Reset();
        Farm.ResetViewHistory();
        UE_LOG(LogFarm, Display, TEXT("BenchLightPulse frame=%d power=%.6f"), B.Ordinal,
               Site->Lights.Level(INDEX_NONE, INDEX_NONE));
    }
    const double Target = B.SourceStart + Time;
    const int32 Next = Algo::UpperBoundBy(Farm.Replay, Target, &FFarmFrame::Time) - 1;
    if (Warm && !B.Tick) Farm.LastIndex = INDEX_NONE; // Rewind invalidates the previous take's motion.
    const bool Changed = Next != Farm.Step || Farm.LastIndex == INDEX_NONE;
    if (Changed)
    {
        Farm.Stride = Farm.LastIndex == INDEX_NONE ? 1 : Next - Farm.Step;
        Farm.Step = Next;
    }
    else Settle();

    const auto& State = Farm.Replay[Farm.Step];
    ApplyPose(Target - State.Time, !Changed);
    if (Farm.bFinished) return;
    const FString Lane = Site->Walk.Aisle(State.Position);
    auto* Lens = Farm.Observer->GetCameraComponent();
    const TCHAR* Phase;
    if (Camera == EFarmCamera::Free)
    {
        Phase = B.Free(Site->Walk, Time, Eye, Look);
        Observe(0);
    }
    else
    {
        const auto Shot = TrackedView();
        Phase = Lane.IsEmpty() ? TEXT("cross") : Lane == TEXT("A01") ? TEXT("downwash") : TEXT("return");
        Farm.Observer->SetActorLocationAndRotation(Shot.Eye, Shot.Look);
        Lens->SetFieldOfView(Shot.Fov);
        Lens->PostProcessSettings.DepthOfFieldFocalDistance = Shot.Focus;
        Site->Update(Farm, Shot.Eye, {});
    }
    if (Farm.bFinished) return;
    if (B.bGuardAO)
    {
        // A rapid pan exposes strips with no valid occlusion history. Base
        // the decision on the displayed lens, independent of replay rate.
        const FQuat Now = Lens->GetComponentQuat();
        if (Warm && !B.Tick) B.GuardUntil = 0;
        else if (B.PreviousLook.AngularDistance(Now) > FMath::DegreesToRadians(.01 * Lens->FieldOfView))
            B.GuardUntil = GFrameCounter + 5; // current frame and four stable frames
        B.PreviousLook = Now;
        Site->Lights.SetTurnGuard(GFrameCounter < B.GuardUntil);
    }
    if (Events) Record(TEXT("frame"));
    const FVector P = Farm.Observer->GetActorLocation();
    const FRotator R = Farm.Observer->GetActorRotation();
    const auto& Post = Lens->PostProcessSettings;
    FVector Mount;
    const bool Spot = Spotlight.Eye(Mount);
    if (Spot != Spotlight.bOn) return Farm.Stop(false);
    // Audit the placed mesh separately from the immutable source columns.
    static const FString Root(TEXT("airframe"));
    const auto* Airframe = Farm.Body.FindRef(Root).Get();
    if (!Airframe) return Farm.Stop(false);
    const FVector Shown = Airframe->GetComponentLocation() -
        Airframe->GetComponentQuat().RotateVector(Farm.Pivots[Root]);
    const TCHAR* Stage = Warm ? TEXT("warmup") : !Run ? TEXT("drain") : Writer ? TEXT("capture") : TEXT("run");
    B.Csv.Appendf(TEXT("%llu,%s,%s,%s,%s,%.9f,%.9f,%d,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%s,%s,%.9f,%d,")
                  TEXT("%s,%s,%d,%.0f,%s,%d,%s,%d,%d,%d,%d,%d,%d,%.9f,%d,%d,")
                  TEXT("%.5f,%.5f,%.5f,%.6f,%.9f,%.5f,%.5f,%.6f,%.8f,%d,%.5f,%.5f,%.5f,%.9f"),
        QPC, *B.Scene, *B.Route, B.bFull ? TEXT("full") : TEXT("default"), B.bHot ? TEXT("hot") : TEXT("cold"),
        Elapsed, State.Time, State.Index, Phase, P.X, P.Y, P.Z, R.Pitch, R.Yaw, R.Roll, *Site->Aisle, *Lane,
        State.Source, State.Count, Stage, FarmRaster() ? TEXT("raster") : TEXT("hardware"), int32(IsRayTracingEnabled()),
        1. / FPlatformTime::GetSecondsPerCycle64(), *State.SessionId, Site->Map.Seed, *Farm.AirframeId,
        B.Size.X, B.Size.Y, Applied.Value[FFarmSettings::Preset], B.Scale, B.Limit, Run ? B.Ordinal : -1,
        Time, int32(B.bOffscreen), B.CaptureFPS, State.Position.X, State.Position.Y, State.Position.Z,
        State.RPM.X, State.Phase.X, Lens->FieldOfView, Post.DepthOfFieldFocalDistance, Post.AutoExposureBias,
        Farm.ShutterSeconds, int32(Spot), Shown.X, Shown.Y, Shown.Z, BodyFraction);
    if (B.bTimedPulse || B.bPulse || B.bGuardAO)
    {
        static auto* Grid = IConsoleManager::Get().FindConsoleVariable(TEXT("r.MegaLights.DownsampleMode"));
        static auto* TraceBudget = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"));
        static auto* AO = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.DownsampleFactor"));
        static auto* Samples = IConsoleManager::Get().FindConsoleVariable(TEXT("r.MegaLights.NumSamplesPerPixel"));
        B.Csv.Appendf(TEXT(",%.6f,%d,%d,%d,%d"), Site->Lights.Level(INDEX_NONE, INDEX_NONE), Grid ? Grid->GetInt() : -1,
                      TraceBudget ? TraceBudget->GetInt() : -1, AO ? AO->GetInt() : -1,
                      Samples ? Samples->GetInt() : -1);
    }
    B.Csv += TEXT("\n");

    ++B.Tick;
    if (Run)
    {
        if (Writer)
        {
            Farm.PendingTime = State.Time;
            Farm.PendingShot = B.Ordinal;
        }
        else Farm.Timing.Mark(B.Ordinal);
        ++B.Ordinal;
        if (Writer ? B.Ordinal < B.Images : Elapsed < B.Duration) return;
        B.Stage = EStage::Drain;
    }
    else if (Warm && B.Tick >= 48) B.Stage = EStage::Run;
    else if (!Warm && B.Tick >= 16)
    {
        B.Stage = B.bHot || Writer ? EStage::Finish : EStage::Warmup;
        B.bHot = true;
    }
    else return;
    B.Tick = 0;
}
