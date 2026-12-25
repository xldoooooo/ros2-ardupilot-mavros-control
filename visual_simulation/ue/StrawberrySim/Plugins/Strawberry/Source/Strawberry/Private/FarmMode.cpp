// Standalone viewer. A fixed sequence advances by source sample, a live viewer
// consumes one complete message at a time and never integrates a new state.
#include "FarmMode.h"
#include "FarmState.h"
#include "FarmOptics.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformMemory.h"
#include "Kismet/GameplayStatics.h"
#include "ProceduralMeshComponent.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY(LogFarm);

AFarmMode::AFarmMode()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    DefaultPawnClass = nullptr;
    HUDClass = nullptr;
}

// The observer can run interactively or offscreen on the real RHI.
void AFarmMode::StartPlay()
{
    Super::StartPlay();
    SetActorHiddenInGame(false);
    SetActorTickEnabled(true);
    const TCHAR* Cmd = FCommandLine::Get();
    FString Folder = FPaths::ProjectDir() / TEXT("FarmData");
    Farm = TEXT("fuyang");
    View = TEXT("follow");
    Output = FPaths::ProjectSavedDir() / TEXT("Farm");
    FParse::Value(Cmd, TEXT("Farm="), Farm);
    FParse::Value(Cmd, TEXT("FarmData="), Folder);
    FParse::Value(Cmd, TEXT("FarmOutput="), Output);
    FParse::Value(Cmd, TEXT("View="), View);
    FParse::Value(Cmd, TEXT("StartFrame="), Start);
    FParse::Value(Cmd, TEXT("RunFrames="), Frames);
    FParse::Value(Cmd, TEXT("SaveEvery="), Still);
    FParse::Value(Cmd, TEXT("Stride="), Stride);
    if (Frames < 0 || Still < 0) return Stop(false);
    Warmup = 36;
    FParse::Value(Cmd, TEXT("Warmup="), Warmup);
    if (Warmup < 0) return Stop(false);
    bPaced = FParse::Param(Cmd, TEXT("Paced"));
    bResearch = FParse::Param(Cmd, TEXT("Research"));
    if (bResearch && FParse::Param(Cmd, TEXT("Detail")))
    {
        UE_LOG(LogFarm, Error, TEXT("Research sensors require the original geometry. Remove -Detail."));
        return Stop(false);
    }
    FPaths::NormalizeDirectoryName(Folder);
    IFileManager::Get().MakeDirectory(*Output, true);
    UE_LOG(LogFarm, Display, TEXT("Site=%s view=%s data=%s output=%s"), *Farm, *View, *Folder, *Output);
    auto Set = [](const TCHAR* Key, int32 Value)
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Key)) Var->Set(Value, ECVF_SetByCode);
    };
    if (FParse::Param(Cmd, TEXT("Temporal")) || FParse::Param(Cmd, TEXT("SensorTemporal")))
        Set(TEXT("r.AntiAliasingMethod"), 4);
    if (FParse::Param(Cmd, TEXT("Lumen")))
    {
        Set(TEXT("r.DynamicGlobalIlluminationMethod"), 1);
        Set(TEXT("r.ReflectionMethod"), 1);
    }
    for (const TCHAR* Name : {TEXT("r.DynamicGlobalIlluminationMethod"), TEXT("r.AntiAliasingMethod"),
                              TEXT("r.ReflectionMethod"), TEXT("r.ScreenPercentage"), TEXT("r.Nanite")})
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Name))
            UE_LOG(LogFarm, Display, TEXT("%s = %s"), Name, *Var->GetString());
    }
    Observer = GetWorld()->SpawnActor<ACameraActor>();
    auto* Camera = Observer->GetCameraComponent();
    Camera->bConstrainAspectRatio = false;
    auto& Post = Camera->PostProcessSettings;
    Post.bOverride_AutoExposureMethod = true;
    Post.AutoExposureMethod = AEM_Manual;
    Post.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Post.AutoExposureApplyPhysicalCameraExposure = false;
    Post.bOverride_AutoExposureBias = true;
    Post.AutoExposureBias = View == TEXT("canopy") ? -.85f : 0.f;
    FParse::Value(Cmd, TEXT("Exposure="), Post.AutoExposureBias);
    Post.bOverride_BloomIntensity = true;
    Post.BloomIntensity = .17f;
    Post.bOverride_VignetteIntensity = true;
    Post.VignetteIntensity = .18f;
    Post.bOverride_AmbientOcclusionIntensity = true;
    Post.AmbientOcclusionIntensity = .9f;
    Post.bOverride_AmbientOcclusionRadius = true;
    Post.AmbientOcclusionRadius = 14;
    if (View == TEXT("berries"))
    {
        Post.bOverride_DepthOfFieldFocalDistance = true;
        Post.DepthOfFieldFocalDistance = 29.73f;
        Post.bOverride_DepthOfFieldFstop = true;
        Post.DepthOfFieldFstop = 15;
    }
    auto* Player = GetWorld()->GetFirstPlayerController();
    if (!Player || (Farm != TEXT("fuyang") && Farm != TEXT("jiande")) || !Import(Folder / Farm))
        return Stop(false);
    Player->bAutoManageActiveCameraTarget = false;
    Player->SetViewTarget(Observer);
    if (View == TEXT("canopy"))
        for (auto& Pair : Body) Pair.Value->SetVisibility(false);
    FString Sensors;
    if (FParse::Value(Cmd, TEXT("Sensors="), Sensors))
    {
        Optics = MakeShared<FOptics>(this, Output);
        if (Sensors == TEXT("down") || Sensors == TEXT("both")) Optics->Add(true, Body);
        if (Sensors == TEXT("gimbal") || Sensors == TEXT("both")) Optics->Add(false, Body);
        if (Sensors != TEXT("down") && Sensors != TEXT("gimbal") && Sensors != TEXT("both")) return Stop(false);
        if (bResearch) GetWorld()->GetGameViewport()->bDisableWorldRendering = true;
    }
    else if (bResearch) return Stop(false);
    FString Sample, Samples;
    if (FParse::Value(Cmd, TEXT("StatePort="), Port))
    {
        if (Port < 1 || Port > 65535) return Stop(false);
    }
    else if (FParse::Value(Cmd, TEXT("FarmReplay="), Sample))
    {
        FParse::Value(Cmd, TEXT("Samples="), Samples);
        if (!OpenReplay(Samples / Sample)) return Stop(false);
        if (Stride < 1 || !Replay.IsValidIndex(Start)) return Stop(false);
        if (Frames == 0) Frames = FMath::DivideAndRoundUp(Replay.Num() - Start, Stride);
    }
    FString List;
    if (FParse::Value(Cmd, TEXT("Sequence="), List, false))
    {
        TArray<FString> Tokens;
        List.ParseIntoArray(Tokens, TEXT("+"), true);
        for (const FString& Token : Tokens) Sequence.Add(FCString::Atoi(*Token));
        Frames = Sequence.Num();
    }
    Metrics = TEXT("step,frame,t,source_s,wall_s,interval_ms,apply_ms,rss_mib,cpu_pct,organs,")
              TEXT("rpm1,phase1,rpm2,phase2,rpm3,phase3,rpm4,phase4,x_cm,y_cm,z_cm,qx,qy,qz,qw\n");
}

void AFarmMode::Tick(float Delta)
{
    Super::Tick(Delta);
    if (bFinished) return;
    if (Optics && !Optics->Pump()) return Stop(false);
    if (bStopping)
    {
        if (!Optics || !Optics->Pending()) Stop(true);
        return;
    }
    // Hold the offline cursor until the entire exposure fits. This wait is
    // visible in wall_s. Never throttle a live source or skip a physical state.
    if (!Port && Optics && Optics->Backlogged())
    {
        ++ReadbackWaitTicks;
        return;
    }
    const double Now = FPlatformTime::Seconds();
    FFarmFrame Frame;
    // Start the producer clock only once both render targets have warmed up.
    if (Port && !Warmup && !Receiver)
    {
        Receiver = MakeShared<FReceiver>();
        if (!Receiver->Connect(Port)) return Stop(false);
    }
    if (Receiver)
    {
        int32 Result = Receiver->Poll(Farm, Frame, Sparse);
        if (Result == 0) return;
        if (Result == -1 && Step > 0) {bStopping = true; return;}
        if (Result < 0 || (!Frame.Sensor.IsEmpty() && !Optics)) return Stop(false);
    }
    else if (!Replay.IsEmpty())
    {
        const int32 Index = Sequence.IsEmpty() ? Start + Step * Stride : Sequence[Step];
        if (!Replay.IsValidIndex(Index)) return Stop(false);
        Frame = Replay[Index];
        // In paced playback, wait for the source timestamp. Never generate an extra
        // exposure or skip a recorded state to make up for a slow render.
        if (bPaced && Step > 0 && Sequence.IsEmpty() && Now - PlaybackStart < Frame.Time - Replay[Start].Time) return;
    }
    else
    {
        Frame.Index = Step;
        if (View == TEXT("drone")) Frame.Position = FVector(-10, 0, 125);
        if (View == TEXT("aisle")) Frame.Position = FVector(300, 0, 175);
        if (View == TEXT("canopy")) Frame.Position = FVector(610, 0, 225);
    }
    if (!Apply(Frame, MakeArrayView(Sparse).Slice(Frame.Offset, Frame.Count * 20))) return Stop(false);
    if (Optics && !Optics->Expose(Frame, Warmup > 0, Still > 0 && Step % Still == 0,
                                  Frame.Sensor.IsEmpty() ? nullptr : Receiver)) return Stop(false);
    CpuMs = (FPlatformTime::Seconds() - Now) * 1000;
    if (Warmup > 0)
    {
        --Warmup;
        return;
    }
    Record(Frame);
    if (Still > 0 && Step % Still == 0 && !bResearch)
    {
        const FString File = FString::Printf(TEXT("main_%06d.png"), Frame.Index);
        FScreenshotRequest::RequestScreenshot(Output / File, false, false);
    }
    ++Step;
    if (Frames > 0 && Step >= Frames) bStopping = true;
}

void AFarmMode::Record(const FFarmFrame& Frame)
{
    const double Now = FPlatformTime::Seconds();
    if (!Step) PlaybackStart = Now;
    const double Ms = Step ? (Now - LastTime) * 1000 : 0;
    LastTime = Now;
    const double Rss = FPlatformMemory::GetStats().UsedPhysical / 1048576.;
    Metrics += FString::Printf(TEXT("%d,%d,%.9f,%.9f,%.9f,%.5f,%.5f,%.2f,%.2f,%d,")
        TEXT("%.5f,%.9f,%.5f,%.9f,%.5f,%.9f,%.5f,%.9f,%.5f,%.5f,%.5f,%.9f,%.9f,%.9f,%.9f\n"),
        Step, Frame.Index, Frame.Time, Frame.Source, Now - PlaybackStart, Ms, CpuMs, Rss, FPlatformTime::GetCPUTime().CPUTimePct, Frame.Count,
        Frame.RPM.X, Frame.Phase.X, Frame.RPM.Y, Frame.Phase.Y, Frame.RPM.Z, Frame.Phase.Z,
        Frame.RPM.W, Frame.Phase.W, Frame.Position.X, Frame.Position.Y, Frame.Position.Z,
        Frame.Rotation.X, Frame.Rotation.Y, Frame.Rotation.Z, Frame.Rotation.W);
    if (Frame.Index == 192 || Step == 0)
        UE_LOG(LogFarm, Display, TEXT("Step=%d frame=%d t=%.6f source=%.6f organs=%d rpm=%.2f phase=%.7f"),
               Step, Frame.Index, Frame.Time, Frame.Source, Frame.Count, Frame.RPM.X, Frame.Phase.X);
}

void AFarmMode::Stop(bool Success)
{
    bFinished = true;
    if (!Success) UE_LOG(LogFarm, Error, TEXT("Invalid assets, source state or connection at step %d"), Step);
    UE_LOG(LogFarm, Display, TEXT("Completed %d rendered source states, readback wait ticks=%d"), Step, ReadbackWaitTicks);
    FPlatformMisc::RequestExitWithStatus(false, Success ? 0 : 2);
}

void AFarmMode::EndPlay(const EEndPlayReason::Type Reason)
{
    if (!Metrics.IsEmpty())
        FFileHelper::SaveStringToFile(Metrics, *(Output / TEXT("frames.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    if (Optics) Optics->Finish();
    Receiver.Reset();
    Super::EndPlay(Reason);
}
