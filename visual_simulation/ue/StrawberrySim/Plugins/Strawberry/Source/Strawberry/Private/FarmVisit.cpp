// Life cycle and reproducible viewport checks for the local player's worlds.
#include "FarmExplore.h"
#include "FarmSite.h"
#include "FarmMode.h"
#include "FarmMesh.h"
#include "FarmProfile.h"
#include "FarmTransfer.h"
#include "FarmLightingJob.h"
#include "SFarmMenu.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "UnrealClient.h"

void FFarmExplore::FinishCheck()
{
    // Shipping builds omit the log. Only an explicit end-of-test signal may
    // mark the run complete; a normal early window close must still fail.
    Farm.Stop(FFileHelper::SaveStringToFile(TEXT("passed\n"), *(Farm.Output / TEXT("explore-check.txt")),
                                          FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM));
}

// Exercise the real cancel button with a live, dimmed reference view behind it.
// A successful retry then crosses both cache namespaces and returns to Fuyang.
void FFarmExplore::CheckLightingJourney()
{
    if (FParse::Param(FCommandLine::Get(), TEXT("RetryRendererCheck"))) return CheckLightingRetry();
    using P = EFarmPage;
    auto Fail = [&]
    {
        UE_LOG(LogFarm, Error, TEXT("LightingJourney step=%d page=%d"), CheckStep, int32(Page));
        Farm.Stop(false);
    };
    if (!FarmRaster() || !Menu) return Fail();
    const bool StopBeforeWatch = FParse::Param(FCommandLine::Get(), TEXT("CancelWatchLoad"));
    if (Page == P::Loading)
    {
        // Never advance a prospective observer to scene entry in this test.
        if (CheckStep == 2 && StopBeforeWatch)
        {
            if (!PendingSite || !PendingSite->bExternal || !LightingJob) return Fail();
            if (SincePage <= .08f) return;
        }
        if (CheckStep == 2 && LightingJob && SincePage > .08f)
        {
            if (!bCanCancelLighting || LightingTask.IsReady()) return Fail();
            if (!CheckWait++)
            {
                FScreenshotRequest::RequestScreenshot(Farm.Output / TEXT("cancel.png"), true, false);
                return;
            }
            if (FScreenshotRequest::IsScreenshotRequested()) return;
            if (!Menu->Activate(EFarmAction::Back, 0) || !LightingJob->Cancel.Load()) return Fail();
            CheckWait = 0;
            ++CheckStep;
            return;
        }
        return Load();
    }
    if (!bLoaded || FScreenshotRequest::IsScreenshotRequested() || ++CheckWait < 24) return;
    CheckWait = 0;
    auto Location = [this](const TCHAR* Name)
    {
        return Site && Site->Map.Farm == Name && Site->LightingData && Site->bRecorded && CanContinue();
    };
    auto Select = [this](int32 Index)
    {
        MapPath.Reset();
        Selected[0] = Index;
        Selected[2] = 0;
        Start();
    };
    auto Shot = [this](const TCHAR* Name)
    {
        MessageTime = 0;
        FScreenshotRequest::RequestScreenshot(Farm.Output / Name, false, false);
    };
    UE_LOG(LogFarm, Display, TEXT("LightingJourney step=%d page=%d"), CheckStep, int32(Page));
    switch (CheckStep++)
    {
    case 0:
        if (!Location(TEXT("fuyang"))) return Fail();
        bPaused = true;
        bHUD = false;
        SetCamera(EFarmCamera::Free);
        FrameAisle(true);
        SetLevel(0, .37f);
        break;
    case 1:
        if (!CanFrameAisle() || FramedAisle != 3 || !FMath::IsNearlyEqual(Level(0), .37f)) return Fail();
        // Latch the viewport before opening the second room.
        if (Photographed < 0)
        {
            Photographed = Farm.Step;
            Shot(TEXT("before.png"));
            --CheckStep;
            break;
        }
        if (StopBeforeWatch)
        {
            MapPath.Reset();
            Selected[0] = 2;
            Selected[2] = 3;
            Start();
        }
        else Select(0);
        break;
    case 3:
        if (Page != P::Pause || bHUD || !Location(TEXT("fuyang")) || !CanFrameAisle() || FramedAisle != 3 ||
            Selected[2] != 1 || Farm.Step != Photographed || !FMath::IsNearlyEqual(Level(0), .37f) ||
            !Menu->Activate(EFarmAction::Continue, 0)) return Fail();
        Record(TEXT("light_restored"));
        break;
    case 4:
        if (Page != P::World || !CanFrameAisle() || Farm.Step != Photographed) return Fail();
        Shot(TEXT("restored.png"));
        break;
    case 5: Select(0); break;
    case 6:
        if (Site || !Farm.Lighting.Prepared || Farm.Replay.Num() != 661 || !CanContinue()) return Fail();
        Shot(TEXT("sample.png"));
        break;
    case 7: Select(2); break;
    case 8:
        if (!Location(TEXT("jiande"))) return Fail();
        Shot(TEXT("jiande.png"));
        break;
    case 9: Select(1); break;
    case 10:
        if (!Location(TEXT("fuyang")) || !Site->LightingData->bHit || !CanFrameAisle()) return Fail();
        Shot(TEXT("reopened.png"));
        break;
    case 11: return FinishCheck();
    default: return Fail();
    }
}

void FFarmExplore::Unload()
{
    if (!bLoaded) return;
    Record(TEXT("unload_begin"));
    Live.Reset();
    LiveFirst = LiveStart = LiveLast = LiveRetry = 0;
    LiveConnections = LiveFrames = LiveEvents = 0;
    bLinked = bCheckedHold = false;
    PendingLink = {};
    LiveLog.Reset();
    CloseRig();
    Farm.Lighting.Close();
    if (Site) Site->Close();
    Site.Reset();
    Lab.Reset();
    Farm.GetWorld()->GetGameViewport()->bDisableWorldRendering = true;
    Controller->SetViewTarget(&Farm);
    if (Farm.Observer) Farm.Observer->Destroy();
    Farm.Observer = nullptr;
    Farm.LodTrace.Reset();
    TInlineComponentArray<UActorComponent*> Parts(&Farm);
    for (auto* Part : Parts)
        if (IsValid(Part) && !PersistentComponents.Contains(Part)) Part->DestroyComponent();
    PersistentComponents.Reset();
    Farm.Lighting = FFarmLighting();
    Farm.Discs.Reset();
    Farm.Blades.Reset();
    Farm.Body.Reset();
    Farm.Pivots.Reset();
    Farm.AirframeId = TEXT("01");
    Farm.Table = Farm.Previous = nullptr;
    Farm.OrganPatch.Empty();
    Farm.WindPatches.Empty();
    Farm.Motion.Empty();
    Farm.Sparse.Empty();
    Farm.Replay.Empty();
    Farm.LayoutHash.Reset();
    Farm.LastIndex = INDEX_NONE;
    Farm.Step = Farm.Frames = Farm.Start = Farm.Organs = 0;
    Farm.Stride = 1;
    BodyFraction = 0.;
    InitialLight.Reset();
    LightAisle = INDEX_NONE;
    LightPage = 0;
    bLoaded = bPlaying = bPaused = bEnded = bHoldVelocity = false;
    // Streaming can complete inside the game mode tick, with component ticks
    // still queued. Collect after this world tick, before LoadDelay expires.
    GEngine->ForceGarbageCollection(true);
    Record(TEXT("unload_end"));
}

// ENU metres in, UE centimetres out. Groups 0/1/2 are entry/middle/last.
// Normal inputs use the first aisle's West, East, Y+Width/2 and level 3 lip.
// Old 08: use West=5, East=7, NorthFace=.5 and ThirdLip=1.235 for its central bay.
// Advance is relative to the fitted pose. For neighbouring frames use .015*(frame-3).
static FFarmWalkShot FarmDensityPose(bool bJiande, int32 Group, double West, double East,
                                     double NorthFace, double ThirdLip, double Advance = 0.)
{
    struct FReference
    {
        double Depth, Side, Rise, Pitch, Yaw;
    };
    // The six fits use a 78-degree pinhole camera with no roll. The estimates
    // are derived from aisle vanishing points and adjacent board spacing.
    constexpr FReference Table[] =
    {
        {1.98, .7212, .7003, -16.0644, -10.6581},
        {2.02, .5561, .6871, -18.0567,   1.7979},
        {2.39, .4962, .6443, -12.6363,   6.1877},
        {1.76, .5188, .9512, -32.8296,   5.0983},
        {1.48, .5023, .4595, -23.8272,   4.5877},
        {1.35, .3953, .5085, -15.4422,   5.4813},
    };
    const int32 K = FMath::Clamp(Group, 0, 2);
    const auto& R = Table[(bJiande ? 3 : 0) + K];
    const int32 Last = FMath::Max(0, FMath::RoundToInt((East-West)*.5) - 1);
    const int32 Bay = K == 0 ? FMath::Min(1, Last) : K == 1 ? Last / 2 : Last;
    const double Center = West + 2 * Bay + 1;
    FFarmWalkShot Shot;
    Shot.Eye = FVector(Center - R.Depth + Advance, R.Side - NorthFace, ThirdLip + R.Rise) * 100.;
    Shot.Look = FRotator(R.Pitch, R.Yaw, 0);
    Shot.Fov = 78.f;
    Shot.Focus = float(FVector::Distance(Shot.Eye, 100. * FVector(Center, -NorthFace-.04375, ThirdLip+.18775)));
    Shot.Aisle = TEXT("A01");
    return Shot;
}


// These are reference-matched inspection views, separate from scientific cameras.
void FFarmExplore::CheckDensity()
{
    const TCHAR* Cmd = FCommandLine::Get();
    const bool Legacy = FParse::Param(Cmd, TEXT("DensityLegacy"));
    const bool Sequence = FParse::Param(Cmd, TEXT("DensityMotion"));
    if (Legacy == !!Site || !bLoaded || Page != EFarmPage::World) return Farm.Stop(false);
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    if (CheckStep >= (Sequence ? 21 : 3))
    {
        UE_LOG(LogFarm,Display,TEXT("ExploreCheck passed, matched views=%d legacy=%d"), CheckStep, Legacy);
        return FinishCheck();
    }
    const int32 Group = Sequence ? CheckStep/7 : CheckStep;
    const double Advance = Sequence ? .015 * ((CheckStep%7)-3) : 0;
    if (!CheckWait)
    {
        FString Requested;
        FParse::Value(Cmd,TEXT("Site="), Requested);
        bool Jiande = Requested == TEXT("jiande");
        double West=5, East=7, Face=.5, Lip=1.235;
        if (Site)
        {
            const auto& A = Site->Map.Aisles[0];
            const int32 R = Site->Map.RackIndex(A.NorthRack);
            if (!Site->Map.Racks.IsValidIndex(R)) return Farm.Stop(false);
            const auto& Rack = Site->Map.Racks[R];
            Jiande = Site->Map.Farm == TEXT("jiande");
            West=A.West;
            East=A.East;
            Face=A.Y+A.Width*.5;
            Lip=Rack.FirstLip+2*Rack.Pitch;
        }
        const auto Shot = FarmDensityPose(Jiande, Group, West, East, Face, Lip, Advance);
        Camera = EFarmCamera::Free;
        Farm.View = TEXT("free");
        Farm.SetLens();
        Eye = Shot.Eye;
        Look = Shot.Look;
        Farm.Observer->GetCameraComponent()->PostProcessSettings.DepthOfFieldFocalDistance = Shot.Focus;
        bHUD = false;
        MessageTime = 0;
        bPaused = true;
        if (!Sequence || CheckStep%7 == 0) Farm.ResetViewHistory();
        UE_LOG(LogFarm,Display,TEXT("Matched view=%d site=%s vigor=%.3f eye_cm=%s look=%s focus=%.2f"),
           CheckStep, Jiande ? TEXT("jiande") : TEXT("fuyang"), Site ? Site->Map.Display.Vigor : -1.,
           *Eye.ToString(), *Look.ToString(), Shot.Focus);
    }
    if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
    Observe(0);
    if (Events) Record(TEXT("frame"));
    if (++CheckWait < (Sequence && CheckStep%7 != 0 ? 2 : 32)) return;
    const FString Name = FString::Printf(TEXT("site-%02d.png"), CheckStep++);
    FScreenshotRequest::RequestScreenshot(Farm.Output / Name, false, false);
    CheckWait = 0;
}

// Step every sample in the 08 recording once, with an optional moving spotlight.
// Timings and pose traces are independent of the interactive replay clock.
void FFarmExplore::CheckSamplePlayback()
{
    if (Site || !bLoaded || Page != EFarmPage::World || Farm.Replay.Num() != 661 ||
        Farm.AirframeId != TEXT("04") || !Spotlight.Trace) return Farm.Stop(false);
    if (!CheckStep && !CheckWait)
    {
        Farm.Timing.Begin(Farm.Output);
        Farm.Stride = 1;
        MessageTime = 0;
        bHUD = false;
        bPaused = true;
        if (FParse::Param(FCommandLine::Get(), TEXT("SiteFullLights"))) Farm.Lighting.Set(TEXT("All"), 1);
    }
    if (CheckStep == Farm.Replay.Num())
    {
        if (++CheckWait < 16 || !Farm.Timing.Finished()) return;
        Spotlight.Trace->Flush();
        if (Spotlight.Trace->IsError()) return Farm.Stop(false);
        return FinishCheck();
    }
    if (!CheckStep && ++CheckWait < 36) return;
    CheckWait = 0;
    Farm.Step = CheckStep;
    ApplyPose();
    if (Farm.bFinished) return;
    const auto& Frame = Farm.Replay[CheckStep];
    if (Frame.Index != CheckStep || !Spotlight.Sample(Frame, Farm.AirframeId, TEXT("playback")))
        return Farm.Stop(false);
    Observe(0);
    if (Events) Record(TEXT("frame"));
    Farm.Timing.Mark(CheckStep++);
}

// Only the local offscreen screenshot check may reuse a world. All shots
// specify absolute state. Never use the shared process for performance runs.
bool FFarmExplore::ReadReferenceViews(const TCHAR* Cmd)
{
    FString Path;
    if (!FParse::Value(Cmd, TEXT("RefBatch="), Path, false))
        return !FParse::Param(Cmd, TEXT("RefBatch"));
    if (CheckMode != TEXT("site") || !FParse::Param(Cmd, TEXT("ReferenceCheck")) ||
        !FParse::Param(Cmd, TEXT("RenderOffscreen")) || Farm.Output.IsEmpty()) return false;
    for (const TCHAR* Flag : {TEXT("WindCheck"), TEXT("DensityCheck"), TEXT("AisleKeyCheck"),
        TEXT("Observe"), TEXT("ObserveCheck"), TEXT("SamplePlayback"), TEXT("ReplayLensCheck"),
        TEXT("SpotCheck"), TEXT("DimmerCheck"), TEXT("LightingJourney"), TEXT("LightingCheck"),
        TEXT("FarmTiming"), TEXT("FarmBenchmark"), TEXT("FarmInsights")})
        if (FParse::Param(Cmd, Flag)) return false;
    FString Conflict;
    for (const TCHAR* Key : {TEXT("SiteViews="), TEXT("RefX="), TEXT("RefY="), TEXT("RefZ="),
        TEXT("RefPitch="), TEXT("RefYaw="), TEXT("RefRoll="), TEXT("RefStep="), TEXT("RefFov="),
        TEXT("RefFocus="), TEXT("RefFStop="), TEXT("FarmBenchmark="), TEXT("PreviewStress=")})
        if (FParse::Value(Cmd, Key, Conflict)) return false;
    TArray<FString> Prior, Lines;
    IFileManager& Files = IFileManager::Get();
    Files.FindFiles(Prior, *(Farm.Output / TEXT("site-*.png")), true, false);
    const FString Copy = Farm.Output / TEXT("reference-batch.csv");
    const int64 Bytes = Files.FileSize(*Path);
    if (!Prior.IsEmpty() || Files.FileExists(*Copy) || Files.FileExists(*(Farm.Output / TEXT("explore-check.txt"))) ||
        Bytes <= 0 || Bytes > 65536 || !FFileHelper::LoadFileToStringArray(Lines, *Path) ||
        Lines.Num() < 2 || Lines.Num() > 101 ||
        Lines[0] != TEXT("frame,x_cm,y_cm,z_cm,pitch,yaw,roll,hfov,focus_cm,f_stop")) return false;
    for (int32 I = 1; I < Lines.Num(); ++I)
    {
        TArray<FString> Cells;
        Lines[I].ParseIntoArray(Cells, TEXT(","), false);
        double V[10];
        if (Cells.Num() != UE_ARRAY_COUNT(V)) return false;
        for (int32 J = 0; J < Cells.Num(); ++J)
        {
            const FString& Value = Cells[J];
            if (Value.IsEmpty() || !Value.IsNumeric() || !FChar::IsDigit(Value[Value.Len()-1])) return false;
            V[J] = FCString::Atod(*Value);
            if (!FMath::IsFinite(V[J]) || FMath::Abs(V[J]) > 1.e7) return false;
        }
        if (V[0] < 0 || V[0] != int32(V[0]) || V[7] < 1 || V[7] >= 180 ||
            V[8] < 0 || V[9] < 1 || V[9] > 32) return false;
        ReferenceViews.Add(FReferenceView{FVector(V[1], V[2], V[3]), FRotator(V[4], V[5], V[6]),
            float(V[7]), float(V[8]), float(V[9]), int32(V[0])});
    }
    return FFileHelper::SaveStringArrayToFile(Lines, *Copy, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

void FFarmExplore::CheckSite()
{
    if (FParse::Param(FCommandLine::Get(),TEXT("SamplePlayback"))) return CheckSamplePlayback();
    if (FParse::Param(FCommandLine::Get(),TEXT("DensityCheck"))) return CheckDensity();
    if (!Site || !bLoaded || Page != EFarmPage::World) return Farm.Stop(false);
    if (CheckFilm()) return;
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    const TCHAR* Cmd = FCommandLine::Get();
    int32 Frames = 26;
    FParse::Value(Cmd, TEXT("SiteSettle="), Frames);
    const auto& Aisles = Site->Map.Aisles;
    const int32 Count = Aisles.Num();
    int32 Length = Count + 10;
    FParse::Value(Cmd, TEXT("SiteViews="), Length);
    const bool Reference = FParse::Param(Cmd, TEXT("ReferenceCheck"));
    const bool AisleKeys = FParse::Param(Cmd, TEXT("AisleKeyCheck"));
    // Measured closed-loop snapshots at peak bending and adjacent settled states.
    const bool Wind = FParse::Param(Cmd,TEXT("WindCheck"));
    if (!ReferenceViews.IsEmpty())
    {
        Length = ReferenceViews.Num();
        if (ReferenceGap > 0)
        {
            --ReferenceGap;
            return;
        }
        if (!CheckStep && !CheckWait)
            for (const auto& Shot : ReferenceViews)
                if (Site->bRecorded ? !Farm.Replay.IsValidIndex(Shot.Frame) : Shot.Frame != 0)
                    return Farm.Stop(false);
        if (CheckStep && !CheckWait && IFileManager::Get().FileSize(
                *(Farm.Output / FString::Printf(TEXT("site-%02d.png"), CheckStep-1))) <= 0)
            return Farm.Stop(false);
    }
    if (AisleKeys)
    {
        if (Wind || Reference) return Farm.Stop(false);
        Length = 4;
    }
    if (Wind)
    {
        if (!Site->bRecorded || Farm.Replay.Num() != 43420 ||
            Farm.Replay[0].SessionId != TEXT("591dddf6-b88b-4600-8205-3d25830a3a8a"))
            return Farm.Stop(false);
        Length = 9;
    }
    if (CheckStep >= Length)
    {
        if (!Site->Lights.Valid()) return Farm.Stop(false);
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, site=%s views=%d recorded=%d"),
               *Site->Map.LayoutId, CheckStep, Site->bRecorded);
        return FinishCheck();
    }
    const FReferenceView* Shot = ReferenceViews.IsEmpty() ? nullptr : &ReferenceViews[CheckStep];
    if (AisleKeys && !CheckWait)
    {
        // Exercise the same input handler and lens restoration as the live viewer.
        if (!CheckStep)
        {
            bHUD = false;
            bPaused = true;
            SetCamera(EFarmCamera::Free);
            if (!CanFrameAisle()) return Farm.Stop(false);
        }
        else Key(EKeys::F3);
        MessageTime = 0;
        const auto* Lens = Farm.Observer->GetCameraComponent();
        constexpr int32 Order[] = {0, 1, 3, 0};
        if (FramedAisle != Order[CheckStep] ||
            (FramedAisle && (Lens->PostProcessSettings.DepthOfFieldFstop != 9.f ||
                             Lens->PostProcessSettings.DepthOfFieldFocalDistance != 255.f)) ||
            (CheckStep == 3 && (!Eye.Equals(ReturnEye) || !Look.Equals(ReturnLook) ||
                                Lens->bOverrideAspectRatioAxisConstraint || Lens->FieldOfView != 78.f ||
                                Lens->PostProcessSettings.DepthOfFieldFocalDistance != 0.f)))
            return Farm.Stop(false);
    }
    else if (!CheckWait)
    {
        bHUD = false;
        MessageTime = 0;
        bPaused = true;
        const auto& A = Aisles[CheckStep % Count];
        const double TargetX = 100*(A.West + A.East)*.5;
        Camera = EFarmCamera::Free;
        Eye = FVector(100*(A.West+.42), -100*A.Y, 161);
        Look = FRotator(-4,0,0);
        if (Shot)
        {
            Eye = Shot->Eye;
            Look = Shot->Look;
            Farm.LastIndex = INDEX_NONE;
            Farm.Stride = 1;
            for (auto& Patch : Farm.WindPatches) Patch.ActiveThrough = INDEX_NONE;
            // Even a cut of less than one metre must discard the previous
            // camera's crop LOD hysteresis and moving-cluster selection.
            Site->ResetCropHistory();
        }
        else if (Reference)
        {
            // Free camera fit to the aisle in the user-provided video. The XY
            // coordinates below are UE centimetres. The scientific rig is untouched.
            Eye = FVector(749.46,-1.09,163.33);
            Look = FRotator(-9.64,1.135,1.9);
            FParse::Value(Cmd,TEXT("RefX="),Eye.X);
            FParse::Value(Cmd,TEXT("RefY="),Eye.Y);
            FParse::Value(Cmd,TEXT("RefZ="),Eye.Z);
            FParse::Value(Cmd,TEXT("RefPitch="),Look.Pitch);
            FParse::Value(Cmd,TEXT("RefYaw="),Look.Yaw);
            FParse::Value(Cmd,TEXT("RefRoll="),Look.Roll);
            double StepCm = 600;
            FParse::Value(Cmd,TEXT("RefStep="),StepCm);
            Eye.X += CheckStep*StepCm;
        }
        else if (Wind)
        {
            static const FVector Points[] = {{450.723,-340,41.229}, {649.56,-340,45.47}, {278.064,0,36.52}};
            static const FRotator Angles[] = {{-10.668,79.665,0}, {-11.61,-78.716,0}, {-12.33,77.985,0}};
            Eye = Points[CheckStep/3];
            Look = Angles[CheckStep/3];
        }
        else if (CheckStep >= Count)
        {
            const auto& First = Aisles[0];
            Eye = FVector(TargetX, -100*First.Y, 161);
            switch (CheckStep - Count)
            {
            case 0: Look = FRotator(-15,-60,0); break;
            case 1: Look = FRotator(18,50,0); break;
            case 2: Eye.X = 100*(First.East-.8); Look = FRotator(-4,155,0); break;
            case 3: Eye.X = 100*(First.East+.95); Look = FRotator(-8,-90,0); break;
            case 4: Eye.X = 100*(First.West-1.2); Look = FRotator(-8,-90,0); break;
            case 5:
                if (!Site->Map.Tags.IsEmpty())
                {
                    const auto Centre = Site->Map.World(Site->Map.Tags[0]);
                    Eye = FVector(100*Centre.X,-100*Centre.Y,67);
                }
                Look = FRotator(-90,0,0);
                break;
            case 6: Camera = EFarmCamera::Follow; break;
            case 7: Camera = EFarmCamera::Orbit; break;
            case 8: Camera = EFarmCamera::Stroll; Site->Time = .35*Site->Walk.Duration(); break;
            default: Camera = EFarmCamera::Stroll; Site->Time = Site->Walk.Duration(); break;
            }
        }
        if (Site->bRecorded)
        {
            Farm.Step = FMath::Clamp(FMath::RoundToInt((Farm.Replay.Num()-1)*double(CheckStep)/FMath::Max(1,Length-1)),
                                    0, Farm.Replay.Num()-1);
            if (Shot) Farm.Step = Shot->Frame;
            if (Wind)
            {
                static constexpr int32 FramesAt[] = {38746,39030,39433,37128,37259,37780,9958,10770,11066};
                Farm.Step = FramesAt[CheckStep];
            }
            ApplyPose();
        }
        Farm.View = Camera == EFarmCamera::Free ? TEXT("free") : TEXT("stroll");
        Farm.SetLens();
        if (Wind)
        {
            static constexpr float Focus[] = {56.72f,52.17f,52.f};
            Farm.Observer->GetCameraComponent()->PostProcessSettings.DepthOfFieldFocalDistance = Focus[CheckStep/3];
        }
        Farm.ResetViewHistory();
    }
    if (bHoldVelocity && CheckWait) { Farm.SettleMotion(); bHoldVelocity = false; }
    Observe(0);
    if (Reference)
    {
        auto* Lens = Farm.Observer->GetCameraComponent();
        float Fov = 34.3591f, Focus = 255.f;
        float Aperture = 0;
        if (Shot)
        {
            Fov = Shot->Fov;
            Focus = Shot->Focus;
            Aperture = Shot->Aperture;
        }
        else
        {
            FParse::Value(Cmd,TEXT("RefFov="),Fov);
            FParse::Value(Cmd,TEXT("RefFocus="),Focus);
            FParse::Value(Cmd,TEXT("RefFStop="),Aperture);
        }
        Lens->bOverrideAspectRatioAxisConstraint = true;
        Lens->SetAspectRatioAxisConstraint(AspectRatio_MaintainXFOV);
        Lens->SetFieldOfView(Fov);
        Lens->PostProcessSettings.DepthOfFieldFocalDistance = Focus;
        if (Aperture >= 1 && Aperture <= 32)
            Lens->PostProcessSettings.DepthOfFieldFstop = Aperture;
        if (!CheckWait)
            UE_LOG(LogFarm, Display, TEXT("Reference view=%d plants/m=%.3f vigor=%.3f lights=%.3f eye_cm=%s look=%s hfov=%.4f focus_cm=%.2f f_stop=%.2f"),
                CheckStep, Site->Map.PlantsPerM, Site->Map.Display.Vigor, Site->Lights.Level(INDEX_NONE,INDEX_NONE),
                *Eye.ToString(), *Look.ToString(), Fov, Focus, Lens->PostProcessSettings.DepthOfFieldFstop);
    }
    if (Events) Record(TEXT("frame"));
    if (++CheckWait < FMath::Max(3, Frames)) return;
    const FString Name = FString::Printf(TEXT("site-%02d.png"), CheckStep);
    const auto Where = Farm.Observer->GetActorLocation();
    UE_LOG(LogFarm,Display,TEXT("Site view=%d camera=%d aisle=%s frame=%d xyz_cm=%.2f,%.2f,%.2f"),
           CheckStep, int32(Camera), *Site->Aisle, Farm.Step, Where.X, -Where.Y, Where.Z);
    FScreenshotRequest::RequestScreenshot(Farm.Output / Name, false, false);
    ++CheckStep;
    // Keep the eight-frame sampling phase across cuts. Any extra frames
    // precede the next camera cut, outside its full settling interval.
    if (Shot && CheckStep < Length) ReferenceGap = (8 - CheckWait % 8) % 8;
    CheckWait = 0;
}
