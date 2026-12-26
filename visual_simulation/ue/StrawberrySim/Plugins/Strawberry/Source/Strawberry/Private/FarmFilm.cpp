// One route to the existing asynchronous, lossless main-viewport writer.
#include "FarmFilm.h"
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmOptics.h"
#include "FarmSite.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "UnrealClient.h"

namespace FarmFilm
{
bool Integer(const TCHAR* Cmd, const TCHAR* Key, int32& Result)
{
    FString Text;
    if (!FParse::Value(Cmd, Key, Text)) return true;
    TCHAR* Tail = nullptr;
    const int64 N = FCString::Strtoi64(*Text, &Tail, 10);
    if (!Tail || Tail == *Text || *Tail || N < 0 || N > MAX_int32) return false;
    Result = int32(N);
    return true;
}

FString Quote(const FString& S)
{
    return TEXT("\"") + S.Replace(TEXT("\""), TEXT("\"\"")) + TEXT("\"");
}
}

bool FFarmFilm::Open(const TCHAR* Cmd, const FString& Folder, const FString& Mode,
                     const FFarmSite& Site, int32 States, const FString& Airframe)
{
    using namespace FarmFilm;
    View = Mode.ToLower();
    bTour = View == TEXT("tour");
    Model = Airframe;
    if ((!bTour && View != TEXT("follow") && View != TEXT("stroll") && View != TEXT("orbit")) ||
        Site.bExternal || States < 1 || Folder.IsEmpty()) return false;
    if (!bTour && (!Site.bRecorded || Model != TEXT("04")))
    {
        UE_LOG(LogFarm, Error, TEXT("Tracking requires the matching local recording and -Airframe=04."));
        return false;
    }
    FString Rate;
    if (FParse::Value(Cmd, TEXT("FilmFPS="), Rate))
    {
        if (!Rate.IsNumeric()) return false;
        FPS = FCString::Atod(*Rate);
    }
    if (!FMath::IsFinite(FPS) || FPS <= 0 || Site.Walk.Duration() * FPS >= MAX_int32 - 1. ||
        !Integer(Cmd, TEXT("FilmStart="), Start) || !Integer(Cmd, TEXT("FilmEnd="), End) ||
        !Integer(Cmd, TEXT("FilmStride="), Stride) || !Stride ||
        !Integer(Cmd, TEXT("FilmSettle="), Settle) || !Integer(Cmd, TEXT("FilmHold="), Hold)) return false;
    const int32 Last = bTour ? FMath::CeilToInt(Site.Walk.Duration() * FPS) : States - 1;
    if (End == INDEX_NONE) End = Last;
    if (Start > End || End > Last)
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid FilmStart=%d FilmEnd=%d, available range 0..%d."), Start, End, Last);
        return false;
    }

    // Never mix a previous clip or a failed readback with a new take.
    Output = Folder;
    TArray<FString> Existing;
    IFileManager::Get().FindFiles(Existing, *(Output / TEXT("main_*.png")), true, false);
    if (!Existing.IsEmpty() || FPaths::FileExists(Output / TEXT("observer.csv")) ||
        FPaths::FileExists(Output / TEXT("film.csv")) || FPaths::FileExists(Output / TEXT("film.partial.csv")))
    {
        UE_LOG(LogFarm, Error, TEXT("Use a fresh -FarmOutput folder for this film."));
        return false;
    }
    Buffer = TEXT("output,file,pts_s,fps,sample,observer_s,mode,airframe,width,height,")
             TEXT("layout,revision,layout_hash,session,rig_hash,source_kind,source_index,source_s,plant_s,")
             TEXT("eye_aisle,body_aisle,x_cm,y_cm,z_cm,pitch_deg,yaw_deg,roll_deg,qx,qy,qz,qw,hfov_deg,focus_cm,")
             TEXT("body_x_cm,body_y_cm,body_z_cm,step_cm,step_deg,cut\n");
    return Flush(true);
}

bool FFarmFilm::Flush(bool bCreate)
{
    if (Buffer.IsEmpty()) return true;
    const auto Encoding = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
    if (!FFileHelper::SaveStringToFile(Buffer, *(Output / TEXT("film.partial.csv")), Encoding,
        &IFileManager::Get(), bCreate ? FILEWRITE_NoReplaceExisting : FILEWRITE_Append)) return false;
    Buffer.Reset();
    return true;
}

bool FFarmFilm::Append(const FFarmSite& Site, const FFarmFrame& State, const ACameraActor& Camera)
{
    using namespace FarmFilm;
    const FVector P = Camera.GetActorLocation();
    const FQuat Q = Camera.GetActorQuat();
    const FRotator R = Q.Rotator();
    const auto* Lens = Camera.GetCameraComponent();
    const double T = bTour ? Site.Time : State.Time;
    const FString Source = Site.bRecorded
        ? FString::Printf(TEXT("%d,%.12f,%.12f"), State.Index, State.Time, State.Source)
        : FString(TEXT(",,"));
    Buffer += FString::Printf(TEXT("%d,main_%06d.png,%.12f,%.12g,%d,%.12f,%s,%s,%d,%d,")
                              TEXT("%s,%d,%s,%s,%s,%s,%s,%s,%s,"),
        Index, Index, Index / FPS, FPS, Sample(), T, *View, *Model, Size.X, Size.Y,
        *Quote(Site.Map.LayoutId), Site.Map.Revision, *Quote(State.LayoutHash), *Quote(State.SessionId),
        *Quote(State.RigHash), *Quote(State.SourceKind), *Source, *Quote(Site.Aisle), *Quote(Site.Walk.Aisle(State.Position)));
    Buffer += FString::Printf(TEXT("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.10f,%.10f,%.10f,%.10f,%.6f,%.6f,")
                              TEXT("%.6f,%.6f,%.6f,%.6f,%.6f,%d\n"),
        P.X, P.Y, P.Z, R.Pitch, R.Yaw, R.Roll, Q.X, Q.Y, Q.Z, Q.W, Lens->FieldOfView,
        Lens->PostProcessSettings.DepthOfFieldFocalDistance, State.Position.X, State.Position.Y, State.Position.Z,
        Index ? FVector::Distance(P, Previous) : 0., Index ? FMath::RadiansToDegrees(Rotation.AngularDistance(Q)) : 0.,
        int32(bCut));
    Previous = P;
    Rotation = Q;
    return (Index + 1) % 120 != 0 || Flush();
}

bool FFarmFilm::Finish()
{
    // Called only after the final viewport callback and every PNG worker have completed.
    return Flush() && IFileManager::Get().Move(*(Output / TEXT("film.csv")),
                                                *(Output / TEXT("film.partial.csv")), false);
}

bool FFarmExplore::CheckFilm()
{
    auto Fail = [&](const TCHAR* Reason)
    {
        UE_LOG(LogFarm, Error, TEXT("FarmFilm failed at output %d: %s"), Film ? Film->Index : 0, Reason);
        Farm.Stop(false);
        return true;
    };
    FViewport* Viewport = Farm.GetWorld()->GetGameViewport()->Viewport;
    if (!Film)
    {
        const TCHAR* Cmd = FCommandLine::Get();
        FString Mode;
        if (!FParse::Value(Cmd, TEXT("FarmFilm="), Mode)) return false;
        Film = MakeShared<FFarmFilm>();
        if (!Viewport || Farm.ViewportWriter || bFallback || !Site->Lights.Valid() ||
            !Film->Open(Cmd, Farm.Output, Mode, *Site, Farm.Replay.Num(), Farm.AirframeId))
            return Fail(TEXT("check the film options, scene, aircraft and output path"));
        Film->Size = Viewport->GetSizeXY();
        if (Film->Size.X <= 0 || Film->Size.Y <= 0) return Fail(TEXT("invalid viewport"));
        Camera = Film->View == TEXT("orbit") ? EFarmCamera::Orbit :
                 Film->View == TEXT("follow") ? EFarmCamera::Follow : EFarmCamera::Stroll;
        Farm.View = Film->bTour ? TEXT("stroll") : Film->View;
        Farm.SetLens();
        auto* Lens = Farm.Observer->GetCameraComponent();
        Lens->bOverrideAspectRatioAxisConstraint = true;
        Lens->SetAspectRatioAxisConstraint(AspectRatio_MaintainXFOV);
        bPaused = true;
        bHUD = false;
        MessageTime = 0;
        Farm.Stride = Film->Stride;
        Farm.ViewportWriter = MakeShared<FOptics>(&Farm, Farm.Output);
        UGameViewportClient::OnViewportRendered().AddUObject(&Farm, &AFarmMode::CaptureObserver);
        UE_LOG(LogFarm, Display, TEXT("FarmFilm %s %s %dx%d %.6g fps %d..%d stride=%d count=%d recorded=%d"),
            *Site->Map.LayoutId, *Film->View, Film->Size.X, Film->Size.Y, Film->FPS, Film->Start, Film->End,
            Film->Stride, Film->Count(), int32(Site->bRecorded));
    }

    auto& Clip = *Film;
    auto& Writer = *Farm.ViewportWriter;
    if (!Viewport || Viewport->GetSizeXY() != Clip.Size) return Fail(TEXT("viewport resized"));
    if (!Writer.Pump()) return Fail(TEXT("PNG readback, compression or write error"));
    auto Settle = [&]()
    {
        if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
    };
    if (Farm.PendingShot != INDEX_NONE || Writer.Backlogged())
    {
        Settle();
        ++Farm.ReadbackWaitTicks;
        return true;
    }
    if (Clip.Index == Clip.Count())
    {
        Settle();
        if (Writer.Pending()) return true;
        if (!Clip.Finish()) return Fail(TEXT("cannot commit film.csv"));
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, FarmFilm frames=%d, %s"), Clip.Index, *Farm.Output);
        FinishCheck();
        return true;
    }

    if (Clip.Wait == INDEX_NONE)
    {
        if (Clip.bTour)
        {
            // Hold the initial recorded or parked pose. Only the dolly moves.
            Settle();
            Site->Time = Clip.TourTime(Site->Walk.Duration());
        }
        else
        {
            Farm.Step = Clip.Sample();
            ApplyPose();
            if (Farm.bFinished) return true;
        }
        const auto Shot = Clip.bTour ? Site->Walk.Tour(Site->Time)
                                     : Site->Walk.Track(Farm.Replay, Farm.Step, Camera);
        Clip.bCut = !Clip.Index || FVector::DistSquared(Clip.Previous, Shot.Eye) > 120. * 120. ||
            Clip.Rotation.AngularDistance(Shot.Look.Quaternion()) > FMath::DegreesToRadians(25.) ||
            !Site->Walk.Move(Clip.Previous, Shot.Eye).Equals(Shot.Eye, .01);
        Farm.Observer->SetActorLocationAndRotation(Shot.Eye, Shot.Look);
        auto* Lens = Farm.Observer->GetCameraComponent();
        Lens->SetFieldOfView(Shot.Fov);
        Lens->PostProcessSettings.DepthOfFieldFocalDistance = Shot.Focus;
        if (Clip.bCut) Farm.ResetViewHistory();
        Clip.Wait = Clip.bCut ? FMath::Max(Clip.Settle, Clip.Hold) : Clip.Hold;
    }
    else Settle();

    Site->Update(Farm, Farm.Observer->GetActorLocation(), {});
    if (Farm.bFinished) return true;
    if (Clip.Wait > 0) { --Clip.Wait; return true; }
    if (Events) Record(TEXT("frame"));
    if (!Clip.Append(*Site, Farm.Replay[Farm.Step], *Farm.Observer)) return Fail(TEXT("cannot write pose log"));
    Farm.PendingTime = Clip.bTour ? Site->Time : Farm.Replay[Farm.Step].Time;
    Farm.PendingShot = Clip.Index++;
    Clip.Wait = INDEX_NONE;
    if (Clip.Index % 120 == 0)
        UE_LOG(LogFarm, Display, TEXT("FarmFilm queued %d/%d"), Clip.Index, Clip.Count());
    return true;
}
