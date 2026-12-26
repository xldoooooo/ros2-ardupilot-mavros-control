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

// Interpolate only the observer across the two neighbouring, real camera fits.
// Do not cross a cut, a blocked chord, a session boundary or a recording gap.
bool SmoothCamera(const FFarmFilm& Clip, const FFarmWalk& Walk, TConstArrayView<FFarmFrame> Replay,
                  int32 Step, EFarmCamera Mode, FFarmWalkShot& Shot)
{
    if (!Clip.bSourceClock) return false;
    const double T = Clip.TargetTime();
    const auto& Here = Replay[Step];
    if (T == Here.Time) return false;
    const int32 Other = Step + (T < Here.Time ? -1 : 1);
    if (Other < Clip.Start || Other > Clip.End) return false;
    const auto& There = Replay[Other];
    const double Gap = There.Time - Here.Time;
    if (There.SessionId != Here.SessionId || Gap == 0. || FMath::Abs(Gap) > .10) return false;
    const double Alpha = (T - Here.Time) / Gap;
    if (Alpha <= 0. || Alpha >= 1.) return false;
    const auto Next = Walk.Track(Replay, Other, Mode);
    if (FVector::DistSquared(Shot.Eye, Next.Eye) > 120. * 120. ||
        Shot.Look.Quaternion().AngularDistance(Next.Look.Quaternion()) > FMath::DegreesToRadians(25.) ||
        !Walk.Move(Shot.Eye, Next.Eye).Equals(Next.Eye, .01)) return false;
    Shot.Eye = FMath::Lerp(Shot.Eye, Next.Eye, Alpha);
    Shot.Look += (Next.Look - Shot.Look).GetNormalized() * Alpha;
    Shot.Fov = FMath::Lerp(Shot.Fov, Next.Fov, float(Alpha));
    Shot.Focus = FMath::Lerp(Shot.Focus, Next.Focus, float(Alpha));
    return true;
}
}

FString FFarmFilm::Request(const TCHAR* Cmd)
{
    FString Mode;
    if (FParse::Value(Cmd, TEXT("FarmFilm="), Mode))
        return Mode.IsEmpty() ? FString(TEXT("invalid")) : Mode.ToLower();
    return FParse::Param(Cmd, TEXT("FarmFilm")) ? FString(TEXT("follow")) : FString();
}

bool FFarmFilm::Bind(const TCHAR* Cmd, FFarmSite& Site)
{
    const FString Mode = Request(Cmd);
    if (Mode.IsEmpty()) return true; // Existing still checks and interactive selection.
    FString Name, Field, Session;
    if ((FParse::Value(Cmd, TEXT("Site="), Name) && Name != Site.Map.Farm) ||
        (FParse::Value(Cmd, TEXT("FilmField="), Field) &&
         (Field.IsEmpty() || Field != FPaths::GetCleanFilename(Site.Field))))
    {
        UE_LOG(LogFarm, Error, TEXT("FarmFilm layout or field mismatch: %s, %s."), *Site.Map.Farm, *Site.Field);
        return false;
    }
    if (Mode == TEXT("tour"))
    {
        if (FParse::Value(Cmd, TEXT("FilmSession="), Session) || FParse::Param(Cmd, TEXT("RecordingAudit")))
        {
            UE_LOG(LogFarm, Error, TEXT("A camera tour has no recording session."));
            return false;
        }
        // This new site instance keeps the actual layout and organ binding. Its
        // display model uses the existing parked branch, even with a replay on disk.
        Site.bRecorded = false;
        Site.Status = TEXT("自由漫游 · 仅观察相机");
        UE_LOG(LogFarm, Display, TEXT("FarmFilm tour: local replay deliberately detached before indexing."));
        return true;
    }
    if (!Site.bRecorded || (Mode != TEXT("follow") && Mode != TEXT("stroll") && Mode != TEXT("orbit")))
    {
        UE_LOG(LogFarm, Error, TEXT("FarmFilm requires a matching local replay or an explicit -FarmFilm=tour."));
        return false;
    }
    return true;
}

bool FFarmFilm::Open(const TCHAR* Cmd, const FString& Folder, const FString& Mode,
                     const FFarmSite& Site, TConstArrayView<FFarmFrame> Replay, const FString& Airframe)
{
    using namespace FarmFilm;
    View = Mode.ToLower();
    bTour = View == TEXT("tour");
    Model = Airframe;
    if ((!bTour && View != TEXT("follow") && View != TEXT("stroll") && View != TEXT("orbit")) ||
        Site.bExternal || Replay.IsEmpty() || Folder.IsEmpty()) return false;
    const auto& First = Replay[0];
    FString Session;
    if (bTour && (Site.bRecorded || Site.Recording || Replay.Num() != 1 ||
                  First.SourceKind != TEXT("parked") || !First.SessionId.IsEmpty() || !First.RigHash.IsEmpty()))
        return false;
    if (!bTour && (!Site.bRecorded || !Site.Recording || Model != TEXT("04") ||
        First.SessionId.IsEmpty() || First.RigHash.IsEmpty() || First.SourceKind != TEXT("replay") ||
        (FParse::Value(Cmd, TEXT("FilmSession="), Session) && Session != First.SessionId)))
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
    const int32 Last = bTour ? FMath::CeilToInt(Site.Walk.Duration() * FPS) : Replay.Num() - 1;
    if (End == INDEX_NONE) End = Last;
    if (Start > End || End > Last)
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid FilmStart=%d FilmEnd=%d, available range 0..%d."), Start, End, Last);
        return false;
    }

    FString StepText;
    bSourceClock = !bTour && !FParse::Value(Cmd, TEXT("FilmStride="), StepText);
    FirstTime = bTour ? 0. : Replay[Start].Time;
    LastTime = bTour ? Site.Walk.Duration() : Replay[End].Time;
    Frames = 1 + (End - Start) / Stride;
    if (bSourceClock && End != Start)
    {
        const double Ticks = (LastTime - FirstTime) * FPS;
        if (!FMath::IsFinite(Ticks) || Ticks <= 0 || Ticks >= MAX_int32 - 1.) return false;
        Frames = 1 + FMath::Max(1, FMath::RoundToInt(Ticks));
    }

    // Never mix a previous clip or a failed readback with a new take.
    Output = Folder;
    bBench = FParse::Param(Cmd, TEXT("FilmBench"));
    TArray<FString> Existing;
    IFileManager::Get().FindFiles(Existing, *(Output / TEXT("main_*.png")), true, false);
    if (!Existing.IsEmpty() || FPaths::FileExists(Output / TEXT("observer.csv")) ||
        FPaths::FileExists(Output / TEXT("film-bench.csv")) || FPaths::FileExists(Output / TEXT("film.csv")) || FPaths::FileExists(Output / TEXT("film.partial.csv")))
    {
        UE_LOG(LogFarm, Error, TEXT("Use a fresh -FarmOutput folder for this film."));
        return false;
    }
    Buffer = TEXT("output,file,pts_s,fps,sample,observer_s,mode,airframe,width,height,")
             TEXT("layout,revision,layout_hash,session,rig_hash,source_kind,source_index,source_s,plant_s,")
             TEXT("eye_aisle,body_aisle,x_cm,y_cm,z_cm,pitch_deg,yaw_deg,roll_deg,qx,qy,qz,qw,hfov_deg,focus_cm,")
             TEXT("body_x_cm,body_y_cm,body_z_cm,step_cm,step_deg,cut,clock,target_s,offset_s,held,")
             TEXT("camera_blend,exposure_ev,shutter_s,field\n");
    return Flush(true);
}

double FFarmFilm::TargetTime() const
{
    if (bTour) return FMath::Min(LastTime, (Start + Index * Stride) / FPS);
    return Index + 1 == Frames ? LastTime : FirstTime + Index / FPS;
}

int32 FFarmFilm::Sample(TConstArrayView<FFarmFrame> Replay) const
{
    if (!bSourceClock) return Start + Index * Stride;
    if (!Index) return Start;
    if (Index + 1 == Frames) return End;
    const double T = TargetTime();
    int32 Lo = Start, Hi = End;
    while (Hi - Lo > 1)
    {
        const int32 Mid = Lo + (Hi - Lo) / 2;
        if (Replay[Mid].Time <= T) Lo = Mid;
        else Hi = Mid;
    }
    return T - Replay[Lo].Time <= Replay[Hi].Time - T ? Lo : Hi;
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

bool FFarmFilm::Append(const FFarmSite& Site, const FFarmFrame& State, const ACameraActor& Camera, double Shutter)
{
    using namespace FarmFilm;
    const FVector P = Camera.GetActorLocation();
    const FQuat Q = Camera.GetActorQuat();
    const FRotator R = Q.Rotator();
    const auto* Lens = Camera.GetCameraComponent();
    const auto& Post = Lens->PostProcessSettings;
    if (!Index) { Bias = Post.AutoExposureBias; ShutterSeconds = Shutter; }
    if (!Post.bOverride_AutoExposureMethod || Post.AutoExposureMethod != AEM_Manual ||
        !Post.bOverride_AutoExposureApplyPhysicalCameraExposure || Post.AutoExposureApplyPhysicalCameraExposure ||
        !Post.bOverride_AutoExposureBias || !FMath::IsFinite(Bias) || !FMath::IsFinite(Shutter) ||
        Post.AutoExposureBias != Bias || Shutter != ShutterSeconds || Shutter < 0.)
    {
        UE_LOG(LogFarm, Error, TEXT("FarmFilm observer exposure is not fixed."));
        return false;
    }
    if (Site.bRecorded == bTour || (bTour ? State.SourceKind != TEXT("parked") :
        State.SourceKind != TEXT("replay") || State.Index < PreviousState)) return false;
    const double Target = bTour || bSourceClock ? TargetTime() : State.Time;
    const double T = bTour ? Site.Time : (bBlended ? Target : State.Time);
    const int32 SampleId = bTour ? Start + Index * Stride : State.Index;
    const FString Source = !bTour
        ? FString::Printf(TEXT("%d,%.12f,%.12f"), State.Index, State.Time, State.Source)
        : FString(TEXT(",,"));
    const FString Body = !bTour
        ? FString::Printf(TEXT("%.6f,%.6f,%.6f"), State.Position.X, State.Position.Y, State.Position.Z)
        : FString(TEXT(",,"));
    const FString Delta = !bTour
        ? FString::Printf(TEXT("%.12f,%d"), State.Time - Target, int32(PreviousState == State.Index))
        : FString(TEXT(","));
    const FString File = bBench ? FString() : FString::Printf(TEXT("main_%06d.png"), Index);
    Buffer += FString::Printf(TEXT("%d,%s,%.12f,%.12g,%d,%.12f,%s,%s,%d,%d,")
                              TEXT("%s,%d,%s,%s,%s,%s,%s,%s,%s,"),
        Index, *File, Index / FPS, FPS, SampleId, T, *View, *Model, Size.X, Size.Y,
        *Quote(Site.Map.LayoutId), Site.Map.Revision, *Quote(State.LayoutHash), *Quote(State.SessionId),
        *Quote(State.RigHash), bTour ? TEXT("camera-tour") : *Quote(State.SourceKind), *Source,
        *Quote(Site.Aisle), bTour ? TEXT("") : *Quote(Site.Walk.Aisle(State.Position)));
    Buffer += FString::Printf(TEXT("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.10f,%.10f,%.10f,%.10f,%.6f,%.6f,")
                              TEXT("%s,%.6f,%.6f,%d,%s,%.12f,%s,%d,%.9f,%.12f,%s\n"),
        P.X, P.Y, P.Z, R.Pitch, R.Yaw, R.Roll, Q.X, Q.Y, Q.Z, Q.W, Lens->FieldOfView,
        Post.DepthOfFieldFocalDistance, *Body,
        Index ? FVector::Distance(P, Previous) : 0., Index ? FMath::RadiansToDegrees(Rotation.AngularDistance(Q)) : 0.,
        int32(bCut), bTour ? TEXT("tour") : (bSourceClock ? TEXT("source") : TEXT("index")),
        Target, *Delta, int32(bBlended), Bias, Shutter, *Quote(FPaths::GetCleanFilename(Site.Field)));
    PreviousState = State.Index;
    Previous = P;
    Rotation = Q;
    return (Index + 1) % 120 != 0 || Flush();
}

bool FFarmFilm::Finish()
{
    // Called only after the final viewport callback and every PNG worker have completed.
    return Flush() && IFileManager::Get().Move(*(Output / (bBench ? TEXT("film-bench.csv") : TEXT("film.csv"))),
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
        const FString Mode = FFarmFilm::Request(Cmd);
        if (Mode.IsEmpty()) return false;
        Film = MakeShared<FFarmFilm>();
        if (!Viewport || Farm.ViewportWriter || bFallback || !Site->Lights.Valid() ||
            !Film->Open(Cmd, Farm.Output, Mode, *Site, Farm.Replay, Farm.AirframeId))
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
        if (Film->bBench)
        {
            // Same camera schedule and view history, without readback or compression.
            Farm.Timing.Begin(Farm.Output);
        }
        else
        {
            Farm.ViewportWriter = MakeShared<FOptics>(&Farm, Farm.Output);
            UGameViewportClient::OnViewportRendered().AddUObject(&Farm, &AFarmMode::CaptureObserver);
        }
        UE_LOG(LogFarm, Display, TEXT("FarmFilm %s %s %dx%d %.6g fps %d..%d stride=%d count=%d recorded=%d source_clock=%d session=%s"),
            *Site->Map.LayoutId, *Film->View, Film->Size.X, Film->Size.Y, Film->FPS, Film->Start, Film->End,
            Film->Stride, Film->Count(), int32(Site->bRecorded), int32(Film->bSourceClock), *Farm.Replay[0].SessionId);
    }

    auto& Clip = *Film;
    auto* Writer = Farm.ViewportWriter.Get();
    if (!Viewport || Viewport->GetSizeXY() != Clip.Size) return Fail(TEXT("viewport resized"));
    if (Writer && !Writer->Pump()) return Fail(TEXT("PNG readback, compression or write error"));
    auto Settle = [&]()
    {
        if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
    };
    if (Farm.PendingShot != INDEX_NONE || (Writer && Writer->Backlogged()))
    {
        Settle();
        ++Farm.ReadbackWaitTicks;
        return true;
    }
    if (Clip.Index == Clip.Count())
    {
        Settle();
        if (Writer && Writer->Pending()) return true;
        if (Clip.bBench && !Farm.Timing.Finished()) return true;
        if (!Clip.Finish()) return Fail(TEXT("cannot commit film.csv"));
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, FarmFilm frames=%d, %s"), Clip.Index, *Farm.Output);
        FinishCheck();
        return true;
    }

    if (Clip.Wait == INDEX_NONE)
    {
        if (Clip.bTour)
        {
            // The display model is parked. Only the observer moves.
            Settle();
            Site->Time = Clip.TargetTime();
        }
        else
        {
            const int32 Next = Clip.Sample(Farm.Replay);
            if (Next == Farm.Step) Settle();
            else
            {
                // A variable number of original states can fall between ticks.
                // Keep the renderer's previous-state history across that advance.
                if (Clip.bSourceClock && Clip.Index) Farm.Stride = Next - Farm.Step;
                Farm.Step = Next;
                ApplyPose();
                if (Farm.bFinished) return true;
            }
        }
        auto Shot = Clip.bTour ? Site->Walk.Tour(Site->Time)
                               : Site->Walk.Track(Farm.Replay, Farm.Step, Camera);
        Clip.bBlended = FarmFilm::SmoothCamera(Clip, Site->Walk, Farm.Replay, Farm.Step, Camera, Shot);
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
    if (!Clip.Append(*Site, Farm.Replay[Farm.Step], *Farm.Observer, Farm.ShutterSeconds))
        return Fail(TEXT("cannot verify or write pose log"));
    if (Clip.bBench) Farm.Timing.Mark(Clip.Index);
    else
    {
        Farm.PendingTime = Clip.bTour ? Site->Time : Farm.Replay[Farm.Step].Time;
        Farm.PendingShot = Clip.Index;
    }
    ++Clip.Index;
    Clip.Wait = INDEX_NONE;
    if (Clip.Index % 120 == 0)
        UE_LOG(LogFarm, Display, TEXT("FarmFilm queued %d/%d"), Clip.Index, Clip.Count());
    return true;
}
