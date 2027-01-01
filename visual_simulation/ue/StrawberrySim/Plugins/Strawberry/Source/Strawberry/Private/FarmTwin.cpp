// Single-consumer UE observer. Never initializes the camera request/reply path.
// Transport clocks are comparable only for the local Linux worker and viewer.
#include "FarmTwin.h"
#include "FarmState.h"
#include "FarmLibrary.h"
#include "Async/Async.h"
#include "Components/PointLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/GameViewportClient.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Serialization/Archive.h"
#include "Serialization/JsonSerializer.h"
#include "UnrealClient.h"
#include "Widgets/SWidget.h"

THIRD_PARTY_INCLUDES_START
#include <openssl/sha.h>
#if PLATFORM_LINUX
#include <time.h>
#endif
THIRD_PARTY_INCLUDES_END

namespace FarmTwinData
{
// A stopped sender must also be visible to a remote viewer with unrelated clocks.
constexpr double StallSeconds = 1.;
constexpr double RejoinSeconds = 15.; // Give the station time to reopen its HZ tunnel.

int64 MonoNs()
{
#if PLATFORM_LINUX
    timespec Stamp{};
    clock_gettime(CLOCK_MONOTONIC, &Stamp);
    return int64(Stamp.tv_sec) * 1000000000 + Stamp.tv_nsec;
#else
    return int64(FPlatformTime::Seconds() * 1.e9);
#endif
}

bool Matches(const FJsonObject& Scene, const TCHAR* Field, const uint8* Bytes, int64 Size)
{
    uint8 Digest[SHA256_DIGEST_LENGTH];
    FString Expected;
    return Size > 0 && Scene.TryGetStringField(Field, Expected) && SHA256(Bytes, Size, Digest) &&
        Expected.Equals(BytesToHex(Digest, UE_ARRAY_COUNT(Digest)), ESearchCase::IgnoreCase);
}

using FValues = TArray<TSharedPtr<FJsonValue>>;

bool Numbers(const FValues& Data, double* Out, int32 Count)
{
    if (Data.Num() != Count) return false;
    for (int32 I = 0; I < Count; ++I)
        if (!Data[I] || Data[I]->Type != EJson::Number || !Data[I]->TryGetNumber(Out[I]) ||
            !FMath::IsFinite(Out[I])) return false;
    return true;
}

FVector Point(const double* V)
{
    return 100. * FVector(V[0], -V[1], V[2]);
}

// Optional layers are replaced as a whole. A missing field always clears it.
template<typename F>
bool Layer(const FJsonObject& Data, const TCHAR* Key, int32 Width, F Add)
{
    if (!Data.HasField(Key)) return true;
    const FValues* Items;
    if (!Data.TryGetArrayField(Key, Items)) return false;
    for (const auto& Item : *Items)
    {
        const FValues* Array;
        double V[6];
        if (!Item || !Item->TryGetArray(Array) || !Numbers(*Array, V, Width) || !Add(V)) return false;
    }
    return true;
}
}

// Bind display assets only. Even a malformed combination of CLI flags must
// never cause this observer to announce a rig or send a response.
bool FFarmTwin::Configure(const TCHAR* Cmd)
{
    FString Unused;
    for (const TCHAR* Key : {TEXT("Research"), TEXT("Explore"), TEXT("Sample"), TEXT("Slice"), TEXT("LightTest")})
        if (FParse::Param(Cmd, Key)) return false;
    for (const TCHAR* Key : {TEXT("Sensors="), TEXT("CameraRig="), TEXT("FarmReplay="), TEXT("Shots=")})
        if (FParse::Value(Cmd, Key, Unused)) return false;
    if (!FParse::Value(Cmd, TEXT("StatePort="), Farm.Port) || Farm.Port < 1 || Farm.Port > 65535 ||
        !FParse::Value(Cmd, TEXT("Airframe="), Model) ||
        (Model != TEXT("01") && Model != TEXT("03") && Model != TEXT("04")) ||
        !FParse::Value(Cmd, TEXT("FarmData="), BodyRoot)) return false;
    FParse::Value(Cmd, TEXT("TwinBodyData="), BodyRoot);
    BodyRoot /= TEXT("fuyang");
    if (FParse::Value(Cmd, TEXT("TwinSketch="), Sketch))
    {
        if (Sketch.Len() != 64) return false;
        for (TCHAR C : Sketch) if (!FChar::IsHexDigit(C)) return false;
        Farm.LayoutHash = Sketch;
    }
    bRemote = FParse::Param(Cmd, TEXT("TwinRemote"));
    bShared = !bRemote && FParse::Param(Cmd, TEXT("TwinShared"));
    NormalRate = bShared ? 31 : 35;
    FParse::Value(Cmd, TEXT("TwinFPS="), NormalRate);
    Rate = NormalRate = FMath::Clamp(NormalRate, 10, 35);
    bCheck = FParse::Param(Cmd, TEXT("TwinCheck"));
    bShots = bCheck && !FParse::Param(Cmd, TEXT("TwinNoShots"));
    bCounter = bCheck && FParse::Param(Cmd, TEXT("TwinCounter"));
    return true;
}

// The original 01 lives in a native Fuyang hall. Alternate aircraft have
// their own geometry.bin. Hash the same file handle ReadAircraft will seek.
bool FFarmTwin::VerifyAircraft(const FJsonObject& Scene, FArchive& File, bool Original)
{
    FString Site;
    if (Original && (!Scene.TryGetStringField(TEXT("farm"), Site) || Site != TEXT("fuyang"))) return false;
    if (File.TotalSize() <= 0) return false;
    TArray64<uint8> Bytes;
    Bytes.SetNumUninitialized(File.TotalSize());
    File.Serialize(Bytes.GetData(), Bytes.Num());
    return !File.IsError() && FarmTwinData::Matches(Scene, TEXT("geometry_sha256"), Bytes.GetData(), Bytes.Num());
}

// Legacy single-aisle exports omit the L1 identity. An incomplete L1 export
// must not become an unversioned hall just because layout_hash is missing.
bool FFarmTwin::BindScene(const FString& Folder, const TSharedPtr<FJsonObject>& Scene, const TArray64<uint8>& Data)
{
    FString Site;
    if (!Scene || !Scene->TryGetStringField(TEXT("farm"), Site) || Site != Farm.Farm ||
        !FarmTwinData::Matches(*Scene, TEXT("geometry_sha256"), Data.GetData(), Data.Num())) return false;
    if (Farm.LayoutHash.IsEmpty())
        return Scene->TryGetStringField(TEXT("legacy_hall_hash"), LegacyHash) && LegacyHash.Len() == 64 &&
            !Scene->HasField(TEXT("layout_hash")) && !Scene->HasField(TEXT("layout_id")) &&
            !Scene->HasField(TEXT("binding_hash")) && !Scene->HasField(TEXT("hall_hash"));
    TArray<uint8> Organs;
    if (Farm.LayoutHash.Len() != 64 || !Scene->HasTypedField<EJson::String>(TEXT("layout_id")) ||
        !Scene->HasTypedField<EJson::Number>(TEXT("revision")) ||
        !FFileHelper::LoadFileToArray(Organs, *(Folder / TEXT("organs.bin"))) ||
        !FarmTwinData::Matches(*Scene, TEXT("organ_hash"), Organs.GetData(), Organs.Num())) return false;
    Geometry = MakeShared<FJsonObject>();
    for (const TCHAR* Key : {TEXT("layout_id"), TEXT("revision"), TEXT("mesh_version"), TEXT("binding_hash"),
                             TEXT("hall_hash"), TEXT("organ_hash")})
        if (auto Field = Scene->Values.FindRef(Key)) Geometry->SetField(Key, Field);
    return true;
}

bool FFarmTwin::Open(APlayerController* Player)
{
    auto* Solid = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Farm.M_Farm"));
    auto* Atlas = FarmLibrary::LoadTexture(BodyRoot / TEXT("aircraft-fine.png"), true, true);
    auto* Relief = FarmLibrary::LoadTexture(BodyRoot / TEXT("aircraft-relief.png"), false, true);
    if (!Solid || !Atlas || !Relief || !Farm.GetWorld()->GetGameViewport()) return false;
    auto* Skin = UMaterialInstanceDynamic::Create(Solid, &Farm);
    Skin->SetTextureParameterValue(TEXT("Atlas"), Atlas);
    Skin->SetTextureParameterValue(TEXT("Relief"), Relief);
    if (!Farm.InstallAirframe(BodyRoot, Skin, Model)) return false;
    for (auto& Part : Farm.Body)
    {
        Part.Value->SetLightingChannels(true, true, false);
        Part.Value->SetHiddenInGame(true);
    }
    // A body-only fill separates landing gear from dark staging floors.
    // This channel lights no hall surfaces and never enters a sensor process.
    auto* Hull = Farm.Body.FindRef(TEXT("airframe")).Get();
    if (!Hull) return false;
    auto* Fill = NewObject<UPointLightComponent>(&Farm);
    Fill->SetMobility(EComponentMobility::Movable);
    Fill->SetupAttachment(Hull);
    Fill->SetRelativeLocation(FVector(-54, -32, 85));
    Fill->SetLightingChannels(false, true, false);
    Fill->bAllowMegaLights = false;
    Fill->SetCastShadows(false);
    Fill->SetAffectGlobalIllumination(false);
    Fill->SetIndirectLightingIntensity(0);
    Fill->SetIntensityUnits(ELightUnits::Candelas);
    Fill->SetIntensity(1580);
    Fill->SetAttenuationRadius(220);
    Fill->SetSourceRadius(18);
    Fill->RegisterComponent();
    Controller = Player;
    if (Player->PlayerInput)
        Player->PlayerInput->DebugExecBindings.RemoveAll([](const FKeyBind& Bind)
        {
            return Bind.Key == EKeys::F1 || Bind.Key == EKeys::F2;
        });
    Farm.AddTickPrerequisiteActor(Player);
    AttachOverlay();
    LastRate = FPlatformTime::Seconds();
    if (bCheck)
        Rows = TEXT("viewport_mono_ns,arrival_mono_ns,sent_mono_ns,received_frames,rendered_frames,session_id,source,")
               TEXT("frame,source_frame,t,view,valid,stale,x_m,y_m,z_m,age_s,transport_ms,width,height\n");
    return true;
}

// Decode the portable observer extension. Camera poses are optical-to-world,
// with all mount and gimbal transforms already applied by CameraRig.
bool FFarmTwin::FSample::Read(const FJsonObject& Object)
{
    using namespace FarmTwinData;
    const FValues *Vel, *Index, *Cameras;
    double V[3], P[2];
    FString Stamp;
    if (!Object.TryGetBoolField(TEXT("valid"), bValid) ||
        !Object.TryGetStringField(TEXT("mode"), Mode) || !Object.TryGetStringField(TEXT("status"), Status) ||
        !Object.TryGetStringField(TEXT("view"), View) || !Object.TryGetStringArrayField(TEXT("layers"), Layers) ||
        !Object.TryGetNumberField(TEXT("age_s"), Age) || !FMath::IsFinite(Age) ||
        !Object.TryGetNumberField(TEXT("ground_z"), Ground) || !FMath::IsFinite(Ground) ||
        !Object.TryGetStringField(TEXT("sent_mono_ns"), Stamp) || !LexTryParseString(SentNs, *Stamp) || SentNs <= 0 ||
        !Object.TryGetArrayField(TEXT("velocity"), Vel) || (!Vel->IsEmpty() && !Numbers(*Vel, V, 3)) ||
        !Object.TryGetArrayField(TEXT("progress"), Index) || !Numbers(*Index, P, 2) ||
        !Object.TryGetArrayField(TEXT("cameras"), Cameras)) return false;
    if (Object.HasField(TEXT("view_request")) && !FarmViewer::Integer(Object, TEXT("view_request"), ViewRequest))
        return false;
    Object.TryGetStringField(TEXT("segment"), Segment);
    Object.TryGetBoolField(TEXT("capture_busy"), bCaptureBusy);
    Object.TryGetStringField(TEXT("aircraft_id"), Aircraft);
    Object.TryGetStringField(TEXT("autopilot"), Autopilot);
    bool IsArmed;
    if (Object.TryGetBoolField(TEXT("armed"), IsArmed)) Armed = IsArmed;
    for (double N : P) if (N < 0 || N > MAX_int32 || N != int32(N)) return false;
    Progress = FIntPoint(int32(P[0]), int32(P[1]));
    Ground *= 100.;
    if (!Vel->IsEmpty()) Velocity = FVector(V[0], V[1], V[2]);
    for (const auto& Item : *Cameras)
    {
        const TSharedPtr<FJsonObject>* Lens;
        FString Id;
        FFarmCapture Pose;
        double FovDeg;
        if (!Item || !Item->TryGetObject(Lens) || !*Lens ||
            !(**Lens).TryGetStringField(TEXT("camera_id"), Id) || !Frame.CameraIds.Contains(Id) ||
            Lenses.Contains(Id) || !(**Lens).TryGetNumberField(TEXT("fov_deg"), FovDeg) ||
            !(FovDeg > 0 && FovDeg < 180) ||
            !FarmViewer::OpticalPose(**Lens, TEXT("T_world_camera"), Pose)) return false;
        Lenses.Add(Id, FLens{Pose.Position, Pose.Rotation, float(FovDeg)});
    }
    auto Points = [&](const TCHAR* Key, TArray<FVector>& Out)
    {
        return Layer(Object, Key, 3, [&](const double* XYZ) { Out.Add(Point(XYZ)); return true; });
    };
    auto Bounds = [&](const TCHAR* Key, TArray<FBox>& Out)
    {
        return Layer(Object, Key, 6, [&](const double* R)
        {
            const FVector Half = 50. * FVector(R[3], R[4], R[5]);
            if (Half.GetMin() <= 0) return false;
            Out.Emplace(Point(R) - Half, Point(R) + Half);
            return true;
        });
    };
    return Points(TEXT("route"), Route) && Points(TEXT("trace"), Trace) &&
        Points(TEXT("reference"), Reference) && Points(TEXT("path"), Path) &&
        Points(TEXT("targets"), Targets) && Points(TEXT("cloud"), Cloud) &&
        Layer(Object, TEXT("tags"), 4, [&](const double* R)
        {
            if (R[3] < 0 || R[3] > MAX_int32 || int32(R[3]) != R[3]) return false;
            Tags.Emplace(Point(R), R[3]);
            return true;
        }) &&
        Bounds(TEXT("boxes"), Boxes) && Bounds(TEXT("moving"), Moving) &&
        Layer(Object, TEXT("obstacles"), 5, [&](const double* R)
        {
            if (R[3] <= 0 || R[4] <= 0) return false;
            Obstacles.Add({Point(R), 100. * R[3], 100. * R[4]});
            return true;
        });
}

const TCHAR* FFarmTwin::Validate(const FJsonObject& Header, FSample& Next, const TArray<uint8>& Data)
{
    const auto& F = Next.Frame;
    const TSharedPtr<FJsonObject>* Object;
    int64 Version;
    FString Aircraft;
    if (Header.HasField(TEXT("sensor")) || !Header.TryGetObjectField(TEXT("twin"), Object) || !*Object ||
        !FarmViewer::Integer(**Object, TEXT("v"), Version) || Version != 1) return TEXT("twin.v");
    if (!(**Object).TryGetStringField(TEXT("airframe"), Aircraft) || Aircraft != Model) return TEXT("airframe");
    if (F.SourceKind != TEXT("edit") && F.SourceKind != TEXT("sitl") && F.SourceKind != TEXT("hardware") &&
        F.SourceKind != TEXT("replay")) return TEXT("source");
    if (!Header.HasTypedField<EJson::String>(TEXT("scene")) ||
        !F.LayoutHash.Equals(Farm.LayoutHash, ESearchCase::CaseSensitive)) return TEXT("layout_hash");
    if (!LegacyHash.IsEmpty())
    {
        FString Hall;
        if (!Header.TryGetStringField(TEXT("hall_hash"), Hall) ||
            !Hall.Equals(LegacyHash, ESearchCase::CaseSensitive)) return TEXT("hall_hash");
    }
    if (Geometry)
    {
        int64 Revision;
        bool Legacy;
        if (!F.LayoutId.Equals(Geometry->GetStringField(TEXT("layout_id")), ESearchCase::CaseSensitive) ||
            !FarmViewer::Integer(Header, TEXT("layout_revision"), Revision) ||
            Revision != Geometry->GetNumberField(TEXT("revision"))) return TEXT("layout_revision");
        if (const TCHAR* Key = FarmViewer::GeometryMismatch(Header, *Geometry, Legacy)) return Key;
        if (Legacy || !Header.HasField(TEXT("organ_hash"))) return TEXT("geometry");
    }
    if (const TCHAR* Key = Link->ObserverMismatch(Header, F)) return Key;
    if (Header.HasField(TEXT("source_frame")))
        FarmViewer::Integer(Header, TEXT("source_frame"), Next.SourceFrame);
    if (F.Count > Farm.Organs || Data.Num() != F.Count * 20) return TEXT("count");
    for (int32 I = 0; I < Data.Num(); I += 20)
    {
        uint32 Id;
        FVector4f Shift;
        FMemory::Memcpy(&Id, Data.GetData() + I, 4);
        FMemory::Memcpy(&Shift, Data.GetData() + I + 4, 16);
        if (Id >= uint32(Farm.Organs) || Shift.ContainsNaN()) return TEXT("organs");
    }
    if (!Next.Read(**Object)) return TEXT("twin");
    if (!Next.Aircraft.IsEmpty() && Next.Aircraft != Model &&
        !(Next.Aircraft == TEXT("02") && Model == TEXT("01"))) return TEXT("aircraft_id");
    // Match CameraRig.body_poses for missing feedback and the single left mount.
    Next.Frame.Gimbal = FQuat::Identity;
    if (Model != TEXT("04") && !F.Gimbals.Contains(TEXT("gimbal")))
        if (const FQuat* Left = F.Gimbals.Find(TEXT("legacy_left")))
            Next.Frame.Gimbal = *Left;
    if (IsSketch() && Received && (Sample.Ground != Next.Ground || Sample.Boxes != Next.Boxes))
        return TEXT("boxes");
    return nullptr;
}

void FFarmTwin::Disconnect(const FString& Reason)
{
    Link.Reset();
    Error = Reason;
    const double Now = FPlatformTime::Seconds();
    Retry = Now + 1.;
    LastArrival = 0;
    if (!bRemote || (!Reason.IsEmpty() && Reason != TEXT("connect"))) return Farm.Stop(Error.IsEmpty());
    if (!LostAt) LostAt = Now;
    if (Now - LostAt >= FarmTwinData::RejoinSeconds)
    {
        // The remote station has gone away. An idle observer must not retain the GPU.
        if (Received) Error.Reset();
        Farm.Stop(Received != 0);
    }
}

// Drain only whole queued display packets, never research requests. Bound
// work per tick so a burst still leaves time to paint and process input.
void FFarmTwin::Poll(double Now)
{
    if (!Link)
    {
        if (Now < Retry) return;
        if (!Pending.IsValid())
        {
            Pending = Async(EAsyncExecution::ThreadPool, [Port = Farm.Port]()
            {
                auto Socket = MakeShared<FReceiver>();
                return Socket->Connect(Port) ? TSharedPtr<FReceiver>(Socket) : TSharedPtr<FReceiver>();
            });
            return;
        }
        if (!Pending.IsReady()) return;
        Link = Pending.Get();
        Pending = {};
        if (!Link) return Disconnect(TEXT("connect"));
    }
    FSample Next;
    TArray<uint8> Payload;
    bool Updated = false;
    for (int32 I = 0; I < 16; ++I)
    {
        FSample Candidate;
        TArray<uint8> Bytes;
        TSharedPtr<FJsonObject> Header;
        const int32 Read = Link->Poll(Farm.Farm, Candidate.Frame, Bytes, &Header);
        if (!Read) break;
        if (Read < 0) return Disconnect(Read == -1 ? TEXT("") : TEXT("packet"));
        Candidate.ArrivalNs = FarmTwinData::MonoNs();
        if (const TCHAR* Key = Validate(*Header, Candidate, Bytes)) return Disconnect(Key);
        Next = MoveTemp(Candidate);
        Payload = MoveTemp(Bytes);
        Updated = true;
        if (FPlatformTime::Seconds() - Now > .006) break;
    }
    if (!Updated)
    {
        if (bSettle) Farm.SettleMotion();
        bSettle = false;
        return;
    }
    if (IsSketch() && !Received && !BuildSketch(Next)) return Disconnect(TEXT("sketch"));
    const auto& F = Next.Frame;
    const bool Cut = !LastArrival || bStale || F.SessionId != Sample.Frame.SessionId ||
        Next.Segment != Sample.Segment || Next.bValid != Sample.bValid ||
        F.SourceKind != Sample.Frame.SourceKind || F.Index < Sample.Frame.Index || F.Time < Sample.Frame.Time;
    if (Cut)
    {
        Farm.LastIndex = INDEX_NONE;
        Farm.ResetViewHistory();
    }
    if (Cut || Next.View != Sample.View || Next.ViewRequest != Sample.ViewRequest) View.Reset();
    if (bShared)
    {
        // Relieve a backed-up research queue by halving only our own cap.
        const int32 Budget = Next.bCaptureBusy ? FMath::Max(10, NormalRate / 2) : NormalRate;
        if (Budget != Rate)
        {
            Rate = Budget;
            if (auto* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS")))
                Var->Set(Rate, ECVF_SetByCode);
        }
    }
    const bool ApplyTable = !IsSketch() && (Cut || F.Count || Sample.Frame.Count);
    if (bSettle && !ApplyTable) Farm.SettleMotion();
    if (!(ApplyTable ? Farm.Apply(F, Payload) : Farm.ApplyBody(F))) return Disconnect(TEXT("pose"));
    bSettle = ApplyTable;
    ++Farm.Step;
    ++Received;
    LastArrival = FPlatformTime::Seconds();
    LostAt = 0;
    Error.Reset();
#if PLATFORM_LINUX
    if (!bRemote) Delay = FMath::Max(0., double(Next.ArrivalNs - Next.SentNs) * 1.e-9);
#endif
    Sample = MoveTemp(Next);
}

void FFarmTwin::Tick(float Delta)
{
    const bool WasValid = Valid(), WasStale = bStale;
    Poll(FPlatformTime::Seconds());
    const double Now = FPlatformTime::Seconds();
    if (bRemote && LastArrival && Now - LastArrival > FarmTwinData::RejoinSeconds)
        Disconnect(TEXT(""));
    bStale = !LastArrival || Now - LastArrival + FMath::Max(0., Delay) > FarmTwinData::StallSeconds;
    if (!Farm.bFinished) Observe(FMath::Clamp(Delta, 0.f, .1f));
    if (Now - LastRate >= 1.)
    {
        Fps = (RenderCount - LastCount) / (Now - LastRate);
        LastCount = RenderCount;
        LastRate = Now;
    }
    if (Now - LastReport >= 1. || WasValid != Valid() || WasStale != bStale || Farm.bFinished) Report(Now);
}

// A viewport submission is not a camera exposure or confirmed screen presentation.
void FFarmTwin::Rendered(FIntPoint Size)
{
    ++RenderCount;
    Viewport = Size;
    if (!bCheck || !Received) return;
    const auto& F = Sample.Frame;
    Rows += FString::Printf(TEXT("%lld,%lld,%lld,%d,%d,%s,%s,%d,%lld,%.9f,%s,%d,%d,%.6f,%.6f,%.6f,%.6f,%.3f,%d,%d\n"),
        FarmTwinData::MonoNs(), Sample.ArrivalNs, Sample.SentNs, Received, RenderCount, *F.SessionId,
        *F.SourceKind, F.Index, Sample.SourceFrame, F.Time, *View, int32(Valid()), int32(bStale),
        F.Position.X / 100., -F.Position.Y / 100., F.Position.Z / 100., Sample.Age,
        Delay < 0 ? -1. : Delay * 1000., Size.X, Size.Y);
    if (!bShots || !Fps || Pictures.Num() >= 12) return;
    const FString Key = F.SourceKind + TEXT("/") + View + (bStale ? TEXT("/lost") : Valid() ? TEXT("/live") : TEXT("/idle"));
    const double Now = FPlatformTime::Seconds();
    if (Key != ShotKey) { ShotKey = Key; ShotStart = Now; }
    if (Now - ShotStart > .3 && !Pictures.Contains(Key) && !FScreenshotRequest::IsScreenshotRequested())
    {
        const FString Name = FString::Printf(TEXT("twin-%02d-%d.png"), Pictures.Num(), RenderCount);
        FScreenshotRequest::RequestScreenshot(Farm.Output / Name, true, false);
        Pictures.Add(Key);
    }
}

// No network acknowledgements. The owning station may inspect this single local file.
void FFarmTwin::Report(double Now)
{
    LastReport = Now;
    const auto& F = Sample.Frame;
    auto State = MakeShared<FJsonObject>();
    State->SetBoolField(TEXT("valid"), Valid());
    State->SetBoolField(TEXT("stale"), bStale);
    State->SetStringField(TEXT("session_id"), F.SessionId);
    State->SetStringField(TEXT("source"), F.SourceKind);
    State->SetStringField(TEXT("view"), View);
    State->SetStringField(TEXT("airframe"), Model);
    State->SetStringField(TEXT("aircraft_id"), Sample.Aircraft);
    State->SetStringField(TEXT("autopilot"), Sample.Autopilot);
    if (Sample.Armed.IsSet()) State->SetBoolField(TEXT("armed"), Sample.Armed.GetValue());
    State->SetStringField(TEXT("layout_hash"), Farm.LayoutHash);
    State->SetStringField(TEXT("segment"), Sample.Segment);
    State->SetStringField(TEXT("mode"), Sample.Mode);
    State->SetStringField(TEXT("status"), Sample.Status);
    auto Layers = MakeShared<FJsonObject>();
    Layers->SetNumberField(TEXT("route"), Sample.Route.Num());
    Layers->SetNumberField(TEXT("trace"), Sample.Trace.Num());
    Layers->SetNumberField(TEXT("reference"), Sample.Reference.Num());
    Layers->SetNumberField(TEXT("path"), Sample.Path.Num());
    Layers->SetNumberField(TEXT("tags"), Sample.Tags.Num());
    Layers->SetNumberField(TEXT("targets"), Sample.Targets.Num());
    Layers->SetNumberField(TEXT("cloud"), Sample.Cloud.Num());
    Layers->SetNumberField(TEXT("obstacles"), Sample.Obstacles.Num() + Sample.Moving.Num());
    State->SetObjectField(TEXT("layers"), Layers);
    State->SetNumberField(TEXT("frame"), F.Index);
    State->SetNumberField(TEXT("viewport_fps"), Fps);
    State->SetNumberField(TEXT("viewport_cap"), Rate);
    State->SetNumberField(TEXT("width"), Viewport.X);
    State->SetNumberField(TEXT("height"), Viewport.Y);
    State->SetNumberField(TEXT("received_frames"), Received);
    State->SetNumberField(TEXT("rendered_frames"), RenderCount);
    if (Delay >= 0.) State->SetNumberField(TEXT("transport_ms"), Delay * 1000.);
    if (!Error.IsEmpty()) State->SetStringField(TEXT("error"), Error);
    FString Json;
    const FString File = Farm.Output / TEXT("twin-status.json"), Temp = File + TEXT(".tmp");
    const auto Utf8 = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
    if (!FJsonSerializer::Serialize(State, TJsonWriterFactory<>::Create(&Json)) ||
        !FFileHelper::SaveStringToFile(Json, *Temp, Utf8) ||
        !IFileManager::Get().Move(*File, *Temp, true))
        UE_LOG(LogFarm, Warning, TEXT("Cannot publish twin status %s"), *File);
    if (!Rows.IsEmpty())
    {
        if (!FFileHelper::SaveStringToFile(Rows, *(Farm.Output / TEXT("twin-frames.csv")), Utf8,
                                           &IFileManager::Get(), FILEWRITE_Append))
            UE_LOG(LogFarm, Warning, TEXT("Cannot append twin viewport trace"));
        Rows.Reset();
    }
}

void FFarmTwin::Close()
{
    Link.Reset();
    if (!Overlay) return;
    if (auto* ViewportClient = Farm.GetWorld()->GetGameViewport())
        ViewportClient->RemoveViewportWidgetContent(Overlay.ToSharedRef());
    Overlay.Reset();
    bStale = true;
    Report(FPlatformTime::Seconds());
}
