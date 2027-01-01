// Source-clock replay and optional loopback TCP, using the same 20-byte records.
#include "FarmState.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Texture2D.h"
#include "IPAddress.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Engine/StaticMesh.h"
#include "Misc/ScopeLock.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonSerializer.h"
#include "SocketSubsystem.h"

namespace
{
constexpr int32 RecordBytes = 20; // uint32 global index, ENU displacement XYZ and twist.
constexpr double Limit = UE_DOUBLE_PI / 6; // Mechanical leveller limit in radians.

bool VectorFields(const FJsonObject& Row, const TCHAR* Field, double* Out, int32 Count)
{
    const TArray<TSharedPtr<FJsonValue>>* Values = nullptr;
    if (!Row.TryGetArrayField(Field, Values) || Values->Num() != Count) return false;
    for (int32 I = 0; I < Count; ++I)
        if (!(*Values)[I]->TryGetNumber(Out[I]) || !FMath::IsFinite(Out[I])) return false;
    return true;
}
}

FQuat FarmAttitude(double R, double P, double Y)
{
    // S Rz Ry Rx S in UE's left-handed world, S = diag(1,-1,1).
    return FQuat(FVector::UpVector, -Y) * FQuat(FVector::RightVector, P) *
           FQuat(FVector::ForwardVector, -R);
}

static bool DecodeFarmHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame,
                             const FFarmRig* Rig, TSharedPtr<FJsonObject>& Row)
{
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Line), Row) || !Row) return false;
    FString Site(TEXT("fuyang"));
    Row->TryGetStringField(TEXT("scene"), Site);
    if (Site != Farm) return false;
    if (!Row->TryGetNumberField(TEXT("frame"), Frame.Index) ||
        !Row->TryGetNumberField(TEXT("t"), Frame.Time) ||
        !Row->TryGetNumberField(TEXT("plant_source_s"), Frame.Source) ||
        !Row->TryGetNumberField(TEXT("offset_bytes"), Frame.Offset) ||
        !Row->TryGetNumberField(TEXT("count"), Frame.Count)) return false;
    if (Frame.Index < 0 || Frame.Count < 0 || Frame.Count > 1000000 || Frame.Offset < 0 ||
        Frame.Offset % RecordBytes || !FMath::IsFinite(Frame.Time) || !FMath::IsFinite(Frame.Source)) return false;
    double Pose[6], Phases[4], Speeds[4];
    if (!VectorFields(*Row, TEXT("pose"), Pose, 6) || !VectorFields(*Row, TEXT("phase_rad"), Phases, 4) ||
        !VectorFields(*Row, TEXT("rpm"), Speeds, 4)) return false;
    Frame.Position = 100 * FVector(Pose[0], -Pose[1], Pose[2]);
    const double R = Pose[3], P = Pose[4];
    Frame.Rotation = FarmAttitude(R, P, Pose[5]);
    Frame.Gimbal = FarmAttitude(.9 * FMath::Clamp(R, -Limit, Limit), .9 * FMath::Clamp(P, -Limit, Limit), 0).Inverse();
    for (int32 I = 0; I < 4; ++I)
    {
        Frame.Phase[I] = Phases[I];
        Frame.RPM[I] = Speeds[I];
    }
    Row->TryGetStringField(TEXT("sensor"), Frame.Sensor);
    Row->TryGetStringField(TEXT("layout_hash"), Frame.LayoutHash);
    Row->TryGetStringField(TEXT("layout_id"), Frame.LayoutId);
    Row->TryGetNumberField(TEXT("layout_revision"), Frame.LayoutRevision);
    Row->TryGetStringField(TEXT("session_id"), Frame.SessionId);
    Row->TryGetStringField(TEXT("rig_hash"), Frame.RigHash);
    Row->TryGetStringField(TEXT("source"), Frame.SourceKind);
    Row->TryGetBoolField(TEXT("paused"), Frame.bPaused);
    Row->TryGetNumberField(TEXT("playback_speed"), Frame.PlaybackSpeed);
    Row->TryGetStringArrayField(TEXT("camera_ids"), Frame.CameraIds);
    const TSharedPtr<FJsonObject>* Joints = nullptr;
    if (Row->TryGetObjectField(TEXT("gimbals"), Joints))
    {
        for (const auto& Pair : (*Joints)->Values)
        {
            double Angles[3];
            if (!VectorFields(**Joints, *Pair.Key, Angles, 3)) return false;
            Frame.Gimbals.Add(FString(*Pair.Key), FarmAttitude(Angles[0], Angles[1], Angles[2]));
        }
    }
    if (Rig) return Rig->ReadCaptures(*Row, Frame);
    return !Row->HasField(TEXT("protocol_version")) && !Row->HasField(TEXT("captures"));
}

bool ReadHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame, const FFarmRig* Rig)
{
    TSharedPtr<FJsonObject> Row;
    return DecodeFarmHeader(Line, Farm, Frame, Rig, Row);
}

bool FarmViewer::ReadRecordedHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame,
                                    TSharedPtr<FJsonObject>& Row)
{
    return DecodeFarmHeader(Line, Farm, Frame, nullptr, Row);
}

// UE's JSON reader represents numbers as doubles. Never silently round or
// truncate an integer identity or a nanosecond stamp.
bool FarmViewer::Integer(const FJsonObject& Row, const TCHAR* Key, int64& Value)
{
    double Number = 0;
    if (!Row.HasTypedField<EJson::Number>(Key) || !Row.TryGetNumberField(Key, Number) ||
        !FMath::IsFinite(Number) || FMath::Abs(Number) > 9007199254740991.) return false;
    Value = int64(Number);
    return double(Value) == Number;
}

bool FarmViewer::BindText(const FJsonObject& Row, const TCHAR* Key, FString& Expected, int32 Length)
{
    FString Actual;
    if (!Row.HasTypedField<EJson::String>(Key) || !Row.TryGetStringField(Key, Actual) ||
        Actual.IsEmpty() || (Length && Actual.Len() != Length)) return false;
    if (Expected.IsEmpty()) Expected = MoveTemp(Actual);
    else if (!Actual.Equals(Expected, ESearchCase::CaseSensitive)) return false;
    return true;
}

// Check unique IDs once, then keep the same case-sensitive order for this source.
bool FarmViewer::BindCameras(const FJsonObject& Row, TArray<FString>& Expected, bool AllowEmpty)
{
    const TArray<TSharedPtr<FJsonValue>>* Ids = nullptr;
    if (!Row.TryGetArrayField(TEXT("camera_ids"), Ids)) return false;
    if (Ids->IsEmpty()) return AllowEmpty && Expected.IsEmpty();
    const bool Capture = Expected.IsEmpty();
    if (!Capture && Ids->Num() != Expected.Num()) return false;
    for (int32 I = 0; I < Ids->Num(); ++I)
    {
        const auto& Item = (*Ids)[I];
        FString Id;
        if (!Item || Item->Type != EJson::String || !Item->TryGetString(Id) || Id.IsEmpty()) return false;
        if (Capture)
        {
            for (const FString& Seen : Expected)
                if (Seen.Equals(Id, ESearchCase::CaseSensitive)) return false;
            Expected.Add(MoveTemp(Id));
        }
        else if (!Id.Equals(Expected[I], ESearchCase::CaseSensitive)) return false;
    }
    return true;
}

// A layout can keep its ID and revision across changes of the hall or
// the organ table. Use the binding selected by Prepare, even without a replay.
const TCHAR* FarmViewer::GeometryMismatch(const FJsonObject& Header, const FJsonObject& Scene, bool& Legacy)
{
    constexpr auto Mesh = TEXT("mesh_version");
    Legacy = !Header.HasField(Mesh) || !Header.HasField(TEXT("hall_hash")) || !Header.HasField(TEXT("binding_hash"));
    if (Header.HasField(Mesh))
    {
        // The original two-aisle export represents v1 by omitting this field.
        double Expected = 1, Actual = 0;
        if (Scene.HasField(Mesh) && (!Scene.HasTypedField<EJson::Number>(Mesh) ||
            !Scene.TryGetNumberField(Mesh, Expected))) return Mesh;
        if (!Header.HasTypedField<EJson::Number>(Mesh) || !Header.TryGetNumberField(Mesh, Actual) ||
            Actual != Expected || Actual < 1 || Actual > MAX_int32 || int32(Actual) != Actual) return Mesh;
    }
    // A recorded source can also identify the exact organ table. A live
    // source may not have that export, even if it supplies the other fields.
    for (const TCHAR* Key : {TEXT("hall_hash"), TEXT("binding_hash"), TEXT("organ_hash")})
    {
        if (!Header.HasField(Key)) continue;
        FString Expected, Actual;
        if (!Scene.HasTypedField<EJson::String>(Key) || !Scene.TryGetStringField(Key, Expected) ||
            Expected.Len() != 64 || !Header.HasTypedField<EJson::String>(Key) ||
            !Header.TryGetStringField(Key, Actual) || !Actual.Equals(Expected, ESearchCase::CaseSensitive))
            return Key;
    }
    return nullptr;
}

const TCHAR* FReceiver::ObserverMismatch(const FJsonObject& Header, const FFarmFrame& Frame)
{
    if (!Header.HasTypedField<EJson::String>(TEXT("session_id")) || Frame.SessionId.IsEmpty()) return TEXT("session_id");
    if (!Header.HasTypedField<EJson::String>(TEXT("source"))) return TEXT("source");
    // The cursor may pause or move backwards. Session/source switches and
    // reconnects establish a new identity, not a new local time origin.
    if (!ObserverSession.Equals(Frame.SessionId, ESearchCase::CaseSensitive) ||
        !ObserverSource.Equals(Frame.SourceKind, ESearchCase::CaseSensitive))
    {
        ObserverSession = Frame.SessionId;
        ObserverSource = Frame.SourceKind;
        ObserverRun.Reset();
        ObserverPlan.Reset();
        ObserverRig.Reset();
        ObserverCameras.Reset();
    }
    // A preview may start without a capture identity. Once published, each
    // field must remain present until the session or source changes.
    auto Bind = [&](const TCHAR* Key, FString& Expected, int32 Length = 0)
    {
        if (!Header.HasField(Key)) return Expected.IsEmpty();
        return FarmViewer::BindText(Header, Key, Expected, Length);
    };
    if (!Bind(TEXT("run_id"), ObserverRun)) return TEXT("run_id");
    if (!Bind(TEXT("plan_hash"), ObserverPlan, 64)) return TEXT("plan_hash");
    if (!Bind(TEXT("rig_hash"), ObserverRig, 64)) return TEXT("rig_hash");
    // The legacy observer bridge may send [] when there is no capture pipeline.
    if ((Header.HasField(TEXT("camera_ids")) || !ObserverCameras.IsEmpty()) &&
        !FarmViewer::BindCameras(Header, ObserverCameras, ObserverRun.IsEmpty())) return TEXT("camera_ids");
    int64 SourceFrame;
    if (Header.HasField(TEXT("source_frame")) && (!FarmViewer::Integer(Header, TEXT("source_frame"), SourceFrame) ||
        SourceFrame < 0)) return TEXT("source_frame");
    return nullptr;
}

bool AFarmMode::OpenReplay(const FString& Stem)
{
    TArray<FString> Lines;
    if (!FFileHelper::LoadFileToStringArray(Lines, *(Stem + TEXT(".jsonl"))) ||
        !FFileHelper::LoadFileToArray(Sparse, *(Stem + TEXT(".bin")))) return false;
    Replay.Reserve(Lines.Num());
    for (const FString& Line : Lines)
    {
        FFarmFrame& F = Replay.AddDefaulted_GetRef();
        if (!ReadHeader(Line, Farm, F, CameraRig.Get()) || F.Index != Replay.Num() - 1 ||
            (!F.LayoutHash.IsEmpty() && F.LayoutHash != LayoutHash) ||
            (F.LayoutHash.IsEmpty() && !LayoutHash.IsEmpty() && !LayoutHash.StartsWith(TEXT("legacy-"))) ||
            int64(F.Offset) + F.Count * RecordBytes > Sparse.Num()) return false;
    }
    UE_LOG(LogFarm, Display, TEXT("Loaded %d source states from %s"), Replay.Num(), *Stem);
    return Replay.Num() > 0;
}

namespace
{
void UploadMotion(UTexture2D* Table, const TArray<FVector4f>& Data)
{
    auto* Copy = new TArray<FVector4f>(Data);
    const int32 Width = Table->GetSizeX();
    auto* Area = new FUpdateTextureRegion2D(0, 0, 0, 0, Width, Table->GetSizeY());
    Table->UpdateTextureRegions(0, 1, Area, Width * sizeof(FVector4f), sizeof(FVector4f),
        reinterpret_cast<uint8*>(Copy->GetData()),
        [Copy, Area](uint8*, const FUpdateTextureRegion2D*) {delete Copy; delete Area;});
}
}

// Integrate the three blade silhouettes over the exposure around the true shaft phase.
void AFarmMode::Shutter(const FFarmFrame& Frame)
{
    // Exercise the actual translucent draw during unused pre-roll. Scheduling
    // PSOs without drawing left the first two exposures empty on D3D12.
    // Keep the recorded phase, speed and shutter. Restore the ordinary mesh
    // for the final settling frames, before any output is eligible.
    const bool PreRoll = bShowcase && !bResearch && !Port && !bRepeatPose && !Step && Warmup > 16;
    for (const auto& Disc : Discs)
    {
        const int32 Id = FCString::Atoi(*Disc.Key.Right(1)) - 1;
        const float Sweep = FMath::Abs(Frame.RPM[Id]) * ShutterSeconds / 20.f;
        const bool Blur = PreRoll || Sweep >= .025f;
        auto* Rotor = Body[Disc.Key].Get();
        UStaticMesh* Shape = Blur ? Disc.Value.Get() : Blades[Disc.Key].Get();
        if (Rotor->GetStaticMesh() != Shape) Rotor->SetStaticMesh(Shape);
        if (Blur)
            CastChecked<UMaterialInstanceDynamic>(Shape->GetMaterial(1))->SetScalarParameterValue(TEXT("Sweep"), Sweep);
    }
}

// Clear then scatter, including after a seek. GPU work owns its upload until completion.
bool AFarmMode::Apply(const FFarmFrame& Frame, TArrayView<const uint8> Records)
{
    if (Frame.Count > Organs || Records.Num() != Frame.Count * RecordBytes) return false;
    // V2 live frames carry the original FDM sequence. It advances even between
    // exposures, and alternating lens groups need not have a fixed stride.
    const bool LiveCapture = Port && (Frame.bMulti || Twin) && !Frame.SessionId.IsEmpty();
    const bool Cut = LastIndex == INDEX_NONE || (LiveCapture
        ? Frame.SessionId != LastCaptureSession || Frame.Time < LastCaptureTime || Frame.Index < LastIndex
        : Frame.Index != LastIndex && Frame.Index != LastIndex + Stride);
    if (!Cut) UploadMotion(Previous, Motion);
    FMemory::Memzero(Motion.GetData(), Motion.Num() * sizeof(FVector4f));
    for (int32 Offset = 0; Offset < Records.Num(); Offset += RecordBytes)
    {
        uint32 Id;
        FMemory::Memcpy(&Id, Records.GetData() + Offset, sizeof(Id));
        if (Id >= uint32(Organs)) return false;
        FMemory::Memcpy(&Motion[Id], Records.GetData() + Offset + sizeof(Id), sizeof(FVector4f));
        // Keep a moving patch allocated across brief gaps in the sparse list.
        if (!OrganPatch.IsEmpty() && OrganPatch[Id] != INDEX_NONE)
            WindPatches[OrganPatch[Id]].ActiveThrough = Step + 12;
    }
    for (auto& Patch : WindPatches)
    {
        // A twin skips empty uploads after settling. Do not leave ray geometry
        // in dynamic update mode while the canopy stays at rest.
        if (Twin && !Frame.Count) Patch.ActiveThrough = -1;
        const bool Active = Step <= Patch.ActiveThrough;
        if (Active != Patch.Deformed)
        {
            Patch.Mesh->SetEvaluateWorldPositionOffsetInRayTracing(Active);
            Patch.Deformed = Active;
        }
    }
    if (Cut)
    {
        UploadMotion(Previous, Motion);
        ResetViewHistory();
    }
    UploadMotion(Table, Motion);
    LastIndex = Frame.Index;
    LastCaptureSession = Frame.SessionId;
    LastCaptureTime = Frame.Time;
    if (!ApplyBody(Frame)) return false;
    if (!Explore && !Twin) PositionObserver(Frame);
    return true;
}

bool AFarmMode::ApplyBody(const FFarmFrame& Frame)
{
    Shutter(Frame);

    const FVector Target = Frame.Position;
    for (auto& Pair : Body)
    {
        FQuat Local = FQuat::Identity;
        if (Pair.Key.StartsWith(TEXT("rotor")))
        {
            int32 Id = FCString::Atoi(*Pair.Key.Right(1)) - 1;
            if (Id < 0 || Id > 3) return false;
            Local = FQuat(FVector::UpVector, -Frame.Phase[Id]);
        }
        // Both exterior yokes stabilise in body axes. The research lens is independent.
        if (const FQuat* Joint = Frame.Gimbals.Find(Pair.Key)) Local = *Joint;
        else if (Pair.Key == TEXT("gimbal") || Pair.Key == TEXT("gimbal2")) Local = Frame.Gimbal;
        Pair.Value->SetWorldLocationAndRotation(Target + Frame.Rotation.RotateVector(Pivots[Pair.Key]),
                                                Frame.Rotation * Local);
    }
    return true;
}

// A held pose must not keep writing the preceding frame's velocity into TSR.
void AFarmMode::SettleMotion()
{
    if (Previous) UploadMotion(Previous, Motion);
}

// Shared camera tracks. Moving the observer never advances the physical source.
void AFarmMode::PositionObserver(const FFarmFrame& Frame)
{
    const FVector Target = Frame.Position;
    FVector Eye = Target + FVector(-216.657706, 0, 38.202599);
    FVector Aim = Target;
    float Fov = 92.641057f;
    // Keep the observer at adult eye height for like-for-like lighting studies.
    // These poses are independent of the two calibrated, aircraft-mounted cameras.
    if (View == TEXT("walk"))
    {
        Eye = FVector(421, -7, 163);
        Aim = FVector(771, 6, 158);
        Fov = 80;
    }
    else if (View == TEXT("row"))
    {
        Eye = FVector(469, 19, 163);
        Aim = FVector(615, -48, 153);
        Fov = 68;
    }
    else if (View == TEXT("bench"))
    {
        Eye = FVector(551, 17, 163);
        Aim = FVector(609, -68, 130);
        Fov = 61;
    }
    else if (View == TEXT("reverse"))
    {
        Eye = FVector(915, -18, 163);
        Aim = FVector(744, 48, 168);
        Fov = 72;
    }
    else if (View == TEXT("arrival"))
    {
        // Keep both the plant in the foreground and the hovering inspection craft in view.
        Eye = FVector(453, 23, 155);
        Aim = FVector(620, -43, 147);
        Fov = 61;
    }
    else if (View == TEXT("return"))
    {
        Eye = FVector(815, 24, 176);
        Aim = FVector(645, -42, 144);
        Fov = 58;
    }
    else if (View == TEXT("stroll"))
    {
        // An observer walking down the bay looks up as the aircraft moves past.
        // All camera motion is keyed to source time, including pauses and seeks.
        const double T = FMath::Clamp(Frame.Time / 11., 0., 1.);
        const double X = 406 + 340 * T;
        const double Phase = 2 * UE_DOUBLE_PI * (X - 406) / 87;
        Eye = FVector(X, 15 - 27 * T + 1.15 * FMath::Sin(Phase), 163 + .52 * FMath::Cos(2 * Phase));
        const double Look = FMath::SmoothStep(.025, .35, T) * (1 - FMath::SmoothStep(.66, .98, T));
        const double Turn = FMath::SmoothStep(.45, .65, T);
        // Look farther down the second row as the aircraft passes. At 61 degrees
        // the rotor guards then stay within the frame at both ends of the walk.
        const FVector Row(X + 142 + 62 * Turn, -51 + 105 * Turn, 134 + 35 * Turn);
        Aim = FMath::Lerp(Row, Target, Look);
        Fov = 61;
        auto& Post = Observer->GetCameraComponent()->PostProcessSettings;
        Post.DepthOfFieldFocalDistance = float((Aim - Eye).Size());
        Post.DepthOfFieldFstop = 3.5f;
    }
    else if (View == TEXT("fruitrow"))
    {
        Eye = FVector(526, 19, 157);
        Aim = FVector(624, -42, 129);
        Fov = 46;
    }
    else if (View == TEXT("crossing"))
    {
        Eye = FVector(493, -16, 168);
        Aim = FVector(697, 8, 148);
        Fov = 62;
    }
    else if (View == TEXT("upstage"))
    {
        Eye = FVector(773, 17, 157);
        Aim = FVector(603, -44, 187);
        Fov = 52;
    }
    else if (View == TEXT("drone"))
    {
        Eye = Target + FVector(74.789749, 24.300663, 55.063338);
        Fov = 70.005978f;
    }
    else if (View == TEXT("canopy"))
    {
        Eye = Target + FVector(0, -8.1, 1.6);
        Aim = Eye + FVector(0, -100, 0);
        Fov = 70;
    }
    else if (View == TEXT("berries"))
    {
        Eye = FVector(447.876167, -26.075363, 114.782178);
        Aim = FVector(431.876135, -49.575365, 123.482180);
        Fov = 40.34131f;
    }
    else if (View == TEXT("skin"))
    {
        // Check grazing highlights at the surface without depth-of-field filtering.
        Eye = FVector(442.2, -36.8, 124.5);
        Aim = FVector(433.5, -48.25, 122.15);
        Fov = 14;
    }
    else if (View == TEXT("seeds"))
    {
        // Look down across the shoulder and keep the calyx in a portrait frame.
        Eye = FVector(439.4, -37.4, 132.8);
        Aim = FVector(433.37, -48.75, 122.91);
        Fov = 7.6f;
    }
    else if (View == TEXT("portrait"))
    {
        Eye = FVector(650, -34, 220);
        Aim = FVector(620, -48, 216);
        Fov = 34;
    }
    else if (View == TEXT("truss"))
    {
        Eye = FVector(645, -23, 228);
        Aim = FVector(617, -49, 220);
        Fov = 49;
    }
    else if (View == TEXT("harvest"))
    {
        Eye = FVector(594, -32.5, 212);
        Aim = FVector(620, -44, 218.2);
        Fov = 42;
    }
    else if (View == TEXT("blossom"))
    {
        Eye = FVector(598.5, -28, 239.4);
        Aim = FVector(601.22, -50.61, 238.08);
        Fov = 24;
    }
    else if (View == TEXT("calyx"))
    {
        Eye = FVector(440, -37, 130.5);
        Aim = FVector(433, -49, 123.15);
        Fov = 17;
    }
    else if (View == TEXT("diodes"))
    {
        Eye = FVector(594, -34, 144);
        Aim = FVector(615, -56, 157);
        Fov = 69;
    }
    // Repeatable free-camera checks for the underside and grazing lens brightness.
    else if (View == TEXT("uplook"))
    {
        Eye = FVector(476, 1, 107);
        Aim = FVector(676, -3, 229);
        Fov = 78;
    }
    else if (View == TEXT("tubes"))
    {
        Eye = FVector(599, 13, 127);
        Aim = FVector(700, -53, 159);
        Fov = 58;
    }
    else if (View == TEXT("wind"))
    {
        Eye = FVector(636, -24, 117.5);
        Aim = FVector(636, -56, 122);
        Fov = 62;
    }
    else if (View == TEXT("orbit"))
    {
        // Clear the propellers while pulling back, then cross the aisle during the pass.
        const double T = FMath::Clamp(Frame.Time / 11.0, 0., 1.);
        const double Pull = FMath::SmoothStep(0., .34, T);
        const double Arc = FMath::SmoothStep(.28, 1., T);
        Eye = Target + FVector(45 + 44 * Pull - 24 * Arc, 14 + 15 * Pull - 50 * Arc,
                               15 + 37 * Pull - 50 * Arc);
        Aim = Target + FVector(9 - 9 * Pull + 4 * Arc, 0, 3 - 3 * Pull);
        Fov = float(40 + 16 * Pull + 5 * Arc);
        auto& Post = Observer->GetCameraComponent()->PostProcessSettings;
        Post.DepthOfFieldFocalDistance = float((Aim - Eye).Size());
        Post.DepthOfFieldFstop = float(5.6 + 3 * Pull);
    }
    else if (View == TEXT("glide"))
    {
        // Slow down over the truss, then open the lens as we clear the next bay.
        const double T = FMath::Sin(.5 * UE_DOUBLE_PI * FMath::Clamp(Frame.Time / 5.5 - 1, -1., 1.));
        const double T2 = T * T;
        Eye = FVector(621 + T * (.15 + .85 * T2) * (350.5 + 76.5 * T), -20 + 38 * T2, 220.5 + 30 * T2);
        Aim = FVector(621, -48.6, 217.0);
        Fov = 51 + 41 * T2 * (.4 + .6 * T2);
        Observer->GetCameraComponent()->PostProcessSettings.DepthOfFieldFocalDistance = (Aim - Eye).Size() - 1;
    }
    else if (View == TEXT("lens"))
    {
        Eye = Target + FVector(45, 14, 15);
        Aim = Target + FVector(9, 0, 3);
        Fov = 40;
    }
    else if (View == TEXT("lights"))
    {
        Eye = FVector(350, 0, 165);
        Aim = FVector(740, 0, 165);
        Fov = 109;
    }
    else if (View == TEXT("follow"))
    {
        Eye = Target + FVector(-114, 12, 24);
        Fov = 83;
    }
    Observer->SetActorLocationAndRotation(Eye, (Aim - Eye).Rotation());
    Observer->GetCameraComponent()->SetFieldOfView(Fov);
}

FReceiver::~FReceiver()
{
    if (Socket)
    {
        Socket->Close();
        ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
    }
}

bool FReceiver::Connect(int32 Port)
{
    ISocketSubsystem* Net = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
    auto Address = Net->CreateInternetAddr();
    Address->SetIp(0x7f000001);
    Address->SetPort(Port);
    Socket = Net->CreateSocket(NAME_Stream, TEXT("FarmLoopback"), Address->GetProtocolType());
    if (!Socket || !Socket->Connect(*Address)) return false;
    Socket->SetNoDelay(true);
    return Socket->SetNonBlocking(true);
}

int32 FReceiver::Poll(const FString& Farm, FFarmFrame& Frame, TArray<uint8>& Payload,
                      TSharedPtr<FJsonObject>* ObserverHeader)
{
    // TCP can fragment either the header or a sparse record. Do not merge requests.
    while (true)
    {
        if (!HeaderBytes && Buffer.Num() >= 4)
        {
            FMemory::Memcpy(&HeaderBytes, Buffer.GetData(), 4);
            if (HeaderBytes <= 0 || HeaderBytes > 65536) return -2;
        }
        if (HeaderBytes && Buffer.Num() >= 4 + HeaderBytes)
        {
            // Sparse payloads often span several reads. Validate the header only once per packet.
            if (!PendingHeader)
            {
                const FUTF8ToTCHAR Text(reinterpret_cast<const ANSICHAR*>(Buffer.GetData() + 4), HeaderBytes);
                Pending = FFarmFrame();
                TSharedPtr<FJsonObject> Header;
                if (!DecodeFarmHeader(FString(Text.Length(), Text.Get()), Farm, Pending, CameraRig.Get(), Header) ||
                    Pending.Offset != 0) return -2;
                PendingHeader = MoveTemp(Header);
            }
            const int32 Bytes = Pending.Count * RecordBytes;
            if (Buffer.Num() >= 4 + HeaderBytes + Bytes)
            {
                Frame = MoveTemp(Pending);
                Payload.Reset(Bytes);
                Payload.Append(Buffer.GetData() + 4 + HeaderBytes, Bytes);
                Buffer.RemoveAt(0, 4 + HeaderBytes + Bytes, EAllowShrinking::No);
                HeaderBytes = 0;
                if (ObserverHeader) *ObserverHeader = MoveTemp(PendingHeader);
                else PendingHeader.Reset();
                return 1;
            }
        }
        if (!Socket->Wait(ESocketWaitConditions::WaitForRead, FTimespan::Zero())) return 0;
        uint8 Part[32768];
        int32 Read = 0;
        if (!Socket->Recv(Part, sizeof(Part), Read) || Read <= 0) return Buffer.IsEmpty() ? -1 : -2;
        Buffer.Append(Part, Read);
    }
}

bool FReceiver::Write(const uint8* Data, int32 Size)
{
    while (Size > 0)
    {
        int32 Sent = 0;
        if (!Socket->Wait(ESocketWaitConditions::WaitForWrite, FTimespan::FromSeconds(10)) ||
            !Socket->Send(Data, Size, Sent) || Sent <= 0) return false;
        Size -= Sent;
        Data += Sent;
    }
    return true;
}

bool FReceiver::Send(uint32 Index, TArrayView<const uint8> Jpeg)
{
    const uint32 Header[] = {Index, uint32(Jpeg.Num())};
    FScopeLock Lock(&WriteMutex);
    return Write(reinterpret_cast<const uint8*>(Header), sizeof(Header)) && Write(Jpeg.GetData(), Jpeg.Num());
}

// All segments share one V2 message and one write lock. Keep encoder buffers in place.
bool FReceiver::SendJson(const TSharedRef<FJsonObject>& Header, TArrayView<const uint8> Payload,
                         TArrayView<const uint8> Gray, TArrayView<const uint8> Jpeg)
{
    constexpr int32 MaxPayload = 16 * 1024 * 1024; // V2 receiver's combined payload limit.
    const int64 Bytes = int64(Payload.Num()) + Gray.Num() + Jpeg.Num();
    if (Bytes > MaxPayload) return false;
    FString Json;
    Header->SetNumberField(TEXT("protocol_version"), 2);
    Header->SetNumberField(TEXT("payload_bytes"), double(Bytes));
    if (!FJsonSerializer::Serialize(Header, TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json)))
        return false;
    const FTCHARToUTF8 Utf8(*Json);
    const uint32 Size = Utf8.Length();
    if (!Size || Size > 65536) return false;
    FScopeLock Lock(&WriteMutex);
    return Write(reinterpret_cast<const uint8*>(&Size), sizeof(Size)) &&
           Write(reinterpret_cast<const uint8*>(Utf8.Get()), Size) &&
           Write(Payload.GetData(), Payload.Num()) &&
           Write(Gray.GetData(), Gray.Num()) &&
           Write(Jpeg.GetData(), Jpeg.Num());
}

// Echo the submitted exposure, never the game thread's current frame or clock.
static TSharedRef<FJsonObject> ExposureHeader(const FFarmCapture& Capture)
{
    auto Header = MakeShared<FJsonObject>();
    Header->SetStringField(TEXT("session_id"), Capture.SessionId);
    Header->SetStringField(TEXT("rig_hash"), Capture.RigHash);
    Header->SetStringField(TEXT("camera_id"), Capture.Camera.Id);
    Header->SetNumberField(TEXT("seq"), double(Capture.Seq));
    Header->SetNumberField(TEXT("frame"), Capture.Frame);
    Header->SetNumberField(TEXT("exposure_ns"), double(Capture.ExposureNs));
    Header->SetNumberField(TEXT("width"), Capture.Camera.Width);
    Header->SetNumberField(TEXT("height"), Capture.Camera.Height);
    return Header;
}

bool FReceiver::Send(const FFarmCapture& Capture, TArrayView<const uint8> Jpeg, const FString& Error)
{
    if (Jpeg.IsEmpty() == Error.IsEmpty() || (Capture.bGpuVideo && Error.IsEmpty())) return false;
    auto Header = ExposureHeader(Capture);
    Header->SetStringField(TEXT("encoding"), TEXT("jpeg"));
    Header->SetStringField(TEXT("status"), Error.IsEmpty() ? TEXT("ok") : TEXT("error"));
    if (!Error.IsEmpty()) Header->SetStringField(TEXT("error"), Error);
    return SendJson(Header, Jpeg);
}

// One optional H.264 access unit, a tightly packed navigation plane and an optional JPEG.
bool FReceiver::SendVideo(const FFarmCapture& Capture, TArrayView<const uint8> Packet,
                          TArrayView<const uint8> Gray, TArrayView<const uint8> Jpeg, bool Keyframe)
{
    const int64 Pixels = int64(Capture.Camera.Width) * Capture.Camera.Height;
    if (!CameraRig || !CameraRig->bGpuVideoReady || !Capture.bGpuVideo ||
        Capture.bRecord != !Packet.IsEmpty() || Capture.bJpeg != !Jpeg.IsEmpty() ||
        Gray.Num() != (Capture.bGray ? Pixels : 0) ||
        (Capture.bFirst && !Keyframe) || (!Capture.bRecord && Keyframe)) return false;
    auto Header = ExposureHeader(Capture);
    Header->SetStringField(TEXT("encoding"), FFarmRig::VideoEncoding);
    Header->SetStringField(TEXT("status"), TEXT("ok"));
    Header->SetNumberField(TEXT("h264_bytes"), Packet.Num());
    Header->SetNumberField(TEXT("gray_bytes"), Gray.Num());
    Header->SetNumberField(TEXT("jpeg_bytes"), Jpeg.Num());
    Header->SetBoolField(TEXT("keyframe"), Keyframe);
    return SendJson(Header, Packet, Gray, Jpeg);
}
