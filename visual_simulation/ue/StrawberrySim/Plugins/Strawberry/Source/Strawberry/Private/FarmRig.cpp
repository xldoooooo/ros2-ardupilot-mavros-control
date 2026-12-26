// Validated researcher-owned calibrations and per-exposure poses.
// No mount inference or filtering is applied a second time in the renderer.
#include "FarmState.h"
#include "Dom/JsonObject.h"
#include "Math/RotationMatrix.h"
#include "Serialization/JsonSerializer.h"

namespace
{
using FNumbers = TArray<TSharedPtr<FJsonValue>>;

bool Numbers(const FJsonObject& Row, const TCHAR* Field, double* Out, int32 Count)
{
    const FNumbers* Values = nullptr;
    if (!Row.TryGetArrayField(Field, Values) || Values->Num() != Count) return false;
    for (int32 I = 0; I < Count; ++I)
        if (!(*Values)[I]->TryGetNumber(Out[I]) || !FMath::IsFinite(Out[I])) return false;
    return true;
}

template<int32 N>
bool Matrix(const FJsonObject& Row, const TCHAR* Field, double (&Out)[N][N])
{
    const FNumbers* Rows = nullptr;
    if (!Row.TryGetArrayField(Field, Rows) || Rows->Num() != N) return false;
    for (int32 I = 0; I < N; ++I)
    {
        const FNumbers* Values = nullptr;
        if (!(*Rows)[I]->TryGetArray(Values) || Values->Num() != N) return false;
        for (int32 J = 0; J < N; ++J)
            if (!(*Values)[J]->TryGetNumber(Out[I][J]) || !FMath::IsFinite(Out[I][J])) return false;
    }
    return true;
}

// Reflect ENU Y once. Optical columns are right, down, forward. UE wants forward and up.
bool OpticalPose(const FJsonObject& Row, const TCHAR* Field, FFarmCapture& Shot)
{
    double M[4][4];
    if (!Matrix(Row, Field, M) || M[3][0] || M[3][1] || M[3][2] || M[3][3] != 1) return false;
    const FVector Right(M[0][0], -M[1][0], M[2][0]);
    const FVector Up(-M[0][1], M[1][1], -M[2][1]);
    const FVector Forward(M[0][2], -M[1][2], M[2][2]);
    constexpr double Eps = 1.e-5; // Allow decimal round trips but reject non-rigid transforms.
    if (FMath::Abs(Forward.SizeSquared() - 1.) > Eps || FMath::Abs(Up.SizeSquared() - 1.) > Eps ||
        FMath::Abs(FVector::DotProduct(Up, Forward)) > Eps ||
        !FVector::CrossProduct(Up, Forward).Equals(Right, Eps)) return false;
    Shot.Position = FVector(M[0][3], -M[1][3], M[2][3]) * 100.;
    Shot.Rotation = FRotationMatrix::MakeFromXZ(Forward, Up).ToQuat();
    return true;
}

bool ExposureSettings(const FJsonObject& Row, FFarmCamera& Lens)
{
    return Row.TryGetNumberField(TEXT("exposure_us"), Lens.ExposureUs) && Lens.ExposureUs > 0 &&
           Row.TryGetNumberField(TEXT("gain"), Lens.Gain) && Lens.Gain > 0 &&
           Row.TryGetNumberField(TEXT("white_balance_k"), Lens.WhiteBalanceK) && Lens.WhiteBalanceK > 0 &&
           Row.TryGetNumberField(TEXT("aperture"), Lens.Aperture) && Lens.Aperture >= 0 &&
           Row.TryGetNumberField(TEXT("focus_m"), Lens.FocusM) && Lens.FocusM > 0 &&
           Row.TryGetNumberField(TEXT("jpeg_quality"), Lens.Quality) && Lens.Quality >= 1 && Lens.Quality <= 100;
}

bool ReadCamera(const FJsonObject& Row, FFarmCapture& Shot)
{
    FFarmCamera& Lens = Shot.Camera;
    const TSharedPtr<FJsonObject>* Physical = nullptr;
    double K[3][3];
    Lens.D.SetNumZeroed(5);
    Row.TryGetNumberField(TEXT("reference_ev"), Lens.ReferenceEV);
    if (!Row.TryGetStringField(TEXT("camera_id"), Lens.Id) || Lens.Id.IsEmpty() ||
        !Row.TryGetNumberField(TEXT("width"), Lens.Width) || Lens.Width <= 0 ||
        !Row.TryGetNumberField(TEXT("height"), Lens.Height) || Lens.Height <= 0 ||
        !Row.TryGetStringField(TEXT("output_mode"), Lens.OutputMode) ||
        (Lens.OutputMode != TEXT("rectified") && Lens.OutputMode != TEXT("raw")) ||
        !ExposureSettings(Row, Lens) || !Matrix(Row, TEXT("K"), K) ||
        K[0][0] <= 0 || K[1][1] <= 0 || K[0][1] || K[1][0] || K[2][0] || K[2][1] || K[2][2] != 1 ||
        !Numbers(Row, TEXT("D"), Lens.D.GetData(), 5) ||
        !Row.TryGetObjectField(TEXT("physical"), Physical) ||
        !OpticalPose(**Physical, TEXT("T_fcu_camera"), Shot)) return false;
    for (double Value : Lens.D)
        if (Lens.OutputMode == TEXT("rectified") && Value != 0.) return false;
    Lens.Fx = K[0][0];
    Lens.Fy = K[1][1];
    Lens.Cx = K[0][2];
    Lens.Cy = K[1][2];
    return true;
}

// JSON numbers remain exact for all relative nanoseconds in a single inspection.
bool Counter(const FJsonObject& Row, const TCHAR* Field, int64& Out)
{
    double Number = 0;
    if (!Row.TryGetNumberField(Field, Number) || !(Number >= 0 && Number < 9007199254740992.)) return false;
    Out = int64(Number);
    return double(Out) == Number;
}
}

bool FFarmRig::Load(const FString& Path, const FString& Sensors)
{
    FString Json;
    TSharedPtr<FJsonObject> Root;
    int32 Schema = 0;
    const FNumbers* Entries = nullptr;
    if (!FFileHelper::LoadFileToString(Json, *Path) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Root) || !Root ||
        !Root->TryGetNumberField(TEXT("schema_version"), Schema) || Schema != 1 ||
        !Root->TryGetStringField(TEXT("rig_hash"), Hash) || Hash.Len() != 64 ||
        !Root->TryGetArrayField(TEXT("resolved"), Entries)) return false;
    const bool All = Sensors == TEXT("all");
    TArray<FString> Selected;
    if (!All) Sensors.ParseIntoArray(Selected, TEXT(","), false);
    Cameras.Reset();
    Neutral.Reset();
    TSet<FString> Ids;
    for (const auto& Entry : *Entries)
    {
        const TSharedPtr<FJsonObject>* Row = nullptr;
        FString Id;
        bool Enabled = false, Required = false;
        if (!Entry->TryGetObject(Row) || !(**Row).TryGetStringField(TEXT("camera_id"), Id) ||
            Ids.Contains(Id) || !(**Row).TryGetBoolField(TEXT("enabled"), Enabled) ||
            !(**Row).TryGetBoolField(TEXT("required"), Required) || (All && Required && !Enabled)) return false;
        Ids.Add(Id);
        if (!Enabled || (!All && !Selected.Contains(Id))) continue;
        FFarmCapture& Shot = Neutral.AddDefaulted_GetRef();
        if (!ReadCamera(**Row, Shot)) return false;
        Cameras.Add(Id, Shot.Camera);
    }
    return Cameras.Num() > 0 && (All || Selected.Num() == Cameras.Num());
}

bool FFarmRig::ReadCaptures(const FJsonObject& Row, FFarmFrame& Frame) const
{
    const FNumbers* Entries = nullptr;
    int32 Version = 0;
    if (!Row.TryGetNumberField(TEXT("protocol_version"), Version) || Version != 2 ||
        Frame.RigHash != Hash || Frame.SessionId.IsEmpty() || Frame.LayoutHash.IsEmpty() ||
        Row.HasField(TEXT("sensor")) || !Row.TryGetArrayField(TEXT("captures"), Entries) ||
        Entries->Num() > Cameras.Num()) return false;
    Frame.bMulti = true;
    TSet<FString> Ids;
    for (const auto& Entry : *Entries)
    {
        const TSharedPtr<FJsonObject>* Data = nullptr;
        FString Id;
        if (!Entry->TryGetObject(Data) || !(**Data).TryGetStringField(TEXT("camera_id"), Id) ||
            !Cameras.Contains(Id) || Ids.Contains(Id)) return false;
        Ids.Add(Id);
        FFarmCapture& Shot = Frame.Captures.AddDefaulted_GetRef();
        Shot.Camera = Cameras[Id];
        Shot.RigHash = Frame.RigHash;
        Shot.SessionId = Frame.SessionId;
        Shot.Frame = Frame.Index;
        if (!Counter(**Data, TEXT("seq"), Shot.Seq) ||
            !Counter(**Data, TEXT("exposure_ns"), Shot.ExposureNs) ||
            !ExposureSettings(**Data, Shot.Camera) ||
            !OpticalPose(**Data, TEXT("T_world_camera"), Shot)) return false;
    }
    return true;
}

bool FReceiver::Announce(const FString& Farm, const FString& Layout, TSharedPtr<FFarmRig> Rig)
{
    CameraRig = MoveTemp(Rig);
    auto Header = MakeShared<FJsonObject>();
    Header->SetStringField(TEXT("status"), TEXT("ready"));
    Header->SetStringField(TEXT("scene"), Farm);
    Header->SetStringField(TEXT("layout_hash"), Layout);
    Header->SetStringField(TEXT("rig_hash"), CameraRig->Hash);
    TArray<TSharedPtr<FJsonValue>> Lenses;
    for (const auto& Pair : CameraRig->Cameras)
    {
        auto Lens = MakeShared<FJsonObject>();
        Lens->SetStringField(TEXT("camera_id"), Pair.Key);
        Lens->SetNumberField(TEXT("width"), Pair.Value.Width);
        Lens->SetNumberField(TEXT("height"), Pair.Value.Height);
        Lens->SetStringField(TEXT("output_mode"), Pair.Value.OutputMode);
        Lenses.Add(MakeShared<FJsonValueObject>(Lens));
    }
    Header->SetArrayField(TEXT("cameras"), Lenses);
    return SendJson(Header, {});
}
