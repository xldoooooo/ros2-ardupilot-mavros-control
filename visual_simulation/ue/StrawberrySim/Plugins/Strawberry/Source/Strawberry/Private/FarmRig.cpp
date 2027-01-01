// Validated researcher-owned calibrations and per-exposure poses.
// No mount inference or filtering is applied a second time in the renderer.
#include "FarmState.h"
#include "FarmProfile.h"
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
}

// Reflect ENU Y once. Both the read-only observer and the research lens use this convention.
bool FarmViewer::OpticalPose(const FJsonObject& Row, const TCHAR* Field, FFarmCapture& Shot)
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

namespace
{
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
        !FarmViewer::OpticalPose(**Physical, TEXT("T_fcu_camera"), Shot)) return false;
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

bool WantsGpuVideo()
{
#if PLATFORM_LINUX
    const TCHAR* Args = FarmArguments();
    return Args && FParse::Param(Args, TEXT("FarmNvenc"));
#else
    return false;
#endif
}

// The encoder is configured from resolved calibration, never from a live request.
bool VideoSettings(const FJsonObject& Row, FFarmCamera& Lens)
{
    auto Positive = [](const FJsonObject& Object, const TCHAR* Key, int32& Out)
    {
        int64 Value;
        if (!Object.HasTypedField<EJson::Number>(Key) || !Counter(Object, Key, Value) ||
            Value <= 0 || Value > MAX_int32) return false;
        Out = int32(Value);
        return true;
    };
    const TSharedPtr<FJsonObject>* Outputs = nullptr;
    FString Codec, Role;
    if (!Row.TryGetObjectField(TEXT("outputs"), Outputs) || !*Outputs ||
        !(*Outputs)->TryGetStringField(TEXT("codec"), Codec) ||
        !Codec.Equals(TEXT("h264"), ESearchCase::CaseSensitive) ||
        !Positive(**Outputs, TEXT("bitrate_bps"), Lens.VideoBitrate) ||
        !Positive(Row, TEXT("fps"), Lens.VideoFps) ||
        !Positive(Row, TEXT("width"), Lens.Width) || Lens.Width % 2 ||
        !Positive(Row, TEXT("height"), Lens.Height) || Lens.Height % 2 ||
        !Row.TryGetStringField(TEXT("role"), Role)) return false;
    Lens.bNavigation = Role.Equals(TEXT("navigation"), ESearchCase::CaseSensitive);
    return Lens.bNavigation || Role.Equals(TEXT("inspection"), ESearchCase::CaseSensitive) ||
           Role.Equals(TEXT("monitor"), ESearchCase::CaseSensitive);
}

// An exposure outside a recording window can still supply the navigation image.
bool ReadVideoOptions(const FJsonObject& Row, FFarmCapture& Shot)
{
    const TSharedPtr<FJsonObject>* Options = nullptr;
    if (!Row.TryGetObjectField(TEXT("gpu_video"), Options) || !*Options || (*Options)->Values.Num() != 4)
        return false;
    auto Flag = [&](const TCHAR* Key, bool& Value)
    {
        return (*Options)->HasTypedField<EJson::Boolean>(Key) && (*Options)->TryGetBoolField(Key, Value);
    };
    if (!Flag(TEXT("record"), Shot.bRecord) || !Flag(TEXT("first"), Shot.bFirst) ||
        !Flag(TEXT("gray"), Shot.bGray) || !Flag(TEXT("jpeg"), Shot.bJpeg) ||
        Shot.bGray != Shot.Camera.bNavigation ||
        (!Shot.bRecord && (Shot.bFirst || !Shot.bGray || Shot.bJpeg))) return false;
    Shot.bGpuVideo = true;
    return true;
}
}

bool FFarmRig::Load(const FString& Path, const FString& Sensors)
{
    bGpuVideoReady = false;
    const bool Video = WantsGpuVideo();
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
        if (!ReadCamera(**Row, Shot) || (Video && !VideoSettings(**Row, Shot.Camera))) return false;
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
        Row.HasField(TEXT("sensor")) || Row.HasField(TEXT("gpu_video")) ||
        !Row.TryGetArrayField(TEXT("captures"), Entries) ||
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
        if ((*Data)->HasField(TEXT("gpu_video")) && (!bGpuVideoReady || !ReadVideoOptions(**Data, Shot)))
            return false;
        if (!Counter(**Data, TEXT("seq"), Shot.Seq) ||
            !Counter(**Data, TEXT("exposure_ns"), Shot.ExposureNs) ||
            !ExposureSettings(**Data, Shot.Camera) ||
            !FarmViewer::OpticalPose(**Data, TEXT("T_world_camera"), Shot)) return false;
    }
    return true;
}

bool FReceiver::Announce(const FString& Farm, const FString& Layout, TSharedPtr<FFarmRig> Rig)
{
    CameraRig = MoveTemp(Rig);
    const bool Video = WantsGpuVideo();
    auto Header = MakeShared<FJsonObject>();
    Header->SetStringField(TEXT("status"), TEXT("ready"));
    Header->SetStringField(TEXT("scene"), Farm);
    Header->SetStringField(TEXT("layout_hash"), Layout);
    Header->SetStringField(TEXT("rig_hash"), CameraRig->Hash);
    if (Video) Header->SetStringField(TEXT("gpu_video"), FFarmRig::VideoEncoding);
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
    if (!SendJson(Header, {})) return false;
    CameraRig->bGpuVideoReady = Video;
    return true;
}
