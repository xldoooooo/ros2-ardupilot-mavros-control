// Editable schema v1 for the interactive observer. There are no model-specific
// optical constants here. Physics and final exposure poses belong to FarmState.
#include "FarmLocalRig.h"
#include "FarmState.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"

namespace FarmLocal
{
using Obj = TSharedPtr<FJsonObject>;
using Val = TSharedPtr<FJsonValue>;
using Arr = TArray<Val>;

bool Fail(FString& Error, const FString& Message)
{
    Error = Message;
    return false;
}

bool Text(const Obj& O, const TCHAR* Key, FString& Value)
{
    return O && O->HasTypedField<EJson::String>(Key) && O->TryGetStringField(Key, Value) &&
           !Value.TrimStartAndEnd().IsEmpty();
}

bool Number(const Val& V, double& Out)
{
    return V && V->Type == EJson::Number && V->TryGetNumber(Out) && FMath::IsFinite(Out);
}

bool Optional(const Obj& O, const TCHAR* Key, double& Out)
{
    return !O->HasField(Key) || Number(O->TryGetField(Key), Out);
}

bool Flag(const Obj& O, const TCHAR* Key, bool& Out)
{
    return !O->HasField(Key) || (O->HasTypedField<EJson::Boolean>(Key) && O->TryGetBoolField(Key, Out));
}

bool Integer(double Value, int32 Minimum, int32 Maximum)
{
    return Value >= Minimum && Value <= Maximum && Value == int32(Value);
}

template<int32 N>
bool ReadRow(const Val& V, double (&Values)[N])
{
    const Arr* Row;
    if (!V || !V->TryGetArray(Row) || Row->Num() != N) return false;
    for (int32 I = 0; I < N; ++I)
        if (!Number((*Row)[I], Values[I])) return false;
    return true;
}

template<int32 N>
bool ReadMatrix(const Obj& O, const FString& Key, double (&Values)[N][N])
{
    const Arr* Rows;
    if (!O || !O->TryGetArrayField(Key, Rows) || Rows->Num() != N) return false;
    for (int32 I = 0; I < N; ++I)
        if (!ReadRow((*Rows)[I], Values[I])) return false;
    return true;
}

bool ReadList(const Obj& Root, const TCHAR* List, const TCHAR* Key, TMap<FString, Obj>& Result, FString& Error)
{
    const Arr* Items;
    if (!Root->TryGetArrayField(List, Items) || Items->IsEmpty())
        return Fail(Error, FString::Printf(TEXT("方案缺少 %s 或列表为空"), List));
    for (int32 I = 0; I < Items->Num(); ++I)
    {
        const Obj* O;
        FString Id;
        const Val& Item = (*Items)[I];
        if (!Item || !Item->TryGetObject(O) || !Text(*O, Key, Id))
            return Fail(Error, FString::Printf(TEXT("%s 第 %d 项缺少 %s"), List, I+1, Key));
        if (Result.Contains(Id))
            return Fail(Error, FString::Printf(TEXT("%s 重复，请重命名 %s"), Key, *Id));
        Result.Add(Id, *O);
    }
    return true;
}

bool Intrinsics(const Obj& O, FFarmCamera& C)
{
    double W = C.Width, H = C.Height;
    if (!Optional(O, TEXT("width"), W) || !Optional(O, TEXT("height"), H) ||
        !Integer(W, 1, 32766) || !Integer(H, 1, 32766) ||
        (C.Width && (C.Width != W || C.Height != H))) return false;
    C.Width = int32(W);
    C.Height = int32(H);
    if (O->HasField(TEXT("K")))
    {
        double K[3][3];
        if (!ReadMatrix(O, TEXT("K"), K) || K[0][0] <= 0 || K[1][1] <= 0 ||
            K[0][1] != 0 || K[1][0] != 0 || K[2][0] != 0 || K[2][1] != 0 || K[2][2] != 1) return false;
        C.Fx = K[0][0]; C.Fy = K[1][1]; C.Cx = K[0][2]; C.Cy = K[1][2];
    }
    else if (!C.Fx)
    {
        if (O->HasField(TEXT("hfov_deg")))
        {
            double Degrees = 0;
            if (!Number(O->TryGetField(TEXT("hfov_deg")), Degrees) || Degrees <= 0 || Degrees >= 180) return false;
            C.Fx = .5 * W / FMath::Tan(.5 * FMath::DegreesToRadians(Degrees));
        }
        else
        {
            double Focal = 0, Sensor = 0;
            if (!Number(O->TryGetField(TEXT("focal_length_mm")), Focal) || Focal <= 0 ||
                !Number(O->TryGetField(TEXT("sensor_width_mm")), Sensor) || Sensor <= 0) return false;
            C.Fx = W * Focal / Sensor;
        }
        C.Fy = C.Fx;
        C.Cx = W*.5;
        C.Cy = H*.5;
    }
    FString Model;
    if (O->HasField(TEXT("distortion_model")) &&
        (!Text(O, TEXT("distortion_model"), Model) || Model != TEXT("plumb_bob"))) return false;
    if (O->HasField(TEXT("D")))
    {
        double D[5];
        if (!ReadRow(O->TryGetField(TEXT("D")), D)) return false;
        C.D.Reset();
        C.D.Append(D, 5);
    }
    if (C.D.IsEmpty()) C.D.Init(0., 5);
    return FMath::IsFinite(C.Fx) && C.Fx > 0;
}

// Crop in native sensor pixels before applying pixel-centre-aware scaling.
// D remains in normalized camera space.
bool OutputSize(const Obj& O, FFarmCamera& C)
{
    double Crop[4] = {0., 0., double(C.Width), double(C.Height)};
    if (O->HasField(TEXT("crop")) && !ReadRow(O->TryGetField(TEXT("crop")), Crop)) return false;
    if (!Integer(Crop[0], 0, C.Width-1) || !Integer(Crop[1], 0, C.Height-1) ||
        !Integer(Crop[2], 1, C.Width-int32(Crop[0])) || !Integer(Crop[3], 1, C.Height-int32(Crop[1]))) return false;
    double Size[2] = {Crop[2], Crop[3]};
    if (O->HasField(TEXT("output_size")) && !ReadRow(O->TryGetField(TEXT("output_size")), Size)) return false;
    if (!Integer(Size[0], 1, 32766) || !Integer(Size[1], 1, 32766)) return false;
    const double Sx = Size[0] / Crop[2], Sy = Size[1] / Crop[3];
    C.Fx *= Sx; C.Fy *= Sy;
    C.Cx = (C.Cx-Crop[0]+.5)*Sx-.5;
    C.Cy = (C.Cy-Crop[1]+.5)*Sy-.5;
    C.Width = int32(Size[0]);
    C.Height = int32(Size[1]);
    return FMath::IsFinite(C.Fx) && FMath::IsFinite(C.Fy) && FMath::IsFinite(C.Cx) && FMath::IsFinite(C.Cy);
}

struct FLens
{
    FString Mount;
    FTransform Local;
    FFarmCamera Camera;
    double Fps = 30;
    int64 PhaseNs = 0;
    bool bPreview = true;
};

bool Options(const Obj& O, FLens& Lens)
{
    FFarmCamera& C = Lens.Camera;
    double Quality = C.Quality;
    if (!Optional(O, TEXT("reference_ev"), C.ReferenceEV) ||
        !Optional(O, TEXT("exposure_us"), C.ExposureUs) || C.ExposureUs <= 0 ||
        !Optional(O, TEXT("gain"), C.Gain) || C.Gain <= 0 ||
        !Optional(O, TEXT("white_balance_k"), C.WhiteBalanceK) || C.WhiteBalanceK <= 0 ||
        !Optional(O, TEXT("aperture"), C.Aperture) || C.Aperture < 0 ||
        !Optional(O, TEXT("focus_m"), C.FocusM) || C.FocusM <= 0 ||
        !Optional(O, TEXT("fps"), Lens.Fps) || Lens.Fps <= 0 ||
        !Optional(O, TEXT("jpeg_quality"), Quality) || !Integer(Quality, 1, 100)) return false;
    C.Quality = int32(Quality);
    if (O->HasField(TEXT("output_mode")) && !Text(O, TEXT("output_mode"), C.OutputMode)) return false;
    return C.OutputMode == TEXT("raw") || C.OutputMode == TEXT("rectified");
}

bool LensSettings(const Obj& O, FLens& Lens, FString& Error)
{
    const Obj* Child;
    FFarmCamera& C = Lens.Camera;
    const FString Prefix = C.Id + TEXT(" · ");
    if (O->HasField(TEXT("physical")) &&
        (!O->TryGetObjectField(TEXT("physical"), Child) || !Intrinsics(*Child, C)))
        return Fail(Error, Prefix + TEXT("物理标定无效，请检查原生尺寸与 K、D"));
    // The algorithm's calibration is never used as the lens projection.
    if (O->HasField(TEXT("algorithm")))
    {
        FFarmCamera Algorithm = C;
        FTransform Pose;
        if (!O->TryGetObjectField(TEXT("algorithm"), Child) || !Intrinsics(*Child, Algorithm) ||
            ((*Child)->HasField(TEXT("T_fcu_camera")) &&
             !FFarmLocalRig::Decode(*Child, TEXT("T_fcu_camera"), true, Pose)))
            return Fail(Error, Prefix + TEXT("算法标定无效"));
    }
    if (!OutputSize(O, C)) return Fail(Error, Prefix + TEXT("裁切超出原生画幅或输出尺寸无效"));
    if (!Options(O, Lens) || Lens.Fps * C.ExposureUs > 1.e6 + 1.e-6)
        return Fail(Error, Prefix + TEXT("请核对成像参数，曝光时长不可超过帧周期"));
    if (C.OutputMode == TEXT("rectified")) C.D.Init(0., 5);
    double Phase = 0;
    if (!Optional(O, TEXT("phase_ns"), Phase) || Phase < 0 || Phase >= 1.e9 / Lens.Fps ||
        Phase >= double(MAX_int64) || Phase != int64(Phase))
        return Fail(Error, Prefix + TEXT("相位应为帧周期内的整数纳秒"));
    Lens.PhaseNs = int64(Phase);
    if (O->HasField(TEXT("outputs")) && (!O->TryGetObjectField(TEXT("outputs"), Child) ||
        !Flag(*Child, TEXT("preview"), Lens.bPreview))) return Fail(Error, Prefix + TEXT("预览开关无效"));
    if (O->HasField(TEXT("effects")))
    {
        if (!O->TryGetObjectField(TEXT("effects"), Child)) return Fail(Error, Prefix + TEXT("误差配置无效"));
        for (const TCHAR* Key : { TEXT("noise_std"), TEXT("rolling_shutter_s"), TEXT("delay_s"), TEXT("jitter_s"), TEXT("drop") })
        {
            double Value = 0;
            if (!Optional(*Child, Key, Value) || Value < 0 ||
                (FCString::Strcmp(Key, TEXT("drop")) == 0 && Value > 1) ||
                (FCString::Strcmp(Key, TEXT("rolling_shutter_s")) == 0 && Value * Lens.Fps > 1))
                return Fail(Error, Prefix + TEXT("误差参数越界  ") + Key);
        }
    }
    return true;
}

struct FMount
{
    FString Id, Parent;
    FTransform Base;
    bool bJoint = false, bManual = false, bFollowSource = true;
    double Home[2] = {};
    double Limits[2][2] = {{-UE_DOUBLE_PI, UE_DOUBLE_PI}, {-UE_DOUBLE_PI, UE_DOUBLE_PI}};
    double Stabilization = 0, Response = 0, Rate = 0;
    TArray<FQuat> History;

    bool Load(const Obj& Item)
    {
        if (!Text(Item, TEXT("parent_id"), Parent) ||
            !FFarmLocalRig::Decode(Item, TEXT("T_parent_mount"), false, Base)) return false;
        if (Item->HasField(TEXT("T_install_error")))
        {
            FTransform Bias;
            if (!FFarmLocalRig::Decode(Item, TEXT("T_install_error"), false, Bias)) return false;
            Base = Bias * Base; // UE transforms compose in application order.
        }
        if (!Item->HasField(TEXT("joint"))) return true;
        const Obj* Joint;
        if (!Item->TryGetObjectField(TEXT("joint"), Joint)) return false;
        const Obj& J = *Joint;
        FString Mode;
        if (!Text(J, TEXT("mode"), Mode) || (Mode != TEXT("manual") && Mode != TEXT("stabilized"))) return false;
        bJoint = true;
        Stabilization = 1;
        if (!Optional(J, TEXT("stabilization"), Stabilization) || Stabilization < 0 || Stabilization > 1 ||
            !Optional(J, TEXT("response_s"), Response) || Response < 0 ||
            !Optional(J, TEXT("max_rate_rad_s"), Rate) || Rate < 0 ||
            (J->HasField(TEXT("home_rad")) && !ReadRow(J->TryGetField(TEXT("home_rad")), Home)) ||
            (J->HasField(TEXT("limits_rad")) && !ReadMatrix(J, TEXT("limits_rad"), Limits))) return false;
        for (int32 I = 0; I < 2; ++I)
            if (Limits[I][0] < -UE_DOUBLE_PI || Limits[I][1] > UE_DOUBLE_PI ||
                Limits[I][0] > 0 || Limits[I][1] < 0 ||
                Home[I] < Limits[I][0] || Home[I] > Limits[I][1]) return false;
        bManual = Mode == TEXT("manual");
        if (bManual) Stabilization = 0;
        return true;
    }

    bool SameControl(const FMount& Original) const
    {
        // Moving the pivot changes its world point but does not invalidate a
        // measured attitude. A new base rotation or joint law is a local edit.
        if (bJoint != Original.bJoint || bManual != Original.bManual || Parent != Original.Parent ||
            !Base.GetRotation().Equals(Original.Base.GetRotation(),1.e-8) ||
            !FMath::IsNearlyEqual(Stabilization,Original.Stabilization,1.e-10) ||
            !FMath::IsNearlyEqual(Response,Original.Response,1.e-10) ||
            !FMath::IsNearlyEqual(Rate,Original.Rate,1.e-10)) return false;
        for (int32 Axis = 0; Axis < 2; ++Axis)
        {
            if (!FMath::IsNearlyEqual(Home[Axis],Original.Home[Axis],1.e-10)) return false;
            for (int32 I = 0; I < 2; ++I)
                if (!FMath::IsNearlyEqual(Limits[Axis][I],Original.Limits[Axis][I],1.e-10)) return false;
        }
        return true;
    }

    FVector2D Target(const FFarmFrame& Frame) const
    {
        const FRotator Body = Frame.Rotation.Rotator();
        auto Aim = [&](int32 Axis, double Correction)
        {
            const double Min = Limits[Axis][0], Max = Limits[Axis][1];
            return FMath::Clamp(Home[Axis] + Stabilization * FMath::Clamp(Correction, Min, Max), Min, Max);
        };
        // UE pitch has the opposite sign to FLU. Limit the compensation before
        // applying stabilization gain, then enforce the limits at the home offset.
        return FVector2D(Aim(0, -FMath::DegreesToRadians(Body.Roll)), Aim(1, FMath::DegreesToRadians(Body.Pitch)));
    }

    FVector2D Advance(const FFarmFrame& Frame, FVector2D Last, double Dt) const
    {
        FVector2D Angle = Target(Frame);
        if (Dt < 0) return Angle;
        const double Alpha = Response > 0 ? 1. - FMath::Exp(-Dt / Response) : 1.;
        for (int32 Axis = 0; Axis < 2; ++Axis)
        {
            const double Step = (Angle[Axis]-Last[Axis])*Alpha;
            Angle[Axis] = Last[Axis] + (Rate > 0 ? FMath::Clamp(Step, -Rate*Dt, Rate*Dt) : Step);
        }
        return Angle;
    }

    // Pausing or revisiting a recorded frame never integrates it twice.
    void Prepare(TConstArrayView<FFarmFrame> Replay)
    {
        History.Reset();
        if (!bJoint || (Response == 0 && Rate == 0)) return;
        History.Reserve(Replay.Num());
        FVector2D Angle = FVector2D::ZeroVector;
        for (int32 I = 0; I < Replay.Num(); ++I)
        {
            Angle = Advance(Replay[I], Angle, I ? Replay[I].Time - Replay[I-1].Time : -1.);
            History.Add(FarmAttitude(-Angle.X, -Angle.Y, 0).Inverse());
        }
    }

    FQuat Rotation(const FFarmFrame& Frame, int32 Index, const FVector2D* Live) const
    {
        if (!Live && History.IsValidIndex(Index)) return History[Index];
        const FVector2D Angle = Live ? *Live : Target(Frame);
        return FarmAttitude(-Angle.X, -Angle.Y, 0).Inverse();
    }
};
} // namespace FarmLocal

struct FFarmLocalRig::FAssembly
{
    TMap<FString, FarmLocal::FLens> Lenses;
    TArray<FarmLocal::FMount> Supports;
    FString Session, Hash;
    int32 FirstFrame = 0;
    TArray<double> Times;
};

bool FFarmLocalRig::Decode(const TSharedPtr<FJsonObject>& Owner, const FString& Key, bool bOptical, FTransform& Out)
{
    double M[4][4];
    if (!FarmLocal::ReadMatrix(Owner, Key, M) || M[3][0] != 0 || M[3][1] != 0 || M[3][2] != 0 || M[3][3] != 1)
        return false;
    // S=diag(1,-1,1) converts parent coordinates to UE. A child support uses
    // FLU. A lens instead stores right/down/forward columns in its parent.
    auto Column = [&](int32 J) { return FVector(M[0][J], -M[1][J], M[2][J]); };
    const FVector X = bOptical ? Column(2) : Column(0);
    const FVector Y = bOptical ? Column(0) : -Column(1);
    const FVector Z = bOptical ? -Column(1) : Column(2);
    const FVector Position = 100. * Column(3);
    constexpr double Tol = 1.e-6;
    if (!FMath::IsNearlyEqual(X.SizeSquared(), 1., Tol) || !FMath::IsNearlyEqual(Y.SizeSquared(), 1., Tol) ||
        !FMath::IsNearlyZero(X | Y, Tol) || !(X ^ Y).Equals(Z, Tol) || Position.ContainsNaN()) return false;
    Out = FTransform(FQuat(FMatrix(X, Y, Z, FVector::ZeroVector)).GetNormalized(), Position);
    return Out.IsValid();
}

bool FFarmLocalRig::Load(const TSharedPtr<FJsonObject>& Root, FString& Error, const FFarmLocalRig* Reference)
{
    using namespace FarmLocal;
    Error.Reset();
    double Version;
    FString RigId, Aircraft;
    if (!Root || !Number(Root->TryGetField(TEXT("schema_version")), Version) || Version != 1)
        return Fail(Error, TEXT("请使用 schema_version 为 1 的相机方案"));
    if ((Root->HasField(TEXT("protocol_version")) &&
         (!Number(Root->TryGetField(TEXT("protocol_version")), Version) || Version != 2)) ||
        Root->HasField(TEXT("sensors")))
        return Fail(Error, TEXT("相机方案不能混用旧版传感器请求"));
    if (!Text(Root, TEXT("rig_id"), RigId) || !Text(Root, TEXT("aircraft_id"), Aircraft))
        return Fail(Error, TEXT("相机方案缺少 rig_id 或 aircraft_id"));
    TMap<FString, Obj> Profiles, Supports, Instances;
    if (!ReadList(Root, TEXT("profiles"), TEXT("profile_id"), Profiles, Error) ||
        !ReadList(Root, TEXT("mounts"), TEXT("mount_id"), Supports, Error) ||
        !ReadList(Root, TEXT("instances"), TEXT("camera_id"), Instances, Error)) return false;

    TMap<FString, FLens> Models;
    for (const auto& Pair : Profiles)
    {
        FLens& Default = Models.Add(Pair.Key);
        Default.Camera.OutputMode = TEXT("rectified");
        if (!Intrinsics(Pair.Value, Default.Camera) || !Options(Pair.Value, Default))
            return Fail(Error, Pair.Key + TEXT(" · 型号参数无效，请检查画幅、K、D 与曝光"));
    }
    auto Next = MakeShared<FAssembly>();
    Next->Session = TEXT("preview-") + FGuid::NewGuid().ToString(EGuidFormats::Digits);
    Root->TryGetStringField(TEXT("rig_hash"), Next->Hash);
    // Sort by parent once. Scene anchors are resolved at display time because
    // a mobile platform may only exist in the selected map.
    TSet<FString> Roots{TEXT("body"), TEXT("world")};
    if (Root->HasField(TEXT("scene_parents")))
    {
        TArray<FString> Names;
        if (!Root->TryGetStringArrayField(TEXT("scene_parents"), Names))
            return Fail(Error, TEXT("场景支架 scene_parents 应为名称列表"));
        for (const FString& Name : Names)
        {
            if (Name.TrimStartAndEnd().IsEmpty() || Roots.Contains(Name))
                return Fail(Error, Name + TEXT(" · 场景父级名称为空或重复"));
            Roots.Add(Name);
        }
    }
    TMultiMap<FString, int32> Children;
    TArray<FMount> Pending;
    TArray<int32> Order;
    for (const auto& Pair : Supports)
    {
        FMount& M = Pending.AddDefaulted_GetRef();
        M.Id = Pair.Key;
        if (Roots.Contains(M.Id) || !M.Load(Pair.Value))
            return Fail(Error, M.Id + TEXT(" · 请核对支架名称、刚体变换、关节零位与限位"));
        if (Reference && Reference->Data)
        {
            const auto* Original = Reference->Data->Supports.FindByPredicate(
                [&](const FMount& Item) { return Item.Id == M.Id; });
            M.bFollowSource = Original ? M.SameControl(*Original) : M.Parent == TEXT("body");
        }
        const int32 Idx = Pending.Num()-1;
        if (Supports.Contains(M.Parent)) Children.Add(M.Parent, Idx);
        else if (Roots.Contains(M.Parent)) Order.Add(Idx);
        else return Fail(Error, M.Id + TEXT(" · 未声明的父级  ") + M.Parent);
    }
    for (int32 I = 0; I < Order.Num(); ++I)
    {
        FMount& M = Pending[Order[I]];
        for (auto It = Children.CreateConstKeyIterator(M.Id); It; ++It) Order.Add(It.Value());
    }
    if (Order.Num() != Pending.Num())
    {
        TSet<int32> Sorted(Order);
        for (int32 I = 0; I < Pending.Num(); ++I)
            if (!Sorted.Contains(I)) return Fail(Error, Pending[I].Id + TEXT(" · 支架父级存在循环，请重新挂接"));
        return Fail(Error, TEXT("支架父级存在循环"));
    }
    for (const int32 Idx : Order) Next->Supports.Add(MoveTemp(Pending[Idx]));
    for (const auto& Pair : Instances)
    {
        const Obj& O = Pair.Value;
        const FString& Id = Pair.Key;
        FString Profile;
        if (Id.Equals(TEXT("main"), ESearchCase::IgnoreCase) || Id != FPaths::GetCleanFilename(Id) ||
            Id.Contains(TEXT(",")) || !FPaths::ValidatePath(Id)) return Fail(Error, Id + TEXT(" · 相机 ID 不可用"));
        if (!Text(O, TEXT("profile_id"), Profile) || !Models.Contains(Profile))
            return Fail(Error, Id + TEXT(" · 引用了不存在的相机型号"));
        FLens Lens = Models.FindChecked(Profile);
        Lens.Camera.Id = Id;
        if (!Text(O, TEXT("mount_id"), Lens.Mount) || !Supports.Contains(Lens.Mount) ||
            !Decode(O, TEXT("T_mount_camera"), true, Lens.Local))
            return Fail(Error, Id + TEXT(" · 请检查挂接支架与光心变换"));
        bool Enabled = true, Required = false;
        if (!Flag(O, TEXT("enabled"), Enabled) || !Flag(O, TEXT("required"), Required) || (Required && !Enabled))
            return Fail(Error, Id + TEXT(" · 停用前请先取消必需标记"));
        if (!LensSettings(O, Lens, Error)) return false;
        if (Enabled) Next->Lenses.Add(Id, MoveTemp(Lens));
    }
    Data = MoveTemp(Next);
    Observed.Reset();
    ObservedIndex = INDEX_NONE;
    ObservedTime = -1;
    return true;
}

bool FFarmLocalRig::Prepare(TConstArrayView<FFarmFrame> Replay, FString& Error)
{
    Error.Reset();
    if (!Data) return FarmLocal::Fail(Error, TEXT("请先选择装配方案"));
    auto Next = MakeShared<FAssembly>(*Data);
    Next->FirstFrame = Replay.IsEmpty() ? 0 : Replay[0].Index;
    Next->Times.Reset(Replay.Num());
    for (int32 I = 0; I < Replay.Num(); ++I)
    {
        const FFarmFrame& F = Replay[I];
        if (F.Index < 0 || int64(F.Index) != int64(Next->FirstFrame)+I || !FMath::IsFinite(F.Time) ||
            F.Time < 0 || (I && F.Time < Replay[I-1].Time) || !F.Rotation.IsNormalized())
            return FarmLocal::Fail(Error, FString::Printf(TEXT("回放第 %d 帧编号、时刻或姿态无效"), I));
        Next->Times.Add(F.Time);
    }
    for (auto& M : Next->Supports) M.Prepare(Replay);
    Data = MoveTemp(Next);
    Observed.Reset();
    ObservedIndex = INDEX_NONE;
    ObservedTime = -1;
    return true;
}

FFarmLocalRig::ESample FFarmLocalRig::Classify(const FFarmFrame* Last, const FFarmFrame& Frame, bool bObserver)
{
    if (!Last || Last->SessionId != Frame.SessionId || Last->SourceKind != Frame.SourceKind ||
        Last->RigHash != Frame.RigHash || Last->LayoutHash != Frame.LayoutHash ||
        Last->LayoutId != Frame.LayoutId || Last->LayoutRevision != Frame.LayoutRevision ||
        Last->CameraIds != Frame.CameraIds)
        return ESample::NewSource;
    if (Frame.Index < Last->Index || Frame.Time < Last->Time) return ESample::Cut;
    // Observer packets may legitimately skip source indices. A sparse stream
    // retains actuator state. A local seek or paused reposition starts afresh.
    if (int64(Frame.Index) > int64(Last->Index)+1 && (!bObserver || Frame.bPaused || Last->bPaused))
        return ESample::Cut;
    if (Frame.Time > Last->Time) return ESample::Next;
    // A paused edit or positioning command can replace the current pose
    // without advancing time. Repaint it without fabricating another slot.
    if (Frame.Index != Last->Index || Frame.Source != Last->Source ||
        !Frame.Position.Equals(Last->Position,1.e-8) || !Frame.Rotation.Equals(Last->Rotation,1.e-10) ||
        Frame.Count != Last->Count || !Frame.RPM.Equals(Last->RPM,1.e-8) ||
        !Frame.Phase.Equals(Last->Phase,1.e-10) || Frame.Gimbals.Num() != Last->Gimbals.Num())
        return ESample::Cut;
    for (const auto& Pair : Frame.Gimbals)
    {
        const FQuat* Before = Last->Gimbals.Find(Pair.Key);
        if (!Before || !Before->Equals(Pair.Value,1.e-10)) return ESample::Cut;
    }
    return ESample::Hold;
}

bool FFarmLocalRig::Observe(const FFarmFrame& Frame, bool bCut, FString& Error)
{
    if (!Data || Frame.Index < 0 || Frame.Time < 0 || !FMath::IsFinite(Frame.Time) ||
        !Frame.Rotation.IsNormalized()) return FarmLocal::Fail(Error,TEXT("观察源时刻或姿态无效"));
    Error.Reset();
    if (bCut || Frame.Index < ObservedIndex || Frame.Time < ObservedTime) Observed.Reset();
    for (const auto& Mount : Data->Supports)
    {
        if (!Mount.bJoint) continue;
        const FVector2D* Last = Observed.Find(Mount.Id);
        const FVector2D Angle = Mount.Advance(Frame, Last ? *Last : FVector2D::ZeroVector,
                                             Last ? Frame.Time - ObservedTime : -1.);
        Observed.Add(Mount.Id,Angle);
    }
    ObservedIndex = Frame.Index;
    ObservedTime = Frame.Time;
    return true;
}

bool FFarmLocalRig::Resolve(const FFarmFrame& Frame, const TMap<FString, FTransform>& Anchors,
                            TArray<FFarmCapture>& Captures, FString& Error, TMap<FString, FTransform>* Mounts) const
{
    using namespace FarmLocal;
    Error.Reset();
    Captures.Reset();
    if (Mounts) Mounts->Reset();
    if (!Data) return Fail(Error, TEXT("请先选择装配方案"));
    if (Frame.Index < 0 || Frame.Time < 0 || !(Frame.Time < double(MAX_int64) / 1.e9) ||
        !Frame.Rotation.IsNormalized() || Frame.Position.ContainsNaN()) return Fail(Error, TEXT("机体姿态或源时刻无效"));
    const FTransform Body(Frame.Rotation, Frame.Position);
    int32 Index = Frame.Index-Data->FirstFrame;
    if (!Data->Times.IsValidIndex(Index) || Data->Times[Index] != Frame.Time) Index = INDEX_NONE;
    TMap<FString, FTransform> Poses;
    Poses.Reserve(Data->Supports.Num());
    for (const auto& M : Data->Supports)
    {
        const FTransform* Parent = M.Parent == TEXT("body") ? &Body :
            M.Parent == TEXT("world") ? &FTransform::Identity : Poses.Find(M.Parent);
        if (!Parent) Parent = Anchors.Find(M.Parent);
        if (!Parent || !Parent->IsValid() || !Parent->GetScale3D().Equals(FVector::OneVector))
            return Fail(Error, M.Id + TEXT(" · 找不到有效的父级  ") + M.Parent);
        FTransform Pose = M.Base * (*Parent);
        if (M.bJoint)
        {
            // Recorded joint attitudes are final and measured relative to the body.
            // Only a locally edited joint uses the draft law in their place.
            if (const FQuat* Joint = M.bFollowSource ? Frame.Gimbals.Find(M.Id) : nullptr)
            {
                if (!Joint->IsNormalized()) return Fail(Error, M.Id + TEXT(" · 云台源姿态无效"));
                Pose.SetRotation(Frame.Rotation * (*Joint));
            }
            else
            {
                const FVector2D* Live = ObservedIndex == Frame.Index && ObservedTime == Frame.Time
                    ? Observed.Find(M.Id) : nullptr;
                Pose.SetRotation(Pose.GetRotation() * M.Rotation(Frame, Index, Live));
            }
        }
        if (!Pose.IsValid()) return Fail(Error, M.Id + TEXT(" · 支架变换无效"));
        Poses.Add(M.Id, Pose);
    }
    Captures.Reserve(Data->Lenses.Num());
    for (const auto& Pair : Data->Lenses)
    {
        const FLens& Lens = Pair.Value;
        const FTransform Pose = Lens.Local * Poses.FindChecked(Lens.Mount);
        FFarmCapture& Capture = Captures.AddDefaulted_GetRef();
        Capture.Camera = Lens.Camera;
        Capture.Frame = Frame.Index;
        Capture.Seq = Frame.Index;
        Capture.ExposureNs = FMath::RoundToInt64(Frame.Time * 1.e9);
        Capture.SessionId = Data->Session;
        Capture.RigHash = Data->Hash;
        Capture.Position = Pose.GetTranslation();
        Capture.Rotation = Pose.GetRotation();
    }
    if (Mounts) *Mounts = MoveTemp(Poses);
    return true;
}

bool FFarmLocalRig::GetTiming(const FString& Id, double& Fps, int64& PhaseNs) const
{
    const auto* Lens = Data ? Data->Lenses.Find(Id) : nullptr;
    if (!Lens) return false;
    Fps = Lens->Fps;
    PhaseNs = Lens->PhaseNs;
    return true;
}

bool FFarmLocalRig::WantsPreview(const FString& Id) const
{
    const auto* Lens = Data ? Data->Lenses.Find(Id) : nullptr;
    return Lens && Lens->bPreview;
}

namespace FarmLocal
{
// Exercise the same source selection used by the viewer, without a socket
// or any changes to the active world. The sample has intentionally different
// recorded attitudes on the two supports.
bool CheckObserver(const Obj& Root, const FFarmLocalRig& Reference, FString& Error)
{
    using E = FFarmLocalRig::ESample;
    FFarmFrame Source;
    Source.SessionId = TEXT("observer-test");
    Source.SourceKind = TEXT("replay");
    Source.Index = 800;
    Source.Time = 42.125;
    Source.Rotation = FarmAttitude(0,0,.4);
    const FQuat Left = FarmAttitude(-.17,.1,.075), Right = FarmAttitude(.08,-.05,-.07);
    Source.Gimbals.Add(TEXT("gimbal2"),Left);
    Source.Gimbals.Add(TEXT("gimbal"),Right);
    FFarmFrame Change = Source;
    Change.bPaused = true;
    if (FFarmLocalRig::Classify(&Source,Change,true) != E::Hold) return false;
    Change.Gimbals.Add(TEXT("gimbal"),FQuat::Identity);
    if (FFarmLocalRig::Classify(&Source,Change,true) != E::Cut) return false;
    Change = Source;
    Change.Index += 5;
    Change.Time += .08;
    if (FFarmLocalRig::Classify(&Source,Change,true) != E::Next ||
        FFarmLocalRig::Classify(&Source,Change,false) != E::Cut ||
        FFarmLocalRig::Classify(&Change,Source,true) != E::Cut) return false;
    Change = Source;
    Change.SessionId = TEXT("other");
    if (FFarmLocalRig::Classify(&Source,Change,true) != E::NewSource) return false;

    Obj Draft = MakeShared<FJsonObject>();
    FJsonObject::Duplicate(Root,Draft);
    Draft->GetArrayField(TEXT("instances"))[0]->AsObject()->SetNumberField(TEXT("gain"),1.25);
    FFarmLocalRig Live;
    TArray<FFarmCapture> Views;
    TMap<FString,FTransform> Current, Expected;
    auto Matches = [&](const TCHAR* Key, const FQuat& Q)
    {
        const auto* M = Current.Find(Key);
        return M && M->GetRotation().Equals(Q,1.e-7);
    };
    if (!Live.Load(Draft,Error,&Reference) || !Live.Observe(Source,true,Error) ||
        !Live.Resolve(Source,{},Views,Error,&Current) ||
        !Matches(TEXT("gimbal2"),Source.Rotation * Left) ||
        !Matches(TEXT("gimbal"),Source.Rotation * Right)) return false;

    for (const auto& Value : Draft->GetArrayField(TEXT("mounts")))
    {
        const Obj& Mount = Value->AsObject();
        if (Mount->GetStringField(TEXT("mount_id")) == TEXT("gimbal"))
            Mount->GetObjectField(TEXT("joint"))->SetArrayField(TEXT("home_rad"),
                Arr{MakeShared<FJsonValueNumber>(.2),MakeShared<FJsonValueNumber>(0.)});
    }
    // Identical edited controls must give the same result by indexed replay
    // and by observing each incoming sample, including a 240 -> 121 window roll.
    TArray<FFarmFrame> Frames, Window;
    for (int32 I = 0; I <= 240; ++I)
    {
        auto& F = Frames.Add_GetRef(Source);
        F.Index += I;
        F.Time += I * .01;
        F.Rotation = FarmAttitude(.15*FMath::Sin(.1*I),-.09*FMath::Sin(.2*I),.4);
    }
    FFarmLocalRig Offline;
    if (!Live.Load(Draft,Error,&Reference) || !Offline.Load(Draft,Error,&Reference) ||
        !Offline.Prepare(Frames,Error)) return false;
    for (int32 I = 0; I < Frames.Num(); ++I)
    {
        if (Window.Num() == 240) Window.RemoveAt(0,120,EAllowShrinking::No);
        const auto& F = Window.Add_GetRef(Frames[I]);
        const E Action = FFarmLocalRig::Classify(I ? &Frames[I-1] : nullptr,F,true);
        if (Action != (I ? E::Next : E::NewSource) || !Live.Observe(F,I==0,Error) ||
            !Live.Resolve(F,{},Views,Error,&Current) || !Offline.Resolve(F,{},Views,Error,&Expected) ||
            !Matches(TEXT("gimbal2"), F.Rotation * Left) ||
            !Matches(TEXT("gimbal"),Expected.FindChecked(TEXT("gimbal")).GetRotation()) ||
            !F.Gimbals.FindChecked(TEXT("gimbal")).Equals(Right,1.e-10)) return false;
        if (!I && !Matches(TEXT("gimbal"),F.Rotation * FarmAttitude(-.2,0,0).Inverse())) return false;
    }
    UE_LOG(LogFarm,Display,TEXT("PreviewSourceCheck frames=%d retained=%d priority=1 local_joint=1"),
        Frames.Num(),Window.Num());
    return true;
}

// The optional reference is a set of mathematical targets from the other
// host. It exercises UE's actual frame parser and the editor's transforms.
bool CameraTargets(const FFarmLocalRig& Rig, const FString& Path)
{
    FString Json;
    Obj Root;
    const Obj* Points = nullptr;
    const Arr* Cases = nullptr;
    if (!FFileHelper::LoadFileToString(Json, *Path) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Root) || !Root ||
        !Root->TryGetObjectField(TEXT("points_enu_m"), Points) || !Root->TryGetArrayField(TEXT("cases"), Cases))
        return false;
    int32 Count = 0, Hidden = 0;
    double Worst = 0;
    for (const auto& V : *Cases)
    {
        const Obj *Case = nullptr, *State = nullptr, *Pixels = nullptr;
        FString Line, Error, Site;
        TArray<FFarmCapture> Shots;
        FFarmFrame Frame;
        if (!V->TryGetObject(Case) || !(*Case)->TryGetObjectField(TEXT("state"), State) ||
            !(*Case)->TryGetObjectField(TEXT("pixels"), Pixels) || !Text(*State, TEXT("scene"), Site) ||
            !FJsonSerializer::Serialize(State->ToSharedRef(), TJsonWriterFactory<>::Create(&Line)) ||
            !ReadHeader(Line, Site, Frame) || !Rig.Resolve(Frame, {}, Shots, Error)) return false;
        for (const auto& Shot : Shots)
        {
            const FFarmCamera& C = Shot.Camera;
            const Obj* Expected;
            if (C.OutputMode != TEXT("rectified") || !(*Pixels)->TryGetObjectField(C.Id, Expected)) return false;
            for (const auto& Pair : (*Points)->Values)
            {
                const Arr *Targets = nullptr, *Corners = nullptr;
                if (!Pair.Value->TryGetArray(Targets) || !(*Expected)->TryGetArrayField(*Pair.Key, Corners) ||
                    Targets->Num() != Corners->Num()) return false;
                for (int32 I = 0; I < Targets->Num(); ++I)
                {
                    double P[3], UV[2];
                    if (!ReadRow((*Targets)[I], P)) return false;
                    const FVector D = Shot.Rotation.UnrotateVector(100. * FVector(P[0], -P[1], P[2]) - Shot.Position);
                    const double U = D.X > 0 ? C.Cx + C.Fx * D.Y / D.X : -1.;
                    const double Vpx = D.X > 0 ? C.Cy - C.Fy * D.Z / D.X : -1.;
                    if (U < 0 || Vpx < 0 || U >= C.Width || Vpx >= C.Height)
                    {
                        if (!(*Corners)[I]->IsNull()) return false;
                        ++Hidden;
                        continue;
                    }
                    if (!ReadRow((*Corners)[I], UV)) return false;
                    Worst = FMath::Max(Worst, FVector2D(U-UV[0], Vpx-UV[1]).Size());
                    ++Count;
                }
            }
        }
    }
    UE_LOG(LogFarm, Display, TEXT("PreviewProjection cases=%d visible=%d outside=%d max_px=%.12g"),
           Cases->Num(), Count, Hidden, Worst);
    return Count > 0 && Worst < 1.e-5;
}
}

// Invoked explicitly by the packaged UI tour. Use the same templates and
// parser as the editor, never a second table of model calibrations.
bool FFarmLocalRig::Check(const FString& PresetFolder, FString& Error)
{
    using namespace FarmLocal;
    FFarmLocalRig Rig;
    Obj Root;
    FFarmFrame Frame;
    Frame.Position = FVector::ZeroVector;
    TArray<FFarmCapture> Views;
    TMap<FString, FTransform> Mounts;
    auto Find = [&](const TCHAR* Id) {
        return Views.FindByPredicate([&](const FFarmCapture& C) { return C.Camera.Id == Id; });
    };
    for (const TCHAR* Id : { TEXT("01"), TEXT("03"), TEXT("04") })
    {
        FString Json;
        const FString File = PresetFolder / Id / TEXT("camera_rig.json");
        if (!FFileHelper::LoadFileToString(Json, *File) ||
            !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Root))
            return Fail(Error, TEXT("无法加载装配预设  ") + File);
        if (!Rig.Load(Root, Error) || !Rig.Resolve(Frame, {}, Views, Error, &Mounts)) return false;
        const bool bPair = FCString::Strcmp(Id, TEXT("04")) != 0;
        const FFarmCapture* Down = Find(TEXT("down"));
        const FFarmCapture* Left = Find(bPair ? TEXT("gimbal") : TEXT("gimbal_left"));
        const FFarmCapture* Right = Find(TEXT("gimbal_right"));
        if (Views.Num() != (bPair ? 2 : 3) || !Down || !Left ||
            !Down->Rotation.GetAxisX().Equals(-FVector::UpVector) ||
            !Down->Rotation.GetAxisY().Equals(FVector::RightVector) ||
            !Left->Rotation.GetAxisX().Equals(-FVector::RightVector) || Left->Position.Y >= 0 ||
            !Left->Rotation.GetAxisZ().Equals(FVector::UpVector) ||
            (!bPair && (!Right || !Right->Rotation.GetAxisX().Equals(FVector::RightVector) || Right->Position.Y <= 0)))
            return Fail(Error, FString::Printf(TEXT("%s 光轴、安装侧或相机数量错误"), Id));
    }

    FString Path;
    if (FParse::Value(FCommandLine::Get(), TEXT("PreviewProjection="), Path) && !CameraTargets(Rig, Path))
        return Fail(Error, TEXT("装配预览与投影基准不一致，请核对方案版本和测试点"));
    if (!Mounts.Contains(TEXT("gimbal"))) return Fail(Error, TEXT("04 缺少右云台"));
    if (!CheckObserver(Root,Rig,Error))
        return Fail(Error,TEXT("云台源姿态、编辑副本或观察窗口检查失败  ") + Error);
    const FFarmCapture Down = *Find(TEXT("down")), Left = *Find(TEXT("gimbal_left")), Right = *Find(TEXT("gimbal_right"));
    const FVector Pivot = Mounts[TEXT("gimbal")].GetTranslation();
    const FQuat Turn = FarmAttitude(.24, -.09, 0);
    Frame.Gimbals.Add(TEXT("gimbal"), Turn);
    if (!Rig.Resolve(Frame, {}, Views, Error)) return false;
    auto Matches = [&](const FFarmCapture& Prior, const FVector& Position, const FQuat& Rotation)
    {
        const FFarmCapture* Actual = Find(*Prior.Camera.Id);
        return Actual && Actual->Position.Equals(Position, 1.e-6) && Actual->Rotation.Equals(Rotation, 1.e-7);
    };
    if (!Matches(Down, Down.Position, Down.Rotation) || !Matches(Left, Left.Position, Left.Rotation) ||
        !Matches(Right, Pivot + Turn.RotateVector(Right.Position-Pivot), Turn * Right.Rotation) ||
        Find(TEXT("gimbal_right"))->Position.Equals(Right.Position))
        return Fail(Error, TEXT("04 单独转动右云台或光心跟随检查失败"));

    Frame.Gimbals.Reset();
    FFarmFrame Moved = Frame;
    Moved.Index = 1;
    Moved.Time = 1./60.;
    Moved.Rotation = FarmAttitude(.2, .1, -.4);
    Moved.Position = FVector(300, 42, 105);
    const TArray<FFarmFrame> Replay{Frame, Moved};
    if (!Rig.Prepare(Replay, Error) || !Rig.Resolve(Moved, {}, Views, Error)) return false;
    const FFarmCapture MovingRight = *Find(TEXT("gimbal_right"));
    if (!Matches(Down, Moved.Position + Moved.Rotation.RotateVector(Down.Position), Moved.Rotation * Down.Rotation) ||
        !Rig.Resolve(Frame, {}, Views, Error) || !Rig.Resolve(Moved, {}, Views, Error) ||
        !Matches(MovingRight, MovingRight.Position, MovingRight.Rotation))
        return Fail(Error, TEXT("暂停、回放或机体旋转时光心漂移"));

    Arr Items = Root->GetArrayField(TEXT("instances"));
    Obj Extra = MakeShared<FJsonObject>();
    FJsonObject::Duplicate(Items[0]->AsObject(), Extra);
    Extra->SetStringField(TEXT("camera_id"), TEXT("extra_test"));
    Extra->SetBoolField(TEXT("required"), false);
    Extra->SetStringField(TEXT("output_mode"), TEXT("raw"));
    auto N = [](int32 V) { return MakeShared<FJsonValueNumber>(V); };
    Extra->SetArrayField(TEXT("crop"), Arr{N(4), N(8), N(640), N(480)});
    Extra->SetArrayField(TEXT("output_size"), Arr{N(320), N(120)});
    Items.Add(MakeShared<FJsonValueObject>(Extra));
    Root->SetArrayField(TEXT("instances"), Items);
    if (!Rig.Load(Root, Error) || !Rig.Resolve(Frame, {}, Views, Error)) return false;
    const FFarmCapture* Fourth = Find(TEXT("extra_test"));
    const FFarmCapture* Original = Find(*Items[0]->AsObject()->GetStringField(TEXT("camera_id")));
    if (Views.Num() != 4 || !Fourth || !Original || Fourth->Camera.Width != 320 || Fourth->Camera.Height != 120 ||
        Fourth->Camera.OutputMode != TEXT("raw") ||
        !FMath::IsNearlyEqual(Fourth->Camera.Fx, Original->Camera.Fx*.5) ||
        !FMath::IsNearlyEqual(Fourth->Camera.Cy, (Original->Camera.Cy-8+.5)*.25-.5))
        return Fail(Error, TEXT("第四路像素中心重映射检查失败"));
    FString Rejected;
    Items.Add(MakeShared<FJsonValueObject>(Extra));
    Root->SetArrayField(TEXT("instances"), Items);
    if (Rig.Load(Root, Rejected) || Rejected.IsEmpty() ||
        !Rig.Resolve(Frame, {}, Views, Error) || Views.Num() != 4)
        return Fail(Error, TEXT("重复 ID 未被拦截或破坏了原方案"));
    return true;
}
