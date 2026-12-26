// Keep calibration and attachment changes on a private, reversible JSON draft.
// Source camera profiles are never modified by a per-camera override.
#include "FarmRigEdit.h"
#include "FarmLocalRig.h"
#include "FarmMode.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"

namespace FarmRigDraft
{
using Obj = TSharedPtr<FJsonObject>;
using Val = TSharedPtr<FJsonValue>;
using Arr = TArray<Val>;

Obj Clone(const Obj& In)
{
    Obj Result = MakeShared<FJsonObject>();
    FJsonObject::Duplicate(In, Result);
    return Result;
}

Obj Child(const Obj& In, const FString& Key)
{
    const Obj* Out = nullptr;
    return In && In->TryGetObjectField(Key, Out) ? *Out : Obj();
}

Obj EditChild(const Obj& In, const FString& Key)
{
    if (Obj Out = Child(In, Key)) return Out;
    Obj Out = MakeShared<FJsonObject>();
    In->SetObjectField(Key, Out);
    return Out;
}

const Arr& Items(const Obj& In, const FString& Key)
{
    static const Arr Empty;
    const Arr* Out = nullptr;
    return In && In->TryGetArrayField(Key, Out) ? *Out : Empty;
}

FString Text(const Obj& In, const FString& Key, const FString& Fallback = FString())
{
    FString Result;
    return In && In->TryGetStringField(Key, Result) ? Result : Fallback;
}

Obj ById(const Obj& In, const FString& List, const FString& Key, const FString& Id)
{
    for (const auto& V : Items(In, List))
        if (V && V->Type == EJson::Object && Text(V->AsObject(), Key) == Id) return V->AsObject();
    return {};
}

TArray<FString> Ids(const Obj& In, const FString& List, const FString& Key)
{
    TArray<FString> Out;
    for (const auto& V : Items(In, List))
        if (V && V->Type == EJson::Object) Out.Add(Text(V->AsObject(), Key));
    return Out;
}

FString Unique(FString Prefix, const TArray<FString>& Existing)
{
    for (int32 I = 1;; ++I)
    {
        const FString Name = FString::Printf(TEXT("%s_%02d"), *Prefix.Left(40), I);
        if (!Existing.Contains(Name)) return Name;
    }
}

bool Flag(const Obj& In, const FString& Key, bool Fallback = true)
{
    bool Out;
    return In && In->TryGetBoolField(Key, Out) ? Out : Fallback;
}

Val Num(double Value) { return MakeShared<FJsonValueNumber>(Value); }

void AssignParent(const Obj& Root, const Obj& Support, const FString& Parent)
{
    Support->SetStringField(TEXT("parent_id"),Parent);
    if (Parent == TEXT("body") || Parent == TEXT("world") ||
        ById(Root,TEXT("mounts"),TEXT("mount_id"),Parent)) return;
    Arr Scene = Items(Root,TEXT("scene_parents"));
    for (const auto& V : Scene) if (V && V->AsString() == Parent) return;
    Scene.Add(MakeShared<FJsonValueString>(Parent));
    Root->SetArrayField(TEXT("scene_parents"),MoveTemp(Scene));
}

void PutPose(const Obj& Object, const FTransform& Pose, bool bMount, const TCHAR* Key = nullptr)
{
    // Undo the single handedness conversion at the UE boundary. Columns are
    // FLU for a support and right/down/forward for an optical frame.
    const FQuat Q = Pose.GetRotation();
    const FVector X = Q.GetAxisX(), Y = Q.GetAxisY(), Z = Q.GetAxisZ();
    const FVector C[] = { bMount ? X : Y, bMount ? -Y : -Z, bMount ? Z : X, .01 * Pose.GetTranslation() };
    Arr Rows;
    for (int32 R = 0; R < 3; ++R)
    {
        Arr Cells;
        for (const FVector& V : C) Cells.Add(Num(R == 1 ? -V[R] : V[R]));
        Rows.Add(MakeShared<FJsonValueArray>(MoveTemp(Cells)));
    }
    Rows.Add(MakeShared<FJsonValueArray>(Arr{Num(0),Num(0),Num(0),Num(1)}));
    Object->SetArrayField(Key ? Key : bMount ? TEXT("T_parent_mount") : TEXT("T_mount_camera"), MoveTemp(Rows));
}

void Attach(const Obj& Root, const Obj& Camera, const FString& ParentId)
{
    Obj Support = MakeShared<FJsonObject>();
    const FString Name = Unique(TEXT("mount"), Ids(Root,TEXT("mounts"),TEXT("mount_id")));
    Support->SetStringField(TEXT("mount_id"),Name);
    AssignParent(Root,Support,ParentId);
    PutPose(Support,FTransform::Identity,true);
    Arr List = Items(Root,TEXT("mounts"));
    List.Add(MakeShared<FJsonValueObject>(Support));
    Root->SetArrayField(TEXT("mounts"),MoveTemp(List));
    Camera->SetStringField(TEXT("mount_id"),Name);
}

bool Read(const FString& Path, Obj& Result, FString& Error)
{
    FString Json;
    const int64 Size = IFileManager::Get().FileSize(*Path);
    if (!FPaths::GetExtension(Path).Equals(TEXT("json"), ESearchCase::IgnoreCase) ||
        Size <= 0 || Size > 8 * 1024 * 1024 || !FFileHelper::LoadFileToString(Json, *Path))
    {
        Error = TEXT("请选择可读的本地 JSON 文件，大小不超过 8 MiB");
        return false;
    }
    auto Reader = TJsonReaderFactory<>::Create(Json);
    if (!FJsonSerializer::Deserialize(Reader, Result) || !Result)
    {
        Error = TEXT("无法解析 JSON  ") + Reader->GetErrorMessage();
        return false;
    }
    return true;
}
}

using namespace FarmRigDraft;

bool FFarmRigEdit::Load(const FString& Path, const FString& Aircraft, FString& Error, bool bInitial)
{
    FFarmRigEdit Next;
    if (!Read(Path, Next.Root, Error)) return false;
    if (Text(Next.Root, TEXT("aircraft_id")) != Aircraft)
    {
        Error = FString::Printf(TEXT("方案适用机型为 %s，当前选择 %s"), *Text(Next.Root,TEXT("aircraft_id")), *Aircraft);
        return false;
    }
    Next.Root->RemoveField(TEXT("rig_hash"));
    Next.Root->RemoveField(TEXT("resolved"));
    if (!Next.Valid(Error)) return false;
    if (bInitial)
    {
        Past.Reset();
        Future.Reset();
        Applied = Revision = ++NextRevision;
    }
    else Begin();
    Root = MoveTemp(Next.Root);
    Reference = Snapshot();
    Selected = 0;
    return true;
}

bool FFarmRigEdit::Valid(FString& Error) const
{
    if (!Root || Count() == 0)
    {
        Error = TEXT("方案内至少要保留一台相机");
        return false;
    }
    FFarmLocalRig Rig;
    return Rig.Load(Root, Error);
}

bool FFarmRigEdit::Save(const FString& Path, bool bReplace, FString& Error) const
{
    if (!Valid(Error)) return false;
    IFileManager& Files = IFileManager::Get();
    if (!bReplace && Files.FileExists(*Path))
    {
        Error = TEXT("已有同名方案，请使用新名称");
        return false;
    }
    const FString Tmp = Path + TEXT(".") + FGuid::NewGuid().ToString() + TEXT(".tmp");
    FString Json;
    if (!Files.MakeDirectory(*FPaths::GetPath(Path), true) ||
        !FJsonSerializer::Serialize(Root.ToSharedRef(), TJsonWriterFactory<>::Create(&Json)) ||
        !FFileHelper::SaveStringToFile(Json, *Tmp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) ||
        !Files.Move(*Path, *Tmp, bReplace))
    {
        if (Files.FileExists(*Tmp)) Files.Delete(*Tmp);
        Error = TEXT("方案写入失败，请检查目录权限与磁盘容量");
        return false;
    }
    return true;
}

FFarmRigEdit::FObject FFarmRigEdit::Snapshot() const { return Clone(Root); }
FString FFarmRigEdit::RigId() const { return Text(Root,TEXT("rig_id")); }
int32 FFarmRigEdit::Count() const { return Items(Root,TEXT("instances")).Num(); }
TArray<FString> FFarmRigEdit::Profiles() const { return Ids(Root,TEXT("profiles"),TEXT("profile_id")); }

int32 FFarmRigEdit::Find(const FString& Name) const
{
    for (int32 I = 0; I < Count(); ++I)
        if (Id(I) == Name) return I;
    return INDEX_NONE;
}

FFarmRigEdit::FObject FFarmRigEdit::Instance(int32 Index) const
{
    const auto& List = Items(Root, TEXT("instances"));
    return List.IsValidIndex(Index) && List[Index]->Type == EJson::Object ? List[Index]->AsObject() : Obj();
}

FFarmRigEdit::FObject FFarmRigEdit::Mount(int32 Index) const
{
    return ById(Root, TEXT("mounts"), TEXT("mount_id"), Parent(Index));
}

FFarmRigEdit::FObject FFarmRigEdit::Profile(int32 Index) const
{
    return ById(Root, TEXT("profiles"), TEXT("profile_id"), Text(Instance(Index), TEXT("profile_id")));
}

FString FFarmRigEdit::Id(int32 Index) const { return Text(Instance(Index), TEXT("camera_id")); }
FString FFarmRigEdit::Parent(int32 Index) const { return Text(Instance(Index), TEXT("mount_id")); }
FString FFarmRigEdit::Role(int32 Index) const { return Text(Instance(Index), TEXT("role")); }
bool FFarmRigEdit::Enabled(int32 Index) const { return Flag(Instance(Index), TEXT("enabled")); }
bool FFarmRigEdit::HasPreview(int32 Index) const
{
    return Enabled(Index) && Flag(Child(Instance(Index), TEXT("outputs")),TEXT("preview"));
}

bool FFarmRigEdit::IsExternal(int32 Index) const
{
    Obj Support = Mount(Index);
    for (int32 N = Items(Root, TEXT("mounts")).Num(); N > 0 && Support; --N)
    {
        const FString IdParent = Text(Support, TEXT("parent_id"));
        if (IdParent == TEXT("body")) return false;
        Support = ById(Root, TEXT("mounts"), TEXT("mount_id"), IdParent);
    }
    return true;
}

void FFarmRigEdit::Begin()
{
    if (Root)
    {
        if (Past.Num() >= 48) Past.RemoveAt(0);
        Past.Add({Snapshot(), Reference, Selected, Revision});
    }
    Future.Reset();
    Revision = ++NextRevision;
}

bool FFarmRigEdit::Undo(bool bForward)
{
    auto& From = bForward ? Future : Past;
    auto& To = bForward ? Past : Future;
    if (From.IsEmpty()) return false;
    To.Add({Root, Reference, Selected, Revision});
    FState Previous = From.Pop();
    Root = MoveTemp(Previous.Root);
    Reference = MoveTemp(Previous.Reference);
    Selected = Previous.Selected;
    Revision = Previous.Revision;
    return true;
}

void FFarmRigEdit::Copy(int32 Index)
{
    if (!Instance(Index)) return;
    Begin();
    Obj Camera = Clone(Instance(Index));
    Camera->SetStringField(TEXT("camera_id"), Unique(Id(Index), Ids(Root,TEXT("instances"),TEXT("camera_id"))));
    Camera->SetBoolField(TEXT("required"), false);
    Camera->SetBoolField(TEXT("enabled"), true);
    if (Obj Outputs = Child(Camera,TEXT("outputs")))
    {
        Outputs->SetStringField(TEXT("path"), TEXT("{camera_id}"));
        Outputs->SetBoolField(TEXT("preview"), true);
        for (const TCHAR* Key : { TEXT("record"),TEXT("stream"),TEXT("ros") }) Outputs->SetBoolField(Key, false);
    }
    Arr List = Items(Root,TEXT("instances"));
    Selected = List.Add(MakeShared<FJsonValueObject>(Camera));
    Root->SetArrayField(TEXT("instances"), MoveTemp(List));
}

void FFarmRigEdit::NewMount(const FString& ParentId)
{
    if (!Instance(Selected)) return;
    Begin();
    Attach(Root,Instance(Selected),ParentId);
}

void FFarmRigEdit::NewCamera(const FString& ProfileId, const TOptional<FTransform>& BodyPose)
{
    if (!Instance(Selected)) return;
    Copy(Selected);
    Obj Camera = Instance(Selected);
    Camera->SetStringField(TEXT("camera_id"), Unique(TEXT("cam"), Ids(Root,TEXT("instances"),TEXT("camera_id"))));
    Camera->SetStringField(TEXT("profile_id"), ProfileId);
    Camera->SetStringField(TEXT("role"), TEXT("monitor"));
    // Drop the copied installation and its overrides when using the catalogue.
    for (const TCHAR* Key : {TEXT("physical"),TEXT("algorithm"),TEXT("effects"),TEXT("crop"),
             TEXT("output_size"),TEXT("output_mode"),TEXT("reference_ev"),TEXT("exposure_us"),TEXT("gain"),TEXT("white_balance_k"),
             TEXT("aperture"),TEXT("focus_m"),TEXT("jpeg_quality")}) Camera->RemoveField(Key);
    if (Obj Lens = Profile(Selected))
        if (Val Rate = Lens->TryGetField(TEXT("fps"))) Camera->SetField(TEXT("fps"), FJsonValue::Duplicate(Rate));
    if (BodyPose)
    {
        Attach(Root,Camera,TEXT("body"));
        SetLocal(*BodyPose);
    }
}

void FFarmRigEdit::Remove()
{
    if (Count() <= 1 || !Instance(Selected)) return;
    Begin();
    Arr List = Items(Root,TEXT("instances"));
    List.RemoveAt(Selected);
    Selected = FMath::Min(Selected,List.Num()-1);
    Root->SetArrayField(TEXT("instances"), MoveTemp(List));
}

void FFarmRigEdit::Toggle(int32 Index)
{
    if (!Instance(Index)) return;
    Begin();
    const bool bEnable = !Enabled(Index);
    Instance(Index)->SetBoolField(TEXT("enabled"), bEnable);
    if (!bEnable) Instance(Index)->SetBoolField(TEXT("required"), false);
}

FTransform FFarmRigEdit::Local(bool bMount) const
{
    FTransform Pose = FTransform::Identity;
    if (bMount) FFarmLocalRig::Decode(Mount(Selected),TEXT("T_parent_mount"),false,Pose);
    else FFarmLocalRig::Decode(Instance(Selected),TEXT("T_mount_camera"),true,Pose);
    return Pose;
}

void FFarmRigEdit::SetLocal(const FTransform& Pose, bool bMount)
{
    const Obj Target = bMount ? Mount(Selected) : Instance(Selected);
    if (Target) PutPose(Target, Pose, bMount);
}

void FFarmRigEdit::SetAlgorithmPose(const FTransform& BodyFromCamera)
{
    if (!Instance(Selected) || IsExternal(Selected)) return;
    Begin();
    PutPose(EditChild(Instance(Selected),TEXT("algorithm")),BodyFromCamera,false,TEXT("T_fcu_camera"));
}

namespace FarmRigDraft
{
double Number(const Obj& In, const FString& Key, double Fallback = 0)
{
    double Result;
    return In && In->TryGetNumberField(Key, Result) && FMath::IsFinite(Result) ? Result : Fallback;
}

double Cell(const Arr& Values, int32 Index, double Fallback = 0)
{
    double Result;
    return Values.IsValidIndex(Index) && Values[Index] && Values[Index]->TryGetNumber(Result) &&
        FMath::IsFinite(Result) ? Result : Fallback;
}

Arr Row(const Arr& Matrix, int32 Index)
{
    const Arr* Result = nullptr;
    return Matrix.IsValidIndex(Index) && Matrix[Index] && Matrix[Index]->TryGetArray(Result) ? *Result : Arr();
}

void ReplaceCell(Arr& Matrix, int32 R, int32 C, double Value)
{
    Arr Cells = Row(Matrix, R);
    Cells[C] = Num(Value);
    Matrix[R] = MakeShared<FJsonValueArray>(MoveTemp(Cells));
}

Arr DefaultK(const Obj& Profile)
{
    const auto& K = Items(Profile, TEXT("K"));
    if (K.Num() == 3) return K;
    // The same schema permits a profile without a calibrated K. Its FOV or
    // sensor width is then the sole source of the default focal length.
    const double W = Number(Profile, TEXT("width")), H = Number(Profile,TEXT("height"));
    const double HFov = Number(Profile,TEXT("hfov_deg"));
    const double WidthMM = Number(Profile,TEXT("sensor_width_mm"));
    const double F = HFov > 0 ? W / (2 * FMath::Tan(.5 * FMath::DegreesToRadians(HFov)))
        : WidthMM > 0 ? W * Number(Profile,TEXT("focal_length_mm")) / WidthMM : 0;
    return {MakeShared<FJsonValueArray>(Arr{Num(F),Num(0),Num(W*.5)}),
            MakeShared<FJsonValueArray>(Arr{Num(0),Num(F),Num(H*.5)}),
            MakeShared<FJsonValueArray>(Arr{Num(0),Num(0),Num(1)})};
}

Arr Intrinsics(const Obj& Camera, const Obj& Profile, bool bAlgorithm, bool bK)
{
    const FString Key = bK ? TEXT("K") : TEXT("D");
    if (bAlgorithm)
    {
        const Arr& Values = Items(Child(Camera, TEXT("algorithm")), Key);
        if (!Values.IsEmpty()) return Values;
    }
    const Arr& Values = Items(Child(Camera, TEXT("physical")), Key);
    if (!Values.IsEmpty()) return Values;
    if (bK) return DefaultK(Profile);
    const Arr& D = Items(Profile,Key);
    return D.Num() == 5 ? D : Arr{Num(0),Num(0),Num(0),Num(0),Num(0)};
}

Arr Region(const Obj& Camera, const Obj& Lens, bool bCrop)
{
    const Arr& Crop = Items(Camera,TEXT("crop"));
    Arr Box = Crop.Num() == 4 ? Crop : Arr{Num(0),Num(0), Num(Number(Lens,TEXT("width"))),
                                                   Num(Number(Lens,TEXT("height")))};
    if (bCrop) return Box;
    const Arr& Size = Items(Camera,TEXT("output_size"));
    return Size.Num() == 2 ? Size : Arr{Box[2],Box[3]};
}

FString Scalar(double V)
{
    return FString::Printf(TEXT("%.12g"), FMath::Abs(V) < 1.e-12 ? 0. : V);
}

bool SafeId(const FString& Id)
{
    if (Id.IsEmpty() || Id.Len() > 64) return false;
    for (TCHAR C : Id)
        if (!((C >= 'a' && C <= 'z') || (C >= 'A' && C <= 'Z') ||
              (C >= '0' && C <= '9') || C == '_' || C == '-')) return false;
    return true;
}

bool Parse(const FString& Value, double& Result)
{
    FString Base, Exponent;
    if (Value.Split(TEXT("e"), &Base, &Exponent, ESearchCase::IgnoreCase))
    {
        if (Exponent.IsEmpty() || Exponent.Contains(TEXT(".")) || !Exponent.IsNumeric() ||
            !FChar::IsDigit(Exponent[Exponent.Len()-1])) return false;
    }
    else Base = Value;
    if (Base.IsEmpty() || !Base.IsNumeric() ||
        !Base.GetCharArray().ContainsByPredicate([](TCHAR C){ return FChar::IsDigit(C); })) return false;
    Result = FCString::Atod(*Value);
    return FMath::IsFinite(Result);
}
}

bool FFarmRigEdit::ImportLens(const FString& Path, bool bAlgorithm, FString& Error)
{
    Obj Source;
    if (!Read(Path, Source, Error) || !Instance(Selected)) return false;
    const FString TargetKey = bAlgorithm ? TEXT("algorithm") : TEXT("physical");
    if (Obj Section = Child(Source, TargetKey)) Source = Section;
    const Obj Lens = Profile(Selected);
    if (Number(Source, TEXT("width"), Number(Source, TEXT("image_width"), Number(Lens, TEXT("width"))))
                != Number(Lens,TEXT("width")) ||
        Number(Source, TEXT("height"), Number(Source, TEXT("image_height"), Number(Lens,TEXT("height"))))
                != Number(Lens,TEXT("height")) ||
        Text(Source,TEXT("distortion_model"),TEXT("plumb_bob")) != TEXT("plumb_bob"))
    {
        Error = TEXT("标定需使用所选型号的原生尺寸与 plumb_bob 模型");
        return false;
    }
    Arr K = Items(Source,TEXT("K")), D = Items(Source,TEXT("D"));
    if (K.IsEmpty()) K = Items(Child(Source,TEXT("camera_matrix")),TEXT("data"));
    if (D.IsEmpty()) D = Items(Child(Source,TEXT("distortion_coefficients")),TEXT("data"));
    if (K.Num() == 9)
    {
        Arr Rows;
        for (int32 R = 0; R < 3; ++R)
            Rows.Add(MakeShared<FJsonValueArray>(Arr{K[R*3],K[R*3+1],K[R*3+2]}));
        K = MoveTemp(Rows);
    }
    if (K.Num() != 3 || Row(K,0).Num() != 3 || Row(K,1).Num() != 3 || Row(K,2).Num() != 3 || D.Num() != 5)
    {
        Error = TEXT("需要 3 × 3 的 K 和 5 项 D，请检查标定文件");
        return false;
    }
    FFarmRigEdit Candidate;
    Candidate.Root = Snapshot();
    Obj To = EditChild(Candidate.Instance(Selected), TargetKey);
    To->SetArrayField(TEXT("K"), MoveTemp(K));
    To->SetArrayField(TEXT("D"), MoveTemp(D));
    if (bAlgorithm && Source->HasField(TEXT("T_fcu_camera")))
        To->SetField(TEXT("T_fcu_camera"), Source->TryGetField(TEXT("T_fcu_camera")));
    if (!Candidate.Valid(Error)) return false;
    Begin();
    Root = MoveTemp(Candidate.Root);
    return true;
}

bool FFarmRigEdit::LensConflict() const
{
    const Obj Lens = Profile(Selected);
    const double Sensor = Number(Lens,TEXT("sensor_width_mm")), F = Number(Lens,TEXT("focal_length_mm"));
    const auto K = Intrinsics(Instance(Selected), Lens, false, true);
    return Sensor > 0 && F > 0 && FMath::Abs(Number(Lens,TEXT("width")) * F / Sensor - Cell(Row(K,0),0)) > .5;
}

bool FFarmRigEdit::UseFocalLength(FString& Error)
{
    const Obj Camera = Instance(Selected), Lens = Profile(Selected);
    const double Sensor = Number(Lens,TEXT("sensor_width_mm")), F = Number(Lens,TEXT("focal_length_mm"));
    const double H = Number(Lens,TEXT("sensor_height_mm"));
    if (Sensor <= 0 || F <= 0)
    {
        Error = TEXT("先填写传感器宽度与焦距");
        return false;
    }
    Arr K = Intrinsics(Camera, Lens, false, true);
    const double Fx = F * Number(Lens, TEXT("width")) / Sensor;
    ReplaceCell(K,0,0,Fx);
    ReplaceCell(K,1,1,H > 0 ? F * Number(Lens,TEXT("height")) / H : Fx);
    Begin();
    EditChild(Camera,TEXT("physical"))->SetArrayField(TEXT("K"),MoveTemp(K));
    return true;
}


TArray<FFarmRigField> FFarmRigEdit::Fields(EPage Page, const TArray<FString>& SceneIds) const
{
    TArray<FFarmRigField> Out;
    Obj Camera = Instance(Selected), Support = Mount(Selected), Lens = Profile(Selected);
    if (!Camera || !Support || !Lens) return Out;
    auto String = [&](const FString& Key, const FString& Label, const FString& Value,
                      TArray<FString> Options = {}) -> FFarmRigField&
    {
        auto& Field = Out.AddDefaulted_GetRef();
        Field.Key = Key;
        Field.Label = Label;
        Field.Value = Value;
        Field.Choices = MoveTemp(Options);
        return Field;
    };
    auto Numeric = [&](const FString& Key, const FString& Label, double Value, const FString& Unit,
                       double Step, double Min, double Max, bool bInteger = false) -> FFarmRigField&
    {
        auto& Field = String(Key, Label, Scalar(Value));
        Field.Step = Step;
        Field.Unit = Unit;
        Field.Min = Min;
        Field.Max = Max;
        Field.bInteger = bInteger;
        return Field;
    };
    auto ToggleField = [&](const FString& Key, const FString& Label, bool bValue)
    {
        String(Key, Label, bValue ? TEXT("开启") : TEXT("关闭"), {TEXT("关闭"),TEXT("开启")}).bToggle = true;
    };
    auto PoseFields = [&](const FTransform& Pose, const FString& Key, const FString& Title)
    {
        const FVector P = Pose.GetTranslation() * 10;
        const FRotator A = Pose.Rotator();
        Numeric(Key+TEXT("0"),Title+TEXT(" X"), P.X, TEXT("mm"),1,-1.e6,1.e6);
        Numeric(Key+TEXT("1"),Title+TEXT(" Y"),-P.Y, TEXT("mm"),1,-1.e6,1.e6);
        Numeric(Key+TEXT("2"),Title+TEXT(" Z"), P.Z, TEXT("mm"),1,-1.e6,1.e6);
        Numeric(Key+TEXT("3"),Title+TEXT(" 横滚"), A.Roll,TEXT("°"),1,-180,180);
        Numeric(Key+TEXT("4"),Title+TEXT(" 俯仰"), A.Pitch,TEXT("°"),1,-90,90);
        Numeric(Key+TEXT("5"),Title+TEXT(" 偏航"),-A.Yaw,TEXT("°"),1,-180,180);
    };
    const double FPS = Number(Camera, TEXT("fps"), Number(Lens, TEXT("fps"), 30));
    if (Page == Install)
    {
        String(TEXT("camera_id"),TEXT("相机 ID"), Id(Selected));
        String(TEXT("profile_id"),TEXT("型号"), Text(Camera,TEXT("profile_id")), Profiles());
        String(TEXT("mount_id"),TEXT("安装支架"),Parent(Selected),Ids(Root,TEXT("mounts"),TEXT("mount_id")));
        String(TEXT("role"),TEXT("用途"),Role(Selected),{TEXT("navigation"),TEXT("inspection"),TEXT("monitor")});
        ToggleField(TEXT("required"),TEXT("任务必需"),Flag(Camera,TEXT("required"),false));
        PoseFields(Local(),TEXT("pose"),TEXT("光心"));
    }
    else if (Page == Joint)
    {
        TArray<FString> Options = {TEXT("body"),TEXT("world")};
        for (const auto& Anchor : SceneIds) Options.AddUnique(Anchor);
        for (const FString& Other : Ids(Root,TEXT("mounts"),TEXT("mount_id")))
        {
            FString Ancestor = Other;
            for (int32 Depth = Items(Root,TEXT("mounts")).Num(); Depth > 0; --Depth)
            {
                if (Ancestor == Parent(Selected)) break;
                const Obj Above = ById(Root,TEXT("mounts"),TEXT("mount_id"),Ancestor);
                if (!Above) { Options.AddUnique(Other); break; }
                Ancestor = Text(Above,TEXT("parent_id"));
            }
        }
        String(TEXT("parent_id"),TEXT("父级"), Text(Support, TEXT("parent_id")), Options);
        const Obj JointData = Child(Support, TEXT("joint"));
        String(TEXT("joint.mode"),TEXT("控制模式"),Text(JointData,TEXT("mode"),TEXT("fixed")),
               {TEXT("fixed"),TEXT("manual"),TEXT("stabilized")});
        if (JointData)
        {
            const Arr& Limits = Items(JointData, TEXT("limits_rad"));
            const Arr& Home = Items(JointData, TEXT("home_rad"));
            for (int32 Axis = 0; Axis < 2; ++Axis)
            {
                const Arr Span = Row(Limits, Axis);
                const double Lo = FMath::RadiansToDegrees(Cell(Span,0,-UE_DOUBLE_PI));
                const double Hi = FMath::RadiansToDegrees(Cell(Span,1, UE_DOUBLE_PI));
                const FString Suffix = FString::FromInt(Axis);
                const FString AxisLabel = Axis ? TEXT("关节 Y") : TEXT("关节 X");
                Numeric(TEXT("home")+Suffix,AxisLabel+TEXT(" 初始角"),FMath::RadiansToDegrees(Cell(Home,Axis)),TEXT("°"),1,Lo,Hi);
            }
            Numeric(TEXT("joint.stabilization"),TEXT("自稳比例"),Number(JointData,TEXT("stabilization")),TEXT(""),.05,0,1);
            Numeric(TEXT("joint.response_s"),TEXT("响应时间"),1000*Number(JointData,TEXT("response_s")),TEXT("ms"),5,0,60000);
            Numeric(TEXT("joint.max_rate_rad_s"),TEXT("最大角速度"),FMath::RadiansToDegrees(
                        Number(JointData,TEXT("max_rate_rad_s"))),TEXT("°/s"),10,0,36000);
            for (int32 Axis = 0; Axis < 2; ++Axis)
            {
                const FString Name = Axis ? TEXT("关节 Y") : TEXT("关节 X");
                const Arr Span = Row(Limits, Axis);
                const double Initial = FMath::RadiansToDegrees(Cell(Home, Axis));
                Numeric(Axis ? TEXT("limit2") : TEXT("limit0"), Name+TEXT(" 下限"),
                        FMath::RadiansToDegrees(Cell(Span,0,-UE_DOUBLE_PI)),TEXT("°"),1,-180,FMath::Min(Initial,0.));
                Numeric(Axis ? TEXT("limit3") : TEXT("limit1"), Name+TEXT(" 上限"),
                        FMath::RadiansToDegrees(Cell(Span,1,UE_DOUBLE_PI)),TEXT("°"),1,FMath::Max(Initial,0.),180);
            }
        }
        PoseFields(Local(true),TEXT("base"),TEXT("基座"));
    }
    else if (Page == Optics || Page == Algorithm)
    {
        const bool bAlgorithm = Page == Algorithm;
        const auto& Section = Child(Camera,bAlgorithm ? TEXT("algorithm") : TEXT("physical"));
        const auto K = Intrinsics(Camera,Lens,bAlgorithm,true);
        const auto D = Intrinsics(Camera,Lens,bAlgorithm,false);
        const FString Prefix = bAlgorithm ? TEXT("a") : TEXT("p");
        const double Fx = Cell(Row(K,0),0), Fy = Cell(Row(K,1),1);
        const double Cx = Cell(Row(K,0),2), Cy = Cell(Row(K,1),2);
        auto KField = [&](const FString& Key,const FString& Label,double Value,bool bFocal)
        {
            Numeric(Prefix + Key, Label, Value, TEXT("px"),1,bFocal ? .001 : -1.e5,1.e5).bInherited =
                !Section || !Section->HasField(TEXT("K"));
        };
        KField(TEXT("fx"),TEXT("焦距 fx"),Fx,true);
        KField(TEXT("fy"),TEXT("焦距 fy"),Fy,true);
        KField(TEXT("cx"),TEXT("主点 cx"),Cx,false);
        KField(TEXT("cy"),TEXT("主点 cy"),Cy,false);
        if (!bAlgorithm && Fx > 0)
            Numeric(TEXT("hfov_deg"),TEXT("水平视场"),FMath::RadiansToDegrees(2*FMath::Atan(
                          Number(Lens,TEXT("width"))/(2*Fx))),TEXT("°"),1,.1,179.9);
        const TCHAR* Names[] = {TEXT("径向 k1"),TEXT("径向 k2"),TEXT("切向 p1"),TEXT("切向 p2"),TEXT("径向 k3")};
        for (int32 I = 0; I < 5; ++I)
            Numeric(Prefix+TEXT("d")+FString::FromInt(I), Names[I], Cell(D,I), TEXT(""),.0001,-1000,1000).bInherited =
                !Section || !Section->HasField(TEXT("D"));
        if (!bAlgorithm)
        {
            auto Physical = [&](const FString& Key,const FString& Label)
            {
                auto& Field = Numeric(Key,Label,Number(Lens,Key),TEXT("mm"),.1,.001,1.e5);
                if (!Lens->HasField(Key)) Field.Value.Empty();
            };
            Physical(TEXT("sensor_width_mm"),TEXT("传感器宽"));
            Physical(TEXT("sensor_height_mm"),TEXT("传感器高"));
            Physical(TEXT("focal_length_mm"),TEXT("镜头焦距"));
        }
        else
        {
            FTransform Extrinsic;
            if (Section && FFarmLocalRig::Decode(Section,TEXT("T_fcu_camera"),true,Extrinsic))
                PoseFields(Extrinsic,TEXT("algo"),TEXT("算法外参"));
        }
    }
    else if (Page == Exposure)
    {
        auto Setting = [&](const FString& Key,const FString& Label, const FString& Unit,double Step,
                           double Min,double Max,bool bInteger=false)
        {
            Numeric(Key,Label,Number(Camera,Key,Number(Lens,Key)),Unit,Step,Min,Max,bInteger).bInherited =
                !Camera->HasField(Key);
        };
        Setting(TEXT("exposure_us"),TEXT("曝光时间"),TEXT("μs"),100,.001,1.e6/FPS);
        Numeric(TEXT("reference_ev"),TEXT("基准曝光"),Number(Camera,TEXT("reference_ev"),
            Number(Lens,TEXT("reference_ev"),FFarmCamera().ReferenceEV)),TEXT("EV"),.1,-30,30).bInherited = !Camera->HasField(TEXT("reference_ev"));
        Setting(TEXT("gain"),TEXT("增益"),TEXT("×"),.1,.001,1.e4);
        Setting(TEXT("white_balance_k"),TEXT("白平衡"),TEXT("K"),100,1,20000);
        Setting(TEXT("aperture"),TEXT("光圈，0 关闭景深"),TEXT("f"),.1,0,128);
        Setting(TEXT("focus_m"),TEXT("对焦距离"),TEXT("m"),.1,.001,1.e4);
        Setting(TEXT("fps"),TEXT("曝光频率"),TEXT("Hz"),1,.01,1000);
        Numeric(TEXT("phase_ns"),TEXT("同步相位"),Number(Camera,TEXT("phase_ns")),TEXT("ns"),1000,0,1.e9/FPS,true);
        String(TEXT("sync_group"),TEXT("同步组"),Text(Camera,TEXT("sync_group")));
        String(TEXT("output_mode"),TEXT("畸变输出"),Text(Camera,TEXT("output_mode"),Text(Lens,TEXT("output_mode"))),
               {TEXT("rectified"),TEXT("raw")}).bInherited = !Camera->HasField(TEXT("output_mode"));
        Setting(TEXT("jpeg_quality"),TEXT("JPEG 质量"),TEXT(""),1,1,100,true);
        const auto Size = Region(Camera,Lens,false), Crop = Region(Camera,Lens,true);
        Numeric(TEXT("size0"),TEXT("输出宽"),Cell(Size,0),TEXT("px"),8,1,32766,true);
        Numeric(TEXT("size1"),TEXT("输出高"),Cell(Size,1),TEXT("px"),8,1,32766,true);
        Numeric(TEXT("crop0"),TEXT("裁切左距"),Cell(Crop,0),TEXT("px"),1,0,Number(Lens,TEXT("width"))-Cell(Crop,2),true);
        Numeric(TEXT("crop1"),TEXT("裁切上距"),Cell(Crop,1),TEXT("px"),1,0,Number(Lens,TEXT("height"))-Cell(Crop,3),true);
        Numeric(TEXT("crop2"),TEXT("裁切宽"),Cell(Crop,2),TEXT("px"),8,1,Number(Lens,TEXT("width"))-Cell(Crop,0),true);
        Numeric(TEXT("crop3"),TEXT("裁切高"),Cell(Crop,3),TEXT("px"),8,1,Number(Lens,TEXT("height"))-Cell(Crop,1),true);
    }
    else if (Page == Output)
    {
        Obj Outputs = Child(Camera,TEXT("outputs"));
        ToggleField(TEXT("outputs.preview"),TEXT("本地预览"),Flag(Outputs,TEXT("preview")));
        ToggleField(TEXT("outputs.snapshot"),TEXT("任务抓拍"),Flag(Outputs,TEXT("snapshot"),false));
        ToggleField(TEXT("outputs.record"),TEXT("录像"),Flag(Outputs,TEXT("record"),false));
        ToggleField(TEXT("outputs.ros"),TEXT("ROS 2"),Flag(Outputs,TEXT("ros"),false));
        ToggleField(TEXT("outputs.stream"),TEXT("视频流"),Flag(Outputs,TEXT("stream"),false));
        String(TEXT("outputs.codec"),TEXT("视频编码"),Text(Outputs,TEXT("codec")), {TEXT("h264"),TEXT("h265")});
        Numeric(TEXT("outputs.bitrate_bps"),TEXT("目标码率"),Number(Outputs,TEXT("bitrate_bps")),TEXT("bps"),
                100000,1,2147483647.,true);
        String(TEXT("outputs.path"),TEXT("相对路径"),Text(Outputs,TEXT("path")));
    }
    else if (Page == Fault)
    {
        Obj Effects = Child(Camera,TEXT("effects"));
        Numeric(TEXT("seed"),TEXT("误差种子"),Number(Camera,TEXT("seed")),TEXT(""),1,0,2147483647.,true);
        Numeric(TEXT("effects.noise_std"),TEXT("噪声标准差"),Number(Effects,TEXT("noise_std")),TEXT(""),.1,0,255);
        Numeric(TEXT("effects.rolling_shutter_s"),TEXT("滚动快门读出"),1000*Number(Effects,TEXT("rolling_shutter_s")),
                TEXT("ms"),.1,0,1000/FPS);
        Numeric(TEXT("effects.delay_s"),TEXT("固定延迟"),1000*Number(Effects,TEXT("delay_s")),TEXT("ms"),1,0,1.e6);
        Numeric(TEXT("effects.jitter_s"),TEXT("延迟抖动"),1000*Number(Effects,TEXT("jitter_s")),TEXT("ms"),1,0,1.e6);
        Numeric(TEXT("effects.drop"),TEXT("丢帧概率"),100*Number(Effects,TEXT("drop")),TEXT("%"),.1,0,100);
        FTransform Offset = FTransform::Identity;
        if (Support->HasField(TEXT("T_install_error")))
            FFarmLocalRig::Decode(Support,TEXT("T_install_error"),false,Offset);
        PoseFields(Offset,TEXT("bias"),TEXT("安装偏差"));
    }
    return Out;
}


bool FFarmRigEdit::Set(const FFarmRigField& Field, const FString& Input, FString& Error)
{
    Obj Camera = Instance(Selected), Lens = Profile(Selected), Support = Mount(Selected);
    if (!Camera || !Lens || !Support) return false;
    const FString& Key = Field.Key;
    const FString Value = Input.TrimStartAndEnd();
    double V = 0;
    if (Field.Step > 0)
    {
        if (!Parse(Value,V) || V < Field.Min - 1.e-10 || V > Field.Max + 1.e-10 ||
            (Field.bInteger && FMath::RoundToDouble(V) != V))
        {
            Error = Field.Label + (Field.bInteger ? TEXT(" 请输入整数  ") : TEXT(" 范围  ")) +
                Scalar(Field.Min) + TEXT(" 至 ") + Scalar(Field.Max) + TEXT(" ") + Field.Unit;
            return false;
        }
        V = FMath::Clamp(V,Field.Min,Field.Max);
    }
    else if (!Field.Choices.IsEmpty() && !Field.Choices.Contains(Value))
    {
        Error = TEXT("选项已更新，请重新选择");
        return false;
    }
    else if (Key == TEXT("outputs.path"))
    {
        if (Value.IsEmpty() || !FPaths::IsRelative(Value) || Value.Contains(TEXT("..")) ||
            Value.Contains(TEXT(":")) || Value.Contains(TEXT("\\")))
        {
            Error = TEXT("请使用相对路径，可包含 {camera_id}");
            return false;
        }
    }
    else if (Field.Choices.IsEmpty() && !SafeId(Value))
    {
        Error = TEXT("ID 仅支持 1 至 64 个英文字母、数字、下划线或短横线");
        return false;
    }
    if (Key == TEXT("camera_id") && Find(Value) != INDEX_NONE && Find(Value) != Selected)
    {
        Error = TEXT("相机 ID 重复  ") + Value;
        return false;
    }
    if (Key == TEXT("required") && Value == TEXT("开启") && !Enabled(Selected))
    {
        Error = TEXT("请先启用此相机，再设置任务必需");
        return false;
    }
    if (Value == Field.Value) return true;
    Begin();
    const int32 I = Key.IsEmpty() ? 0 : Key[Key.Len()-1] - '0';
    const FString Prefix = Key.Left(4);
    if (Prefix == TEXT("pose") || Prefix == TEXT("base") || Prefix == TEXT("bias") || Prefix == TEXT("algo"))
    {
        const bool bMount = Prefix == TEXT("base");
        FTransform Pose = FTransform::Identity;
        if (Prefix == TEXT("bias"))
        {
            if (Support->HasField(TEXT("T_install_error")))
                FFarmLocalRig::Decode(Support,TEXT("T_install_error"),false,Pose);
        }
        else if (Prefix == TEXT("algo"))
            FFarmLocalRig::Decode(Child(Camera,TEXT("algorithm")),TEXT("T_fcu_camera"),true,Pose);
        else Pose = Local(bMount);
        if (I < 3)
        {
            FVector P = Pose.GetTranslation();
            P[I] = V * (I == 1 ? -.1 : .1);
            Pose.SetTranslation(P);
        }
        else
        {
            FRotator A = Pose.Rotator();
            if (I == 3) A.Roll = V;
            else if (I == 4) A.Pitch = V;
            else A.Yaw = -V;
            Pose.SetRotation(A.Quaternion());
        }
        if (Prefix == TEXT("bias") || Prefix == TEXT("algo"))
        {
            const bool bBias = Prefix == TEXT("bias");
            PutPose(bBias ? Support : EditChild(Camera,TEXT("algorithm")),Pose,bBias,
                bBias ? TEXT("T_install_error") : TEXT("T_fcu_camera"));
        }
        else SetLocal(Pose,bMount);
    }
    else if (Prefix == TEXT("home") || Key.StartsWith(TEXT("limit")))
    {
        Obj JointData = EditChild(Support,TEXT("joint"));
        if (Prefix == TEXT("home"))
        {
            Arr A = Items(JointData,TEXT("home_rad"));
            if (A.Num() != 2) A = {Num(0),Num(0)};
            A[I] = Num(FMath::DegreesToRadians(V));
            JointData->SetArrayField(TEXT("home_rad"),MoveTemp(A));
        }
        else
        {
            Arr Limits = Items(JointData,TEXT("limits_rad"));
            if (Limits.Num() != 2)
                Limits = {MakeShared<FJsonValueArray>(Arr{Num(-UE_DOUBLE_PI),Num(UE_DOUBLE_PI)}),
                          MakeShared<FJsonValueArray>(Arr{Num(-UE_DOUBLE_PI),Num(UE_DOUBLE_PI)})};
            ReplaceCell(Limits,I/2,I%2,FMath::DegreesToRadians(V));
            JointData->SetArrayField(TEXT("limits_rad"),MoveTemp(Limits));
        }
    }
    else if (Key == TEXT("joint.mode"))
    {
        if (Value == TEXT("fixed")) Support->RemoveField(TEXT("joint"));
        else
        {
            Obj JointData = EditChild(Support,TEXT("joint"));
            if (!JointData->HasField(TEXT("limits_rad")))
            {
                Arr Limits;
                for (int32 Axis = 0; Axis < 2; ++Axis)
                    Limits.Add(MakeShared<FJsonValueArray>(Arr{Num(-UE_DOUBLE_PI/6),Num(UE_DOUBLE_PI/6)}));
                JointData->SetArrayField(TEXT("limits_rad"),MoveTemp(Limits));
                JointData->SetNumberField(TEXT("max_rate_rad_s"),UE_DOUBLE_PI);
                JointData->SetNumberField(TEXT("response_s"),.04);
                JointData->SetNumberField(TEXT("stabilization"),.9);
            }
            JointData->SetStringField(TEXT("mode"),Value);
        }
    }
    else if (Key.StartsWith(TEXT("joint.")))
    {
        if (Key == TEXT("joint.response_s")) V /= 1000.;
        if (Key == TEXT("joint.max_rate_rad_s")) V = FMath::DegreesToRadians(V);
        EditChild(Support,TEXT("joint"))->SetNumberField(Key.Mid(6),V);
    }
    else if (Key == TEXT("parent_id")) AssignParent(Root,Support,Value);
    else if (Key == TEXT("rig_id")) Root->SetStringField(Key,Value);
    else if (Key.EndsWith(TEXT("_mm")))
    {
        // Dimensions belong to a profile in v1. Derive a private profile so a
        // change to one lens does not affect another instance of the model.
        const FString Name = Text(Lens,TEXT("profile_id"));
        const auto Uses = Ids(Root,TEXT("instances"),TEXT("profile_id"));
        if (ById(Reference,TEXT("profiles"),TEXT("profile_id"),Name) || Uses.FilterByPredicate(
                [&](const FString& Use){return Use == Name;}).Num() > 1)
        {
            Lens = Clone(Lens);
            const FString NewId = Unique(TEXT("lens"),Profiles());
            Lens->SetStringField(TEXT("profile_id"),NewId);
            Camera->SetStringField(TEXT("profile_id"),NewId);
            Lens->SetArrayField(TEXT("K"),DefaultK(Lens));
            Arr List = Items(Root,TEXT("profiles"));
            List.Add(MakeShared<FJsonValueObject>(Lens));
            Root->SetArrayField(TEXT("profiles"),MoveTemp(List));
        }
        Lens->SetNumberField(Key,V);
    }
    else if (Key == TEXT("hfov_deg"))
    {
        Arr K = Intrinsics(Camera,Lens,false,true);
        const double Fx = Number(Lens,TEXT("width"))/(2*FMath::Tan(FMath::DegreesToRadians(.5*V)));
        ReplaceCell(K,1,1,Fx*Cell(Row(K,1),1)/Cell(Row(K,0),0));
        ReplaceCell(K,0,0,Fx);
        EditChild(Camera,TEXT("physical"))->SetArrayField(TEXT("K"),MoveTemp(K));
    }
    else if (Key.Len() == 3 && (Key[0] == 'p' || Key[0] == 'a'))
    {
        const bool bAlgorithm = Key[0] == 'a', bK = Key[1] != 'd';
        Arr A = Intrinsics(Camera,Lens,bAlgorithm,bK);
        if (bK)
        {
            const int32 R = Key[2] == 'x' ? 0 : 1;
            ReplaceCell(A,R,Key[1] == 'f' ? R : 2,V);
        }
        else A[I] = Num(V);
        EditChild(Camera,bAlgorithm ? TEXT("algorithm") : TEXT("physical"))->SetArrayField(
            bK ? TEXT("K") : TEXT("D"),MoveTemp(A));
    }
    else if (Prefix == TEXT("crop") || Prefix == TEXT("size"))
    {
        const bool bCrop = Prefix == TEXT("crop");
        Arr Values = Region(Camera,Lens,bCrop);
        Values[I] = Num(V);
        Camera->SetArrayField(bCrop ? TEXT("crop") : TEXT("output_size"),MoveTemp(Values));
    }
    else if (Key.StartsWith(TEXT("effects.")))
    {
        if (Field.Unit == TEXT("ms")) V /= 1000.;
        if (Field.Unit == TEXT("%")) V /= 100.;
        EditChild(Camera,TEXT("effects"))->SetNumberField(Key.Mid(8),V);
    }
    else
    {
        Obj Destination = Camera;
        FString Name = Key;
        if (Name.RemoveFromStart(TEXT("outputs."))) Destination = EditChild(Camera,TEXT("outputs"));
        if (Field.bToggle) Destination->SetBoolField(Name,Value == TEXT("开启"));
        else if (Field.Step > 0) Destination->SetNumberField(Name,V);
        else Destination->SetStringField(Name,Value);
        if (Key == TEXT("profile_id"))
            for (const TCHAR* Override : {TEXT("physical"),TEXT("algorithm"),TEXT("crop"),TEXT("output_size")})
                Camera->RemoveField(Override);
    }
    return true;
}

void FFarmRigEdit::Reset(EPage Page)
{
    Obj Camera = Instance(Selected), Support = Mount(Selected);
    if (!Camera || !Support) return;
    Begin();
    if (Page == Exposure)
        for (const TCHAR* Key : {TEXT("exposure_us"), TEXT("reference_ev"), TEXT("gain"), TEXT("white_balance_k"), TEXT("aperture"),
               TEXT("focus_m"), TEXT("fps"), TEXT("output_mode"), TEXT("jpeg_quality"), TEXT("crop"), TEXT("output_size")})
            Camera->RemoveField(Key);
    else if (Page == Optics) Camera->RemoveField(TEXT("physical"));
    else if (Page == Algorithm) Camera->RemoveField(TEXT("algorithm"));
    else if (Page == Fault)
    {
        Camera->RemoveField(TEXT("effects"));
        Support->RemoveField(TEXT("T_install_error"));
    }
    else
    {
        const bool bSupport = Page == Joint;
        Obj Source = bSupport ? ById(Reference,TEXT("mounts"),TEXT("mount_id"),Parent(Selected))
                             : ById(Reference,TEXT("instances"),TEXT("camera_id"),Id(Selected));
        Obj Destination = bSupport ? Support : Camera;
        if (!Source) return;
        const auto Keys = Page == Output ? TArray<FString>{TEXT("outputs")} : bSupport ?
            TArray<FString>{TEXT("joint"),TEXT("parent_id"),TEXT("T_parent_mount")} :
            TArray<FString>{TEXT("T_mount_camera"),TEXT("mount_id"),TEXT("role"),TEXT("profile_id")};
        for (const auto& Key : Keys)
        {
            if (Val V = Source->TryGetField(Key)) Destination->SetField(Key,FJsonValue::Duplicate(V));
            else Destination->RemoveField(Key);
        }
    }
}
