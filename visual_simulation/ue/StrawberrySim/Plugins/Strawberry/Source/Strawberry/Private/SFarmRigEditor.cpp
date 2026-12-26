// Assembly interaction, native file and calibration exchange, scene preview.
#include "SFarmRigEditor.h"
#include "FarmDistortion.h"
#include "FarmLocalRig.h"
#include "FarmMode.h"
#include "FarmTurntable.h"
#include "Dom/JsonObject.h"
#include "Fonts/CompositeFont.h"
#include "HAL/PlatformApplicationMisc.h"
#include "Input/DragAndDrop.h"
#include "InputCoreTypes.h"

namespace
{
FVector2f RigPointer(const FGeometry& Geometry, const FPointerEvent& Event)
{
    const FVector2f Size(Geometry.GetLocalSize());
    const float S = FMath::Max(.01f,FMath::Min(Size.X/1920.f,Size.Y/1080.f));
    return (FVector2f(Geometry.AbsoluteToLocal(Event.GetScreenSpacePosition())) - .5f*Size) / S + FVector2f(960,540);
}

bool RigLocalJson(FString& Path, const FString& UserFolder)
{
    Path = Path.TrimStartAndEnd().TrimQuotes();
    FPaths::NormalizeFilename(Path);
    if (Path.IsEmpty() || Path.StartsWith(TEXT("//")) || Path.Contains(TEXT("://")) ||
        !FPaths::GetExtension(Path).Equals(TEXT("json"), ESearchCase::IgnoreCase)) return false;
    if (FPaths::IsRelative(Path)) Path = UserFolder / Path;
    return FPaths::CollapseRelativeDirectories(Path);
}

FVector RigAxis(const FTransform& Mount, int32 Index)
{
    const FQuat Q = Mount.GetRotation();
    if (Index == 0) return Q.GetAxisX();
    if (Index == 1) return -Q.GetAxisY();
    return Q.GetAxisZ();
}
}

void SFarmRigEditor::Construct(const FArguments&, FFarmRigEditorArgs In)
{
    Host = MoveTemp(In);
    SetCanTick(false);
    ForceVolatile(true);
    SetCursor(EMouseCursor::Default);
    const FString Folder = FPaths::ProjectContentDir() / TEXT("Explore");
    Fonts = MakeShared<FCompositeFont>(TEXT("Regular"), Folder / TEXT("Regular.otf"),
                                       EFontHinting::Default,EFontLoadingPolicy::LazyLoad);
    Fonts->DefaultTypeface.AppendFont(TEXT("Bold"), Folder / TEXT("Bold.otf"),
                                     EFontHinting::Default,EFontLoadingPolicy::LazyLoad);
    PresetPath = Host.PresetFolder / Host.Aircraft / TEXT("camera_rig.json");
    ActivePath = Host.UserFolder / (TEXT("active-") + Host.Aircraft + TEXT(".json"));
    Host.Anchors.GetKeys(Objects);
    Objects.Sort();
    FString Error;
    if (!Draft.Load(PresetPath, Host.Aircraft, Error, true))
    {
        Validation = TEXT("机型预设不可用  ") + Error;
        return;
    }
    for (int32 I = 0; I < Draft.Count(); ++I)
    {
        Draft.Selected = I;
        FactoryOffsets.Add(Draft.Parent(I), Draft.Local());
    }
    Draft.Selected = 0;
    if (FPaths::FileExists(ActivePath))
    {
        if (Draft.Load(ActivePath,Host.Aircraft,Error,true))
            Notify(TEXT("已自动加载上次应用的装配  ") + FPaths::GetCleanFilename(ActivePath));
        else Notify(TEXT("上次方案读取失败，已保留原文件  ") + Error,true);
    }
    Refresh();
}

void SFarmRigEditor::Detach()
{
    if (bDetached) return;
    bDetached = true;
    if (IsPreviewing() && Host.Preview) Host.Preview(false);
    View = EView::Assembly;
    Host = {};
}

bool SFarmRigEditor::IsPreviewing() const { return View != EView::Assembly; }
void SFarmRigEditor::ShowPreview() { SetView(EView::Grid); }

void SFarmRigEditor::Notify(const FString& Text, bool bError)
{
    Status = Text;
    MessageUntil = FPlatformTime::Seconds() + (bError ? 8 : 4);
    bMessageError = bError;
}

void SFarmRigEditor::Refresh(bool bEdited)
{
    if (bEdited && IsPreviewing()) SetView(EView::Assembly);
    First = FMath::Clamp(First,0,FMath::Max(0,Draft.Count()-ListRows));
    First = FMath::Clamp(First,FMath::Max(0,Draft.Selected-ListRows+1),Draft.Selected);
    Models = Draft.Profiles();
    FirstProfile = FMath::Clamp(FirstProfile,0,FMath::Max(0,Models.Num()-ProfileRows));
    Properties = Draft.Fields(Page,Objects);
    FirstProperty = FMath::Clamp(FirstProperty,0,FMath::Max(0,Properties.Num()-FieldRows));
    Streams.Reset();
    for (int32 I = 0; I < Draft.Count(); ++I)
        if (Draft.HasPreview(I)) Streams.Add(I);
    FirstStream = FMath::Clamp(FirstStream,0,FMath::Max(Streams.Num()-1,0));
    Resolve();
    Inspect();
    Invalidate(EInvalidateWidgetReason::Paint);
}

void SFarmRigEditor::Select(int32 Index)
{
    if (!Draft.Instance(Index)) return;
    Draft.Selected = Index;
    FirstProperty = 0;
    Refresh();
}

const SFarmRigEditor::FCamera* SFarmRigEditor::Camera(int32 Index) const
{
    return Cameras.FindByPredicate([Index](const FCamera& C) {return C.Index == Index;});
}

void SFarmRigEditor::Resolve()
{
    Cameras.Reset();
    Validation.Reset();
    if (!Draft.Count()) return;
    // Resolve the dormant lenses for assembly only. The host receives the
    // original enabled flags and never renders an inactive subscription.
    auto Copy = Draft.Snapshot();
    for (const auto& V : Copy->GetArrayField(TEXT("instances")))
        V->AsObject()->SetBoolField(TEXT("enabled"), true);
    FFarmLocalRig Rig;
    FFarmFrame Neutral;
    Neutral.Position = FVector::ZeroVector;
    TMap<FString,FTransform> Mounts;
    TArray<FFarmCapture> Shots;
    if (!Rig.Load(Copy,Validation) || !Rig.Resolve(Neutral,Host.Anchors,Shots,Validation,&Mounts)) return;
    for (const auto& Shot : Shots)
    {
        const auto& Lens = Shot.Camera;
        const int32 I = Draft.Find(Lens.Id);
        if (I == INDEX_NONE) continue;
        const FString Support = Draft.Parent(I);
        const auto* Parent = Mounts.Find(Support);
        if (!Parent) continue;
        auto& C = Cameras.AddDefaulted_GetRef();
        C.Index = I;
        C.Pose = FTransform(Shot.Rotation, Shot.Position);
        C.Parent = *Parent;
        C.Size = FIntPoint(Lens.Width,Lens.Height);
        C.bExternal = Draft.IsExternal(I);
        auto RayForPixel = [&](double U, double V, FVector& Direction)
        {
            const FVector2D Pixel(U*(Lens.Width-1),V*(Lens.Height-1));
            FVector2D P;
            if (!FFarmDistortion::Unproject(Lens,Pixel,P)) return false;
            Direction = FVector(1,P.X,-P.Y);
            return true;
        };
        // A distorted image can have curved boundaries. Use the exact inverse
        // lens mapping already used to budget the renderer's overscan.
        const int32 Steps = Lens.OutputMode == TEXT("raw") ? 6 : 1;
        bool Usable = true;
        for (int32 K=0; K<4*Steps; ++K)
        {
            const double T = double(K%Steps)/Steps;
            const int32 Edge = K/Steps;
            const double U = Edge==0 ? T : Edge==1 ? 1. : Edge==2 ? 1.-T : 0.;
            const double V = Edge==0 ? 0. : Edge==1 ? T : Edge==2 ? 1. : 1.-T;
            Usable &= RayForPixel(U,V,C.Contour.AddDefaulted_GetRef());
        }
        for (int32 K=0; K<9; ++K)
            Usable &= RayForPixel(.05+.45*(K%3),.05+.45*(K/3),C.Probes[K]);
        if (!Usable) C.Contour.Reset();
    }
    // Each physical housing follows the first camera attached to that mount.
    // Renaming the instance or duplicating its view must not move the model.
    if (Host.Stand)
    {
        Cameras.Sort([](const FCamera& A, const FCamera& B){ return A.Index < B.Index; });
        for (const auto& Offset : FactoryOffsets)
        {
            if (Offset.Key!=TEXT("gimbal") && Offset.Key!=TEXT("gimbal2")) continue;
            const FCamera* Owner = Cameras.FindByPredicate([&](const FCamera& C)
            {
                return !C.bExternal && Draft.Parent(C.Index)==Offset.Key;
            });
            if (Owner) Host.Stand->PosePart(Offset.Key,Offset.Value.Inverse()*Owner->Pose);
        }
    }
    if (Draft.Valid(Validation))
        for (const auto& C : Cameras)
            if (C.Contour.IsEmpty())
            {
                Validation = Draft.Id(C.Index) + TEXT(" 的原始视场无效，请检查焦距与畸变");
                break;
            }
}

void SFarmRigEditor::Inspect()
{
    Proximity.Reset();
    Occlusion.Reset();
    bContact = bBlocked = false;
    const auto* Selected = Camera(Draft.Selected);
    if (!Selected || !Host.Stand || !Host.Stand->Image() || Selected->bExternal) return;
    // Sample opaque studio geometry, including both gimbals. This is a
    // display-only optical clearance check, not the vehicle collision model.
    const FVector Centre = Selected->Pose.GetTranslation();
    const FString Ignore = Draft.Parent(Draft.Selected);
    FString Obstacle;
    bContact = Host.Stand->Intersects(Centre,.35,Obstacle,Ignore);
    for (const auto& Other : Cameras)
        if (!Other.bExternal && Other.Index != Selected->Index &&
            FVector::DistSquared(Centre, Other.Pose.GetTranslation()) < .7*.7)
        {
            Obstacle = Draft.Id(Other.Index);
            bContact = true;
        }
    Proximity = bContact ? TEXT("光心邻域与 ") + Obstacle + TEXT(" 相交") : TEXT("光心 3.5 mm 邻域无相交");
    if (Selected->Contour.IsEmpty()) return;
    int32 Blocked = 0;
    for (const auto& Probe : Selected->Probes)
    {
        const FVector D = Selected->Pose.TransformVectorNoScale(Probe).GetSafeNormal();
        FVector Point;
        FString Name;
        if (Host.Stand->Trace(Centre+.3*D,Centre+100*D,Point,Name,Ignore)) ++Blocked;
    }
    bBlocked = Blocked > 0;
    Occlusion = FString::Printf(TEXT("机身遮挡采样  %d / 9"),Blocked);
}

bool SFarmRigEditor::Project(const FVector& P, FVector2f& Screen) const
{
    FVector2f UV;
    const auto* C = Camera(Draft.Selected);
    const FVector Point = C && C->bExternal ? .1 * (P-C->Parent.GetTranslation()) : P;
    if (!Host.Stand || !Host.Stand->Project(Point,UV)) return false;
    Screen = FVector2f(ImageX+UV.X*ImageW,ImageY+UV.Y*ImageH);
    return true;
}

bool SFarmRigEditor::Ray(FVector2f Screen, FVector& Eye, FVector& Direction) const
{
    if (!Host.Stand || !Host.Stand->Unproject(
        FVector2f((Screen.X-ImageX)/ImageW,(Screen.Y-ImageY)/ImageH),Eye,Direction)) return false;
    const auto* C = Camera(Draft.Selected);
    if (C && C->bExternal) Eye = Eye*10 + C->Parent.GetTranslation();
    return true;
}

void SFarmRigEditor::Place(int32 ProfileIndex, FVector2f Point)
{
    if (!Models.IsValidIndex(ProfileIndex)) return;
    TOptional<FTransform> Pose;
    if (bMoved)
    {
        if (Draft.IsExternal(Draft.Selected))
            return Notify(TEXT("单击型号可将相机加入当前场景支架"),true);
        if (!FSlateRect(ImageX,ImageY,ImageX+ImageW,ImageY+ImageH).ContainsPoint(Point) || IsPreviewing()) return;
        FVector Eye, D, Hit;
        FString Part;
        if (!Ray(Point,Eye,D) || !Host.Stand->Trace(Eye,Eye+300*D,Hit,Part))
            return Notify(TEXT("拖到机体表面安装，或单击型号添加到当前支架"),true);
        FVector P = Hit - D*.6;
        if (bSnap) P = P.GridSnap(.1);
        Pose = FTransform((-D).Rotation(),P);
    }
    Draft.NewCamera(Models[ProfileIndex], Pose);
    Page = FFarmRigEdit::Install;
    FirstProperty = 0;
    Refresh(true);
    Notify(TEXT("已添加 ") + Draft.Id(Draft.Selected) + TEXT("，应用后可预览"));
}

void SFarmRigEditor::DragTo(FVector2f Point, bool bFree)
{
    if (Drag == ECommand::None) return;
    const FVector2f Delta = Point - StartPoint;
    if (!bMoved && Delta.SizeSquared() > 9)
    {
        if (Drag == ECommand::MoveAxis || Drag == ECommand::Origin) Draft.Begin();
        bMoved = true;
    }
    if (!bMoved) return;
    if (Drag == ECommand::Orbit && Host.Stand) Host.Stand->Rotate(Point.X-LastPoint.X,Point.Y-LastPoint.Y);
    else if (Drag == ECommand::MoveAxis || Drag == ECommand::Origin)
    {
        const FCamera* C = Camera(Draft.Selected);
        if (!C) return;
        const FTransform Initial = Original * C->Parent;
        FVector Position = Initial.GetTranslation();
        FTransform NewLocal = Original;
        const bool bQuantize = bSnap && !bFree;
        if (Drag == ECommand::MoveAxis)
        {
            const FVector Axis = RigAxis(C->Parent, DragId);
            if (bRotate)
            {
                double Degrees = .35 * (Delta.X - Delta.Y);
                if (bQuantize) Degrees = FMath::GridSnap(Degrees,1.);
                const FVector LocalAxis = C->Parent.InverseTransformVectorNoScale(Axis);
                NewLocal.SetRotation((FQuat(LocalAxis,-FMath::DegreesToRadians(Degrees)) *
                                      Original.GetRotation()).GetNormalized());
            }
            else
            {
                FVector2f From, To;
                const double ScaleFactor = C->bExternal ? 10. : 1.;
                if (!Project(Position,From) || !Project(Position+ScaleFactor*Axis,To)) return;
                FVector2f Line = To - From;
                if (Line.SizeSquared() < .04f) return;
                const double Cm = ScaleFactor * FVector2f::DotProduct(Line,Delta) / Line.SizeSquared();
                NewLocal.SetTranslation(C->Parent.InverseTransformPosition(Position+Axis*Cm));
            }
        }
        else
        {
            FVector Eye, StartRay, EndRay, Centre, Normal;
            if (!Ray(StartPoint,Eye,StartRay) || !Ray(Point,Eye,EndRay) ||
                !Ray(FVector2f(ImageX+.5f*ImageW,ImageY+.5f*ImageH),Centre,Normal)) return;
            const double Depth = FVector::DotProduct(Position-Eye,Normal);
            auto Intersect = [&](const FVector& D)
            {
                return D * (Depth / FVector::DotProduct(D,Normal));
            };
            NewLocal.SetTranslation(C->Parent.InverseTransformPosition(Position+Intersect(EndRay)-Intersect(StartRay)));
        }
        if (bQuantize && (!bRotate || Drag == ECommand::Origin))
            NewLocal.SetTranslation(NewLocal.GetTranslation().GridSnap(.1));
        Draft.SetLocal(NewLocal);
        Resolve();
        Properties = Draft.Fields(Page,Objects);
    }
    LastPoint = Point;
}

bool SFarmRigEditor::Install(bool bPersist, FString& Error)
{
    if (!Draft.Valid(Error)) return false;
    if (Host.bInScene && Host.Apply && !Host.Apply(Draft.Snapshot(),Error)) return false;
    bInstalled = true;
    if (bPersist && !Draft.Save(ActivePath,true,Error)) return false;
    Draft.MarkApplied();
    return true;
}

void SFarmRigEditor::SetView(EView Target)
{
    if (Target == View) return;
    if (Target != EView::Assembly)
    {
        if (Draft.Changed())
        {
            PendingView = Target;
            return Ask(EPrompt::Apply);
        }
        if (!Host.bInScene)
        {
            if (Host.EnterScene)
            {
                auto Callback = Host.EnterScene;
                Callback();
            }
            else Notify(TEXT("请先进入场景，再打开装配预览"),true);
            return;
        }
        FString Error;
        if (!bInstalled && !Install(false,Error)) return Notify(Error,true);
        if (Streams.IsEmpty()) return Notify(TEXT("先启用相机和本地预览订阅"),true);
        if (!Streams.Contains(Draft.Selected)) Select(Streams[0]);
    }
    const bool bBefore = IsPreviewing();
    View = Target;
    FirstStream = FMath::Max(0,Streams.IndexOfByKey(Draft.Selected))/StreamLimit()*StreamLimit();
    if (bBefore != IsPreviewing() && Host.Preview) Host.Preview(IsPreviewing());
    Focused = INDEX_NONE;
    Zones.Reset();
}

void SFarmRigEditor::Import(const FString& Path, bool bLens)
{
    FString File = Path, Error;
    if (!RigLocalJson(File,Host.UserFolder)) Error = TEXT("请选择本地 JSON 文件");
    else if (bLens ? Draft.ImportLens(File,Page == FFarmRigEdit::Algorithm,Error)
                   : Draft.Load(File,Host.Aircraft,Error))
    {
        Prompt = EPrompt::None;
        FirstProperty = 0;
        Refresh(true);
        Notify(TEXT("已载入副本  ") + FPaths::GetCleanFilename(File));
        return;
    }
    if (Prompt == EPrompt::None) Notify(Error,true);
    else PromptError = Error;
}

void SFarmRigEditor::Ask(EPrompt Kind, FString Initial)
{
    Prompt = Kind;
    PromptError.Reset();
    Input = MoveTemp(Initial);
    Caret = Input.Len();
    bReplace = true;
    Files.Reset();
    FirstFile = 0;
    if (Kind == EPrompt::Import || Kind == EPrompt::Lens)
    {
        IFileManager::Get().FindFiles(Files,*(Host.UserFolder / TEXT("*.json")),true,false);
        Files.Sort();
    }
    else if (Kind == EPrompt::Mount)
    {
        Files = {TEXT("body"),TEXT("world")};
        for (const auto& Name : Objects) Files.AddUnique(Name);
        if (Draft.Instance(Draft.Selected)) Files.AddUnique(Draft.Parent(Draft.Selected));
    }
    Focused = Pressed = INDEX_NONE;
    Zones.Reset();
}

void SFarmRigEditor::Cancel()
{
    Prompt = EPrompt::None;
    PendingView = EView::Assembly;
    PromptError.Reset();
    Focused = Pressed = INDEX_NONE;
    Zones.Reset();
}

void SFarmRigEditor::Confirm()
{
    PromptError.Reset();
    if (Prompt == EPrompt::Import || Prompt == EPrompt::Lens)
        return Import(Input,Prompt == EPrompt::Lens);
    if (Prompt == EPrompt::Value)
    {
        if (!Draft.Set(Editing,Input,PromptError)) return;
        Refresh(true);
    }
    else if (Prompt == EPrompt::Save)
    {
        FString Name = Input.TrimStartAndEnd();
        Name.RemoveFromEnd(TEXT(".json"),ESearchCase::IgnoreCase);
        if (Name.IsEmpty() || Name.Len() > 90 || Name.StartsWith(TEXT("active-")) ||
            Name.StartsWith(TEXT(".")) || Name.Contains(TEXT("..")) || Name != FPaths::MakeValidFileName(Name) ||
            Name.Contains(TEXT("/")) || Name.Contains(TEXT("\\")) || Name.Contains(TEXT(":")))
        {
            PromptError = TEXT("请使用不含路径的方案名称，勿使用 active- 前缀");
            return;
        }
        const FString File = Name + TEXT(".json");
        if (!Draft.Save(Host.UserFolder / File,false,PromptError)) return;
        Notify(TEXT("已另存副本  ") + File +
               (Draft.Changed() ? TEXT("    要在下次启动时自动加载，请应用装配。") : TEXT("")));
    }
    else if (Prompt == EPrompt::Apply)
    {
        if (!Install(true,PromptError)) return;
        Notify(TEXT("已应用装配并保存，下次进入此机型将自动加载"));
        const EView Target = PendingView;
        Cancel();
        if (Target != EView::Assembly) SetView(Target);
        return;
    }
    else if (Prompt == EPrompt::Exit)
    {
        Cancel();
        auto Callback = Host.Close;
        if (Callback) Callback();
        return;
    }
    else if (Prompt == EPrompt::Delete)
    {
        Draft.Remove();
        Refresh(true);
    }
    else if (Prompt == EPrompt::Focal)
    {
        if (!Draft.UseFocalLength(PromptError)) return;
        Refresh(true);
    }
    else if (Prompt == EPrompt::Mount) return;
    Cancel();
}

void SFarmRigEditor::Adjust(int32 Index, int32 Direction)
{
    if (!Properties.IsValidIndex(Index)) return;
    const auto& Field = Properties[Index];
    FString Value;
    if (!Field.Choices.IsEmpty())
    {
        const int32 Count = Field.Choices.Num();
        const int32 I = Field.Choices.IndexOfByKey(Field.Value);
        Value = Field.Choices[(I + Count + (Direction < 0 ? -1 : 1)) % Count];
    }
    else if (Direction && Field.Step > 0)
    {
        const double V = FMath::Clamp(FCString::Atod(*Field.Value) + Direction * Field.Step,Field.Min,Field.Max);
        Value = FString::Printf(TEXT("%.12g"),V);
    }
    else
    {
        Editing = Field;
        return Ask(EPrompt::Value,Field.Value);
    }
    FString Error;
    if (!Draft.Set(Field,Value,Error)) return Notify(Error,true);
    Refresh(true);
}

void SFarmRigEditor::Dispatch(ECommand Cmd, int32 Index, int32 Direction)
{
    if (bDetached) return;
    using C = ECommand;
    switch (Cmd)
    {
    case C::Close:
        if (Prompt != EPrompt::None) return Cancel();
        if (View == EView::Overlay || View == EView::Solo) return SetView(EView::Grid);
        if (IsPreviewing()) return SetView(EView::Assembly);
        if (Draft.Changed()) return Ask(EPrompt::Exit);
        if (Host.Close)
        {
            auto Callback = Host.Close;
            Callback();
        }
        break;
    case C::Undo:
    case C::Redo:
        if (Draft.Undo(Cmd == C::Redo)) Refresh(true);
        break;
    case C::Preset: Import(PresetPath,false); break;
    case C::Reload: Import(FPaths::FileExists(ActivePath) ? ActivePath : PresetPath,false); break;
    case C::Import: Ask(EPrompt::Import); break;
    case C::Save: Ask(EPrompt::Save,Draft.RigId()+TEXT("-")+FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S"))); break;
    case C::Apply:
        PendingView = EView::Assembly;
        Ask(EPrompt::Apply);
        break;
    case C::Rename:
        Editing = {};
        Editing.Key = TEXT("rig_id");
        Editing.Label = TEXT("装配方案 ID");
        Editing.Value = Draft.RigId();
        Ask(EPrompt::Value,Editing.Value);
        break;
    case C::Select:
        if (!Draft.HasPreview(Index) && IsPreviewing()) SetView(EView::Assembly);
        Select(Index);
        break;
    case C::Enable:
        Draft.Toggle(Index);
        Draft.Selected = Index;
        Refresh(true);
        if (!Draft.Enabled(Index)) Notify(TEXT("已停用此路，并取消任务必需标记"));
        break;
    case C::Copy:
        Draft.Copy(Draft.Selected);
        Page = FFarmRigEdit::Install;
        FirstProperty = 0;
        Refresh(true);
        Notify(TEXT("已复制到 ") + Draft.Id(Draft.Selected) + TEXT("，请调整光心或支架"));
        break;
    case C::Delete:
        if (Draft.Count() < 2) return Notify(TEXT("方案内至少要保留一台相机"),true);
        Ask(EPrompt::Delete);
        break;
    case C::Add: bMoved=false; Place(Index,LastPoint); break;
    case C::NewMount: Ask(EPrompt::Mount); break;
    case C::ChooseMount:
        if (!Files.IsValidIndex(Index)) break;
        Draft.NewMount(Files[Index]);
        Page = FFarmRigEdit::Joint;
        FirstProperty = 0;
        Cancel();
        Refresh(true);
        break;
    case C::Field: Adjust(Index,Direction); break;
    case C::Tab:
        Page = FFarmRigEdit::EPage(Index);
        Properties = Draft.Fields(Page,Objects);
        FirstProperty = 0;
        break;
    case C::Reset:
        Draft.Reset(Page);
        Refresh(true);
        break;
    case C::ImportLens: Ask(EPrompt::Lens); break;
    case C::FromFocal: Ask(EPrompt::Focal); break;
    case C::AlgorithmPose:
        if (const auto* Current = Camera(Draft.Selected); Current && !Current->bExternal)
        {
            Draft.SetAlgorithmPose(Current->Pose);
            Refresh(true);
            FirstProperty = FMath::Max(0,Properties.Num()-FieldRows);
            Notify(TEXT("已用当前安装零位生成独立算法外参"));
        }
        break;
    case C::ListScroll:
        First = FMath::Clamp(First+Index,0,FMath::Max(0,Draft.Count()-ListRows));
        break;
    case C::PropertyScroll:
        FirstProperty = FMath::Clamp(FirstProperty+Index,0,FMath::Max(0,Properties.Num()-FieldRows));
        break;
    case C::LibraryScroll:
        FirstProfile = FMath::Clamp(FirstProfile+Index,0,FMath::Max(0,Models.Num()-ProfileRows));
        break;
    case C::FileScroll:
        FirstFile = FMath::Clamp(FirstFile+Index,0,FMath::Max(0,Files.Num()-FileRows));
        break;
    case C::StreamScroll:
        FirstStream = FMath::Clamp(FirstStream+Index*StreamLimit(),0,
            FMath::Max(0,(Streams.Num()-1)/StreamLimit()*StreamLimit()));
        break;
    case C::OpenFile: if (Files.IsValidIndex(Index)) Import(Files[Index],Prompt == EPrompt::Lens); break;
    case C::Rotate: bRotate = !bRotate; break;
    case C::Snap: bSnap = !bSnap; break;
    case C::Focus:
        if (Host.Stand)
        {
            Host.Stand->Reset();
            if (const auto* Selected = Camera(Draft.Selected); Selected && !Selected->bExternal)
            {
                const auto Aim = Selected->Pose.GetRotation().GetAxisX().Rotation();
                Host.Stand->Azimuth = Aim.Yaw + 28;
                Host.Stand->Elevation = FMath::Clamp(float(Aim.Pitch) + 22.f,-80.f,75.f);
                Host.Stand->Distance = 92;
            }
        }
        break;
    case C::ToggleFrustum: bFrustum = !bFrustum; break;
    case C::View: SetView(EView(Index)); break;
    case C::Snapshot:
        if (Host.Snapshot && IsPreviewing())
        {
            FString Message;
            const bool Ok = Host.Snapshot(Draft.Id(Index),Message);
            Notify(Message.IsEmpty() ? (Ok ? TEXT("已抓拍原图") : TEXT("抓拍失败")) : Message,!Ok);
        }
        break;
    case C::Enlarge:
        if (View == EView::Solo) SetView(EView::Grid);
        else { Select(Index); SetView(EView::Solo); }
        break;
    case C::Confirm: Confirm(); break;
    case C::Cancel: Cancel(); break;
    default: break;
    }
}

int32 SFarmRigEditor::At(FVector2f Point) const
{
    for (int32 I = Zones.Num()-1; I >= 0; --I) if (Zones[I].Rect.ContainsPoint(Point)) return I;
    return INDEX_NONE;
}

FReply SFarmRigEditor::OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E)
{
    if (E.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Handled();
    StartPoint = LastPoint = RigPointer(G,E);
    bMoved = false;
    Pressed = Focused = At(StartPoint);
    if (Zones.IsValidIndex(Pressed))
    {
        const auto& Hit = Zones[Pressed];
        if (Hit.Cmd == ECommand::Add || Hit.Cmd == ECommand::Orbit ||
            Hit.Cmd == ECommand::MoveAxis || Hit.Cmd == ECommand::Origin)
        {
            Drag = Hit.Cmd;
            DragId = Hit.Index;
            Original = Draft.Local();
            return FReply::Handled().SetUserFocus(AsShared()).CaptureMouse(AsShared());
        }
    }
    return FReply::Handled().SetUserFocus(AsShared());
}

FReply SFarmRigEditor::OnMouseMove(const FGeometry& G, const FPointerEvent& E)
{
    const auto Point = RigPointer(G,E);
    if (Drag != ECommand::None) DragTo(Point,E.IsShiftDown());
    else if (!E.GetCursorDelta().IsNearlyZero())
    {
        Focused = At(Point);
        SetCursor(Focused == INDEX_NONE ? EMouseCursor::Default : EMouseCursor::Hand);
    }
    return FReply::Handled();
}

FReply SFarmRigEditor::OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E)
{
    if (E.GetEffectingButton() == EKeys::RightMouseButton)
    {
        Dispatch(ECommand::Close);
        return FReply::Handled();
    }
    if (E.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Handled();
    const FVector2f Point = RigPointer(G,E);
    if (Drag != ECommand::None)
    {
        DragTo(Point,E.IsShiftDown());
        if (Drag == ECommand::Add) Place(DragId,Point);
        else if (Drag == ECommand::MoveAxis || Drag == ECommand::Origin) Refresh(bMoved);
        Drag = ECommand::None;
        Pressed = INDEX_NONE;
        return FReply::Handled().ReleaseMouseCapture();
    }
    if (Zones.IsValidIndex(Pressed) && At(Point) == Pressed)
    {
        const FZone Hit = Zones[Pressed];
        const int32 Direction = Hit.Cmd != ECommand::Field ? 0 :
            Point.X > Hit.Rect.Right-36 ? 1 : Point.X < Hit.Rect.Left+36 ? -1 : 0;
        Pressed = INDEX_NONE;
        Dispatch(Hit.Cmd,Hit.Index,Direction);
    }
    Pressed = INDEX_NONE;
    return FReply::Handled();
}

void SFarmRigEditor::OnMouseCaptureLost(const FCaptureLostEvent&)
{
    if ((Drag == ECommand::MoveAxis || Drag == ECommand::Origin) && bMoved) Refresh(true);
    Drag = ECommand::None;
    Pressed = INDEX_NONE;
}

FReply SFarmRigEditor::OnMouseWheel(const FGeometry& G, const FPointerEvent& E)
{
    const FVector2f Point = RigPointer(G,E);
    const int32 D = E.GetWheelDelta() > 0 ? -1 : 1;
    const int32 Hit = At(Point);
    if (Prompt != EPrompt::None) Dispatch(ECommand::FileScroll,D);
    else if (View==EView::Solo && !Streams.IsEmpty())
    {
        Select(Streams[(Streams.IndexOfByKey(Draft.Selected)+Streams.Num()+D)%Streams.Num()]);
    }
    else if (View==EView::Overlay || View==EView::Pair) Dispatch(ECommand::StreamScroll,D);
    else if (Point.X < 380)
        Dispatch(Point.Y > 680 ? ECommand::LibraryScroll : ECommand::ListScroll,D);
    else if (Point.X >= 1360)
    {
        if (E.IsControlDown() && Zones.IsValidIndex(Hit) && Zones[Hit].Cmd == ECommand::Field)
            Dispatch(ECommand::Field,Zones[Hit].Index,-D);
        else Dispatch(ECommand::PropertyScroll,D);
    }
    else if (View==EView::Grid) Dispatch(ECommand::StreamScroll,D);
    else if (!IsPreviewing() && Host.Stand) Host.Stand->Zoom(E.GetWheelDelta());
    return FReply::Handled();
}

void SFarmRigEditor::Insert(FString Value)
{
    if (bReplace) { Input.Reset(); Caret = 0; bReplace = false; }
    Value.ReplaceInline(TEXT("\n"),TEXT(""));
    Value.ReplaceInline(TEXT("\r"),TEXT(""));
    Value = Value.Left(FMath::Max(0,1024-Input.Len()));
    Input.InsertAt(Caret,Value);
    Caret += Value.Len();
    PromptError.Reset();
}

FReply SFarmRigEditor::OnKeyChar(const FGeometry&, const FCharacterEvent& Event)
{
    if ((Prompt == EPrompt::Value || Prompt == EPrompt::Import || Prompt == EPrompt::Save || Prompt == EPrompt::Lens)
        && !Event.IsControlDown() && Event.GetCharacter() >= 32 && Event.GetCharacter() != 127)
        Insert(FString::Chr(Event.GetCharacter()));
    return FReply::Handled();
}

FReply SFarmRigEditor::OnKeyDown(const FGeometry&, const FKeyEvent& Event)
{
    const FKey Key = Event.GetKey();
    const bool Ctrl = Event.IsControlDown();
    if (Key == EKeys::Escape)
    {
        if (!Event.IsRepeat()) Dispatch(ECommand::Close);
        return FReply::Handled();
    }
    if (Prompt != EPrompt::None)
    {
        if (Key == EKeys::Enter)
        {
            if (!Event.IsRepeat())
            {
                if (Zones.IsValidIndex(Focused))
                {
                    const FZone Target = Zones[Focused];
                    Dispatch(Target.Cmd,Target.Index);
                }
                else Confirm();
            }
        }
        else if (Key == EKeys::Tab && !Zones.IsEmpty())
        {
            const int32 N = Zones.Num();
            if (Focused == INDEX_NONE) Focused = Event.IsShiftDown() ? N-1 : 0;
            else Focused = (Focused+N+(Event.IsShiftDown() ? -1 : 1))%N;
        }
        else if (Ctrl && Key == EKeys::A) bReplace = true;
        else if (Ctrl && Key == EKeys::C) FPlatformApplicationMisc::ClipboardCopy(*Input);
        else if (Ctrl && Key == EKeys::V)
        {
            FString Value;
            FPlatformApplicationMisc::ClipboardPaste(Value);
            Insert(Value);
        }
        else if (Key == EKeys::Left) { bReplace=false; Caret=FMath::Max(0,Caret-1); }
        else if (Key == EKeys::Right) { bReplace=false; Caret=FMath::Min(Input.Len(),Caret+1); }
        else if (Key == EKeys::Home || Key == EKeys::End) { bReplace=false; Caret=Key==EKeys::Home?0:Input.Len(); }
        else if (Key == EKeys::BackSpace || Key == EKeys::Delete)
        {
            if (bReplace) { Input.Reset(); Caret=0; bReplace=false; }
            else if (Key == EKeys::BackSpace && Caret > 0) Input.RemoveAt(--Caret,1);
            else if (Key == EKeys::Delete && Caret < Input.Len()) Input.RemoveAt(Caret,1);
        }
        return FReply::Handled();
    }
    if (Ctrl && Key == EKeys::Z) Dispatch(Event.IsShiftDown() ? ECommand::Redo : ECommand::Undo);
    else if (Ctrl && Key == EKeys::Y) Dispatch(ECommand::Redo);
    else if (Ctrl && Key == EKeys::S) Dispatch(ECommand::Save);
    else if (Ctrl && Key == EKeys::O) Dispatch(ECommand::Import);
    else if (Ctrl && Key == EKeys::D && !Event.IsRepeat()) Dispatch(ECommand::Copy);
    else if (Key == EKeys::Delete) Dispatch(ECommand::Delete);
    else if (Key == EKeys::R) Dispatch(ECommand::Rotate);
    else if (Key == EKeys::F) Dispatch(ECommand::Focus);
    else if (Key == EKeys::P) SetView(IsPreviewing() ? EView::Assembly : EView::Grid);
    else if (Key == EKeys::PageUp || Key == EKeys::PageDown) Dispatch(ECommand::PropertyScroll,Key == EKeys::PageUp ? -FieldRows : FieldRows);
    else if (!Zones.IsEmpty() && (Key == EKeys::Tab || Key == EKeys::Up || Key == EKeys::Down))
        Focused = (Focused+Zones.Num()+((Key == EKeys::Up || Event.IsShiftDown()) ? -1 : 1)) % Zones.Num();
    else if (Zones.IsValidIndex(Focused))
    {
        const FZone Hit = Zones[Focused];
        if (Key == EKeys::Enter && !Event.IsRepeat()) Dispatch(Hit.Cmd,Hit.Index);
        else if (Hit.Cmd == ECommand::Field && (Key == EKeys::Left || Key == EKeys::Right))
            Adjust(Hit.Index,Key == EKeys::Left ? -1 : 1);
    }
    return FReply::Handled();
}

FReply SFarmRigEditor::OnDragOver(const FGeometry&, const FDragDropEvent& Event)
{
    const auto Op = Event.GetOperationAs<FExternalDragOperation>();
    return Op && Op->HasFiles() ? FReply::Handled() : FReply::Unhandled();
}

FReply SFarmRigEditor::OnDrop(const FGeometry&, const FDragDropEvent& Event)
{
    const auto Op = Event.GetOperationAs<FExternalDragOperation>();
    if (!Op || !Op->HasFiles()) return FReply::Unhandled();
    if (Op->GetFiles().Num() == 1) Import(Op->GetFiles()[0],Prompt == EPrompt::Lens);
    else Notify(TEXT("请一次拖入一个装配或标定 JSON"),true);
    return FReply::Handled();
}


// Reuse hit regions, native widgets and files from a fresh acceptance directory.
// No platform cursor events or user settings are changed by the test.
bool SFarmRigEditor::Click(ECommand Cmd, int32 Index)
{
    for (int32 I = 0; I < Zones.Num(); ++I)
    {
        const auto& Hit = Zones[I];
        if (Hit.Cmd != Cmd || Hit.Index != Index) continue;
        const auto& G = GetCachedGeometry();
        const FVector2f Size(G.GetLocalSize());
        const float Scale = FMath::Min(Size.X/1920.f,Size.Y/1080.f);
        const auto Pos = G.LocalToAbsolute(.5f*Size + Scale*(FVector2f(Hit.Rect.GetCenter())-FVector2f(960,540)));
        const FPointerEvent E(0,Pos,Pos,TSet<FKey>{EKeys::LeftMouseButton},
                              EKeys::LeftMouseButton,0,FModifierKeysState());
        if (At(RigPointer(G,E)) != I) return false;
        OnMouseButtonDown(G,E);
        OnMouseButtonUp(G,E);
        return true;
    }
    return false;
}

bool SFarmRigEditor::CheckStep(int32 Step,FString& Error)
{
    FString Output;
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FParse::Param(Cmd,TEXT("ExploreCheck")) || !FParse::Param(Cmd,TEXT("RenderOffscreen")) ||
        !FParse::Value(Cmd,TEXT("FarmOutput="),Output) ||
        !FPaths::IsUnderDirectory(FPaths::ConvertRelativePathToFull(Host.UserFolder),FPaths::ConvertRelativePathToFull(Output)))
    {
        Error = TEXT("Rig check requires a private FarmOutput/Rigs test folder");
        return false;
    }
    using C = ECommand;
    auto ClickView = [&](EView Target)
    {
        return Click(C::View,int32(Target)) && View == Target;
    };
    auto CheckTiles = [&](int32 Count, bool bSave)
    {
        if (!Host.Tile || !Host.Snapshot || Count != Streams.Num()) return false;
        TSet<const UObject*> Targets;
        for (int32 I : Streams)
        {
            const FString Id = Draft.Id(I);
            const auto Tile = Host.Tile(Id);
            if (!Tile.Image || !Tile.Image->GetResourceObject()) return false;
            Targets.Add(Tile.Image->GetResourceObject());
            if (bSave && !Host.Snapshot(Id,Error)) return false;
        }
        return Targets.Num() == Count;
    };
    bool Ok = true;
    switch (Step)
    {
    case 0:
    {
        CheckBaseline = Host.Aircraft == TEXT("04") ? 3 : 2;
        CheckRightId = Host.Aircraft == TEXT("04") ? TEXT("gimbal_right") : TEXT("gimbal");
        CheckFile = TEXT("check-") + Host.Aircraft + TEXT("-") + FGuid::NewGuid().ToString().Left(8);
        Ok = Host.bInScene && Click(C::Preset) && Draft.Count()==CheckBaseline && Validation.IsEmpty();
        if (!Ok) break;
        // Matrix round trips use optical axes and independent keyed copies.
        FFarmRigEdit Test;
        Ok = Test.Load(PresetPath,Host.Aircraft,Error,true);
        if (!Ok) break;
        for (int32 Index=0; Index<Test.Count(); ++Index)
        {
            Test.Selected = Index;
            const FTransform Expected = Test.Local();
            Test.SetLocal(Expected);
            Ok &= Test.Local().Equals(Expected,1.e-7);
            const FTransform Base = Test.Local(true);
            Test.SetLocal(Base,true);
            Ok &= Test.Local(true).Equals(Base,1.e-7);
        }
        Test.Copy(Test.Selected);
        const FString CopyId = Test.Id(Test.Selected);
        Ok &= Test.Count() == CheckBaseline+1 && Test.Find(CopyId)==CheckBaseline;
        Test.Toggle(Test.Selected);
        Ok &= !Test.Enabled(Test.Selected) && Test.Enabled(0) && Test.Undo(false) && Test.Enabled(Test.Selected);
        auto Rows = Test.Fields(FFarmRigEdit::Install,Objects);
        FString Rejection;
        Ok &= !Rows.IsEmpty() && !Test.Set(Rows[0],Test.Id(0),Rejection) && !Rejection.IsEmpty();
        Test.Remove();
        Ok &= Test.Count()==CheckBaseline && Test.Valid(Error);
        break;
    }
    case 1: Ok = Click(C::Apply); break;
    case 2: Ok = Click(C::Confirm) && Prompt == EPrompt::None && !Draft.Changed(); break;
    case 3: Ok = ClickView(EView::Grid); break;
    case 4: Ok = CheckTiles(CheckBaseline,true); break;
    case 5: Ok = ClickView(EView::Pair); break;
    case 6: Ok = ClickView(EView::Overlay); break;
    case 7: Ok = ClickView(EView::Assembly); break;
    case 8:
        CheckPoses.Reset();
        for (const auto& Value : Cameras) CheckPoses.Add(Draft.Id(Value.Index),Value.Pose);
        Ok = CheckPoses.Num()==CheckBaseline && Click(C::Select,Draft.Find(CheckRightId)) &&
             Click(C::Tab,FFarmRigEdit::Joint);
        break;
    case 9:
    {
        const int32 Row = Properties.IndexOfByPredicate([](const FFarmRigField& F){return F.Key==TEXT("home0");});
        Ok = Row!=INDEX_NONE && Click(C::Field,Row) && Prompt==EPrompt::Value;
        break;
    }
    case 10:
        Insert(TEXT("12"));
        Ok = Click(C::Confirm) && Prompt==EPrompt::None && Draft.Changed() && Cameras.Num()==CheckBaseline;
        for (const auto& Value : Cameras)
        {
            const FString Id=Draft.Id(Value.Index);
            const auto* OriginalPose=CheckPoses.Find(Id);
            Ok &= OriginalPose && (OriginalPose->Equals(Value.Pose,1.e-6) == (Id != CheckRightId));
        }
        break;
    case 11: Ok = Click(C::Apply); break;
    case 12: Ok = Click(C::Confirm) && Prompt==EPrompt::None; break;
    case 13: Ok = ClickView(EView::Grid); break;
    case 14: Ok = CheckTiles(CheckBaseline,true) && ClickView(EView::Assembly); break;
    case 15: Ok = Click(C::Copy) && Draft.Count()==CheckBaseline+1; break;
    case 16:
        Ok = Click(C::Save) && Prompt==EPrompt::Save;
        break;
    case 17:
        Insert(CheckFile);
        Ok = Click(C::Confirm) && FPaths::FileExists(Host.UserFolder/(CheckFile+TEXT(".json")));
        break;
    case 18: Ok = Click(C::Preset) && Draft.Count()==CheckBaseline; break;
    case 19: Ok = Click(C::Import); break;
    case 20:
        Insert(CheckFile+TEXT(".json"));
        Ok = Click(C::Confirm) && Prompt==EPrompt::None && Draft.Count()==CheckBaseline+1;
        break;
    case 21:
        Ok = Click(C::View,int32(EView::Grid)) && Prompt==EPrompt::Apply;
        break;
    case 22: Ok = Click(C::Confirm) && View==EView::Grid; break;
    case 23:
        Ok = CheckTiles(CheckBaseline+1,true) && ClickView(EView::Assembly);
        break;
    case 24: Ok = Click(C::Preset) && Click(C::Apply); break;
    case 25: Ok = Click(C::Confirm) && Prompt==EPrompt::None && Draft.Count()==CheckBaseline && !Draft.Changed(); break;
    default: Ok = false; break;
    }
    if (!Ok && Error.IsEmpty())
        Error = FString::Printf(TEXT("Rig check %d failed: %s %s %s"),Step,*Validation,*PromptError,*Status);
    return Ok;
}
