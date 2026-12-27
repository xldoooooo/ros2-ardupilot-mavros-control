#include "SFarmMapEditor.h"
#include "FarmMarkings.h"
#include "Fonts/CompositeFont.h"
#include "Framework/Application/SlateApplication.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Layout/SBox.h"

namespace FarmMapUI
{
FVector2f Point(const FGeometry& G, const FPointerEvent& E)
{
    const FVector2f Size(G.GetLocalSize());
    const float S = FMath::Max(.01f, FMath::Min(Size.X / 1920.f, Size.Y / 1080.f));
    return (FVector2f(G.AbsoluteToLocal(E.GetScreenSpacePosition())) - .5f * Size) / S + FVector2f(960, 540);
}

bool ValidName(const FString& Stem)
{
    if (Stem.IsEmpty() || Stem.Len() > 80) return false;
    for (TCHAR C : Stem)
        if (!FChar::IsAlnum(C) && C != '-' && C != '_') return false;
    return true;
}

double DistanceToSegment(FVector2D P, FVector2D A, FVector2D B)
{
    const FVector2D V = B - A;
    const double T = FMath::Clamp(((P - A) | V) / FMath::Max(1.e-10, V.SizeSquared()), 0., 1.);
    return FVector2D::Distance(P, A + V * T);
}
}

void SFarmMapEditor::Construct(const FArguments&, const FString& TemplateDir, const FString& UserDir,
                               const FString& InitialFile)
{
    Templates = TemplateDir;
    Folder = UserDir;
    SetCursor(EMouseCursor::Default);
    ForceVolatile(true);
    const FString Root = FPaths::ProjectContentDir() / TEXT("Explore");
    Fonts = MakeShared<FCompositeFont>(TEXT("Regular"), Root / TEXT("Regular.otf"),
                                       EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
    Fonts->DefaultTypeface.AppendFont(TEXT("Bold"), Root / TEXT("Bold.otf"),
                                      EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
    ChildSlot.HAlign(HAlign_Center).VAlign(VAlign_Center)
    [
        SNew(SBox).WidthOverride(500).HeightOverride(46)
        [
            SAssignNew(Entry, SEditableTextBox)
                .Font(FSlateFontInfo(Fonts, 16, TEXT("Regular")))
                .Visibility(EVisibility::Collapsed)
                .SelectAllTextWhenFocused(true)
                .ClearKeyboardFocusOnCommit(false)
                .MaximumLength(1024)
                .Padding(FMargin(12, 5))
                .OnKeyDownHandler(this, &SFarmMapEditor::EntryKey)
                .OnTextCommitted(this, &SFarmMapEditor::TextCommitted)
        ]
    ];
    ReadLamps(FPaths::GetPath(Templates) / TEXT("site/scene.json"));
    Load(InitialFile.IsEmpty() ? Templates / TEXT("fuyang.json") : InitialFile);
    if (!FFarmMarkings::ReadCells(FPaths::GetPath(Templates), TagCells))
        Notify(TEXT("未找到有效的标签字典，请检查 site/marks.bin"), true);
}

bool SFarmMapEditor::Load(const FString& File, bool bBlank)
{
    FString Error;
    if (!Draft.Open(File, Error))
    {
        DialogError = Error;
        Notify(Error, true);
        return false;
    }
    CurrentFile = File;
    NextFile.Reset();
    CurrentPreset = INDEX_NONE;
    NextPreset = INDEX_NONE;
    for (int32 I=0; I<PresetCount; ++I)
    {
        const auto& Item = Presets[I];
        if (bBlank == (Item.Section == Group::Blank) && FPaths::IsSamePath(File,Templates / Item.File))
        {
            CurrentPreset = I;
            break;
        }
    }
    CustomId.Reset();
    LastRevision = Draft.Map.Revision;
    bDirty = Draft.Map.LoadedDraft;
    if (bBlank)
    {
        Draft.Begin(EFarmMapChange::Structure);
        Draft.Resize(2);
        Draft.Length(6);
        Draft.Map.Tags.Reset();
        Draft.Map.ConfiguredTags.Reset();
        Draft.Map.Lines.Reset();
        Draft.Map.Targets.Reset();
        Draft.Follow(true);
        Draft.Commit();
        bDirty = true;
    }
    Modal = Dialog::None;
    Entry->SetVisibility(EVisibility::Collapsed);
    Tool = EFarmMapKind::None;
    bCompare = false;
    Fit();
    OpenPanel(Draft.Map.Issues.IsEmpty() ? Panel::Layout : Panel::Checks);
    if (CurrentPreset != INDEX_NONE && Presets[CurrentPreset].Section == Group::Replay)
        Notify(TEXT("已载入  ") + FString(Presets[CurrentPreset].Title) + TEXT("。选择「应用与预览」后进入「自动巡检」。"));
    else if (bBlank) Notify(TEXT("请先在西端放置校准 Tag，再添加标线或调整架排。"));
    else Notify(TEXT("已载入  ") + FPaths::GetCleanFilename(File));
    return true;
}

bool SFarmMapEditor::OpenFile(const FString& File)
{
    if (!bDirty) return Load(File);
    NextPreset = INDEX_NONE;
    NextFile = File;
    Show(Dialog::Replace);
    return false;
}

void SFarmMapEditor::OpenPreset(int32 Index, bool Discard)
{
    if (Index < 0 || Index >= PresetCount || !Available[Index]) return;
    if (bDirty && !Discard)
    {
        NextPreset = Index;
        NextFile.Reset();
        Show(Dialog::Replace);
        return;
    }
    const auto& Item = Presets[Index];
    Load(Templates / Item.File, Item.Section == Group::Blank);
}

void SFarmMapEditor::Notify(const FString& Label, bool bFailed)
{
    Message = Label;
    bError = bFailed;
    MessageUntil = FPlatformTime::Seconds() + (bFailed ? 7 : 3.5);
}

FString SFarmMapEditor::Suggested() const
{
    return Draft.Map.Farm + TEXT("-") + FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S"));
}

bool SFarmMapEditor::CanWrite(const FString& File) const
{
    return !Templates.IsEmpty() && !FPaths::IsUnderDirectory(File, Templates);
}

bool SFarmMapEditor::Write(const FString& File, bool bExport, bool bApply)
{
    if (!CanWrite(File)) { DialogError = TEXT("内置布局目录只读，请另存到用户目录"); return false; }
    FFarmMap Saved = Draft.Map;
    Saved.Validate();
    const bool bInvalid = !Saved.Issues.IsEmpty();
    if (bInvalid && (bExport || bApply))
    {
        DialogError = TEXT("仍有错误。请先修复，或另存草稿");
        return false;
    }
    const bool bPresentationOnly = !Draft.PendingPhysical;
    // Decorative edits must not invalidate the physical layout identity.
    if (!bPresentationOnly)
    {
        if (CustomId.IsEmpty())
            CustomId = FString::Printf(TEXT("hz-%s-%d-%s"), *Saved.Farm, Saved.Aisles.Num(),
                                        *FGuid::NewGuid().ToString(EGuidFormats::Digits).Left(10).ToLower());
        Saved.LayoutId = CustomId;
        if (LastRevision < MAX_int32) Saved.Revision = LastRevision + 1;
    }
    if (!Saved.Save(File, DialogError, bInvalid, bPresentationOnly, &Draft.Map.Root)) return false;
    // The just-verified snapshot becomes the baseline for the next save.
    // An older undo state can still reference its own immutable source.
    Draft.PendingPhysical = false;
    Draft.Map.LoadedDraft = bInvalid;
    LastRevision = FMath::Max(LastRevision, Saved.Revision);
    Draft.Map.LayoutId = Saved.LayoutId;
    Draft.Map.Revision = Saved.Revision;
    if (!bPresentationOnly) CurrentPreset = INDEX_NONE;
    if (!bExport)
    {
        CurrentFile = File;
        bDirty = false;
    }
    Notify((bExport ? TEXT("已导出  ") : bInvalid ? TEXT("已保存草稿  ") : TEXT("已另存  ")) + FPaths::GetCleanFilename(File));
    if (bApply) { bDone = true; Result = File; }
    return true;
}

bool SFarmMapEditor::ConsumeResult(FString& AppliedPath)
{
    if (!bDone) return false;
    AppliedPath = Result;
    bDone = false;
    return true;
}

void SFarmMapEditor::Show(Dialog Which, const FString& Initial)
{
    Modal = Which;
    DialogError.Reset();
    Focus = Pressed = INDEX_NONE;
    Zones.Reset();
    if (Which == Dialog::Templates)
    {
        NextPreset = INDEX_NONE;
        for (int32 I=0; I<PresetCount; ++I)
            Available[I] = FPaths::FileExists(Templates / Presets[I].File);
    }
    if (Which == Dialog::Library)
    {
        Library.Reset();
        FileFirst = 0;
        for (const FString& Dir : {Folder, Folder / TEXT("Export")})
        {
            TArray<FString> Found;
            IFileManager::Get().FindFiles(Found, *(Dir / TEXT("*.json")), true, false);
            for (const FString& Name : Found) Library.Add(Dir / Name);
        }
        Library.Sort([](const FString& A, const FString& B)
        {
            return IFileManager::Get().GetTimeStamp(*A) > IFileManager::Get().GetTimeStamp(*B);
        });
    }
    const bool Editing = Which == Dialog::Value || Which == Dialog::Save ||
                         Which == Dialog::Export || Which == Dialog::Path;
    Entry->SetVisibility(Editing ? EVisibility::Visible : EVisibility::Collapsed);
    if (Editing)
    {
        Entry->SetText(FText::FromString(Initial));
        FSlateApplication::Get().SetKeyboardFocus(Entry);
        Entry->SelectAllText();
    }
    else FSlateApplication::Get().SetKeyboardFocus(AsShared());
}

FReply SFarmMapEditor::EntryKey(const FGeometry&, const FKeyEvent& Event)
{
    if (Event.GetKey() != EKeys::Escape) return FReply::Unhandled();
    Show(Dialog::None);
    return FReply::Handled();
}

void SFarmMapEditor::TextCommitted(const FText&, ETextCommit::Type How)
{
    if (How == ETextCommit::OnEnter) Accept();
}

void SFarmMapEditor::Accept()
{
    FString Text = Entry->GetText().ToString().TrimStartAndEnd();
    if (Modal == Dialog::Value && Fields.IsValidIndex(EditIndex))
    {
        const auto& F = Fields[EditIndex];
        double V;
        if (!Text.IsNumeric() || !LexTryParseString(V, *Text) || !FMath::IsFinite(V) || V < F.Min || V > F.Max ||
            (F.Step == 1 && FMath::TruncToDouble(V) != V))
        {
            DialogError = FString::Printf(TEXT("请输入 %g 到 %g 之间的%s"), F.Min, F.Max,
                                           F.Step == 1 ? TEXT("整数") : TEXT("数值"));
            return;
        }
        SetField(EditIndex, V);
    }
    else if (Modal == Dialog::Save || Modal == Dialog::Export)
    {
        Text.RemoveFromEnd(TEXT(".json"), ESearchCase::IgnoreCase);
        if (!FarmMapUI::ValidName(Text))
        {
            DialogError = TEXT("名称请使用汉字、字母、数字、短横线或下划线，最多 80 字");
            return;
        }
        const bool Export = Modal == Dialog::Export;
        const FString File = (Export ? Folder / TEXT("Export") : Folder) / (Text + TEXT(".json"));
        if (!Write(File, Export)) return;
    }
    else if (Modal == Dialog::Path)
    {
        Text.TrimQuotesInline();
        FPaths::NormalizeFilename(Text);
        if (!Text.EndsWith(TEXT(".json")) || Text.StartsWith(TEXT("//")) || Text.Contains(TEXT("://")))
        {
            DialogError = TEXT("请输入本地 JSON 文件路径");
            return;
        }
        if (!OpenFile(FPaths::IsRelative(Text) ? Folder / Text : Text)) return;
    }
    else if (Modal == Dialog::Apply)
    {
        if (!Draft.Map.Root || !Draft.Map.Issues.IsEmpty()) return;
        if (bDirty)
        {
            FString Stem = Folder / Suggested();
            if (FPaths::FileExists(Stem + TEXT(".json")))
                Stem += TEXT("-") + FGuid::NewGuid().ToString(EGuidFormats::Digits).Left(8);
            if (!Write(Stem + TEXT(".json"), false, true)) return;
        }
        else { Result = CurrentFile; bDone = true; }
    }
    else if (Modal == Dialog::Replace)
    {
        if (NextPreset != INDEX_NONE) return OpenPreset(NextPreset,true);
        const FString File = NextFile;
        Load(File);
        return;
    }
    else if (Modal == Dialog::Cancel) { Result.Reset(); bDone = true; }
    else if (Modal == Dialog::Delete)
    {
        Draft.Begin(Draft.Scope());
        Draft.Remove();
        Changed();
    }
    Show(Dialog::None);
}

void SFarmMapEditor::Back()
{
    if (Modal == Dialog::Replace) Show(NextPreset != INDEX_NONE ? Dialog::Templates : Dialog::Library);
    else if (Modal != Dialog::None) Show(Dialog::None);
    else if (Tool != EFarmMapKind::None) Tool = EFarmMapKind::None;
    else if (bDirty) Show(Dialog::Cancel);
    else { Result.Reset(); bDone = true; }
}

void SFarmMapEditor::OpenPanel(Panel Which)
{
    Page = Which;
    First = 0;
    Focus = INDEX_NONE;
    BuildFields();
}

void SFarmMapEditor::Select(FFarmMapRef Object, bool bShow)
{
    if (Draft.Pick != Object) KnotIndex = DefectIndex = 0;
    Draft.Pick = Object;
    if (bShow) OpenPanel(Panel::Object);
    else BuildFields();
}

void SFarmMapEditor::Changed()
{
    Draft.Commit();
    bDirty = true;
    BuildFields();
}

void SFarmMapEditor::SetField(int32 Index, double Value)
{
    if (!Fields.IsValidIndex(Index)) return;
    const auto F = Fields[Index];
    if (!F.Set) return;
    if (F.Change != EFarmMapChange::None) Draft.Begin(F.Change);
    F.Set(FMath::Clamp(Value, F.Min, F.Max));
    if (F.Change != EFarmMapChange::None) Changed();
    else BuildFields();
}

void SFarmMapEditor::Scroll(int32 By)
{
    const int32 Count = Page == Panel::Checks ? Draft.Map.Issues.Num() : Fields.Num();
    First = FMath::Clamp(First + By, 0, FMath::Max(0, Count - Rows));
}

void SFarmMapEditor::Fit()
{
    Centre = Draft.Map.Centre({});
    Pixels = FMath::Clamp(FMath::Min((Right - Left - 132) / FMath::Max(1., Draft.Map.East - Draft.Map.West),
                                    (Bottom - Top - 114) / FMath::Max(1., Draft.Map.North - Draft.Map.South)), 2., 720.);
}

void SFarmMapEditor::Zoom(double Factor, FVector2f Pivot)
{
    const auto Before = World(Pivot);
    Pixels = FMath::Clamp(Pixels * Factor, 2., 2500.);
    Centre += Before - World(Pivot);
}

FVector2D SFarmMapEditor::World(FVector2f Point) const
{
    return Centre + FVector2D(Point.X - MidX, MidY - Point.Y) / Pixels;
}

FVector2f SFarmMapEditor::Screen(FVector2D Point) const
{
    return {float(MidX + (Point.X - Centre.X) * Pixels), float(MidY - (Point.Y - Centre.Y) * Pixels)};
}

FFarmMapRef SFarmMapEditor::At(FVector2f Point, int32& OutHandle) const
{
    using K = EFarmMapKind;
    OutHandle = INDEX_NONE;
    if (Point.X < Left || Point.X > Right || Point.Y < Top || Point.Y > Bottom) return {};
    const auto P = World(Point);
    const auto& M = Draft.Map;
    // Tape endpoints and the calibration print can be only a few pixels
    // apart in the overview. Give the nearest centre the overlapping pixels.
    double Closest = UE_DOUBLE_BIG_NUMBER;
    FFarmMapRef Hit;
    if (Draft.Pick.Kind == K::Line && M.Has(Draft.Pick))
    {
        const auto& L = M.Lines[Draft.Pick.Index];
        const auto XY = P - M.Anchor(L.Anchor);
        for (int32 I = 0; I < L.Knots.Num() + 2; ++I)
        {
            const auto V = I == 0 ? L.Start : I == 1 ? L.End : L.Knots[I-2];
            const double Dist = FVector2D::Distance(XY, V);
            if (Dist < 12 / Pixels && Dist < Closest)
            {
                Closest = Dist;
                OutHandle = I;
                Hit = Draft.Pick;
            }
        }
    }
    for (int32 I = M.Tags.Num() - 1; I >= 0; --I)
    {
        const auto& T = M.Tags[I];
        const double Dist = FVector2D::Distance(P, M.World(T));
        if (Dist <= FMath::Max(T.Size * .8, 11 / Pixels) && Dist < Closest)
        {
            Closest = Dist;
            OutHandle = INDEX_NONE;
            Hit = {K::Tag, I};
        }
    }
    if (Hit.Kind != K::None) return Hit;
    for (int32 I = 0; I < M.Derived.Num(); ++I)
        if (FVector2D::Distance(P, M.World(M.Derived[I])) <= FMath::Max(.04, 10 / Pixels)) return {K::Target, I};
    if (M.Radius > 0 && FVector2D::Distance(P, M.Pad) <= M.Radius) return {K::Pad, 0};
    for (int32 I = M.Lines.Num() - 1; I >= 0; --I)
    {
        const auto& L = M.Lines[I];
        const auto Path = L.Path(M.Anchor(L.Anchor));
        for (int32 J = 1; J < Path.Num(); ++J)
            if (FarmMapUI::DistanceToSegment(P, Path[J-1], Path[J]) < L.Width / 2 + 5 / Pixels) return {K::Line, I};
    }
    for (int32 I = M.Racks.Num() - 1; I >= 0; --I)
    {
        const auto& R = M.Racks[I];
        const auto Local = (P - FVector2D(R.X, R.Y)).GetRotated(-R.Yaw);
        if (Local.X >= 0 && Local.X <= R.Length() && FMath::Abs(Local.Y) <= R.Depth / 2) return {K::Rack, I};
    }
    for (int32 I = 0; I < M.Aisles.Num(); ++I)
    {
        const auto& A = M.Aisles[I];
        if (P.X >= A.West && P.X <= A.East && FMath::Abs(P.Y - A.Y) <= A.Width / 2) return {K::Aisle, I};
    }
    return {};
}

int32 SFarmMapEditor::ButtonAt(FVector2f Point) const
{
    for (int32 I = Zones.Num() - 1; I >= 0; --I)
        if (Zones[I].Bounds.ContainsPoint(Point)) return I;
    return INDEX_NONE;
}

void SFarmMapEditor::Do(Command Action, int32 Index)
{
    MessageUntil = 0;
    using C = Command;
    using K = EFarmMapKind;
    const auto Pick = Draft.Pick;
    auto& M = Draft.Map;
    const bool Valid = M.Has(Pick);
    switch (Action)
    {
    case C::New: return Show(Dialog::Templates);
    case C::Load: return Show(Dialog::Library);
    case C::Save: if (M.Root) Show(Dialog::Save, Suggested()); return;
    case C::Apply: case C::Export:
        if (!M.Root) return OpenPanel(Panel::Checks);
        M.Validate();
        if (!M.Issues.IsEmpty())
        {
            Notify(TEXT("检查未通过，只能另存为草稿。") + M.Issues[0].Message, true);
            return OpenPanel(Panel::Checks);
        }
        if (Action == C::Apply) return Show(Dialog::Apply);
        return Show(Dialog::Export, Suggested());
    case C::Undo: case C::Redo:
        if (Draft.Undo(Action == C::Redo))
        {
            bDirty = true;
            BuildFields();
            Notify(Action == C::Redo ? TEXT("已重做") : TEXT("已撤销"));
        }
        return;
    case C::Cancel: return Back();
    case C::Tab: return OpenPanel(Panel(Index));
    case C::Field: case C::Minus: case C::Plus:
    {
        if (!Fields.IsValidIndex(Index)) return;
        const auto& F = Fields[Index];
        if (!F.Set) return;
        if (Action == C::Field && F.IsNumber())
        {
            EditIndex = Index;
            return Show(Dialog::Value, FString::SanitizeFloat(F.Value, 0));
        }
        const int32 Dir = Action == C::Minus ? -1 : 1;
        return SetField(Index, F.Value + Dir * F.Step);
    }
    case C::Page: return Scroll(Index * Rows);
    case C::Place:
        Tool = Tool == K(Index) ? K::None : K(Index);
        if (Tool != K::None) Notify(TEXT("单击图面放置，Esc 取消"));
        return;
    case C::SelectKind: if (M.Count(K(Index))) Select({K(Index), 0}); return;
    case C::Previous: case C::Next:
        if (Valid)
        {
            const int32 Count = M.Count(Pick.Kind);
            Select({Pick.Kind, (Pick.Index + Count + (Action == C::Previous ? -1 : 1)) % Count}, false);
            if (Pixels > 70) Centre = M.Centre(Draft.Pick);
        }
        return;
    case C::Fit: return Fit();
    case C::Zoom: return Zoom(Index > 0 ? 1.3 : 1 / 1.3, {MidX, MidY});
    case C::ToggleRoute: bShowRoute = !bShowRoute; return;
    case C::Snap:
        Draft.Snap = Draft.Snap == 0 ? .01 : Draft.Snap == .01 ? .05 : Draft.Snap == .05 ? .1 : 0;
        return;
    case C::Copy: case C::Rotate:
        if (!Valid || Pick.Kind == K::Aisle || Pick.Kind == K::Pad || Pick.Kind == K::Target)
            return Notify(TEXT("请选择架排、标线或 Tag。检查点保留计划中的成对编号"));
        Draft.Begin(Draft.Scope());
        if (Action == C::Copy) Draft.Duplicate();
        else Draft.Rotate(90);
        Changed();
        if (Action == C::Copy && Pick != Draft.Pick)
        {
            if (Pick.Kind == K::Rack) Fit();
            Notify(TEXT("已复制    /    ") + M.Name(Draft.Pick));
        }
        return OpenPanel(Panel::Object);
    case C::Remove:
        if (!Valid || Pick.Kind == K::Aisle) return Notify(TEXT("请先选择可删除的对象"));
        if (Pick.Kind == K::Rack && M.Racks.Num() <= 2) return Notify(TEXT("至少保留两排架体"), true);
        return Show(Dialog::Delete);
    case C::Issue:
        if (M.Issues.IsValidIndex(Index))
        {
            const auto Ref = M.Issues[Index].Object;
            Centre = M.Centre(Ref);
            Select(Ref, false);
            Notify(M.Issues[Index].Message, true);
        }
        return;
    case C::Template: return OpenPreset(Index);
    case C::OpenFile: if (Library.IsValidIndex(Index)) OpenFile(Library[Index]); return;
    case C::Path: return Show(Dialog::Path);
    case C::Accept: return Accept();
    case C::Dismiss: return Back();
    case C::LibraryPage:
        FileFirst = FMath::Clamp(FileFirst + Index * FilesPerPage, 0, FMath::Max(0, Library.Num() - FilesPerPage));
        return;
    }
}

void SFarmMapEditor::Drag(FVector2f Point, bool bFree)
{
    if (bPan)
    {
        Centre = StartCentre + FVector2D(Down.X - Point.X, Point.Y - Down.Y) / Pixels;
        return;
    }
    if (!bDrag || (!bDragging && (Point - Down).SizeSquared() < 9)) return;
    if (!bDragging) Draft.Begin(Draft.Scope());
    bDragging = true;
    if (Draft.Pick.Kind == EFarmMapKind::Rack)
    {
        if (!Draft.DragRack(World(Point) - World(Down), bFree))
        {
            Draft.CancelDrag();
            bDragging = false;
            return BuildFields();
        }
    }
    else
    {
        auto XY = Handle < 0 ? StartCentre + World(Point) - World(Down) : World(Point);
        if (!bFree && Draft.Snap > 0) XY = {FMath::GridSnap(XY.X, Draft.Snap), FMath::GridSnap(XY.Y, Draft.Snap)};
        Draft.MoveTo(XY, Handle);
    }
    Draft.Map.Validate();
    BuildFields();
}

FReply SFarmMapEditor::OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E)
{
    if (bDrag || bPan) return FReply::Handled();
    Pointer = Down = FarmMapUI::Point(G, E);
    Pressed = Focus = ButtonAt(Pointer);
    if (Modal == Dialog::None && Focus < 0 && Pointer.X >= Left && Pointer.X <= Right &&
        Pointer.Y >= Top && Pointer.Y <= Bottom && Draft.Map.Root)
    {
        if (E.GetEffectingButton() == EKeys::LeftMouseButton)
        {
            if (Tool != EFarmMapKind::None)
            {
                auto XY = World(Pointer);
                if (Draft.Snap > 0 && !E.IsShiftDown()) XY = {FMath::GridSnap(XY.X, Draft.Snap), FMath::GridSnap(XY.Y, Draft.Snap)};
                Draft.Begin(Tool == EFarmMapKind::Rack ? EFarmMapChange::Structure : EFarmMapChange::Navigation);
                Draft.Place(Tool, XY);
                Tool = EFarmMapKind::None;
                Changed();
                OpenPanel(Panel::Object);
                return FReply::Handled().SetUserFocus(AsShared());
            }
            const auto Object = At(Pointer, Handle);
            Select(Object, Object.Kind != EFarmMapKind::None && Page != Panel::Defects);
            bDrag = Object.Kind != EFarmMapKind::None && Object.Kind != EFarmMapKind::Aisle;
            bPan = Object.Kind == EFarmMapKind::None;
            if (Object.Kind == EFarmMapKind::Tag)
                Notify(Draft.Map.FollowTags ? TEXT("移动 Tag 会同步校准表") : TEXT("独立配置，移动实物不会改动校准表"));
        }
        else if (E.GetEffectingButton() == EKeys::RightMouseButton ||
                 E.GetEffectingButton() == EKeys::MiddleMouseButton) bPan = true;
        StartCentre = bPan ? Centre : Draft.Map.Centre(Draft.Pick);
        if (bPan || bDrag) return FReply::Handled().SetUserFocus(AsShared()).CaptureMouse(AsShared());
    }
    if (E.GetEffectingButton() != EKeys::LeftMouseButton) Pressed = INDEX_NONE;
    return FReply::Handled();
}

FReply SFarmMapEditor::OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E)
{
    if (bDrag && E.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Handled();
    Pointer = FarmMapUI::Point(G, E);
    if (bPan || bDrag)
    {
        Drag(Pointer, E.IsShiftDown());
        if (bDragging) Changed();
        bPan = bDrag = bDragging = false;
        Pressed = Handle = INDEX_NONE;
        return FReply::Handled().ReleaseMouseCapture();
    }
    if (E.GetEffectingButton() == EKeys::LeftMouseButton && Zones.IsValidIndex(Pressed) && ButtonAt(Pointer) == Pressed)
    {
        const auto Hit = Zones[Pressed];
        Do(Hit.Action, Hit.Index);
    }
    Pressed = INDEX_NONE;
    return FReply::Handled();
}

void SFarmMapEditor::CancelDrag()
{
    if (bDragging)
    {
        Draft.CancelDrag();
        BuildFields();
        Notify(TEXT("已取消移动"));
    }
    if (bPan) Centre = StartCentre;
    bPan = bDrag = bDragging = false;
    Pressed = Handle = INDEX_NONE;
}

void SFarmMapEditor::OnMouseCaptureLost(const FCaptureLostEvent&)
{
    CancelDrag();
}

FReply SFarmMapEditor::OnMouseMove(const FGeometry& G, const FPointerEvent& E)
{
    // A hover refresh has no held button. It must not move a captured edit.
    if (bDrag && !E.IsMouseButtonDown(EKeys::LeftMouseButton)) return FReply::Handled();
    Pointer = FarmMapUI::Point(G, E);
    if (bPan || bDrag) Drag(Pointer, E.IsShiftDown());
    else
    {
        int32 Unused;
        Focus = ButtonAt(Pointer);
        Hover = Modal == Dialog::None && Focus < 0 ? At(Pointer, Unused) : FFarmMapRef();
        SetCursor(Focus >= 0 ? EMouseCursor::Hand :
                  (Tool != EFarmMapKind::None ? EMouseCursor::Crosshairs :
                   Hover.Kind != EFarmMapKind::None ? EMouseCursor::GrabHand : EMouseCursor::Default));
    }
    return FReply::Handled();
}

FReply SFarmMapEditor::OnMouseWheel(const FGeometry& G, const FPointerEvent& E)
{
    Pointer = FarmMapUI::Point(G, E);
    const int32 Dir = E.GetWheelDelta() > 0 ? 1 : -1;
    if (Modal == Dialog::Library) Do(Command::LibraryPage, -Dir);
    if (Modal != Dialog::None || bDrag || bPan) return FReply::Handled();
    const int32 I = ButtonAt(Pointer);
    if (Pointer.X > Right)
    {
        if (E.IsControlDown() && Zones.IsValidIndex(I) && Zones[I].Action == Command::Field)
            Do(Dir > 0 ? Command::Plus : Command::Minus, Zones[I].Index);
        else Scroll(-Dir * 3);
    }
    else if (Pointer.Y >= Top && Pointer.Y <= Bottom) Zoom(FMath::Pow(1.16, E.GetWheelDelta()), Pointer);
    return FReply::Handled();
}

FReply SFarmMapEditor::OnKeyDown(const FGeometry&, const FKeyEvent& E)
{
    using C = Command;
    const FKey Key = E.GetKey();
    if ((bDrag || bPan) && Key == EKeys::Escape)
    {
        CancelDrag();
        return FReply::Handled().ReleaseMouseCapture();
    }
    if (bDrag || bPan) return FReply::Handled();
    if (Key == EKeys::Escape) { if (!E.IsRepeat()) Back(); }
    else if (Key == EKeys::Tab && !Zones.IsEmpty())
        Focus = (Focus + Zones.Num() + (E.IsShiftDown() ? -1 : 1)) % Zones.Num();
    else if (Key == EKeys::Enter && !E.IsRepeat())
    {
        if (Zones.IsValidIndex(Focus)) Do(Zones[Focus].Action, Zones[Focus].Index);
        else if (Modal != Dialog::None) Accept();
    }
    else if (Modal == Dialog::None)
    {
        if (E.IsControlDown() && Key == EKeys::Z) Do(E.IsShiftDown() ? C::Redo : C::Undo);
        else if (E.IsControlDown() && Key == EKeys::Y) Do(C::Redo);
        else if (E.IsControlDown() && Key == EKeys::S) Do(E.IsShiftDown() ? C::Export : C::Save);
        else if (E.IsControlDown() && Key == EKeys::O) Do(C::Load);
        else if (E.IsControlDown() && Key == EKeys::N) Do(C::New);
        else if (E.IsControlDown() && Key == EKeys::D && !E.IsRepeat()) Do(C::Copy);
        else if (Key == EKeys::R && !E.IsRepeat()) Do(C::Rotate);
        else if (Key == EKeys::Delete) Do(C::Remove);
        else if (Key == EKeys::Home || Key == EKeys::F) Fit();
        else if (Key == EKeys::PageDown || Key == EKeys::PageUp) Scroll(Key == EKeys::PageDown ? Rows : -Rows);
        else if (Key == EKeys::Left || Key == EKeys::Right || Key == EKeys::Up || Key == EKeys::Down)
        {
            const FVector2D Axis(Key == EKeys::Right ? 1 : Key == EKeys::Left ? -1 : 0,
                                 Key == EKeys::Up ? 1 : Key == EKeys::Down ? -1 : 0);
            if (!Draft.Map.Has(Draft.Pick) || Draft.Pick.Kind == EFarmMapKind::Aisle) Centre += Axis * (25 / Pixels);
            else
            {
                Draft.Begin(Draft.Scope());
                Draft.MoveTo(Draft.Map.Centre(Draft.Pick) + Axis * (E.IsShiftDown() ? .001 : FMath::Max(.01, Draft.Snap)));
                Changed();
            }
        }
    }
    return FReply::Handled();
}
