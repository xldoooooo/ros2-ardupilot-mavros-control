// Invoked only by the explicit offscreen tour, never by an interactive startup.
#include "SFarmMapEditor.h"
#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "UnrealClient.h"
#include "Widgets/Input/SEditableTextBox.h"

namespace FarmMapCheck
{
bool Contract(const FFarmMap& Base)
{
    auto Rejected = [&](auto Change)
    {
        FFarmMap Copy = Base;
        Change(Copy);
        Copy.Validate();
        return !Copy.Issues.IsEmpty();
    };
    if (Base.PointCount != 82 || Base.Derived.Num()!=72 ||
        !Rejected([](auto& A){ A.Pad.X = .25; }) ||
        !Rejected([](auto& A){ A.Racks[0].Pitch = .45; }) ||
        !Rejected([](auto& A){ A.Racks[0].Levels = 5; }) ||
        !Rejected([](auto& A){ A.Racks[0].X += .001; }) ||
        !Rejected([](auto& A){ A.PlantsPerM = 4.5; }) ||
        !Rejected([](auto& A){ A.Display.FruitSet = -.01; }) ||
        !Rejected([](auto& A){ A.Display.BloomRate = 1.01; }) ||
        !Rejected([](auto& A){ A.Display.Ripeness = -.01; }) ||
        !Rejected([](auto& A){ A.Display.LeafAge = 1.01; }) ||
        !Rejected([](auto& A){ A.East = A.Aisles[0].East + 2.3; }) ||
        !Rejected([](auto& A){ A.Aisles[0].WestOpen = false; }) ||
        !Rejected([](auto& A){ A.Tags[0].Centre.Y = .4; A.Tags[0].Yaw = 45; }) ||
        !Rejected([](auto& A){ A.Lines[0].Bend = .495; }) ||
        !Rejected([](auto& A){ A.FollowTags = false; A.ConfiguredTags = A.Tags; A.ConfiguredTags.RemoveAt(0); }) ||
        !Rejected([](auto& A){ A.RouteLevels = {1,1}; }) ||
        !Rejected([](auto& A){ A.HasWaypoints = true; A.Waypoints.AddDefaulted_GetRef().TagId = 586; }) ||
        !Rejected([](auto& A)
        {
            auto& Target = A.Targets.Add_GetRef(A.Derived[0]);
            Target.bCentre = true;
            Target.Centre.X = A.Aisles[0].West;
        })) return false;
    FFarmMap Subset = Base;
    Subset.Racks[0].Levels = 5;
    Subset.RouteLevels = {2,4};
    Subset.Validate();
    if (!Subset.Issues.IsEmpty() || Subset.Derived.Num() != 24 || Subset.Derived[0].Id != 5) return false;

    // Optional fields can be absent in files from the Qt editor. Unknown
    // defect keys and draft-only files must never replace a usable snapshot.
    auto Source = MakeShared<FJsonObject>();
    FJsonObject::Duplicate(Base.Root,Source);
    Source->RemoveField(TEXT("presentation"));
    Source->GetArrayField(TEXT("lines"))[0]->AsObject()->RemoveField(TEXT("width"));
    auto D = MakeShared<FJsonObject>();
    D->SetStringField(TEXT("kind"),TEXT("dust"));
    TArray<TSharedPtr<FJsonValue>> List{MakeShared<FJsonValueObject>(D)};
    Source->GetArrayField(TEXT("tags"))[0]->AsObject()->SetArrayField(TEXT("defects"),MoveTemp(List));
    FString Error;
    FFarmMap Loaded;
    if (!Loaded.ReadDocument(Source,Error) || Loaded.Tags[0].Defects.Num()!=1 ||
        Loaded.Lines[0].Width != .015 || Loaded.Display.FruitSet != .5 || Loaded.Display.BloomRate != .5 ||
        Loaded.Display.Ripeness != .5 || Loaded.Display.LeafAge != .15) return false;
    const auto& Defect = Loaded.Tags[0].Defects[0];
    if (Defect.Seed != 0 || Defect.Strength != 1 || !Defect.Min.IsZero() || Defect.Max != FVector2D(1,1)) return false;
    FFarmMap Probe;
    D->SetNumberField(TEXT("opacity"),1);
    if (Probe.ReadDocument(Source,Error,true)) return false;
    D->RemoveField(TEXT("opacity"));
    Source->SetBoolField(TEXT("draft"),true);
    if (Probe.ReadDocument(Source,Error) || !Probe.ReadDocument(Source,Error,true) || !Probe.LoadedDraft) return false;
    for (const TCHAR* Field : {TEXT("east_x_m"), TEXT("north_y_m"), TEXT("height_m")})
    {
        auto Large = MakeShared<FJsonObject>();
        FJsonObject::Duplicate(Base.Root, Large);
        Large->GetObjectField(TEXT("hall"))->SetNumberField(Field, 3.e10);
        for (bool Draft : {false, true})
            if (Probe.ReadDocument(Large, Error, Draft) || Error.IsEmpty() || Probe.Root != Source) return false;
    }
    auto Tall = MakeShared<FJsonObject>();
    FJsonObject::Duplicate(Base.Root, Tall);
    Tall->GetObjectField(TEXT("hall"))->SetNumberField(TEXT("height_m"), 20.);
    if (!Probe.ReadDocument(Tall, Error) || Probe.Height != 20.) return false;
    UE_LOG(LogTemp, Display, TEXT("MapCheck contract passed: defects, boundaries, clearance, selected levels and routes"));
    return true;
}
}

bool SFarmMapEditor::Click(Command Action, int32 Index)
{
    const auto& G = GetCachedGeometry();
    const FVector2f Size(G.GetLocalSize());
    const float S = FMath::Min(Size.X / 1920.f, Size.Y / 1080.f);
    for (int32 I = 0; I < Zones.Num(); ++I)
    {
        if (Zones[I].Action != Action || Zones[I].Index != Index) continue;
        const FVector2f Point(Zones[I].Bounds.GetCenter());
        if (ButtonAt(Point) != I) return false;
        const auto Pos = G.LocalToAbsolute(.5f * Size + S * (Point - FVector2f(960,540)));
        const TSet<FKey> Buttons{EKeys::LeftMouseButton}, Released;
        OnMouseButtonDown(G, FPointerEvent(0,Pos,Pos,Buttons,EKeys::LeftMouseButton,0,FModifierKeysState()));
        OnMouseButtonUp(G, FPointerEvent(0,Pos,Pos,Released,EKeys::LeftMouseButton,0,FModifierKeysState()));
        return true;
    }
    return false;
}

void SFarmMapEditor::Type(const FString& Value)
{
    Entry->SetText(FText::FromString(Value));
    TextCommitted(Entry->GetText(), ETextCommit::OnEnter);
}

// Keep the original editing tour intact. Exercise preset hit targets after it,
// on both the full distribution and builds with just the two factory inputs.
bool SFarmMapEditor::CheckPreset(int32 Stage, const FString& Output)
{
    using C = Command;
    if (Stage == 0) return Click(C::New) && Modal == Dialog::Templates;
    const int32 I = (Stage-1)/5;
    const int32 Phase = (Stage-1)%5;
    if (I >= PresetCount) return false;
    const auto& Item = Presets[I];
    const FString File = Templates / Item.File;
    const bool Blank = Item.Section == Group::Blank;
    const auto& M = Draft.Map;
    if (Phase == 0)
    {
        if (I == 0) FScreenshotRequest::RequestScreenshot(Output / TEXT("map-templates.png"),true,false);
        else if (!Click(C::New)) return false;
        return Modal == Dialog::Templates;
    }
    if (Phase == 1)
    {
        if (Available[I] != FPaths::FileExists(File)) return false;
        if (!Available[I]) return !Click(C::Template,I) && Click(C::Dismiss);
        if (CanWrite(File) || CanWrite(Templates / TEXT("copy.json")) || !CanWrite(Folder / Item.File) ||
            !FFileHelper::LoadFileToArray(CheckSource,*File)) return false;
        const bool Confirm = bDirty;
        return Click(C::Template,I) && Modal == (Confirm ? Dialog::Replace : Dialog::None);
    }
    if (Available[I])
    {
        if (Phase == 2)
        {
            if (Modal == Dialog::Replace && !Click(C::Accept)) return false;
            if (Modal != Dialog::None || CurrentPreset != I || !FPaths::IsSamePath(CurrentFile,File) ||
                bDirty != Blank || Draft.PendingPhysical != Blank || !M.Root ||
                M.LayoutId != M.Root->GetStringField(TEXT("layout_id")) ||
                M.Revision != M.Root->GetNumberField(TEXT("revision"))) return false;
            if (Blank) return M.Aisles.Num()==1 && M.Tags.IsEmpty() && M.Lines.IsEmpty() && !M.Issues.IsEmpty();
            if (!M.Issues.IsEmpty()) return false;
            if (Item.Section == Group::Replay)
            {
                const bool Occluded = M.Tags.ContainsByPredicate([](const auto& T)
                {
                    return T.Defects.ContainsByPredicate([](const auto& D)
                    {
                        return D.Kind == TEXT("occlusion") && D.Strength > 0;
                    });
                });
                if (M.Aisles.Num()!=3 || Occluded != File.EndsWith(TEXT("three-occluded.json"))) return false;
            }
            return true;
        }
        if (Phase == 3)
        {
            if (!Click(C::Apply)) return false;
            return Blank ? (Page == Panel::Checks && Modal == Dialog::None) : Modal == Dialog::Apply;
        }
        FString Path;
        if (Blank)
        {
            if (ConsumeResult(Path)) return false;
        }
        else if (!Click(C::Accept) || !ConsumeResult(Path) || !FPaths::IsSamePath(Path,File) ||
                 M.LayoutId != M.Root->GetStringField(TEXT("layout_id")) ||
                 M.Revision != M.Root->GetNumberField(TEXT("revision"))) return false;
        TArray<uint8> After;
        if (!FFileHelper::LoadFileToArray(After,*File) || After != CheckSource) return false;
        CheckSource.Empty();
        UE_LOG(LogTemp, Display, TEXT("MapCheck preset=%s blank=%d layout=%s r%d source unchanged"),
               Item.File,Blank,*M.LayoutId,M.Revision);
    }
    if (I == PresetCount-1 && Phase == 4)
    {
        int32 Count = 0;
        for (bool Present : Available) Count += int32(Present);
        UE_LOG(LogTemp, Display, TEXT("MapCheck passed: editing and %d available preset choices"),Count);
    }
    return true;
}

bool SFarmMapEditor::CheckStep(int32 Step, const FString& Output)
{
    if (Step >= BaseChecks) return CheckPreset(Step-BaseChecks,Output);
    using K = EFarmMapKind;
    using C = Command;
    auto& M = Draft.Map;
    auto Shot = [&](const TCHAR* Name)
    {
        FScreenshotRequest::RequestScreenshot(Output / (FString(Name) + TEXT(".png")), true, false);
    };
    auto Pick = [&](FVector2D XY, FFarmMapRef Expected)
    {
        const auto& G = GetCachedGeometry();
        const FVector2f Size(G.GetLocalSize());
        const float S = FMath::Min(Size.X / 1920.f, Size.Y / 1080.f);
        const auto Pos = G.LocalToAbsolute(.5f * Size + S * (Screen(XY) - FVector2f(960,540)));
        const TSet<FKey> Buttons{EKeys::LeftMouseButton}, Released;
        OnMouseButtonDown(G, FPointerEvent(0,Pos,Pos,Buttons,EKeys::LeftMouseButton,0,FModifierKeysState()));
        OnMouseButtonUp(G, FPointerEvent(0,Pos,Pos,Released,EKeys::LeftMouseButton,0,FModifierKeysState()));
        return Draft.Pick == Expected;
    };
    auto Near = [](double A, double B) { return FMath::Abs(A-B) < 1.e-6; };
    const FString Clean = Output / TEXT("three-clean.json");
    const FString Occluded = Output / TEXT("three-occluded.json");
    switch (Step)
    {
    case 0:
        Shot(TEXT("map-default"));
        return M.Root && M.Farm == TEXT("fuyang") && M.Racks.Num()==6 && M.Issues.IsEmpty();
    case 1: return Click(C::Field,0) && Modal==Dialog::Value;
    case 2: Type(TEXT("4")); return M.Racks.Num()==4 && M.Aisles.Num()==3;
    case 3: return Click(C::Field,1) && Modal==Dialog::Value;
    case 4: Type(TEXT("6")); return Near(Draft.Span(),6);
    case 5: return Click(C::Tab,int32(Panel::Inspection));
    case 6: return Click(C::Field,9) && M.Lines.Num()==6 && Near(M.Lines[1].End.X,8.6);
    case 7: return (M.FollowTags || Click(C::Field,0)) && M.FollowTags;
    case 8: return Pick({5.5,.85},{K::Rack,1});
    case 9: return Click(C::Plus,4) && Near(M.Racks[1].Pitch,.51) && Near(M.Racks[2].Pitch,.5);
    case 10: return Pick({1,0},{K::Tag,0});
    case 11: return Click(C::Plus,3);
    case 12: return Click(C::Plus,3) && Near(M.Tags[0].Centre.X,1.02);
    case 13: return Pick({4.875,0},{K::Line,1});
    case 14:
        // Numerical input preserves a 15 mm shift even at the whole-farm zoom.
        SetField(2,.015);
        SetField(4,.015);
        return Near(M.Lines[1].Start.Y,.015) && Near(M.Lines[1].End.Y,.015);
    case 15: return Click(C::Undo) && Near(M.Lines[1].End.Y,0);
    case 16: return Click(C::Redo) && Near(M.Lines[1].End.Y,.015);
    case 17:
        Shot(TEXT("map-three"));
        return M.Issues.IsEmpty() && Write(Clean,true);
    case 18: return Pick({1.02,0},{K::Tag,0});
    case 19: return Click(C::Tab,int32(Panel::Defects));
    case 20: return Click(C::Field,1) && M.Tags[0].Defects.Num()==1;
    case 21:
        SetField(4,23);
        SetField(5,20);
        SetField(6,47);
        SetField(7,54);
        SetField(8,88);
        SetField(9,42);
        Centre = M.World(M.Tags[0]);
        Pixels = 1750;
        return M.Issues.IsEmpty();
    case 22:
        Shot(TEXT("map-occluded"));
        return TagPreviews.Contains(0) && TagPreviews[0].Image.IsValid() && Write(Occluded,true);
    case 23:
    {
        FFarmMap A, B;
        FString Error;
        if (!A.Read(Clean,Error) || !B.Read(Occluded,Error) || A.LayoutId!=B.LayoutId ||
            B.Revision!=A.Revision+1 || A.Aisles.Num()!=3 || !A.FollowTags || !B.FollowTags ||
            A.Tags.Num()!=3 || B.Tags.Num()!=3 || !A.Tags[0].Defects.IsEmpty() ||
            B.Tags[0].Defects.Num()!=1 || !Near(B.Tags[0].Defects[0].Strength,.88) ||
            !Near(B.Lines[1].Start.Y,.015) || !Near(B.Racks[1].Pitch,.51)) return false;
        const auto Source = A.Root->GetObjectField(TEXT("sources"));
        const auto Last = B.Root->GetObjectField(TEXT("sources"))->GetObjectField(TEXT("last_edit"));
        TArray<FString> Edits;
        if (Draft.PendingPhysical ||
            Source->GetStringField(TEXT("length")) != TEXT("synthetic") ||
            Source->GetStringField(TEXT("aisles")) != TEXT("synthetic") ||
            Source->GetStringField(TEXT("pitch")) != TEXT("synthetic") ||
            Source->GetObjectField(TEXT("base"))->GetStringField(TEXT("length")) != TEXT("user_estimate") ||
            Last->GetNumberField(TEXT("revision")) != A.Revision ||
            !Last->TryGetStringArrayField(TEXT("changed"),Edits) || Edits.Num()!=1 || Edits[0] != TEXT("tags"))
            return false;
        FFarmMapDraft DisplayEdit;
        DisplayEdit.Map = B;
        DisplayEdit.Begin(EFarmMapChange::Appearance);
        DisplayEdit.Map.Display.Bees = !B.Display.Bees;
        DisplayEdit.Commit();
        if (DisplayEdit.PendingPhysical || !DisplayEdit.Undo() || DisplayEdit.Map.Display.Bees != B.Display.Bees)
            return false;
        for (int32 I=0; I<4; ++I)
            if (!A.Tags[0].Corner(I).Equals(B.Tags[0].Corner(I),1.e-6)) return false;
        FFarmMap Conflict = A;
        Conflict.Tags[1].Id = Conflict.Tags[0].Id;
        Conflict.Validate();
        if (Conflict.Issues.IsEmpty()) return false;
        FFarmMap Narrow = A;
        Narrow.Racks[1].Y -= .25;
        Narrow.Validate();
        if (Narrow.Issues.IsEmpty()) return false;
        const FString Bad = Output / TEXT("conflict.draft.json");
        if (!Conflict.Save(Bad, Error, true) || A.Read(Bad,Error) || A.Tags[1].Id == A.Tags[0].Id) return false;
        if (!Conflict.Read(Bad,Error,true) || !Conflict.LoadedDraft || Conflict.Issues.IsEmpty()) return false;
        return FarmMapCheck::Contract(A) && Click(C::Field,10) && bCompare;
    }
    case 24:
        Shot(TEXT("map-clean-tag"));
        return TagPreviews.Contains(0) && TagPreviews[0].Image.IsValid() && TagPreviews[0].Defects.IsEmpty();
    case 25:
        if (!Click(C::Field,10) || bCompare) return false;
        Fit();
        return Pick({4.875,.015},{K::Line,1});
    case 26: return Click(C::Field,2) && M.Lines[1].Defects.Num()==1;
    case 27:
        SetField(4,47);
        SetField(5,0);
        SetField(6,53);
        SetField(7,100);
        SetField(8,55);
        Centre = M.Centre(Draft.Pick);
        Pixels = 1750;
        return M.Issues.IsEmpty();
    case 28:
        Shot(TEXT("map-tape"));
        return TapePreviews.Contains(1) && TapePreviews[1].bReady && TapePreviews[1].Texels > 4;
    case 29: return Click(C::Page,1);
    case 30:
        if (!Click(C::Field,12) || !M.Lines[1].Defects.IsEmpty()) return false;
        Fit();
        return true;
    case 31:
    {
        const auto& G = GetCachedGeometry();
        const FVector2f Size(G.GetLocalSize());
        const float S = FMath::Min(Size.X/1920.f,Size.Y/1080.f);
        auto Position = [&](FVector2D XY)
        {
            return G.LocalToAbsolute(.5f*Size + S*(Screen(XY)-FVector2f(960,540)));
        };
        const auto A = Position(M.Lines[1].End), B = Position({8.45,.05}), D = Position({8.35,.15});
        const TSet<FKey> Press{EKeys::LeftMouseButton}, Release;
        const FModifierKeysState Keys;
        OnMouseButtonDown(G,FPointerEvent(0,A,A,Press,EKeys::LeftMouseButton,0,Keys));
        OnMouseMove(G,FPointerEvent(0,B,A,Press,EKeys::Invalid,0,Keys));
        OnMouseMove(G,FPointerEvent(0,D,B,Press,EKeys::Invalid,0,Keys));
        OnMouseButtonUp(G,FPointerEvent(0,D,D,Release,EKeys::LeftMouseButton,0,Keys));
        return M.Lines[1].End.Equals({8.35,.15},1.e-5);
    }
    case 32:
    {
        const FModifierKeysState Ctrl(false,false,true,false,false,false,false,false,false);
        OnKeyDown(GetCachedGeometry(),FKeyEvent(EKeys::Z,Ctrl,uint32(0),false,0,0));
        return M.Lines[1].End.Equals({8.6,.015},1.e-5);
    }
    case 33: return Click(C::Load) && Modal==Dialog::Library;
    case 34: return Click(C::Path) && Modal==Dialog::Path;
    case 35:
        Type(FPaths::ConvertRelativePathToFull(Clean));
        return Modal==Dialog::Replace && bDirty;
    case 36:
        return Click(C::Accept) && Modal==Dialog::None && !bDirty && M.Issues.IsEmpty() && M.Tags[0].Defects.IsEmpty();
    case 37: return Click(C::Apply) && Modal==Dialog::Apply;
    case 38:
    {
        FString Path;
        if (!Click(C::Accept) || !ConsumeResult(Path) || !FPaths::IsSamePath(Path,Clean)) return false;
        UE_LOG(LogTemp, Display, TEXT("MapCheck core passed layout=%s revisions=%d..%d, 3 aisles, 4 racks, %d targets, %d points"),
               *M.LayoutId,M.Revision,M.Revision+1,M.Derived.Num(),M.PointCount);
        return true;
    }
    case 39: return Click(C::Tab,int32(Panel::Crop));
    case 40: return Click(C::Plus,5) && Click(C::Minus,6) && Click(C::Field,7) && Modal == Dialog::Value;
    case 41:
        Type(TEXT("80"));
        return Modal == Dialog::None && Near(M.Display.FruitSet,.55) &&
               Near(M.Display.BloomRate,.45) && Near(M.Display.Ripeness,.8);
    case 42: return Click(C::Minus,8) && Near(M.Display.LeafAge,.1) && !Draft.PendingPhysical && !Draft.LightingPending();
    case 43:
        Shot(TEXT("map-crop"));
        return Click(C::Field,9) && Near(M.Display.FruitSet,.5) && Near(M.Display.BloomRate,.5) &&
               Near(M.Display.Ripeness,.5) && Near(M.Display.LeafAge,.15);
    case 44:
    {
        const FString File = Output / TEXT("three-crop.json");
        const FString Identity = M.LayoutId;
        const int32 OriginalRevision = M.Revision;
        FFarmMap Saved;
        FString Error;
        return Click(C::Undo) && !Draft.PendingPhysical && Write(File,false) && Saved.Read(File,Error) &&
               Saved.LayoutId == Identity && Saved.Revision == OriginalRevision &&
               Near(Saved.Display.FruitSet,.55) && Near(Saved.Display.BloomRate,.45) &&
               Near(Saved.Display.Ripeness,.8) && Near(Saved.Display.LeafAge,.1);
    }
    default: return false;
    }
}
