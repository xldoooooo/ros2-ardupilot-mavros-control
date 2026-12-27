// Explicit -MapCheck -RasterMapCheck tour. All files stay in the test run.
#include "SFarmMapEditor.h"
#include "FarmSite.h"
#include "FarmSitePlan.h"
#include "Misc/FileHelper.h"
#include "UnrealClient.h"

bool SFarmMapEditor::CheckRasterStep(int32 Step, const FString& Output)
{
    using C = Command;
    using D = Dialog;
    const bool CheckTag = FParse::Param(FCommandLine::Get(),TEXT("RasterTagCheck"));
    const auto& M = Draft.Map;
    const auto& G = GetCachedGeometry();
    const FVector2f Size(G.GetLocalSize());
    const float Scale = FMath::Min(Size.X/1920.f,Size.Y/1080.f);
    const TSet<FKey> Press{EKeys::LeftMouseButton}, Release;
    const FModifierKeysState Keys;
    auto Mouse = [&](FVector2D XY)
    {
        return G.LocalToAbsolute(.5f*Size + Scale*(Screen(XY) - FVector2f(960,540)));
    };
    auto PickRack = [&](int32 I, double Shift = 0.)
    {
        const auto XY = M.Racks[I].Centre();
        const auto A = Mouse(XY), B = Mouse(XY + FVector2D(0,Shift));
        OnMouseButtonDown(G,FPointerEvent(0,A,A,Press,EKeys::LeftMouseButton,0,Keys));
        if (Shift != 0)
        {
            const auto Across = Mouse(XY + FVector2D(.1,Shift));
            OnMouseMove(G,FPointerEvent(0,Across,A,Press,EKeys::Invalid,0,Keys));
            OnMouseMove(G,FPointerEvent(0,B,Across,Press,EKeys::Invalid,0,Keys));
        }
        else OnMouseButtonUp(G,FPointerEvent(0,A,A,Release,EKeys::LeftMouseButton,0,Keys));
        return Draft.Pick == FFarmMapRef{EFarmMapKind::Rack,I} && bDragging == (Shift != 0);
    };
    auto Shot = [&](const TCHAR* Name)
    {
        FScreenshotRequest::RequestScreenshot(Output / (FString(Name) + TEXT(".png")),true,false);
    };
    auto Near = [](double A, double B) { return FMath::Abs(A-B) < 1.e-6; };
    auto Shifted = [&]()
    {
        return M.Issues.IsEmpty() && M.Racks.Num() == 4 && Near(M.Racks[1].Y,.95) &&
               Near(M.Aisles[0].Width,1.1) && Near(M.Aisles[1].Width,.9) && M.FreeWidth(M.Aisles[1]) > 0;
    };
    const FString Data = FPaths::GetPath(Templates); // Includes the owner's -FarmData override.
    const FString Source = Templates / TEXT("three-clean.json");
    const FString ShiftFile = Folder / TEXT("Export/shift-10cm.json");
    const FString Rotated = Folder / TEXT("rotated-draft.json");
    auto Export = [&](const TCHAR* Stem, int32 Circuits)
    {
        if (Modal != D::Export || LampCircuits != Circuits || LampLines.IsEmpty()) return false;
        Type(Stem);
        FString Error;
        const FString File = Folder / TEXT("Export") / (FString(Stem) + TEXT(".json"));
        // Exercise the same local binding gate as the viewer, without loading
        // a world, opening a recording or attaching to an external session.
        FFarmSite Preview;
        const bool ExpectReplay = CurrentPreset == 4;
        if (Modal != D::None || Draft.PendingPhysical || !Preview.Prepare(Data,File,Error) ||
            Preview.Map.LayoutId != M.LayoutId || Preview.Map.Revision != M.Revision ||
            Preview.bRecorded != ExpectReplay || Preview.Scene.IsValid() != ExpectReplay ||
            Preview.Field.IsEmpty() == ExpectReplay || Preview.bExternal) return false;

        // Compare the projected tube ends with the independently transformed
        // assembled geometry, including the opposite face's reversed X axis.
        TArray<FFarmSiteInstance> Plan;
        int32 Polls = 0;
        if (MakeFarmSitePlan(Preview.Map,Plan,Error,false,false,true,[&] { return ++Polls >= 3; }) ||
            Plan.IsEmpty() || Plan.ContainsByPredicate([](const auto& P) { return P.Name == TEXT("wall"); }))
            return false;
        if (!MakeFarmSitePlan(Preview.Map,Plan,Error,LampFixtures.Contains(TEXT("lamp-45")))) return false;
        int32 Matches = 0, HeightChecks = 0;
        TSet<int32> Levels;
        const int32 Row = Draft.Pick.Index;
        for (const auto& Part : Plan)
        {
            const bool Roof = Part.Name == TEXT("ceiling");
            if (Roof)
            {
                const auto& A = M.Aisles[Part.Aisle];
                if (M.RackIndex(A.NorthRack) != Row && M.RackIndex(A.SouthRack) != Row) continue;
            }
            else if (!Part.Name.StartsWith(TEXT("lamp")) || Part.Rack != Row) continue;
            const auto* Tubes = LampFixtures.Find(Part.Name);
            if (!Tubes) return false;
            for (const auto& Tube : *Tubes)
            {
                if (!Roof)
                {
                    const FVector CentreUE(Tube.Centre.X,-Tube.Centre.Y,Tube.Centre.Z);
                    const double Z = Part.Placement.TransformPosition(100.*CentreUE).Z / 100.;
                    if (!LampHeights.IsValidIndex(Part.Level) || !Near(Z,LampHeights[Part.Level])) return false;
                    Levels.Add(Part.Level);
                    ++HeightChecks;
                    if (Part.Level != 0) continue;
                }
                auto End = [&](double Sign)
                {
                    const FVector Local(Tube.Centre.X + Sign * Tube.Width / 2., -Tube.Centre.Y, Tube.Centre.Z);
                    const auto P = Part.Placement.TransformPosition(100.*Local);
                    return FVector2D(P.X,-P.Y) / 100.;
                };
                const auto A = End(-1), B = End(1);
                if (!LampLines.ContainsByPredicate([&](const auto& L)
                    { return L.Ceiling == Roof && L.Start.Equals(A,1.e-6) && L.End.Equals(B,1.e-6); })) return false;
                ++Matches;
            }
        }
        UE_LOG(LogTemp, Display, TEXT("RasterMapCheck %s r%d circuits=%d projections=%d/%d targets=%d points=%d recorded=%d heights=%d"),
               Stem,M.Revision,Circuits,Matches,LampLines.Num(),M.Derived.Num(),M.PointCount,Preview.bRecorded,HeightChecks);
        return Matches == LampLines.Num() && Levels.Num() == M.Racks[Row].Levels;
    };
    switch (Step)
    {
    case 0:
        Folder = FPaths::ConvertRelativePathToFull(Output / TEXT("RasterMap"));
        return CanWrite(Folder) && FFileHelper::LoadFileToArray(CheckSource,*Source) && Click(C::New);
    case 1:
        return Click(C::Template,4) && CurrentPreset == 4 && M.Issues.IsEmpty() &&
               M.Racks.Num() == 4 && M.Aisles.Num() == 3 && !bDirty && !Draft.LightingPending();
    case 2: return PickRack(1) && Near(M.Racks[1].Y,.85) && Near(M.Racks[1].Pitch,.51);
    case 3: return Click(C::Export);
    case 4:
    {
        if (!Export(TEXT("baseline"),39)) return false;
        FFarmMapDraft Odd;
        Odd.Map = M;
        Odd.Pick = Draft.Pick;
        Odd.Length(7.03);
        Odd.Begin(EFarmMapChange::Structure);
        if (!Odd.DragRack({.1,.1},false) || !Odd.DragRack({.002,.098},false)) return false;
        Odd.Commit();
        return Odd.Map.Issues.IsEmpty() && Odd.Map.Racks[1].X == M.Racks[1].X && Near(Odd.Map.Racks[1].Y,.95);
    }
    case 5:
    {
        if (!PickRack(1,.1) || !Shifted() || !Draft.LightingPending()) return false;
        const auto Idle = Mouse({1,0});
        OnMouseMove(G,FPointerEvent(0,Idle,Idle,Release,EKeys::Invalid,0,Keys));
        if (!Shifted() || !bDragging) return false;
        Shot(TEXT("map-drag-10cm"));
        return true;
    }
    case 6:
    {
        // Release at the intended input, never at a position read back from the object under test.
        const auto Pos = Mouse(StartCentre + FVector2D(0,.1));
        const auto Before = M.Racks[1].Centre();
        const bool Held = bDrag && bDragging;
        OnMouseButtonUp(G,FPointerEvent(0,Pos,Pos,Release,EKeys::LeftMouseButton,0,Keys));
        UE_LOG(LogTemp,Display,TEXT("RasterMapCheck drag held=%d before=(%.6f,%.6f) after=(%.6f,%.6f) dirty=%d issues=%d"),
               Held,Before.X,Before.Y,M.Racks[1].Centre().X,M.Racks[1].Centre().Y,bDirty,M.Issues.Num());
        return Held && Near(Before.Y,.95) && !bDragging && bDirty && Shifted();
    }
    case 7:
        return Click(C::Undo) && Near(M.Racks[1].Y,.85) && !Draft.CanUndo() && !Draft.LightingPending();
    case 8:
        if (!PickRack(1,-.25) || M.Issues.IsEmpty() || M.FreeWidth(M.Aisles[0]) > 0) return false;
        Shot(TEXT("map-drag-narrow"));
        return true;
    case 9:
        OnKeyDown(G,FKeyEvent(EKeys::Escape,Keys,uint32(0),false,0,0));
        return !bDrag && !bDragging && Near(M.Racks[1].Y,.85) && M.Issues.IsEmpty() &&
               !Draft.CanUndo() && Draft.CanRedo() && !Draft.LightingPending();
    case 10: return Click(C::Redo) && Shifted() && Draft.LightingPending();
    case 11: return Click(C::Export);
    case 12: return Export(TEXT("shift-10cm"),39) && !CustomId.IsEmpty() && M.LayoutId == CustomId;
    case 13: return Click(C::Apply) && Modal == D::Apply;
    case 14: Shot(TEXT("map-apply-structure")); return !bDone;
    case 15: return Click(C::Dismiss) && Modal == D::None && !bDone;
    case 16: return Click(C::Rotate) && Near(M.Racks[1].Yaw,90) && !M.Issues.IsEmpty();
    case 17:
        if (!Click(C::Apply) || Modal != D::None || Page != Panel::Checks || bDone) return false;
        return !CheckTag || (!M.Issues.IsEmpty() && M.Issues[0].Object == FFarmMapRef{EFarmMapKind::Rack,1} &&
               M.Issues[0].Message.Contains(TEXT("恢复为 0°")) && bError && Message.Contains(M.Issues[0].Message));
    case 18: return Click(C::Export) && Modal == D::None && Page == Panel::Checks;
    case 19: Shot(TEXT("map-rotated-blocked")); return true;
    case 20: return Click(C::Save) && Modal == D::Save;
    case 21:
    {
        Type(TEXT("rotated-draft"));
        FFarmSite Preview;
        FFarmMap Probe;
        FString Error;
        return Modal == D::None && M.LoadedDraft && !bDirty && !Preview.Prepare(Data,Rotated,Error) &&
               Probe.Read(Rotated,Error,true) && Probe.LoadedDraft && !Probe.Issues.IsEmpty();
    }
    case 22: return Click(C::Undo) && Shifted() && Near(M.Racks[1].Yaw,0) && !M.LoadedDraft;
    case 23: return Click(C::Undo) && Near(M.Racks[1].Y,.85) && !Draft.LightingPending();
    case 24: return PickRack(1);
    case 25: return Click(C::Field,4) && Modal == D::Value;
    case 26:
        Type(TEXT("0.52"));
        Scroll(Rows);
        Shot(TEXT("map-pitch-52cm"));
        return Near(M.Racks[1].Pitch,.52) && Near(M.Racks[2].Pitch,.5) && M.Issues.IsEmpty();
    case 27: return Click(C::Export);
    case 28: return Export(TEXT("pitch-52cm"),39);
    case 29: return Click(C::Undo) && Near(M.Racks[1].Pitch,.51);
    case 30: return Click(C::Tab,int32(Panel::Layout));
    case 31: return Click(C::Field,1) && Modal == D::Value;
    case 32:
        Type(TEXT("8"));
        Shot(TEXT("map-length-8m"));
        return Near(Draft.Span(),8) && M.Issues.IsEmpty();
    case 33: return Click(C::Export);
    case 34: return Export(TEXT("length-8m"),39);
    case 35: return Click(C::Undo) && Near(Draft.Span(),6);
    case 36: return PickRack(3);
    case 37: return Click(C::Copy) && M.Issues.IsEmpty() && M.Aisles.Num() == 4 && M.Racks.Num() == 5;
    case 38: Shot(TEXT("map-copy-four")); return Draft.Pick.Index == 4 && LampCircuits == 52;
    case 39: return Click(C::Export);
    case 40: return Export(TEXT("copy-four"),52);
    case 41: return Click(C::Load) && Modal == D::Library;
    case 42: return Click(C::Path) && Modal == D::Path;
    case 43: Type(ShiftFile); return Modal == D::Replace && bDirty;
    case 44: return Click(C::Dismiss) && Modal == D::Library && M.Racks.Num() == 5 && bDirty;
    case 45: return Click(C::Path) && Modal == D::Path;
    case 46: Type(ShiftFile); return Modal == D::Replace;
    case 47:
        if (!Click(C::Accept) || !Shifted() || bDirty || Draft.CanUndo() || Draft.CanRedo()) return false;
        Shot(TEXT("map-reopened"));
        return true;
    case 48: return Click(C::Apply) && Modal == D::Apply;
    case 49:
    {
        FString Path;
        if (!Click(C::Accept) || !ConsumeResult(Path) || !FPaths::IsSamePath(Path,ShiftFile)) return false;
        if (!CheckTag) return true;
        // The three-aisle copy follows its physical Tags. Unlike a rack,
        // a floor marker may turn while remaining at the same world point.
        const FFarmMapRef Marker{EFarmMapKind::Tag,0};
        if (!M.Has(Marker) || !M.FollowTags || M.Tags[0].Id != 0 || !Near(M.Tags[0].Yaw,0)) return false;
        const auto CentreBefore = M.Centre(Marker);
        const auto P = Mouse(CentreBefore);
        OnMouseButtonDown(G,FPointerEvent(0,P,P,Press,EKeys::LeftMouseButton,0,Keys));
        OnMouseButtonUp(G,FPointerEvent(0,P,P,Release,EKeys::LeftMouseButton,0,Keys));
        if (Draft.Pick != Marker) return false;
        OnKeyDown(G,FKeyEvent(EKeys::R,Keys,uint32(0),false,0,0));
        if (!Shifted() || !Near(M.Tags[0].Yaw,90) || !M.Centre(Marker).Equals(CentreBefore,1.e-6) ||
            !bDirty || !Draft.PendingPhysical || Draft.LightingPending() || !Draft.CanUndo()) return false;
        Shot(TEXT("map-tag-90"));
        return true;
    }
    case 50:
    {
        if (!CheckTag) return Click(C::Load);
        const FModifierKeysState Ctrl(false,false,true,false,false,false,false,false,false);
        auto Shortcut = [&](FKey Key) { OnKeyDown(G,FKeyEvent(Key,Ctrl,uint32(0),false,0,0)); };
        Shortcut(EKeys::Z);
        if (!Shifted() || !Near(M.Tags[0].Yaw,0) || Draft.PendingPhysical || !Draft.CanRedo()) return false;
        Shortcut(EKeys::Y);
        if (!Shifted() || !Near(M.Tags[0].Yaw,90) || !Draft.PendingPhysical || Draft.LightingPending()) return false;
        Shortcut(EKeys::S);
        if (Modal != D::Save) return false;
        Type(TEXT("tag-90"));
        FFarmSite Saved;
        FString Error;
        if (bDirty || Modal != D::None || !FPaths::IsSamePath(CurrentFile,Folder / TEXT("tag-90.json")) ||
            !Saved.Prepare(Data,CurrentFile,Error) || Saved.bRecorded || Saved.bExternal || Saved.Scene ||
            Saved.Map.Tags.IsEmpty() || !Near(Saved.Map.Tags[0].Yaw,90) || !Saved.Map.FollowTags) return false;
        UE_LOG(LogTemp, Display, TEXT("RasterTagCheck rack blocked, tag=0 yaw=90 undo=0 redo=90 saved=1 recorded=0"));
        Shortcut(EKeys::O);
        return Modal == D::Library;
    }
    case 51: return Click(C::Path);
    case 52: Type(Rotated); return M.LoadedDraft && !M.Issues.IsEmpty() && bDirty;
    case 53:
    {
        if (!Click(C::Apply) || Modal != D::None || bDone) return false;
        // Only the discarded in-memory draft changes. Exercise both an
        // outlying derived wall and centring on an invalid object.
        const double East = M.East;
        Draft.Pick = {EFarmMapKind::Rack,0};
        Draft.Map.East = 3.e9;
        UpdateLamps();
        if (M.WithinLampPrecision() || !LampLines.IsEmpty()) return false;
        Draft.Map.East = East;
        Draft.Map.Pad.X = 3.e9;
        Draft.Map.Validate();
        int32 Issue = M.Issues.IndexOfByPredicate([](const auto& Item)
            { return Item.Object.Kind == EFarmMapKind::Pad; });
        if (Issue == INDEX_NONE) return false;
        Do(C::Issue,Issue);
        return Centre.X == M.Pad.X && !bDone;
    }
    case 54: return Click(C::Cancel) && Modal == D::Cancel;
    case 55:
    {
        FString Path;
        TArray<uint8> Bytes;
        if (!Click(C::Accept) || !ConsumeResult(Path) || !Path.IsEmpty() ||
            !FFileHelper::LoadFileToArray(Bytes,*Source) || CheckSource != Bytes) return false;
        UE_LOG(LogTemp,Display,TEXT("RasterMapCheck passed: source unchanged, 5 exports, drag undo/redo, invalid draft gated"));
        return true;
    }
    default: return false;
    }
}
