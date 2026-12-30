// Editing happens on a detached copy. The previous world remains intact until Apply.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmSite.h"
#include "SFarmMenu.h"
#include "SFarmMapEditor.h"
#include "SFarmRigEditor.h"
#include "FarmRigPreview.h"
#include "FarmLocalRig.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "UnrealClient.h"

FString FFarmExplore::DataRoot() const
{
    FString Path = FPaths::ProjectDir() / TEXT("../data");
    FParse::Value(FarmArguments(), TEXT("FarmData="), Path);
    return FPaths::ConvertRelativePathToFull(Path);
}

void FFarmExplore::FocusEditor(TSharedRef<SWidget> Widget)
{
    UpdateMenuBackdrop();
    Menu->SetVisibility(EVisibility::Collapsed);
    Farm.GetWorld()->GetGameViewport()->AddViewportWidgetContent(Widget, 30);
    Controller->bShowMouseCursor = true;
    FInputModeUIOnly UI;
    UI.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
    UI.SetWidgetToFocus(Widget);
    Controller->SetInputMode(UI);
}

void FFarmExplore::OpenMap()
{
    if (MapEditor || RigEditor) return;
    if (LabSelected()) return Show(EFarmPage::LabEditor);
    const FString Templates = DataRoot() / TEXT("layouts");
    const FString File = MapPath.IsEmpty() ? Templates / (Selected[0] == 2 ? TEXT("jiande.json") : TEXT("fuyang.json")) : MapPath;
    if (!FPaths::FileExists(File)) return Notice(TEXT("找不到场景模板，请检查布局目录"));
    const FString User = UserRoot / TEXT("Layouts");
    IFileManager::Get().MakeDirectory(*User, true);
    MapEditor = SNew(SFarmMapEditor, Templates, User, File);
    FocusEditor(MapEditor.ToSharedRef());
}

void FFarmExplore::CloseMap()
{
    if (!MapEditor) return;
    if (auto* Viewport = Farm.GetWorld()->GetGameViewport())
        Viewport->RemoveViewportWidgetContent(MapEditor.ToSharedRef());
    MapEditor.Reset();
}

void FFarmExplore::UpdateMap()
{
    if (CheckMode == TEXT("map"))
    {
        if (FScreenshotRequest::IsScreenshotRequested() || ++CheckWait < 6) return;
        CheckWait = 0;
        const bool Raster = FParse::Param(FarmArguments(), TEXT("RasterMapCheck"));
        if (CheckStep == (Raster ? SFarmMapEditor::RasterCheckSteps : SFarmMapEditor::CheckSteps))
        {
            UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, map UI and round trip"));
            return FinishCheck();
        }
        const bool Ok = Raster ? MapEditor->CheckRasterStep(CheckStep, Farm.Output) :
                                MapEditor->CheckStep(CheckStep, Farm.Output);
        UE_LOG(LogFarm, Display, TEXT("MapCheck step=%d ok=%d"), CheckStep, Ok);
        if (!Ok) return Farm.Stop(false);
        ++CheckStep;
        return;
    }
    FString Path;
    if (!MapEditor->ConsumeResult(Path)) return;
    CloseMap();
    if (Path.IsEmpty()) return Show(Page);
    if (Site && Site->bExternal && bPlaying)
    {
        Show(Page);
        return Notice(TEXT("已保存布局副本，外部观察保持原场地。回到主页后可打开副本"));
    }
    MapPath = Path;
    bApplyMap = true;
    if (bPlaying) return Start();
    Show(EFarmPage::Modes);
}

void FFarmExplore::OpenRig(bool bInScene, bool bPreview)
{
    if (RigEditor || MapEditor) return;
    const FString Folder = DataRoot();
    const FString Presets = Folder / TEXT("rigs");
    const FString Airframe = bInScene ? Farm.AirframeId : FString(Aircraft().Id);
    if (!FPaths::FileExists(Presets / Airframe / TEXT("camera_rig.json")))
        return Notice(TEXT("找不到该机型的装配预设"));
    if (CheckMode == TEXT("rig"))
    {
        FString Error;
        if (!FFarmLocalRig::Check(Presets, Error))
        {
            UE_LOG(LogFarm, Error, TEXT("RigCheck import: %s"), *Error);
            return;
        }
    }
    if (!Model.Image() && !Model.Open(*Farm.GetWorld(), Folder / TEXT("fuyang"), Airframe))
        return Notice(TEXT("无法载入机体模型"));
    FFarmRigEditorArgs Args;
    Args.Aircraft = Airframe;
    Args.PresetFolder = Presets;
    Args.UserFolder = UserRoot / TEXT("Rigs");
    IFileManager::Get().MakeDirectory(*Args.UserFolder, true);
    Args.Stand = &Model;
    Args.bInScene = bRigInScene = bInScene;
    Args.Close = [this] { bCloseRig = true; };
    Args.EnterScene = [this] { bEnterRig = true; };
    if (bInScene && Site) Args.Anchors = Site->Anchors();
    else if (bInScene && Lab)
    {
        Args.Anchors.Add(TEXT("lab_entrance"), FTransform(FVector(12,400,170)));
        Args.Anchors.Add(TEXT("lab_windows"), FTransform(FRotator(0,180,0), FVector(1788,400,170)));
    }
    else if (bInScene)
    {
        Args.Anchors.Add(TEXT("west_wall"), FTransform(FVector(380,0,170)));
        Args.Anchors.Add(TEXT("east_wall"), FTransform(FRotator(0,180,0), FVector(1020,0,170)));
        Args.Anchors.Add(TEXT("rack_north"), FTransform(FRotator(0,90,0), FVector(700,-50,173.5)));
        Args.Anchors.Add(TEXT("rack_south"), FTransform(FRotator(0,-90,0), FVector(700,50,173.5)));
    }
    if (bInScene && BodyFraction > 0.)
    {
        // Assembly preview uses the complete recorded sample for every lens.
        ApplyPose(0., true);
        if (Farm.bFinished) return;
        Observe(0);
    }
    Preview = MakeShared<FFarmRigPreview>(Farm);
    Preview->Bind(Args);
    if (bInScene && Site && Site->bExternal) Preview->SetObserver(bLinked, LiveConnections);
    RigEditor = SNew(SFarmRigEditor, MoveTemp(Args));
    FocusEditor(RigEditor.ToSharedRef());
    if (bPreview) RigEditor->ShowPreview();
}

void FFarmExplore::CloseRig()
{
    if (!RigEditor) return;
    if (bPreviewTiming) Record(TEXT("preview_off"));
    bPreviewTiming = false;
    RigEditor->Detach();
    if (auto* Viewport = Farm.GetWorld()->GetGameViewport())
        Viewport->RemoveViewportWidgetContent(RigEditor.ToSharedRef());
    RigEditor.Reset();
    Preview->Close();
    Preview.Reset();
    if (Page != EFarmPage::Inspect) Model.Close();
    bCloseRig = bEnterRig = bRigInScene = false;
}

void FFarmExplore::UpdateRig(float Dt)
{
    if (bCloseRig || bEnterRig)
    {
        const bool Enter = bEnterRig;
        const bool Restore = bRigInScene && !Enter;
        CloseRig();
        if (Restore && bRealtimeReplay && LocalPlayback())
        {
            ApplyPose(Budget, true);
            if (Farm.bFinished) return;
            Observe(0);
        }
        if (!Enter) return Show(Page);
        bShowRig = true;
        return Start();
    }
    const bool Viewing = RigEditor->IsPreviewing();
    if (Viewing != bPreviewTiming)
    {
        Record(Viewing ? TEXT("preview_on") : TEXT("preview_off"));
        bPreviewTiming = Viewing;
    }
    if (!Viewing) Model.Update(Dt);
    if (bRigInScene)
    {
        // Edits hold the source at its current sample, including the aircraft
        // and rotor phase. Only an open local monitor resumes a playing replay.
        if (Viewing && CheckMode != TEXT("rig")) Advance(Dt);
        else if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
        if (Site && Site->bExternal) Preview->SetObserver(bLinked, LiveConnections);
        Preview->Prepare();
        if (Viewing)
        {
            Observe(Dt);
            if (!Site) Farm.SubmitSampleShadows(Preview->Eyes());
            Preview->Capture();
        }
    }
    if (CheckMode != TEXT("rig") || RigJourney) return;
    if (FScreenshotRequest::IsScreenshotRequested() || ++CheckWait < (Viewing ? 21 : 7)) return;
    CheckWait = 0;
    if (CheckStep == SFarmRigEditor::CheckCount)
    {
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, editable rig %s"), *Farm.AirframeId);
        return FinishCheck();
    }
    auto Shot = [&](const TCHAR* Name)
    {
        FScreenshotRequest::RequestScreenshot(Farm.Output / (FString(TEXT("rig-")) + Name + TEXT(".png")), true, false);
    };
    if (CheckStep != Photographed) switch (CheckStep)
    {
    case 0: Shot(TEXT("workspace")); break;
    case 4: Shot(TEXT("grid")); break;
    case 6: Shot(TEXT("pair")); break;
    case 7: Shot(TEXT("observer")); break;
    case 11: Shot(TEXT("right-pose")); break;
    case 14: Shot(TEXT("grid-rotated")); break;
    case 23: Shot(TEXT("extra")); break;
    default: break;
    }
    if (FScreenshotRequest::IsScreenshotRequested())
    {
        Photographed = CheckStep;
        return;
    }
    FString Error;
    const bool Ok = RigEditor->CheckStep(CheckStep, Error);
    UE_LOG(LogFarm, Display, TEXT("RigCheck step=%d ok=%d %s"), CheckStep, Ok, *Error);
    if (!Ok) return Farm.Stop(false);
    ++CheckStep;
}
