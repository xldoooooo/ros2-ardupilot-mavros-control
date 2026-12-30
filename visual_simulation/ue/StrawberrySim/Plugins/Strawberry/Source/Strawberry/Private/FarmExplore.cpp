// Local playback and read-only observation share the same free camera.
#include "FarmExplore.h"
#include "LabRoom.h"
#include "FarmLightingJob.h"
#include "FarmTransfer.h"
#include "FarmFilm.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmSite.h"
#include "FarmRecording.h"
#include "IImageWrapperModule.h"
#include "Async/Async.h"
#include "FarmRigPreview.h"
#include "UnrealClient.h"
#include "SFarmMenu.h"
#include "FarmTour.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"

void FFarmTimings::Sample(float Seconds)
{
    if (Seconds <= 0) return;
    const float Ms = Seconds * 1000;
    Smooth = Size ? FMath::Lerp(Smooth, Ms, 1.f - FMath::Exp(-6.f * Seconds)) : Ms;
    History[Next] = Ms;
    Next = (Next + 1) % Capacity;
    Size = FMath::Min(Size + 1, Capacity);
    Elapsed += Seconds;
    if (Elapsed < .25f && Size > 1) return;
    Elapsed = 0;
    float Recent[Capacity];
    FMemory::Memcpy(Recent, History, Size * sizeof(float));
    Algo::Sort(MakeArrayView(Recent, Size));
    P95 = Recent[FMath::CeilToInt(.95f * Size) - 1];
}

const TArray<FFarmCard>& FFarmExplore::Cards(EFarmPage Collection)
{
    static const TArray<FFarmCard> Scenes = {
        {TEXT("fuyang"), TEXT("富阳 · 六米样板段"), TEXT("双侧六层栽培架"), TEXT("aisle"), true},
        {TEXT("fuyang-full"), TEXT("富阳全厂"), TEXT("五廊 · 每廊 30 m"), TEXT("fuyang"), true},
        {TEXT("jiande"), TEXT("建德全厂"), TEXT("五廊 · 每廊 40 m"), TEXT("jiande"), true},
        {TEXT("lab"), TEXT("无人机实验室"), TEXT("八层 · 动捕飞行区"), TEXT("lab"), true}
    };
    static const TArray<FFarmCard> Aircraft = {
        {TEXT("01"), TEXT("01   原型机"), TEXT("侧置单云台   /   外置电池接头"), TEXT("quad01"), true},
        {TEXT("03"), TEXT("03   巡检机"), TEXT("ODIN1   /   顶置单云台"), TEXT("quad03"), true},
        {TEXT("04"), TEXT("04   双云台巡检机"), TEXT("ODIN1   /   对称双云台"), TEXT("quad04"), true},
        {TEXT("models"), TEXT("更多机型"), TEXT("即将开放"), TEXT("reverse"), false, EFarmCamera::Free,
         TEXT("现有 01、03 和 04 共用巡检回放。\n其他机型需接入几何、旋翼枢轴和状态定义。")},
        {TEXT("payload"), TEXT("传感器与载荷"), TEXT("装配与预览"), TEXT("inspect"), false}
    };
    static const TArray<FFarmCard> Modes = {
        {TEXT("free"), TEXT("自由探索"), TEXT("独立控制观察相机"), TEXT("row"), true},
        {TEXT("stroll"), TEXT("自动巡检"), TEXT("沿巡检路线移动"), TEXT("inspect"), true, EFarmCamera::Stroll},
        {TEXT("pilot"), TEXT("手动驾驶"), TEXT("即将开放"), TEXT("craft"), false, EFarmCamera::Free,
         TEXT("此处预留仿真飞行输入与飞行状态显示。\n自由探索中的键鼠只控制观察相机。")},
        {TEXT("observe"), TEXT("外部观察"), TEXT("只读   /   127.0.0.1"), TEXT("fuyang"), true, EFarmCamera::Stroll,
         TEXT("请先选择全厂或已绑定的布局，再进入外部观察。\n只读取本机 18785 端口的状态，播放由控制端管理。")}
    };
    static const TArray<FFarmCard> Tools = {
        {TEXT("editor"), TEXT("场景设置"), TEXT("布局与作物"), TEXT("aisle"), true},
        {TEXT("environment"), TEXT("高级环境"), TEXT("即将开放"), TEXT("truss"), false, EFarmCamera::Free,
         TEXT("预留风场和环境状态设置。\n现可在场景菜单调光，在镜头效果中调整体积雾。")},
        {TEXT("physics"), TEXT("物理设置"), TEXT("即将开放"), TEXT("row"), false, EFarmCamera::Free,
         TEXT("预留求解步长、气动与植株响应参数。\n当前回放沿用记录的旋翼相位和植株形变。")}
    };
    if (Collection == EFarmPage::Scenes) return Scenes;
    if (Collection == EFarmPage::Aircraft) return Aircraft;
    if (Collection == EFarmPage::Settings) return Tools;
    return Modes;
}

const FFarmCard& FFarmExplore::Info() const { return Cards(InfoFrom)[InfoIndex]; }

const TCHAR* FFarmExplore::CameraName(EFarmCamera View)
{
    static const TCHAR* const Titles[] = {TEXT("自由视角"), TEXT("无人机跟随"), TEXT("自动巡检"), TEXT("环绕摄影")};
    return Titles[int32(View)];
}

void FFarmExplore::Open()
{
    bRealtimeReplay = FParse::Param(FCommandLine::Get(), TEXT("ExploreRealtime"));
    Record(TEXT("app_open"));
    Controller = Farm.GetWorld()->GetFirstPlayerController();
    if (!Controller || !Farm.GetWorld()->GetGameViewport()) return Farm.Stop(false);
    // Development builds bind F1/F2 to wireframe and unlit. Only the interactive
    // player's copy should release those keys, never the editor or sensor run.
    if (Controller->PlayerInput)
        Controller->PlayerInput->DebugExecBindings.RemoveAll([](const FKeyBind& Bind)
        {
            return Bind.Key == EKeys::F1 || Bind.Key == EKeys::F2;
        });
    Farm.AddTickPrerequisiteActor(Controller);
    SettingsPath = FPaths::ProjectSavedDir() / TEXT("Explore.json");
    const TCHAR* Cmd = FCommandLine::Get();
    if (!Spotlight.Open(Cmd)) return Farm.Stop(false);
    FString Requested;
    if (FParse::Value(Cmd,TEXT("Airframe="),Requested))
    {
        const int32 Index = Cards(EFarmPage::Aircraft).IndexOfByPredicate(
            [&](const FFarmCard& Entry) { return Entry.Available && Entry.Id == Requested; });
        if (Index != INDEX_NONE) Selected[1] = Index;
    }
    UserRoot = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir());
    const bool LabWindow = FParse::Param(Cmd, TEXT("LabCheck")) && FParse::Param(Cmd, TEXT("LabWindowCheck"));
    const bool IsCheck = FParse::Param(Cmd, TEXT("ExploreCheck")) &&
        (FParse::Param(Cmd, TEXT("RenderOffscreen")) || LabWindow) &&
        FParse::Value(Cmd, TEXT("FarmOutput="), Farm.Output);
    FString JourneyPhase, JourneyRoot;
    const bool HasPhase = FParse::Value(Cmd,TEXT("RigJourney="),JourneyPhase);
    const bool HasRoot = FParse::Value(Cmd,TEXT("RigJourneyRoot="),JourneyRoot);
    if ((HasPhase || HasRoot) && (!HasPhase || !HasRoot || !IsCheck || FParse::Param(Cmd,TEXT("MapCheck")) ||
        !BeginRigJourney(JourneyPhase, JourneyRoot)))
        return Farm.Stop(false);
    if (IsCheck)
    {
        SettingsPath = Farm.Output / TEXT("Explore.json");
        if (!RigJourney) UserRoot = Farm.Output;
        if (FParse::Param(Cmd, TEXT("LabCheck"))) CheckMode = TEXT("lab");
        else if (FParse::Param(Cmd, TEXT("MapCheck"))) CheckMode = TEXT("map");
        else if (FParse::Param(Cmd, TEXT("RigCheck"))) CheckMode = TEXT("rig");
        else if (FParse::Param(Cmd, TEXT("SiteCheck"))) CheckMode = TEXT("site");
        else if (FParse::Param(Cmd, TEXT("ObserveCheck"))) CheckMode = TEXT("observe");
        else Tour = MakeShared<FFarmTour>();
    }
    ReadLab();
    if (!ReadReferenceViews(Cmd))
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid RefBatch. Use an offline ReferenceCheck, one camera CSV and a new output folder."));
        return Farm.Stop(false);
    }
    const FString FilmMode = FFarmFilm::Request(Cmd);
    if (!FilmMode.IsEmpty())
    {
        FString Name;
        if (CheckMode != TEXT("site") || FParse::Param(Cmd, TEXT("Observe")) ||
            FParse::Param(Cmd, TEXT("ObserveCheck")) || FParse::Param(Cmd, TEXT("DensityLegacy")) ||
            FParse::Param(Cmd, TEXT("ReferenceCheck")) || FParse::Param(Cmd, TEXT("WindCheck")) ||
            (FParse::Value(Cmd, TEXT("Site="), Name) && Name != TEXT("fuyang") && Name != TEXT("jiande")) ||
            (!Requested.IsEmpty() && Cards(EFarmPage::Aircraft)[Selected[1]].Id != Requested))
        {
            UE_LOG(LogFarm, Error, TEXT("FarmFilm needs an offline SiteCheck, a valid site and a local aircraft."));
            return Farm.Stop(false);
        }
        if (Requested.IsEmpty()) Selected[1] = 2; // 04, as in the local dual-gimbal recording.
    }
    const bool ReadOK = FParse::Param(Cmd, TEXT("ExploreDefaults")) || Applied.Read(SettingsPath);
    Applied.Value[FFarmSettings::Renderer] = FarmRendererIndex();
    if (!IsCheck) ReadResume();
    if (FParse::Param(Cmd, TEXT("SiteMaximum"))) Applied.SelectPreset(4);
    if (!PrepareBenchmark()) return Farm.Stop(false);
    if (!LabWindow && !Tour && !Benchmark && !FParse::Param(Cmd, TEXT("RenderOffscreen"))) Applied.ApplyDisplay();
    Menu = SNew(SFarmMenu, this);
    Farm.GetWorld()->GetGameViewport()->AddViewportWidgetContent(Menu.ToSharedRef(), 20);
    Show(EFarmPage::Home);
    if (Resume)
    {
        // Reconnecting a real-time observer always requires an explicit choice.
        if (Selected[2] == 3) return Show(EFarmPage::Modes);
        return Start();
    }
    if (CheckMode == TEXT("lab")) return Show(EFarmPage::Scenes);
    if (!IsCheck && FParse::Param(Cmd,TEXT("ExploreLab")))
    {
        Selected[0] = LabIndex;
        Selected[2] = 0;
        return Start();
    }
    if (CheckMode == TEXT("map")) OpenMap();
    FString SceneFile;
    if (FParse::Value(Cmd, TEXT("LayoutFile="), SceneFile))
    {
        MapPath = FPaths::ConvertRelativePathToFull(SceneFile);
        bApplyMap = true;
    }
    if (Benchmark) return UpdateBenchmark();
    const bool External = CheckMode == TEXT("observe") || FParse::Param(Cmd, TEXT("Observe"));
    if (CheckMode == TEXT("site") || External)
    {
        FString Name;
        FParse::Value(Cmd, TEXT("Site="), Name);
        Selected[0] = Name == TEXT("jiande") ? 2 : 1;
        if (!External && FParse::Param(Cmd,TEXT("DensityLegacy"))) Selected[0] = 0;
        Selected[2] = External ? 3 : 1;
        Start();
    }
    else if (!IsCheck && !FParse::Param(Cmd,TEXT("RenderOffscreen")) && MapPath.IsEmpty() &&
             FParse::Param(Cmd,TEXT("ExploreAisle")))
    {
        // The dedicated launcher enters the same local scene as the three cards.
        Selected[0] = 1;
        Selected[2] = 0;
        Start();
        bOpenAisle = Page == EFarmPage::Loading;
    }
    if (CheckMode == TEXT("rig") && !RigJourney)
    {
        if (Requested.IsEmpty()) Selected[1] = 2;
        bShowRig = true;
        Start();
    }
    if (!ReadOK) Notice(TEXT("部分设置无法读取，已使用默认值"));
}

void FFarmExplore::Close()
{
    Record(TEXT("close"));
    Spotlight.Close();
    if (LightingJob) LightingJob->Cancel.Store(true);
    if (LightingTask.IsValid()) LightingTask.Wait();
    if (PendingIndex.IsValid()) PendingIndex.Wait();
    Live.Reset();
    CloseRig();
    CloseMap();
    Model.Close();
    if (Site) Site->Close();
    if (Menu)
    {
        Menu->Detach();
        if (auto* Viewport = Farm.GetWorld()->GetGameViewport())
        {
            Viewport->RemoveViewportWidgetContent(Menu.ToSharedRef());
            Viewport->bDisableWorldRendering = false;
        }
        Menu.Reset();
    }
}

void FFarmExplore::UpdateMenuBackdrop()
{
    auto* Viewport = Farm.GetWorld()->GetGameViewport();
    const bool Room = bPlaying && bLoaded;
    const bool Static = Room && !RigEditor && !MapEditor && (!Site || !Site->bExternal) &&
        Page != EFarmPage::World && Page != EFarmPage::Lights && Page != EFarmPage::LabEditor && Page != EFarmPage::Loading &&
        !(MenuBenchmark && FParse::Param(FCommandLine::Get(), TEXT("BenchMenuLive")));
    const auto Size = Viewport->Viewport ? Viewport->Viewport->GetSizeXY() : FIntPoint::ZeroValue;
    const bool Frozen = Menu->UpdateBackdrop(Static, Size);
    Viewport->bDisableWorldRendering = !Room || Frozen;
}

void FFarmExplore::Show(EFarmPage To)
{
    // An observer must explicitly choose whether to reconnect.
    if (Page == EFarmPage::Modes && To != EFarmPage::Loading &&
        To != EFarmPage::Modes && To != EFarmPage::Details && To != EFarmPage::Quit) Resume.Reset();
    if (To != EFarmPage::Inspect && To != EFarmPage::Quit && Model.Image()) Model.Close();
    if (To != EFarmPage::World) MessageTime = 0;
    if (To == EFarmPage::World && Page != EFarmPage::Loading && Page != To) Record(TEXT("resume"));
    Page = To;
    if (Page == EFarmPage::Home) Record(TEXT("home"));
    if (Page == EFarmPage::Lights) Record(TEXT("lights"));
    if (Page == EFarmPage::Pause) Record(TEXT("pause_menu"));
    if (Page == EFarmPage::Inspect) Record(TEXT("hangar"));
    SincePage = 0;
    Velocity = FVector::ZeroVector;
    Menu->Refresh();
    const bool World = Page == EFarmPage::World;
    UpdateMenuBackdrop();
    if (World || Page == EFarmPage::Loading) Applied.ApplyRendering();
    else if (auto* Rate = IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS")))
    {
        // Home is shown before the first sample creates MenuBenchmark.
        const bool Legacy = Benchmark && FParse::Param(FCommandLine::Get(), TEXT("BenchMenus")) &&
            FParse::Param(FCommandLine::Get(), TEXT("BenchMenu30"));
        Rate->Set(Legacy ? (bPlaying ? 30 : 60) : 90, ECVF_SetByCode);
    }
    Menu->SetVisibility(World ? EVisibility::HitTestInvisible : EVisibility::Visible);
    Controller->bShowMouseCursor = !World;
    if (World)
    {
        Timings.Reset();
        Controller->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(true));
        // Ignore the warp that occurs when the cursor is re-captured.
        Controller->FlushPressedKeys();
    }
    else
    {
        FInputModeUIOnly UI;
        UI.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
        UI.SetWidgetToFocus(Menu);
        Controller->SetInputMode(UI);
    }
    UE_LOG(LogFarm, Display, TEXT("Explore page=%d camera=%d index=%d paused=%d"), int32(Page),
           int32(Camera), Farm.Step, bPaused);
}

void FFarmExplore::Notice(const FString& Label)
{
    Message = Label;
    MessageTime = 2.4f;
}

void FFarmExplore::Back()
{
    if (Page == EFarmPage::Details) return Show(InfoFrom);
    if (Page == EFarmPage::Inspect) return Show(EFarmPage::Aircraft);
    if (Page == EFarmPage::KeepDisplay) return RevertDisplay();
    if (Page == EFarmPage::KeepRenderer) return CancelRenderer();
    if (Page == EFarmPage::Loading)
    {
        if (bCanCancelLighting && LightingJob)
        {
            LightingJob->Cancel.Store(true);
            LightingStatus = Resume ? TEXT("正在取消，保留恢复信息") : TEXT("正在取消，保留原场景和照明");
            bCanCancelLighting = false;
            Record(TEXT("light_cancel"));
        }
        return;
    }
    if (Page == EFarmPage::Quit) return Show(QuitFrom);
    if (Page == EFarmPage::Home)
    {
        if (CanContinue()) return Act(EFarmAction::Continue);
        QuitFrom = Page;
        return Show(EFarmPage::Quit);
    }
    if (Page == EFarmPage::World) return Show(EFarmPage::Pause);
    if (Page == EFarmPage::Pause) return Show(EFarmPage::World);
    Show(bPlaying ? EFarmPage::Pause : EFarmPage::Home);
}

void FFarmExplore::Act(EFarmAction Action, int32 Index, int32 Direction)
{
    using A = EFarmAction;
    using P = EFarmPage;
    switch (Action)
    {
    case A::LabPart: return ToggleLab(Index);
    case A::Map: return OpenMap();
    case A::Rig: return OpenRig(bPlaying && bLoaded);
    case A::Info:
        if (!Cards(Page).IsValidIndex(Index) ||
            (Cards(Page)[Index].Available && !(Page == P::Modes && Index == 3 && !CanObserve()))) return;
        InfoFrom = Page;
        InfoIndex = Index;
        return Show(P::Details);
    case A::Inspect:
    {
        FString Folder = FPaths::ProjectDir() / TEXT("../data");
        FParse::Value(FarmArguments(), TEXT("FarmData="), Folder);
        // Each full site already uses this same fuyang/aircraft atlas and
        // relief map for all three airframes. The studio never mutates them.
        UMaterialInterface* LoadedSkin = nullptr;
        if (Site && bLoaded && FPaths::IsSamePath(Folder, Site->DataRoot) &&
            !(MenuBenchmark && FParse::Param(FCommandLine::Get(), TEXT("BenchMenuColdModel"))))
        {
            if (auto* Body = Farm.Body.FindRef(TEXT("airframe")).Get())
                LoadedSkin = Body->GetMaterial(0);
        }
        if (!Model.Open(*Farm.GetWorld(), FPaths::ConvertRelativePathToFull(Folder) / TEXT("fuyang"), Aircraft().Id, LoadedSkin))
            return Notice(TEXT("三维预览不可用，请检查样板文件"));
        return Show(P::Inspect);
    }
    case A::AutoSpin:
    case A::Spin:
        Model.bAuto = !Model.bAuto;
        return;
    case A::ResetSpin: return Model.Reset();
    case A::Tab:
        if (P(Index) == P::Quit) QuitFrom = Page;
        if (P(Index) == P::Settings)
        {
            Draft = Applied;
            Category = 0;
        }
        return Show(P(Index));
    case A::Card:
    {
        const int32 Slot = int32(Page) - int32(P::Scenes);
        const auto& Choices = Cards(Page);
        if (Slot < 0 || Slot >= 3 || !Choices.IsValidIndex(Index) || !Choices[Index].Available) return;
        if (Slot == 2 && Index != Selected[2]) Resume.Reset();
        Selected[Slot] = Index;
        if (Slot == 0)
        {
            MapPath.Reset();
            bApplyMap = false;
            if (!CanObserve() && Selected[2] == 3) Selected[2] = 0;
        }
        if (Page == P::Modes) return Start();
        if (Page == P::Aircraft) return Act(A::Inspect);
        return Show(P::Modes);
    }
    case A::Start: return Start();
    case A::Continue:
        if (!CanContinue()) return Start();
        if (!bPlaying)
        {
            if (Farm.AirframeId != Aircraft().Id)
            {
                if (!FitAircraft()) return;
                ApplyPose();
            }
            Farm.ResetViewHistory();
        }
        bPlaying = true;
        return Show(P::World);
    case A::Camera:
        SetCamera(EFarmCamera(Index));
        return Show(P::World);
    case A::Pause:
        if (Site && Site->bExternal) return Notice(TEXT("仅观察，播放由控制端操作"));
        if (bEnded) Restart();
        else
        {
            if (bPaused && WalkingRoute() && Site->Time >= Site->Walk.Duration()) Site->Time = 0;
            bPaused = !bPaused;
        }
        Notice(bPaused ? TEXT("仿真已暂停") : TEXT("正在播放"));
        if (Page != P::World) Show(P::World);
        return;
    case A::Replay:
        if (Site && Site->bExternal) return Notice(TEXT("仅观察，播放由控制端操作"));
        Restart();
        Notice(TEXT("已从起点重新播放"));
        return Show(P::World);
    case A::Lights: return Show(LabSelected() ? P::LabEditor : P::Lights);
    case A::Home:
        bPlaying = false;
        return Show(P::Home);
    case A::Back: return Back();
    case A::Quit:
        Record(TEXT("quit"));
        FPlatformMisc::RequestExit(false);
        return;
    case A::Category:
        Category = Index;
        SincePage = 0;
        Menu->Refresh();
        return;
    case A::Setting:
        Draft.Change(Index, Direction);
        return;
    case A::Apply:
    {
        const bool Resize = Applied.Value[FFarmSettings::Display] != Draft.Value[FFarmSettings::Display] ||
                            Applied.Value[FFarmSettings::Resolution] != Draft.Value[FFarmSettings::Resolution];
        if (!Resize) return CommitSettings();
        if (!FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen"))) Draft.ApplyDisplay();
        ConfirmUntil = FPlatformTime::Seconds() + 15;
        return Show(P::KeepDisplay);
    }
    case A::Keep:
        if (Page == P::KeepRenderer) return RestartRenderer();
        return CommitSettings();
    case A::Defaults:
        Draft = FFarmSettings();
        return Notice(TEXT("已重置，应用后生效"));
    case A::Bank:
        if (Site && (Index == INDEX_NONE || Site->Map.Aisles.IsValidIndex(Index)))
        {
            LightAisle = Index;
            LightPage = 0;
            Menu->Refresh();
        }
        return;
    case A::BankPage:
        if (Site) { LightPage = FMath::Max(0, Index); Menu->Refresh(); }
        return;
    case A::Circuit:
        return SetLevel(Index, Level(Index) + Direction * .05f);
    case A::LightAll:
        if (Site) Site->Lights.Set(LightAisle, INDEX_NONE, Index);
        else Farm.Lighting.Set(TEXT("All"), Index);
        break;
    case A::ResetLights:
        if (Site) Site->Lights.Reset();
        else for (int32 I = 0; I < InitialLight.Num(); ++I)
            Farm.Lighting.Set(FFarmLighting::Name(I), InitialLight[I]);
        break;
    }
    Farm.ResetViewHistory();
}

void FFarmExplore::SetLevel(int32 Index, float Value)
{
    if (Index < 0 || Index >= (Site ? Site->Lights.Count(LightAisle) : FFarmLighting::Roof+1)) return;
    Value = FMath::Clamp(Value, 0.f, 1.f);
    if (FMath::IsNearlyEqual(Level(Index), Value)) return;
    if (Site) Site->Lights.Set(LightAisle, Index, Value);
    else Farm.Lighting.Set(FFarmLighting::Name(Index), Value);
    Farm.ResetViewHistory();
}

int32 FFarmExplore::ConfirmSeconds() const
{
    return FMath::Max(0, FMath::CeilToInt(ConfirmUntil - FPlatformTime::Seconds()));
}

void FFarmExplore::RevertDisplay()
{
    if (!FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen"))) Applied.ApplyDisplay();
    Draft.Value[FFarmSettings::Display] = Applied.Value[FFarmSettings::Display];
    Draft.Value[FFarmSettings::Resolution] = Applied.Value[FFarmSettings::Resolution];
    Show(EFarmPage::Settings);
    Notice(TEXT("显示模式和分辨率已还原"));
}

void FFarmExplore::CommitSettings()
{
    if (Draft.Value[FFarmSettings::Renderer] != Applied.Value[FFarmSettings::Renderer])
        return Show(EFarmPage::KeepRenderer);
    Applied = Draft;
    Menu->ReleaseBackdrop();
    if (bLoaded) Configure();
    Show(bPlaying ? EFarmPage::Pause : EFarmPage::Home);
    bSettingsUnsaved = !Applied.Write(SettingsPath);
    Notice(bSettingsUnsaved ? TEXT("已应用，配置文件写入失败") : TEXT("设置已应用并保存"));
}

// Replace the exterior at the held pose. No seek, new state sample or lens change.
bool FFarmExplore::FitAircraft()
{
    if (Farm.AirframeId == Aircraft().Id) return true;
    if (!Farm.SelectAirframe(Aircraft().Id))
    {
        Notice(TEXT("无法载入机型，请检查模型文件或选择其他机型"));
        return false;
    }
    return true;
}

void FFarmExplore::RestoreSelection()
{
    Resume.Reset(); // A failed or cancelled load must not apply to the next selection.
    PendingSite.Reset();
    bOpenAisle = false;
    bApplyMap = false;
    if (!bLoaded) return;
    MapPath = ActiveMapPath;
    Selected[0] = Lab ? LabIndex : Site ? (Site->Map.Farm == TEXT("jiande") ? 2 : 1) : 0;
    Selected[2] = ActiveMode;
    const int32 AircraftIndex = Cards(EFarmPage::Aircraft).IndexOfByPredicate(
        [this](const FFarmCard& Card){ return Farm.AirframeId == Card.Id; });
    if (AircraftIndex != INDEX_NONE) Selected[1] = AircraftIndex;
}

void FFarmExplore::Start()
{
    Record(TEXT("start"));
    bFirstView = false;
    if (LabSelected())
    {
        if (Selected[2] == 3) return Notice(TEXT("实验室仅支持本地回放"));
        if (!Lab)
        {
            Unload();
            Lab = MakeShared<FLabRoom>();
            ActivePath.Reset();
            bApplyMap = false;
            SelectFarmSite(FString(), false);
        }
        return PlaySelection();
    }
    FString Path = MapPath;
    if (Path.IsEmpty() && Selected[0])
        Path = DataRoot() / TEXT("layouts") / (Selected[0] == 2 ? TEXT("jiande.json") : TEXT("fuyang.json"));
    const bool External = Selected[2] == 3;
    if (External && Path.IsEmpty()) return Notice(TEXT("请先选择全厂或已绑定的布局"));
    if (!bLoaded || Lab || ActivePath != Path || bApplyMap || (Site && External != Site->bExternal))
    {
        TSharedPtr<FFarmSite> Next;
        if (!Path.IsEmpty())
        {
            Next = MakeShared<FFarmSite>();
            FString Error;
            if (!Next->Prepare(DataRoot(), Path, Error))
            {
                UE_LOG(LogFarm, Error, TEXT("Site selection failed: %s"), *Error);
                RestoreSelection();
                if (!CheckMode.IsEmpty()) return Farm.Stop(false);
                Show(EFarmPage::Scenes);
                return Notice(Error);
            }
            // Keep matching the distributed recording against its original layout.
            // Apply presentation changes before either lighting or crop construction.
            if (Benchmark) ApplyBenchmarkVigor(*Next);
            if (CheckMode == TEXT("site") && !FFarmFilm::Bind(FCommandLine::Get(), *Next))
                return Farm.Stop(false);
            if (External)
            {
                if (!Next->Scene)
                {
                    RestoreSelection();
                    if (!CheckMode.IsEmpty()) return Farm.Stop(false);
                    Show(EFarmPage::Scenes);
                    return Notice(TEXT("当前布局缺少配套器官表，请导入相同版本的场地数据"));
                }
                Next->bExternal = Next->bRecorded = true;
                Next->Status = TEXT("只读 · 等待首帧");
            }
            else if (Next->bRecorded)
            {
                // Keep the last world intact until every volume's index is valid.
                Record(TEXT("index_begin"));
                PendingIndex = Async(EAsyncExecution::ThreadPool,
                    [Field=Next->Field, Name=Next->Map.Farm, Scene=Next->Scene]()
                    {
                        return FFarmRecording::Open(Field, Name, *Scene);
                    });
                PendingSite = MoveTemp(Next);
                return Show(EFarmPage::Loading);
            }
        }
        return PrepareLighting(MoveTemp(Next));
    }
    PlaySelection();
}

static bool UseFastLighting(const TSharedPtr<FFarmSite>& Room)
{
    return Room && !Room->bExternal && Room->Map.Lights && Room->Map.Farm == TEXT("fuyang") && FarmRendererIndex() == 2;
}

void FFarmExplore::PrepareLighting(TSharedPtr<FFarmSite> Next)
{
    const bool Cached = FarmRaster() || UseFastLighting(Next) || (Next && !Next->bExternal && FarmTransferTrial());
    if (!Cached || (Next && !Next->Map.Lights)) return EnterSite(MoveTemp(Next));
    FModuleManager::LoadModuleChecked<IImageWrapperModule>(TEXT("ImageWrapper"));
    PendingSite = MoveTemp(Next);
    LightingJob = MakeShared<FFarmLightingJob>();
    LightingJob->bFast = UseFastLighting(PendingSite);
    LightingJob->ThrowMetres = FarmExploreThrow(PendingSite ? PendingSite->Map.Farm : FString());
    LightingStatus = TEXT("正在核对布局、灯具和灯路");
    LightingProgress = 0;
    bCanCancelLighting = true;
    Record(TEXT("light_begin"));
    Show(EFarmPage::Loading);
    LightingTask = Async(EAsyncExecution::ThreadPool,
        [Room = PendingSite, Job = LightingJob, Sample = DataRoot() / TEXT("fuyang/sample")]
    {
        return Room ? Job->Run(Room->Map, Room->DataRoot) : Job->Sample(Sample);
    });
}

void FFarmExplore::UpdateLighting()
{
    using EStage = FFarmLightingJob::EStage;
    if (!LightingTask.IsReady())
    {
        if (!LightingJob->Cancel.Load())
        {
            LightingProgress = .01f * LightingJob->Percentage.Load();
            switch (LightingJob->Stage.Load())
            {
            case EStage::Hash: LightingStatus = TEXT("正在校验静态几何、材质和场地缓存"); break;
            case EStage::Transfer: LightingStatus = TEXT("正在载入或重算各灯路的遮挡与回光"); break;
            case EStage::Publish: LightingStatus = TEXT("正在校验新缓存，完成后切换场景"); break;
            default: break;
            }
        }
        return;
    }
    const bool Success = LightingTask.Get();
    auto Job = MoveTemp(LightingJob);
    const bool Cancelled = Job->Cancel.Load();
    bCanCancelLighting = false;
    LightingStatus.Reset();
    LightingProgress = -1.f;
    Record(TEXT("light_end"));
    const FString Layout = PendingSite ? PendingSite->Map.LayoutId : TEXT("sample");
    const int32 Revision = PendingSite ? PendingSite->Map.Revision : 0;
    const int32 Recorded = !PendingSite || PendingSite->bRecorded;
    const bool CheckCache = CheckMode == TEXT("site") && FParse::Param(FCommandLine::Get(), TEXT("LightingCheck"));
    if (CheckCache)
    {
        const bool OK = Success && !Cancelled && Job->Output;
        const TCHAR* Status = OK ? (Job->Output->bHit ? TEXT("hit") : TEXT("bake")) :
                                  Cancelled ? TEXT("cancelled") : TEXT("failed");
        const FString Result = FString::Printf(
            TEXT("{\"result\":\"%s\",\"ok\":%s,\"key\":\"%s\",\"bytes\":%lld,\"elapsed_ms\":%.3f}\n"),
            Status, OK ? TEXT("true") : TEXT("false"), OK ? *Job->Output->Key : TEXT(""),
            OK ? Job->Output->Bytes : 0LL, Job->Milliseconds);
        if (!FFileHelper::SaveStringToFile(Result, *(Farm.Output / TEXT("lighting-check.json")),
                FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) return Farm.Stop(false);
    }
    if (!Success || Cancelled)
    {
        const bool Restarting = Resume.IsValid();
        UE_LOG(LogFarm, Warning, TEXT("Lighting stopped layout=%s cancelled=%d error=%s"),
               *Layout, int32(Cancelled), *Job->Error);
        // On restart there is no previous world to return to. Keep the
        // verified request only while retrying the same map and mode.
        const auto Retry = !bLoaded ? Resume : TSharedPtr<FJsonObject>();
        RestoreSelection();
        const bool Expected = Cancelled && CheckMode == TEXT("site") && CheckStep == 3 &&
                              FParse::Param(FCommandLine::Get(), TEXT("LightingJourney"));
        if (!CheckMode.IsEmpty() && !Expected) return Farm.Stop(false);
        if (Retry)
        {
            Resume = Retry;
            Show(EFarmPage::Modes);
            FString Reason = Cancelled ? TEXT("已取消照明计算") :
                Job->Error.IsEmpty() ? TEXT("照明计算失败") : Job->Error;
            return Notice(Reason + TEXT("，重选原模式可重试恢复"));
        }
        Show(bPlaying ? EFarmPage::Pause : EFarmPage::Scenes);
        if (Restarting) return Notice(TEXT("未完成场景恢复，原设置已保留"));
        return Notice(Cancelled ? TEXT("已取消照明计算，原场景不变") :
                      Job->Error.IsEmpty() ? TEXT("照明计算失败，请检查场地文件后重试") : *Job->Error);
    }
    if (PendingSite) PendingSite->LightingData = Job->Output;
    const auto& Data = *Job->Output;
    UE_LOG(LogFarm, Display, TEXT("LightReady layout=%s revision=%d recorded=%d hit=%d key=%s ms=%.2f bytes=%lld"),
           *Layout, Revision, Recorded,
           int32(Data.bHit), *Data.Key, Job->Milliseconds, Data.Bytes);
    if (!CheckMode.IsEmpty() || FParse::Param(FCommandLine::Get(), TEXT("ExploreTiming")))
    {
        FString Row = FString::Printf(TEXT("%s,%d,%d,%d,%s,%.4f,%lld,%d\n"), *Layout,
            Revision, Recorded, int32(Data.bHit), *Data.Key,
            Job->Milliseconds, Data.Bytes, Data.Strips.Num());
        const FString File = Farm.Output / TEXT("lighting-cache.csv");
        if (!FPaths::FileExists(File)) Row = TEXT("layout,revision,recorded,hit,key,total_ms,bytes,groups\n") + Row;
        FFileHelper::SaveStringToFile(Row, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
                                     &IFileManager::Get(), FILEWRITE_Append);
    }
    if (CheckCache) return FinishCheck();
    EnterSite(MoveTemp(PendingSite));
    if (!Site) Farm.Lighting.Prepared = Job->Output;
}

void FFarmExplore::EnterSite(TSharedPtr<FFarmSite> Next)
{
    if (bLoaded) Unload();
    ActivePath = Next ? Next->Path : FString();
    if (Next) Selected[0] = Next->Map.Farm == TEXT("jiande") ? 2 : 1;
    Site = MoveTemp(Next);
    if (Site && Site->bExternal) bHUD = true;
    bApplyMap = false;
    SelectFarmSite(Site ? Site->Map.Farm : FString(), UseFastLighting(Site));
    PlaySelection();
}

void FFarmExplore::PlaySelection()
{
    if (bLoaded && !FitAircraft()) return;
    ActiveMapPath = MapPath;
    ActiveMode = Selected[2];
    bPlaying = true;
    Camera = Cards(EFarmPage::Modes)[Selected[2]].Camera;
    UE_LOG(LogFarm, Display, TEXT("Explore scene=%s aircraft=%s mode=%s"),
           Cards(EFarmPage::Scenes)[Selected[0]].Id, Cards(EFarmPage::Aircraft)[Selected[1]].Id,
           Cards(EFarmPage::Modes)[Selected[2]].Id);
    if (!bLoaded)
    {
        // Present the loading plate before the first synchronous mesh import.
        LoadDelay = 3;
        return Show(EFarmPage::Loading);
    }
    Restart();
    SetCamera(Camera);
    Show(EFarmPage::World);
    Record(TEXT("control_ready"));
}

void FFarmExplore::Load()
{
    if (LightingJob) return UpdateLighting();
    if (PendingSite)
    {
        if (!PendingIndex.IsReady()) return;
        Record(TEXT("index_end"));
        PendingSite->Recording = PendingIndex.Get();
        if (!PendingSite->Recording)
        {
            UE_LOG(LogFarm, Error, TEXT("Inconsistent replay at %s"), *PendingSite->Field);
            RestoreSelection();
            if (!CheckMode.IsEmpty()) return Farm.Stop(false);
            Show(EFarmPage::Scenes);
            return Notice(TEXT("回放分卷不完整或版本不一致，请检查场景数据"));
        }
        return PrepareLighting(MoveTemp(PendingSite));
    }
    if (LoadDelay > 0)
    {
        if (--LoadDelay > 0) return;
        TInlineComponentArray<UActorComponent*> Originals(&Farm);
        for (auto* Part : Originals) PersistentComponents.Add(Part);
        Record(TEXT("import_begin"));
        Farm.InitializeScene();
        Record(TEXT("import_end"));
        if (Farm.bFinished) return;
        // Apply the hall profile to the observer only. Leave the rig cameras alone.
        if (Site && Site->Map.Farm == TEXT("fuyang"))
        {
            auto& Post = Farm.Observer->GetCameraComponent()->PostProcessSettings;
            if (Post.bOverride_FilmToe && Post.bOverride_FilmSlope)
            {
                const TCHAR* Args = FarmArguments();
                float Value;
                if (FParse::Value(Args,TEXT("SiteToe="),Value) && Value >= .3f && Value <= .75f)
                    Post.FilmToe = Value;
                if (FParse::Value(Args,TEXT("SiteSlope="),Value) && Value >= .62f && Value <= .95f)
                    Post.FilmSlope = Value;
                UE_LOG(LogFarm,Display,TEXT("Aisle film response %.3f/%.3f"), Post.FilmToe, Post.FilmSlope);
            }
        }
        if (!Site) for (int32 I = 0; I <= FFarmLighting::Roof; ++I) InitialLight.Add(Level(I));
        bLoaded = true;
        if (Site && FParse::Param(FCommandLine::Get(), TEXT("SiteFullLights")))
            Site->Lights.Set(INDEX_NONE, INDEX_NONE, 1.f);
        Configure();
        // A partial data copy can still use the 01 embedded in the room.
        // Complete the normal camera and warmup sequence before showing it.
        bFallback = !FitAircraft();
        if (bFallback) Selected[1] = 0;
        Restart();
        SetCamera(Camera);
        if (bOpenAisle && CanFrameAisle()) FrameAisle(true);
        bOpenAisle = false;
        if (Resume)
        {
            bResumeVerified = RestoreView();
            if (Farm.bFinished) return;
        }
        Farm.GetWorld()->GetGameViewport()->bDisableWorldRendering = false;
    }
    Observe(0);
    if (!bFirstView) { bFirstView = true; Record(TEXT("first_view")); }
    if (Farm.Warmup > 0)
    {
        if (FarmRaster() && (!Site || !Site->bExternal) && Spotlight.WarmShadow(Farm.Warmup))
            Farm.ResetViewHistory();
        if (Events && (!Site || !Site->bExternal) && FParse::Param(FCommandLine::Get(), TEXT("ExploreWarmupTrace")))
            Record(TEXT("warmup_tick"));
        // Interactive loading holds a single pose instead of reapplying it on
        // every warmup tick. Match the final shutter state before settling.
        if (Farm.Warmup == 16 && (!Site || !Site->bExternal) && Farm.Replay.IsValidIndex(Farm.Step))
            Farm.Shutter(Farm.Replay[Farm.Step]);
        Farm.WarmupStep();
        return;
    }
    Record(TEXT("warmup_end"));
    Show(EFarmPage::World);
    Record(TEXT("control_ready"));
    if (Resume)
    {
        Resume.Reset();
        if (!bResumeVerified) return Notice(TEXT("场景或回放已更改，未恢复灯路，原设置已保留"));
        bSettingsUnsaved = !Applied.Write(SettingsPath);
    }
    if (bSettingsUnsaved) return Notice(TEXT("设置仅本次生效，请检查磁盘空间后重新保存"));
    if (FFarmSettings::HardwareUnavailable()) return Notice(TEXT("设备或驱动不支持硬件光追，已切换到实时光栅"));
    if (FarmRendererIndex() == 2 && !FarmFastSite()) return Notice(TEXT("当前场景使用常规硬件光追，高帧率模式适用于富阳内置整厂"));
    if (Lab && !bFallback) return Notice(TEXT("Esc  场景菜单      F2  切换镜头      F3  实验室取景"));
    Notice(bFallback ? TEXT("机体文件不可用，已恢复 01。可返回机库重新选择。") :
                       TEXT("Esc  打开菜单        F1  状态信息        F2  切换镜头"));
}

void FFarmExplore::Configure()
{
    Applied.ApplyRendering();
    // Only the plant components are affected. 0 restores distance-driven LOD.
    static constexpr int32 Lod[] = {2, 0, 1};
    if (Site) Site->Configure(Lod[Applied.Value[FFarmSettings::Plants]]);
    for (auto& Patch : Farm.WindPatches)
        Patch.Mesh->SetForcedLodModel(Lod[Applied.Value[FFarmSettings::Plants]]);
    Farm.ResetViewHistory();
}

float FFarmExplore::Level(int32 Index) const
{
    return Site ? Site->Lights.Level(LightAisle, Index) : Farm.Lighting.Level(Index);
}
// Timed eye-level inspection is independent of the aircraft's take-off delay.
bool FFarmExplore::WalkingRoute() const
{
    return Site && !Site->bExternal && Camera == EFarmCamera::Stroll;
}

bool FFarmExplore::LocalPlayback() const
{
    return Site && Site->bRecorded && !Site->bExternal && !WalkingRoute() && !RigEditor;
}

double FFarmExplore::ViewTime() const
{
    return WalkingRoute() ? Site->Time : SourceTime();
}

float FFarmExplore::Progress() const
{
    if (Site && Site->bExternal) return 0;
    if (Site && (!Site->bRecorded || WalkingRoute())) return Site->Time / Site->Walk.Duration();
    return Farm.Replay.Num() > 1 ? float(Farm.Step) / (Farm.Replay.Num() - 1) : 0;
}
int32 FFarmExplore::SourceIndex() const { return bLoaded ? Farm.Replay[Farm.Step].Index : INDEX_NONE; }
double FFarmExplore::SourceTime() const
{
    if (Site && !Site->bRecorded) return Site->Time;
    return bLoaded ? Farm.Replay[Farm.Step].Time : 0;
}

double FFarmExplore::Duration() const
{
    if (Site && Site->bExternal) return 0;
    return Site && (!Site->bRecorded || WalkingRoute()) ? Site->Walk.Duration() : bLoaded ? Farm.Replay.Last().Time : 0;
}

bool FFarmExplore::CanContinue() const
{
    if (!bLoaded || bApplyMap || (Site && Site->bExternal != (Selected[2] == 3))) return false;
    if (Lab || LabSelected()) return Lab && LabSelected();
    if (!MapPath.IsEmpty()) return MapPath == ActivePath;
    return Site ? Selected[0] == (Site->Map.Farm == TEXT("jiande") ? 2 : 1) &&
                  FPaths::GetBaseFilename(ActivePath) == Site->Map.Farm : !Selected[0];
}

FString FFarmExplore::SceneName() const
{
    if (!MapPath.IsEmpty()) return FPaths::GetBaseFilename(MapPath).Left(26);
    return Cards(EFarmPage::Scenes)[Selected[0]].Label;
}

FString FFarmExplore::SourceStatus() const
{
    if (!Site || !bPlaying) return SceneName();
    if (Site->bExternal) return StreamStatus();
    const FString FarmName = Site->Map.Farm == TEXT("jiande") ? TEXT("建德") : TEXT("富阳");
    return FarmName + TEXT("    /    ") + Site->Status + TEXT("    ") + Site->Aisle;
}

// Only the local real-time viewer has a known next pose. Never bridge a
// discontinuity, extrapolate, or use display poses as input to a camera rig.
double FFarmExplore::ReplayFraction(double Remainder) const
{
    if (!(Remainder > 0.) || (!Lab && (!bRealtimeReplay || !LocalPlayback())) || Preview || Farm.bResearch ||
        !Farm.Replay.IsValidIndex(Farm.Step + 1)) return 0.;
    const auto& A = Farm.Replay[Farm.Step];
    const auto& B = Farm.Replay[Farm.Step + 1];
    const double Span = B.Time - A.Time;
    if (!(Remainder < Span && Span <= .1) || B.Index != A.Index + 1 ||
        A.SessionId != B.SessionId || A.SourceKind != B.SourceKind || A.LayoutHash != B.LayoutHash ||
        FVector::DistSquared(A.Position, B.Position) > 120. * 120. ||
        A.Rotation.AngularDistance(B.Rotation) > FMath::DegreesToRadians(25.)) return 0.;
    return Remainder / Span;
}

FFarmWalkShot FFarmExplore::TrackedView()
{
    const auto& Walk = Site->Walk;
    auto Shot = Walk.Track(Farm.Replay, Farm.Step, Camera, Site->bRecorded ? -1 : Site->Time);
    if (BodyFraction <= 0.) return Shot;
    const auto Next = Walk.Track(Farm.Replay, Farm.Step + 1, Camera);
    const FVector Target = FMath::Lerp(Farm.Replay[Farm.Step].Position, Farm.Replay[Farm.Step + 1].Position, BodyFraction);
    // If a rack blocks interpolation, hold the same complete sample for both.
    if (!Walk.InterpolateTrack(Shot, Next, Target, BodyFraction)) ApplyPose(0., true);
    return Shot;
}

void FFarmExplore::ApplyPose(double Remainder, bool bBodyOnly)
{
    const auto& Frame = Farm.Replay[Farm.Step];
    const double Fraction = ReplayFraction(Remainder);
    if (bBodyOnly && Fraction == BodyFraction) return;
    BodyFraction = Fraction;
    // Keep the exact completed source frame, sparse organ data, RPM and shaft
    // phases. Only the displayed rigid transforms follow the continuous eye.
    TOptional<FFarmFrame> Display;
    if (Fraction > 0.)
    {
        const auto& Next = Farm.Replay[Farm.Step + 1];
        auto& Pose = Display.Emplace(Frame);
        Pose.Position = FMath::Lerp(Frame.Position, Next.Position, Fraction);
        Pose.Rotation = FQuat::Slerp(Frame.Rotation, Next.Rotation, Fraction);
        Pose.Gimbal = FQuat::Slerp(Frame.Gimbal, Next.Gimbal, Fraction);
        for (auto& Pair : Pose.Gimbals)
            if (const FQuat* Joint = Next.Gimbals.Find(Pair.Key))
                Pair.Value = FQuat::Slerp(Pair.Value, *Joint, Fraction);
    }
    if (Lab && Farm.AirframeId == TEXT("01"))
    {
        // 01's landing gear extends 1.35 cm lower than the common 03/04 mesh.
        if (!Display.IsSet()) Display.Emplace(Frame);
        Display->Position.Z += 1.35;
    }
    const auto& Shown = Display.IsSet() ? Display.GetValue() : Frame;
    if (bBodyOnly || Lab)
    {
        if (!Farm.ApplyBody(Shown)) return Farm.Stop(false);
        if (Lab && !bBodyOnly) Spotlight.Apply(Farm.Body, Farm.AirframeId, Frame);
        return;
    }
    TConstArrayView<uint8> Values;
    if (Site && Site->Recording)
    {
        if (!Site->Recording->Payload(Frame, Values)) return Farm.Stop(false);
    }
    else Values = MakeArrayView(Farm.Sparse).Slice(Frame.Offset, Frame.Count * 20);
    if (!Farm.Apply(Shown, Values)) return Farm.Stop(false);
    Spotlight.Apply(Farm.Body, Farm.AirframeId, Frame);
    bHoldVelocity = true;
}

void FFarmExplore::Restart()
{
    if (Site && Site->bExternal)
    {
        if (!LiveFrames)
        {
            for (auto& Part : Farm.Body) Part.Value->SetHiddenInGame(true);
            bPaused = true;
        }
        return;
    }
    Farm.Step = 0;
    Farm.LastIndex = INDEX_NONE;
    if (Site && Site->bRecorded) Farm.Stride = 1;
    for (auto& Patch : Farm.WindPatches) Patch.ActiveThrough = INDEX_NONE;
    Budget = Angle = 0;
    if (Site) Site->Time = 0;
    bPaused = bEnded = !Site && Farm.Replay.Num() <= 1;
    ApplyPose();
}

// The default checks every state. Optional local playback selects the latest
// recorded pose due this frame. Neither clock accumulates menu or pause time.
void FFarmExplore::Advance(float Dt)
{
    if (Site && Site->bExternal) return;
    if (Site && !Site->bRecorded)
    {
        if (!bPaused && !bEnded)
        {
            Site->Time = FMath::Min(Site->Time + Dt, Site->Walk.Duration());
            bPaused = bEnded = Site->Time >= Site->Walk.Duration();
        }
        if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
        return;
    }
    // The pose budget below is always evaluated in source time. Pausing or
    // finishing the local walk must not seek or re-time the recording.
    if (!bPaused && !bEnded && WalkingRoute())
    {
        Site->Time = FMath::Min(Site->Time + Dt, Site->Walk.Duration());
        if (Site->Time >= Site->Walk.Duration())
        {
            bPaused = true;
            Notice(TEXT("漫游结束     空格  重新漫游     F2  切换镜头"));
        }
    }
    // A recording may contain only the initial pose. Its end must not
    // truncate the independent aisle tour or access a nonexistent next pose.
    if (!WalkingRoute() && Farm.Step + 1 >= Farm.Replay.Num()) bPaused = bEnded = true;
    if (!bPaused && !bEnded && Farm.Step + 1 < Farm.Replay.Num())
    {
        int32 Next = Farm.Step + 1;
        const double Current = SourceTime();
        const double Interval = Farm.Replay[Next].Time - Current;
        Budget += Dt;
        if (Budget >= Interval)
        {
            if (Lab || (bRealtimeReplay && LocalPlayback()))
            {
                const double Target = Current + Budget;
                while (Next + 1 < Farm.Replay.Num() && Farm.Replay[Next + 1].Time <= Target) ++Next;
                Budget = FMath::Max(0., Target - Farm.Replay[Next].Time);
            }
            else Budget = FMath::Clamp(Budget - Interval, 0., FMath::Max(0., Interval));
            // Match the film player. Consecutive presentations can be several
            // source samples apart without a camera cut or LOD history reset.
            if (Site && Site->bRecorded) Farm.Stride = Next - Farm.Step;
            Farm.Step = Next;
            ApplyPose(Budget);
            if (Next + 1 == Farm.Replay.Num() && !WalkingRoute())
            {
                bPaused = bEnded = true;
                Notice(TEXT("巡检结束     空格  重新播放     F2  切换镜头"));
            }
            return;
        }
    }
    if (Lab || BodyFraction > 0. || (bRealtimeReplay && LocalPlayback())) ApplyPose(Budget, true);
    if (bHoldVelocity)
    {
        Farm.SettleMotion();
        bHoldVelocity = false;
    }
}

void FFarmExplore::SetCamera(EFarmCamera Next)
{
    FramedAisle = 0;
    LabView = 0;
    Camera = Next;
    if (BodyFraction > 0. && WalkingRoute()) ApplyPose(0., true);
    Record(TEXT("camera"));
    if (Camera == EFarmCamera::Free)
    {
        Farm.View = TEXT("free");
        if (Page == EFarmPage::Loading || !bPlaying || Page == EFarmPage::Home || Page == EFarmPage::Modes)
        {
            Eye = Site ? Site->Walk.Tour(0).Eye : FVector(432, 5, 163);
            Look = Site ? Site->Walk.Tour(0).Look : FRotator(-3, -3, 0);
            if (Lab) { Eye = FVector(378, 457, 160); Look = FRotator(-6, -7, 0); }
        }
        else
        {
            Eye = Farm.Observer->GetActorLocation();
            Look = Farm.Observer->GetActorRotation();
        }
    }
    else if (Camera == EFarmCamera::Stroll) Farm.View = TEXT("stroll");
    else if (Camera == EFarmCamera::Follow) Farm.View = TEXT("follow");
    else
    {
        Angle = 0;
        Farm.View = TEXT("orbit");
    }
    Farm.SetLens();
    Observe(0);
    Notice(CameraName(Camera));
}

bool FFarmExplore::CanFrameAisle() const
{
    return Camera == EFarmCamera::Free && Site && !Site->bExternal && MapPath.IsEmpty() &&
           Site->Map.LayoutId == TEXT("fuyang-strawberry-5x15") && Site->Map.Revision == 1;
}

void FFarmExplore::FrameAisle(bool ThirdOnEntry)
{
    if (!CanFrameAisle()) return;
    // Only the viewing camera moves. No pause, plant, lighting or quality change.
    const int32 Next = ThirdOnEntry || FramedAisle == 1 ? 3 : (FramedAisle == 0 ? 1 : 0);
    if (Next)
    {
        const FVector Point(949.46, Next == 1 ? -1.09 : -341.09, 144.);
        if (Site->Walk.Aisle(Point) != (Next == 1 ? TEXT("A01") : TEXT("A03"))) return;
        if (!FramedAisle)
        {
            ReturnEye = Eye;
            ReturnLook = Look;
        }
        Eye = Point;
        Look = FRotator(-9.64, 1.135, 1.90);
    }
    else
    {
        Eye = ReturnEye;
        Look = ReturnLook;
        Farm.SetLens();
    }
    FramedAisle = Next;
    Velocity = FVector::ZeroVector;
    Farm.ResetViewHistory();
    Observe(0);
    Record(Next == 1 ? TEXT("reference_a01") : Next == 3 ? TEXT("reference_a03") : TEXT("reference_return"));
    Notice(Next == 1 ? TEXT("富阳  A01    F3  切到第三廊") :
           Next == 3 ? TEXT("富阳  A03    F3  返回原位置") : TEXT("已返回原位置"));
}

void FFarmExplore::Move(float Dt, const FVector& Axis, const FVector2D& Mouse, bool Fast)
{
    Look.Yaw = FRotator::NormalizeAxis(Look.Yaw + Mouse.X * .17);
    Look.Pitch = FMath::Clamp(Look.Pitch + Mouse.Y * .17, -88., 88.);
    const FVector Right = FRotator(0, Look.Yaw, 0).RotateVector(FVector::RightVector);
    const FVector Direction = Look.Vector() * Axis.X + Right * Axis.Y + FVector::UpVector * Axis.Z;
    const FVector Goal = Direction.GetSafeNormal() * Speed * (Fast ? 260. : 100.);
    // Integrate the velocity filter exactly so stopping distance is independent of FPS.
    constexpr double Response = 16; // per second
    const double Weight = 1. - FMath::Exp(-Response * Dt);
    const FVector Dest = Eye + Goal * Dt + (Velocity - Goal) * (Weight / Response);
    Eye = Site ? Site->Walk.Move(Eye, Dest) : Dest;
    Velocity += (Goal - Velocity) * Weight;
    // Limit travel to the short bay without adding collisions to research meshes.
    if (Lab) Eye = Eye.BoundToBox(FVector(10, 10, 10), FVector(1790, 790, 280));
    else if (!Site) Eye = Eye.BoundToBox(FVector(385, -106, 8), FVector(1015, 106, 320));
}

void FFarmExplore::Observe(float Dt)
{
    auto* CameraComponent = Farm.Observer->GetCameraComponent();
    if (Camera == EFarmCamera::Free)
    {
        Farm.Observer->SetActorLocationAndRotation(Eye, Look);
        if (FramedAisle)
        {
            // Preserve the portrait reference's vertical coverage in any window.
            int32 Width = 0, Height = 0;
            Controller->GetViewportSize(Width, Height);
            const double Aspect = Width > 0 && Height > 0 ? double(Width) / Height : 16. / 9.;
            const double HalfY = FMath::Tan(FMath::DegreesToRadians(34.3591 * .5)) * (16. / 9.);
            CameraComponent->bOverrideAspectRatioAxisConstraint = true;
            CameraComponent->SetAspectRatioAxisConstraint(AspectRatio_MaintainXFOV);
            CameraComponent->SetFieldOfView(float(FMath::RadiansToDegrees(2. * FMath::Atan(HalfY * Aspect))));
            CameraComponent->PostProcessSettings.DepthOfFieldFocalDistance = 255.f;
            CameraComponent->PostProcessSettings.DepthOfFieldFstop = 9.f;
        }
        else CameraComponent->SetFieldOfView(Lab ? 88 : 78);
    }
    else if (Site)
    {
        const auto Shot = WalkingRoute()
            ? Site->Walk.Tour(Site->Time)
            : TrackedView();
        Farm.Observer->SetActorLocationAndRotation(Shot.Eye, Shot.Look);
        CameraComponent->SetFieldOfView(Shot.Fov);
        CameraComponent->PostProcessSettings.DepthOfFieldFocalDistance = Shot.Focus;
    }
    else if (Lab)
    {
        if (!bPaused) Angle += Dt * .43;
        const auto& Pose = Farm.Replay[Farm.Step];
        const auto& Next = Farm.Replay[FMath::Min(Farm.Step+1,Farm.Replay.Num()-1)];
        const FVector Target = FMath::Lerp(Pose.Position, Next.Position, BodyFraction);
        const FQuat Heading = FQuat::Slerp(Pose.Rotation, Next.Rotation, BodyFraction);
        FVector Offset = Heading.RotateVector(FVector(-155, 0, 49));
        if (Camera == EFarmCamera::Orbit) Offset = FVector(107*FMath::Cos(Angle), 107*FMath::Sin(Angle), 43);
        if (Camera == EFarmCamera::Stroll) Offset = FVector(-203, 71, 65);
        const FVector Point = (Target + Offset).BoundToBox(FVector(380,145,68),FVector(1710,472,232));
        Farm.Observer->SetActorLocationAndRotation(Point, (Target-Point).Rotation());
        CameraComponent->SetFieldOfView(80);
    }
    else if (Camera == EFarmCamera::Orbit)
    {
        if (!bPaused) Angle += Dt * .55;
        const FVector Center = Farm.Replay[Farm.Step].Position;
        // An elevated ellipse avoids intersecting the rotor ring in a one-metre aisle.
        const FVector Offset(83 * FMath::Cos(Angle), 34 * FMath::Sin(Angle), 43);
        Farm.Observer->SetActorLocationAndRotation(Center + Offset, (-Offset).Rotation());
        CameraComponent->SetFieldOfView(76);
        CameraComponent->PostProcessSettings.DepthOfFieldFocalDistance = Offset.Size();
    }
    else Farm.PositionObserver(Farm.Replay[Farm.Step]);
    if (Site)
    {
        TConstArrayView<FVector> Cameras;
        if (Preview) Cameras = Preview->Eyes();
        Site->Update(Farm, Farm.Observer->GetActorLocation(), Cameras);
    }
}

void FFarmExplore::Key(FKey Button)
{
    if (Button == EKeys::Escape) return Back();
    if (Page != EFarmPage::World) return;
    if (Button == EKeys::F1)
    {
        bHUD = !bHUD;
        if (!Applied.Value[FFarmSettings::Stats]) Timings.Reset();
    }
    if (Button == EKeys::F2) SetCamera(EFarmCamera((int32(Camera) + 1) % int32(EFarmCamera::Count)));
    if (Button == EKeys::F3)
    {
        if (Lab) NextLabView();
        else FrameAisle();
    }
    if (Button == EKeys::L && Farm.Replay.IsValidIndex(Farm.Step) &&
        (!Site || !Site->bExternal || LiveFrames))
    {
        Notice(Spotlight.Toggle(Farm.Body, Farm.AirframeId, Farm.Replay[Farm.Step]));
        Farm.ResetViewHistory();
    }
    if (Button == EKeys::R && LocalPlayback())
    {
        bRealtimeReplay = !bRealtimeReplay;
        Budget = 0;
        Record(bRealtimeReplay ? TEXT("replay_realtime") : TEXT("replay_all"));
        Notice(bRealtimeReplay ? TEXT("按记录时间播放    R  切换逐帧") : TEXT("逐帧播放    R  切换原速"));
    }
    if (Button == EKeys::SpaceBar) Act(EFarmAction::Pause);
    if (Camera != EFarmCamera::Free) return;
    if (Button == EKeys::MouseScrollUp || Button == EKeys::MouseScrollDown)
    {
        Speed = FMath::Clamp(Speed * (Button == EKeys::MouseScrollUp ? 1.25f : .8f), .1f, 4.f);
        Notice(FString::Printf(TEXT("移动速度   %.2f m/s"), Speed));
    }
}

void FFarmExplore::Update(float Delta)
{
    const float Dt = FMath::Clamp(Delta, 0.f, .1f);
    SincePage += Dt;
    if (bPlaying && bLoaded && Page != EFarmPage::World && Page != EFarmPage::Loading)
        UpdateMenuBackdrop();
    if (Events && !bMenuReady && Page == EFarmPage::Home && Menu &&
        Menu->GetCachedGeometry().GetLocalSize().X > 0)
    {
        bMenuReady = true;
        Record(TEXT("menu_ready"));
    }
    MessageTime -= Dt;
    if (Page == EFarmPage::World && SincePage > Dt && (bHUD || Applied.Value[FFarmSettings::Stats]))
        Timings.Sample(Delta);
    if (Site && Site->bExternal && bLoaded && Page != EFarmPage::Loading)
    {
        PollObserver();
        if (Farm.bFinished) return;
    }
    if (RigJourney && CheckRigJourney()) return;
    if (CheckMode == TEXT("site") && Page == EFarmPage::World)
    {
        FString StressCase;
        if (FParse::Value(FCommandLine::Get(), TEXT("PreviewStress="), StressCase))
            return CheckPreviewStress(StressCase);
        if (FParse::Param(FCommandLine::Get(), TEXT("ReplayLensCheck"))) return CheckReplayLenses();
    }
    if (RigEditor) return UpdateRig(Dt);
    if (MapEditor) return UpdateMap();
    if (bShowRig && Page == EFarmPage::World)
    {
        bShowRig = false;
        OpenRig(true, CheckMode != TEXT("rig"));
        if (!RigEditor && CheckMode == TEXT("rig")) Farm.Stop(false);
        return;
    }
    if (Tour) Tour->Tick(*this);
    if (Farm.bFinished) return;
    if (Page == EFarmPage::KeepDisplay && !ConfirmSeconds()) return RevertDisplay();
    if (Page == EFarmPage::Inspect)
    {
        Model.Update(Dt);
        if (!MenuBenchmark) return;
    }
    if (CheckMode == TEXT("site") && FParse::Param(FCommandLine::Get(), TEXT("LightingJourney")))
        return CheckLightingJourney();
    if (Page == EFarmPage::Loading) return Load();
    if (CheckMode == TEXT("lab")) return CheckLab();
    if (Benchmark) return UpdateBenchmark();
    if (CheckMode == TEXT("site") && FParse::Param(FCommandLine::Get(), TEXT("DimmerCheck"))) return CheckDimmer();
    if (CheckMode == TEXT("site") && FParse::Param(FCommandLine::Get(), TEXT("SpotCheck"))) return CheckSpotlight();
    if (CheckMode == TEXT("site")) return CheckSite();
    if (Page != EFarmPage::World)
    {
        // The live view behind the dimmers still renders while movement is paused.
        if (Site && bLoaded && Farm.Observer && Site->Lights.GuardsTurns())
            Site->Lights.UpdateSampling(*Farm.Observer->GetCameraComponent());
        if (bLoaded && bHoldVelocity)
        {
            Farm.SettleMotion();
            bHoldVelocity = false;
        }
        return;
    }
    for (FKey Button : {EKeys::Escape, EKeys::SpaceBar, EKeys::F1, EKeys::F2, EKeys::F3, EKeys::R, EKeys::L, EKeys::MouseScrollUp, EKeys::MouseScrollDown})
        if (Controller->WasInputKeyJustPressed(Button)) Key(Button);
    if (Page != EFarmPage::World) return;
    Advance(bRealtimeReplay && LocalPlayback() ? FMath::Max(0.f, Delta) : Dt);
    if (Camera == EFarmCamera::Free)
    {
        auto Down = [&](FKey Button) -> int32 { return Controller->IsInputKeyDown(Button); };
        FVector Axis(Down(EKeys::W) - Down(EKeys::S), Down(EKeys::D) - Down(EKeys::A), Down(EKeys::E) - Down(EKeys::Q));
        float X = 0, Y = 0;
        // UE's processed axis includes a 0.07 sensitivity and mouse smoothing.
        // Raw counts already accumulate over the frame. Do not scale by Delta.
        if (SincePage > Dt && Controller->PlayerInput)
        {
            X = Controller->PlayerInput->GetRawKeyValue(EKeys::MouseX);
            Y = Controller->PlayerInput->GetRawKeyValue(EKeys::MouseY);
        }
        Move(Dt, Axis, FVector2D(X, Y), Down(EKeys::LeftShift) || Down(EKeys::RightShift));
    }
    Observe(Dt);
    if (Events) Record(TEXT("frame"));
}
