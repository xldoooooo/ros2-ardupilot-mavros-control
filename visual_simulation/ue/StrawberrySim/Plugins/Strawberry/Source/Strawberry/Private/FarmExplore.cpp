// Local, replay-only interaction. The solver interface and both calibrated
// cameras never enter this path.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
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
        {TEXT("fuyang-full"), TEXT("富阳全厂"), TEXT("即将开放"), TEXT("row"), false, EFarmCamera::Free,
         TEXT("完整厂房将包含多条栽培通道和设备区。\n当前包仅包含富阳六米样板及其回放。")},
        {TEXT("jiande"), TEXT("建德全厂"), TEXT("即将开放"), TEXT("truss"), false, EFarmCamera::Free,
         TEXT("建德的厂房布局和巡检路线需要单独接入。\n预览使用富阳样板占位。")}
    };
    static const TArray<FFarmCard> Aircraft = {
        {TEXT("01"), TEXT("01   原型机"), TEXT("侧置单云台   /   外置电池接头"), TEXT("quad01"), true},
        {TEXT("03"), TEXT("03   巡检机"), TEXT("ODIN1   /   顶置单云台"), TEXT("quad03"), true},
        {TEXT("04"), TEXT("04   双云台巡检机"), TEXT("ODIN1   /   对称双云台"), TEXT("quad04"), true},
        {TEXT("models"), TEXT("更多机型"), TEXT("即将开放"), TEXT("reverse"), false, EFarmCamera::Free,
         TEXT("现有 01、03 和 04 共用巡检回放。\n其他机型需接入几何、旋翼枢轴和状态定义。")},
        {TEXT("payload"), TEXT("载荷与传感器"), TEXT("即将开放"), TEXT("inspect"), false, EFarmCamera::Free,
         TEXT("当前科研接口保留下视与云台两路相机。\n04 增加外观和云台运动，不改变图像输出。")}
    };
    static const TArray<FFarmCard> Modes = {
        {TEXT("free"), TEXT("自由探索"), TEXT("独立控制观察相机"), TEXT("row"), true},
        {TEXT("stroll"), TEXT("自动巡检"), TEXT("沿巡检路线移动"), TEXT("inspect"), true, EFarmCamera::Stroll},
        {TEXT("pilot"), TEXT("手动驾驶"), TEXT("即将开放"), TEXT("craft"), false, EFarmCamera::Free,
         TEXT("此处预留仿真飞行输入与飞行状态显示。\n自由探索中的键鼠只控制观察相机。")},
        {TEXT("sitl"), TEXT("SITL 联调"), TEXT("即将开放"), TEXT("aisle"), false, EFarmCamera::Free,
         TEXT("预留隔离的软件在环状态流和仿真控制入口。\n当前交互程序只读取本地回放，不连接飞控。")}
    };
    static const TArray<FFarmCard> Tools = {
        {TEXT("editor"), TEXT("场景编辑"), TEXT("即将开放"), TEXT("aisle"), false, EFarmCamera::Free,
         TEXT("预留栽培架、灯具及设备的布局编辑。\n当前样板的几何和器官编号固定。")},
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
    FString Requested;
    if (FParse::Value(Cmd,TEXT("Airframe="),Requested))
    {
        const int32 Index = Cards(EFarmPage::Aircraft).IndexOfByPredicate(
            [&](const FFarmCard& Entry) { return Entry.Available && Entry.Id == Requested; });
        if (Index != INDEX_NONE) Selected[1] = Index;
    }
    if (FParse::Param(Cmd, TEXT("ExploreCheck")) && FParse::Param(Cmd, TEXT("RenderOffscreen")) &&
        FParse::Value(Cmd, TEXT("FarmOutput="), Farm.Output))
    {
        SettingsPath = Farm.Output / TEXT("Explore.json");
        Tour = MakeShared<FFarmTour>();
    }
    const bool ReadOK = FParse::Param(Cmd, TEXT("ExploreDefaults")) || Applied.Read(SettingsPath);
    if (!Tour && !FParse::Param(Cmd, TEXT("RenderOffscreen"))) Applied.ApplyDisplay();
    Menu = SNew(SFarmMenu, this);
    Farm.GetWorld()->GetGameViewport()->AddViewportWidgetContent(Menu.ToSharedRef(), 20);
    Show(EFarmPage::Home);
    if (!ReadOK) Notice(TEXT("部分设置无法读取，已使用默认值"));
}

void FFarmExplore::Close()
{
    Model.Close();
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

void FFarmExplore::Show(EFarmPage To)
{
    if (To != EFarmPage::Inspect && To != EFarmPage::Quit && Model.Image()) Model.Close();
    if (To != EFarmPage::World) MessageTime = 0;
    Page = To;
    SincePage = 0;
    Velocity = FVector::ZeroVector;
    Menu->Refresh();
    const bool World = Page == EFarmPage::World;
    auto* Viewport = Farm.GetWorld()->GetGameViewport();
    Viewport->bDisableWorldRendering = !bPlaying || !bLoaded;
    if (World || Page == EFarmPage::Loading) Applied.ApplyRendering();
    else if (auto* Rate = IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS")))
        Rate->Set(bPlaying ? 30 : 60, ECVF_SetByCode);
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
    if (Page == EFarmPage::Loading) return;
    if (Page == EFarmPage::Quit) return Show(QuitFrom);
    if (Page == EFarmPage::Home)
    {
        if (bLoaded) return Act(EFarmAction::Continue);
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
    case A::Info:
        if (!Cards(Page).IsValidIndex(Index) || Cards(Page)[Index].Available) return;
        InfoFrom = Page;
        InfoIndex = Index;
        return Show(P::Details);
    case A::Inspect:
    {
        FString Folder = FPaths::ProjectDir() / TEXT("../data");
        FParse::Value(FarmArguments(), TEXT("FarmData="), Folder);
        if (!Model.Open(*Farm.GetWorld(), FPaths::ConvertRelativePathToFull(Folder) / TEXT("fuyang"), Aircraft().Id))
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
        Selected[Slot] = Index;
        if (Page == P::Modes) return Start();
        if (Page == P::Aircraft) return Act(A::Inspect);
        return Show(P::Modes);
    }
    case A::Start: return Start();
    case A::Continue:
        if (!bLoaded) return;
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
        if (bEnded) Restart();
        else bPaused = !bPaused;
        Notice(bPaused ? TEXT("仿真已暂停") : TEXT("正在播放"));
        if (Page != P::World) Show(P::World);
        return;
    case A::Replay:
        Restart();
        Notice(TEXT("已从起点重新播放"));
        return Show(P::World);
    case A::Lights: return Show(P::Lights);
    case A::Home:
        bPlaying = false;
        return Show(P::Home);
    case A::Back: return Back();
    case A::Quit:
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
    case A::Keep: return CommitSettings();
    case A::Defaults:
        Draft = FFarmSettings();
        return Notice(TEXT("已重置，应用后生效"));
    case A::Circuit:
        return SetLevel(Index, Level(Index) + Direction * .05f);
    case A::LightAll:
        Farm.Lighting.Set(TEXT("All"), Index);
        break;
    case A::ResetLights:
        for (int32 I = 0; I < InitialLight.Num(); ++I)
            Farm.Lighting.Set(FFarmLighting::Name(I), InitialLight[I]);
        break;
    }
    Farm.ResetViewHistory();
}

void FFarmExplore::SetLevel(int32 Index, float Value)
{
    if (Index < 0 || Index > FFarmLighting::Roof) return;
    Value = FMath::Clamp(Value, 0.f, 1.f);
    if (FMath::IsNearlyEqual(Level(Index), Value)) return;
    Farm.Lighting.Set(FFarmLighting::Name(Index), Value);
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
    Applied = Draft;
    if (bLoaded) Configure();
    Show(bPlaying ? EFarmPage::Pause : EFarmPage::Home);
    Notice(Applied.Write(SettingsPath) ? TEXT("设置已应用并保存") : TEXT("已应用，配置文件写入失败"));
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

void FFarmExplore::Start()
{
    if (bLoaded && !FitAircraft()) return;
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
}

void FFarmExplore::Load()
{
    if (LoadDelay > 0)
    {
        if (--LoadDelay > 0) return;
        Farm.InitializeScene();
        if (Farm.bFinished) return;
        for (int32 I = 0; I <= FFarmLighting::Roof; ++I) InitialLight.Add(Level(I));
        bLoaded = true;
        Configure();
        // A partial data copy can still use the 01 embedded in the room.
        // Complete the normal camera and warmup sequence before showing it.
        bFallback = !FitAircraft();
        if (bFallback) Selected[1] = 0;
        Restart();
        SetCamera(Camera);
        Farm.GetWorld()->GetGameViewport()->bDisableWorldRendering = false;
    }
    Observe(0);
    if (Farm.Warmup > 0)
    {
        Farm.WarmupStep();
        return;
    }
    Show(EFarmPage::World);
    Notice(bFallback ? TEXT("机体文件不可用，已恢复 01。可返回机库重新选择。") :
                       TEXT("Esc  打开菜单        F1  状态信息        F2  切换镜头"));
}

void FFarmExplore::Configure()
{
    Applied.ApplyRendering();
    // Only the plant components are affected. 0 restores distance-driven LOD.
    static constexpr int32 Lod[] = {2, 0, 1};
    for (auto& Patch : Farm.WindPatches)
        Patch.Mesh->SetForcedLodModel(Lod[Applied.Value[FFarmSettings::Plants]]);
    Farm.ResetViewHistory();
}

float FFarmExplore::Level(int32 Index) const { return Farm.Lighting.Level(Index); }
float FFarmExplore::Progress() const
{
    return Farm.Replay.Num() > 1 ? float(Farm.Step) / (Farm.Replay.Num() - 1) : 0;
}
int32 FFarmExplore::SourceIndex() const { return bLoaded ? Farm.Step : INDEX_NONE; }
double FFarmExplore::SourceTime() const { return bLoaded ? Farm.Replay[Farm.Step].Time : 0; }

void FFarmExplore::ApplyPose()
{
    const auto& Frame = Farm.Replay[Farm.Step];
    if (!Farm.Apply(Frame, MakeArrayView(Farm.Sparse).Slice(Frame.Offset, Frame.Count * 20)))
        Farm.Stop(false);
    bHoldVelocity = true;
}

void FFarmExplore::Restart()
{
    Farm.Step = 0;
    Farm.LastIndex = INDEX_NONE;
    for (auto& Patch : Farm.WindPatches) Patch.ActiveThrough = INDEX_NONE;
    Budget = Angle = 0;
    bPaused = bEnded = Farm.Replay.Num() <= 1;
    ApplyPose();
}

// Advance at most one source state per render. Never accumulate menu or pause time.
void FFarmExplore::Advance(float Dt)
{
    if (!bPaused && !bEnded)
    {
        const int32 Next = Farm.Step + 1;
        const double Interval = Farm.Replay[Next].Time - SourceTime();
        Budget += Dt;
        if (Budget >= Interval)
        {
            Budget = FMath::Clamp(Budget - Interval, 0., FMath::Max(0., Interval));
            Farm.Step = Next;
            ApplyPose();
            if (Next + 1 == Farm.Replay.Num())
            {
                bPaused = bEnded = true;
                Notice(TEXT("巡检结束     空格  重新播放     F2  切换镜头"));
            }
            return;
        }
    }
    if (bHoldVelocity)
    {
        Farm.SettleMotion();
        bHoldVelocity = false;
    }
}

void FFarmExplore::SetCamera(EFarmCamera Next)
{
    Camera = Next;
    if (Camera == EFarmCamera::Free)
    {
        Farm.View = TEXT("free");
        if (Page == EFarmPage::Loading || !bPlaying || Page == EFarmPage::Home || Page == EFarmPage::Modes)
        {
            Eye = FVector(432, 5, 163);
            Look = FRotator(-3, -3, 0);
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
    Eye += Goal * Dt + (Velocity - Goal) * (Weight / Response);
    Velocity += (Goal - Velocity) * Weight;
    // Limit travel to the short bay without adding collisions to research meshes.
    Eye = Eye.BoundToBox(FVector(385, -106, 8), FVector(1015, 106, 320));
}

void FFarmExplore::Observe(float Dt)
{
    auto* CameraComponent = Farm.Observer->GetCameraComponent();
    if (Camera == EFarmCamera::Free)
    {
        Farm.Observer->SetActorLocationAndRotation(Eye, Look);
        CameraComponent->SetFieldOfView(78);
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
    MessageTime -= Dt;
    if (Page == EFarmPage::World && SincePage > Dt && (bHUD || Applied.Value[FFarmSettings::Stats]))
        Timings.Sample(Delta);
    if (Tour) Tour->Tick(*this);
    if (Farm.bFinished) return;
    if (Page == EFarmPage::KeepDisplay && !ConfirmSeconds()) return RevertDisplay();
    if (Page == EFarmPage::Inspect) return Model.Update(Dt);
    if (Page == EFarmPage::Loading) return Load();
    if (Page != EFarmPage::World)
    {
        if (bLoaded && bHoldVelocity)
        {
            Farm.SettleMotion();
            bHoldVelocity = false;
        }
        return;
    }
    for (FKey Button : {EKeys::Escape, EKeys::SpaceBar, EKeys::F1, EKeys::F2, EKeys::MouseScrollUp, EKeys::MouseScrollDown})
        if (Controller->WasInputKeyJustPressed(Button)) Key(Button);
    if (Page != EFarmPage::World) return;
    Advance(Dt);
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
}
