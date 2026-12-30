// An explicit viewer restart, never a second RHI in an existing render session.
#include "FarmRestart.h"
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmRecording.h"
#include "FarmSite.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformProcess.h"
#include "Hash/Blake3.h"
#include "Serialization/JsonSerializer.h"
#if PLATFORM_WINDOWS && !WITH_EDITOR
#include "Windows/WindowsHWrapper.h"
#endif

namespace FarmRestart
{
// Consume the one-use receipt before RHI initialization, then transfer it in memory.
static TSharedPtr<FJsonObject> Handoff;

bool LocalMap(const FString& Map)
{
    return Map.IsEmpty() || (Map.Len() >= 4 && FChar::IsAlpha(Map[0]) && Map[1] == ':' &&
        (Map[2] == '/' || Map[2] == '\\') && Map.EndsWith(TEXT(".json")));
}

// Compare the actual loaded documents and the selected replay frame.
FString Binding(const FFarmSite* Room, const FString& Root, TConstArrayView<FFarmFrame> Replay,
                TConstArrayView<uint8> Sparse, int32 At)
{
    auto Id = MakeShared<FJsonObject>();
    Id->SetStringField(TEXT("root"), Root);
    if (Room)
    {
        if (!Room->Map.Root) return {};
        Id->SetStringField(TEXT("path"), FPaths::ConvertRelativePathToFull(Room->Path));
        Id->SetObjectField(TEXT("map"), Room->Map.Root);
        Id->SetStringField(TEXT("field"), Room->Field);
        Id->SetBoolField(TEXT("external"), Room->bExternal);
    }
    else
    {
        FString Stem, Samples = FPaths::ProjectDir() / TEXT("../samples");
        FParse::Value(FarmArguments(),TEXT("Samples="),Samples);
        if (!FParse::Value(FarmArguments(),TEXT("FarmReplay="),Stem) || Stem.IsEmpty()) return {};
        Id->SetStringField(TEXT("sample"), FPaths::ConvertRelativePathToFull(Samples / Stem));
    }
    if (!Room || !Room->bExternal)
    {
        if (!Replay.IsValidIndex(At)) return {};
        const auto& F = Replay[At];
        Id->SetStringField(TEXT("session"), F.SessionId);
        Id->SetStringField(TEXT("rig"), F.RigHash);
        Id->SetStringField(TEXT("source"), F.SourceKind);
        Id->SetNumberField(TEXT("frames"), Replay.Num());
        Id->SetNumberField(TEXT("frame"), F.Index);
        Id->SetNumberField(TEXT("t"), F.Time);
        Id->SetNumberField(TEXT("source_s"), F.Source);
        Id->SetStringField(TEXT("position"), F.Position.ToString());
        Id->SetStringField(TEXT("rotation"), F.Rotation.ToString());
        TConstArrayView<uint8> Data;
        if (Room && Room->Recording)
        {
            if (!Room->Recording->Payload(F,Data)) return {};
        }
        else if (F.Count > 0)
        {
            if (F.Offset < 0 || F.Offset + int64(F.Count)*20 > Sparse.Num()) return {};
            Data = Sparse.Slice(F.Offset,F.Count*20);
        }
        if (Data.Num()) Id->SetStringField(TEXT("motion"), LexToString(FBlake3::HashBuffer(Data.GetData(),Data.Num())));
    }
    FString Json;
    if (!FJsonSerializer::Serialize(Id,TJsonWriterFactory<>::Create(&Json))) return {};
    return LexToString(FBlake3::HashBuffer(*Json, Json.Len() * sizeof(TCHAR)));
}

FString File(const FGuid& Token)
{
    return FPaths::ProjectSavedDir() / (TEXT("Explore-") + Token.ToString(EGuidFormats::Digits) + TEXT(".json"));
}

// The command line can name a one-use receipt in this user's save directory
// only. Never use an executable name, command string or PID supplied by a map.
TSharedPtr<FJsonObject> Pending(FString& Path, uint32& Parent)
{
    const TCHAR* Cmd = FCommandLine::Get();
    FString Name;
    FGuid Token;
    if (!FParse::Value(Cmd, TEXT("FarmResume="), Name) || !FGuid::ParseExact(Name, EGuidFormats::Digits, Token) ||
        !FParse::Param(Cmd, TEXT("Explore")) || FParse::Param(Cmd, TEXT("RenderOffscreen")) ||
        FParse::Param(Cmd, TEXT("Research"))) return {};
    Path = File(Token);
    FString Json, Key;
    TSharedPtr<FJsonObject> Result;
    const int64 Size = IFileManager::Get().FileSize(*Path);
    if (Size <= 0 || Size > 1024 * 1024 || !FFileHelper::LoadFileToString(Json, *Path) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Result) || !Result ||
        !Result->TryGetStringField(TEXT("token"),Key) || Key != Name ||
        !Result->TryGetNumberField(TEXT("pid"),Parent) || !Parent || Parent == FPlatformProcess::GetCurrentProcessId())
        return {};
    return Result;
}
}

void FarmWaitForRestart()
{
#if PLATFORM_WINDOWS && !WITH_EDITOR
    FString Path;
    uint32 Parent;
    auto State = FarmRestart::Pending(Path, Parent);
    if (!State || !IFileManager::Get().Delete(*Path,true)) return;
    int64 Written;
    int32 Mode;
    FString Target;
    const int64 Now = FDateTime::UtcNow().ToUnixTimestamp();
    const TCHAR* Cmd = FCommandLine::Get();
    if (!State->TryGetStringField(TEXT("target"),Target) || !FPaths::IsSamePath(Target,FPlatformProcess::ExecutablePath()) ||
        !State->TryGetNumberField(TEXT("written"),Written) || Written > Now || Written < Now-120 ||
        !State->TryGetNumberField(TEXT("renderer"),Mode) || Mode < 0 || Mode > 2 ||
        FParse::Param(Cmd,TEXT("FarmRaster")) != (Mode == 1) ||
        FParse::Param(Cmd,TEXT("noraytracing")) != (Mode == 1) ||
        FParse::Param(Cmd,TEXT("FarmHardware")) != (Mode != 1) ||
        FParse::Param(Cmd,TEXT("FarmFastRT")) != (Mode == 2)) return;
    // Check and wait on the same handle, with no permission to modify the parent.
    auto Previous = ::OpenProcess(SYNCHRONIZE | PROCESS_QUERY_LIMITED_INFORMATION, false, Parent);
    if (!Previous)
    {
        // ERROR_INVALID_PARAMETER for a nonzero PID means the original game has already closed.
        if (::GetLastError() == ERROR_INVALID_PARAMETER) FarmRestart::Handoff = MoveTemp(State);
        else FPlatformMisc::RequestExit(false);
        return;
    }
    TCHAR Image[4096];
    ::DWORD Length = UE_ARRAY_COUNT(Image);
    const bool SameGame = ::QueryFullProcessImageNameW(Previous, 0, Image, &Length) &&
                          FPaths::IsSamePath(Image, FPlatformProcess::ExecutablePath());
    const bool Timeout = SameGame && ::WaitForSingleObject(Previous, 60000) != WAIT_OBJECT_0;
    ::CloseHandle(Previous);
    if (!SameGame || Timeout) return FPlatformMisc::RequestExit(false);
    FarmRestart::Handoff = MoveTemp(State);
#endif
}

// Isolate the new process's cold lighting step. The desktop restart test
// covers the actual parent exit, receipt consumption and RHI selection.
void FFarmExplore::CheckLightingRetry()
{
    using P = EFarmPage;
    auto Fail = [this]
    {
        UE_LOG(LogFarm, Error, TEXT("RetryRendererCheck step=%d page=%d resume=%d"),
               CheckStep, int32(Page), int32(Resume.IsValid()));
        Farm.Stop(false);
    };
    FString Profile;
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FarmRaster() || !FParse::Param(Cmd, TEXT("RenderOffscreen")) ||
        !FParse::Value(Cmd, TEXT("UserDir="), Profile) || Profile.IsEmpty()) return Fail();
    // The second fixture is in Fuyang 08's lateral move. Exercise the real
    // post-restart loading path at a non-integral playback time.
    const bool Motion = FParse::Param(Cmd, TEXT("ReplayMotionCheck"));
    const int32 At = Motion ? 27673 : 23;
    const FVector Position(949.46, -341.09, 144.);
    const FRotator Rotation(-9.64, 1.135, 1.9);
    if (Page == P::Loading)
    {
        if (CheckStep == 0 && LightingJob)
        {
            if (!bCanCancelLighting || bLoaded || !PendingSite || PendingSite->bExternal ||
                !PendingSite->Recording || PendingSite->Map.Farm != TEXT("fuyang")) return Fail();
            const auto& Frames = PendingSite->Recording->Frames;
            const FString Key = FarmRestart::Binding(PendingSite.Get(), DataRoot(), Frames, {}, At);
            if (Key.IsEmpty()) return Fail();
            Resume = MakeShared<FJsonObject>();
            Resume->SetStringField(TEXT("binding"), Key);
            Resume->SetNumberField(TEXT("mode"), Selected[2]);
            Resume->SetStringField(TEXT("layout"), PendingSite->Scene->GetStringField(TEXT("layout_hash")));
            Resume->SetNumberField(TEXT("revision"), PendingSite->Map.Revision);
            Resume->SetNumberField(TEXT("step"), At);
            Resume->SetBoolField(TEXT("paused"), true);
            Resume->SetNumberField(TEXT("camera"), int32(EFarmCamera::Free));
            if (Motion)
            {
                if (!bRealtimeReplay || !Frames.IsValidIndex(At + 1)) return Fail();
                const FString Next = FarmRestart::Binding(PendingSite.Get(), DataRoot(), Frames, {}, At + 1);
                if (Next.IsEmpty()) return Fail();
                Resume->SetStringField(TEXT("next_binding"), Next);
                Resume->SetNumberField(TEXT("remainder_s"), .5 * (Frames[At + 1].Time - Frames[At].Time));
                Resume->SetNumberField(TEXT("camera"), int32(EFarmCamera::Follow));
            }
            Resume->SetStringField(TEXT("eye"), Position.ToString());
            Resume->SetStringField(TEXT("look"), Rotation.ToString());
            Resume->SetNumberField(TEXT("reference"), 0);
            TArray<TSharedPtr<FJsonValue>> Levels;
            for (int32 I = 0; I < 65; ++I) Levels.Add(MakeShared<FJsonValueNumber>(I == 0 ? .37 : .85));
            Resume->SetArrayField(TEXT("lights"), MoveTemp(Levels));
            Back();
            CheckStep = 3;
            return;
        }
        return Load();
    }
    if (CheckStep == 3)
    {
        if (Page != P::Modes || !Resume || bLoaded) return Fail();
        Act(EFarmAction::Info, 2);
        if (Page != P::Details) return Fail();
        Back();
        if (Page != P::Modes || !Resume) return Fail();
        Act(EFarmAction::Tab, int32(P::Quit));
        if (Page != P::Quit) return Fail();
        Back();
        if (Page != P::Modes || !Resume) return Fail();
        ++CheckStep;
        return Act(EFarmAction::Card, Selected[2]);
    }
    if (Page != P::World || !bResumeVerified || Resume || !Site || !bPaused || Farm.Step != At ||
        !FMath::IsNearlyEqual(Site->Lights.Level(0, 0), .37f) ||
        !FMath::IsNearlyEqual(Site->Lights.Level(4, 12), .85f)) return Fail();
    if (!Motion)
    {
        if (CheckStep != 4 || !Eye.Equals(Position, .01) || !Look.Equals(Rotation, .01)) return Fail();
        return FinishCheck();
    }
    const auto* Root = Farm.Body.FindRef(TEXT("airframe")).Get();
    const auto& A = Farm.Replay[At];
    const auto& B = Farm.Replay[At + 1];
    auto Placed = [&](double Fraction)
    {
        if (!Root || Farm.Step != At || !FMath::IsNearlyEqual(BodyFraction,Fraction,1.e-6)) return false;
        const FVector P = Root->GetComponentLocation() - Root->GetComponentQuat().RotateVector(Farm.Pivots[TEXT("airframe")]);
        return P.Equals(FMath::Lerp(A.Position,B.Position,Fraction),1.e-5) &&
               Root->GetComponentQuat().Equals(FQuat::Slerp(A.Rotation,B.Rotation,Fraction),1.e-6);
    };
    if (Camera != EFarmCamera::Follow || !Placed(.5)) return Fail();
    if (CheckStep == 4)
    {
        Advance(.25f);
        Observe(0);
        if (!Placed(.5)) return Fail();
        OpenRig(true);
        if (!RigEditor || !Placed(0.)) return Fail();
        bCloseRig = true;
        ++CheckStep;
        return;
    }
    if (CheckStep != 5 || RigEditor || Preview) return Fail();
    const float Tick = float((B.Time - A.Time) * .25);
    Act(EFarmAction::Pause);
    Advance(Tick);
    Observe(0);
    if (bPaused || !Placed(.75)) return Fail();
    Key(EKeys::R);
    Advance(0);
    if (bRealtimeReplay || !Placed(0.)) return Fail();
    UE_LOG(LogFarm, Display, TEXT("ReplayMotionCheck fractional resume, pause, assembly, advance and exact step passed"));
    FinishCheck();
}

void FFarmExplore::CancelRenderer()
{
    Draft.Value[FFarmSettings::Renderer] = Applied.Value[FFarmSettings::Renderer];
    if (Draft.Value[FFarmSettings::Display] != Applied.Value[FFarmSettings::Display] ||
        Draft.Value[FFarmSettings::Resolution] != Applied.Value[FFarmSettings::Resolution])
        RevertDisplay();
    else Show(EFarmPage::Settings);
    Notice(TEXT("已取消切换，当前模式不变"));
}

void FFarmExplore::RestartRenderer()
{
    if (Page != EFarmPage::KeepRenderer || IsEngineExitRequested()) return;
    auto Fail = [this](const TCHAR* Reason)
    {
        CancelRenderer();
        Notice(Reason);
    };
#if PLATFORM_WINDOWS && !WITH_EDITOR
    const TCHAR* Cmd = FCommandLine::Get();
    if (FParse::Param(Cmd,TEXT("RenderOffscreen")) || FParse::Param(Cmd,TEXT("Research")))
        return Fail(TEXT("请在独立包窗口内切换渲染模式"));
    if (!FarmRestart::LocalMap(MapPath)) return Fail(TEXT("无法恢复路径，请检查启动参数"));
    const FGuid Token = FGuid::NewGuid();
    const FString Name = Token.ToString(EGuidFormats::Digits);
    const FString Path = FarmRestart::File(Token);
    auto State = MakeShared<FJsonObject>();
    Draft.Write(*State);
    State->SetStringField(TEXT("token"), Name);
    State->SetStringField(TEXT("target"), FPlatformProcess::ExecutablePath());
    State->SetNumberField(TEXT("written"), FDateTime::UtcNow().ToUnixTimestamp());
    State->SetNumberField(TEXT("pid"), FPlatformProcess::GetCurrentProcessId());
    State->SetNumberField(TEXT("scene"), Selected[0]);
    State->SetNumberField(TEXT("aircraft"), Selected[1]);
    State->SetNumberField(TEXT("mode"), Selected[2]);
    State->SetStringField(TEXT("map"), MapPath);
    State->SetBoolField(TEXT("realtime"), bRealtimeReplay);
    if (CanContinue())
    {
        const FString Key = FarmRestart::Binding(Site.Get(),DataRoot(),Farm.Replay,Farm.Sparse,Farm.Step);
        if (Key.IsEmpty()) return Fail(TEXT("无法校验当前场景或回放，设置未更改"));
        State->SetStringField(TEXT("binding"), Key);
        State->SetStringField(TEXT("layout"), Farm.LayoutHash);
        State->SetNumberField(TEXT("revision"), Site ? Site->Map.Revision : 0);
        TArray<TSharedPtr<FJsonValue>> Values;
        for (int32 A = 0; A < (Site ? Site->Map.Aisles.Num() : 1); ++A)
            for (int32 I = 0; I < (Site ? Site->Lights.Count(A) : FFarmLighting::Roof+1); ++I)
                Values.Add(MakeShared<FJsonValueNumber>(Site ? Site->Lights.Level(A,I) : Level(I)));
        State->SetArrayField(TEXT("lights"), MoveTemp(Values));
        if ((!Site || !Site->bExternal) && Farm.Replay.IsValidIndex(Farm.Step))
        {
            State->SetNumberField(TEXT("step"), Farm.Step);
            if (BodyFraction > 0.)
            {
                const FString Next = FarmRestart::Binding(Site.Get(),DataRoot(),Farm.Replay,Farm.Sparse,Farm.Step + 1);
                if (Next.IsEmpty()) return Fail(TEXT("无法校验相邻回放帧，设置未更改"));
                State->SetStringField(TEXT("next_binding"), Next);
                State->SetNumberField(TEXT("remainder_s"), Budget);
            }
            State->SetNumberField(TEXT("tour"), Site ? Site->Time : 0);
            State->SetBoolField(TEXT("paused"), bPaused);
            State->SetBoolField(TEXT("ended"), bEnded);
            State->SetNumberField(TEXT("camera"), int32(Camera));
            State->SetNumberField(TEXT("angle"), Angle);
            if (Camera == EFarmCamera::Free)
            {
                State->SetStringField(TEXT("eye"), Eye.ToString());
                State->SetStringField(TEXT("look"), Look.ToString());
                if (FramedAisle)
                {
                    State->SetStringField(TEXT("return_eye"), ReturnEye.ToString());
                    State->SetStringField(TEXT("return_look"), ReturnLook.ToString());
                }
                State->SetNumberField(TEXT("reference"), FramedAisle);
            }
        }
    }
    // Deliberately allow-list the viewer options. Never forward a stream,
    // an offline job, a synthetic input tour or another one's resume token.
    FString Args = TEXT("-Explore -dx12 -windowed -NoScreenMessages -NoSplash -NoSound -NoTrace -NoMessaging ")
                   TEXT("-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging -FarmResume=") + Name;
    const int32 Renderer = Draft.Value[FFarmSettings::Renderer];
    Args += Renderer == 1 ? TEXT(" -FarmRaster -noraytracing") : TEXT(" -FarmHardware");
    if (Renderer == 2) Args += TEXT(" -FarmFastRT");
    // The initial profile chooses its high-resolution history budget before
    // ApplyDisplay. Use the confirmed client size, including borderless mode.
    int32 Width = 0, Height = 0;
    Controller->GetViewportSize(Width, Height);
    if (Width > 0 && Height > 0) Args += FString::Printf(TEXT(" -ResX=%d -ResY=%d"), Width, Height);
    if (Spotlight.bOn) Args += TEXT(" -FarmSpot");
    for (const TCHAR* Flag : {TEXT("ExploreTiming"), TEXT("ExploreViewTrace"), TEXT("SaveToUserDir"),
                              TEXT("ForceRes"), TEXT("FarmNanitePlants"), TEXT("FarmAdaptiveLighting"),
                              TEXT("NoFarmAdaptiveLighting")})
        if (FParse::Param(Cmd,Flag)) Args += FString(TEXT(" -")) + Flag;
    int32 X, Y;
    if (FParse::Value(Cmd,TEXT("WinX="),X) && FParse::Value(Cmd,TEXT("WinY="),Y))
        Args += FString::Printf(TEXT(" -WinX=%d -WinY=%d"), X, Y);
    TArray<FString> Tokens, Switches;
    FCommandLine::Parse(Cmd,Tokens,Switches);
    for (const TCHAR* Key : {TEXT("UserDir="), TEXT("SavedDirSuffix="), TEXT("FarmData="), TEXT("Samples="),
                             TEXT("FarmReplay="), TEXT("FarmOutput="),
                             TEXT("SpotParent="), TEXT("SpotMM="), TEXT("SpotRPY="), TEXT("SpotIntensity="), TEXT("SpotRGB="),
                             TEXT("SpotUnit="), TEXT("SpotInner="), TEXT("SpotOuter="), TEXT("SpotRangeM=")})
    {
        const auto* Arg = Switches.FindByPredicate([Key](const FString& S) { return S.StartsWith(Key); });
        if (!Arg) continue;
        FString Value = Arg->Mid(FCString::Strlen(Key)).TrimQuotes();
        if (Value.IsEmpty()) continue;
        Value.ReplaceInline(TEXT("\\"),TEXT("/"));
        if (Value.Contains(TEXT("\"")) || Value.StartsWith(TEXT("//")) || Value.Contains(TEXT("://")) ||
            Value.Contains(TEXT("\n")) || Value.Contains(TEXT("\r")) || Value.Contains(TEXT("?")) ||
            Value.Contains(TEXT(" -")) || (FStringView(Key) == TEXT("FarmReplay=") &&
            (Value.Contains(TEXT("@")) || Value.Contains(TEXT("=")) || Value.Contains(TEXT("..")))))
            return Fail(TEXT("无法恢复路径，请检查启动参数"));
        if (FStringView(Key) == TEXT("FarmOutput=")) Value /= TEXT("restart-") + Name;
        Args += FString::Printf(TEXT(" -%s\"%s\""), Key, *Value);
    }
    FString Json;
    if (!FJsonSerializer::Serialize(State,TJsonWriterFactory<>::Create(&Json)) ||
        !FFileHelper::SaveStringToFile(Json, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
    {
        IFileManager::Get().Delete(*Path);
        return Fail(TEXT("无法保存当前场景，请检查磁盘空间"));
    }
    auto Child = FPlatformProcess::CreateProc(FPlatformProcess::ExecutablePath(), *Args, true, false, false,
                                               nullptr, 0, FPlatformProcess::BaseDir(), nullptr);
    if (!Child.IsValid())
    {
        IFileManager::Get().Delete(*Path);
        return Fail(TEXT("无法重新启动，设置未更改"));
    }
    FPlatformProcess::CloseProc(Child);
    Record(TEXT("renderer_restart"));
    FPlatformMisc::RequestExit(false);
#else
    Fail(TEXT("请在 Windows 独立包中切换渲染模式"));
#endif
}

void FFarmExplore::ReadResume()
{
    FString Map;
    auto State = MoveTemp(FarmRestart::Handoff);
    if (!State) return;
    FFarmSettings Options;
    int32 Scene, ModelIndex, Mode;
    if (!Options.Read(*State) || !State->TryGetNumberField(TEXT("scene"),Scene) ||
        !State->TryGetNumberField(TEXT("aircraft"),ModelIndex) || !State->TryGetNumberField(TEXT("mode"),Mode) ||
        !State->TryGetStringField(TEXT("map"),Map) || !Cards(EFarmPage::Scenes).IsValidIndex(Scene) ||
        !Cards(EFarmPage::Aircraft).IsValidIndex(ModelIndex) || !Cards(EFarmPage::Aircraft)[ModelIndex].Available ||
        !Cards(EFarmPage::Modes).IsValidIndex(Mode) || !Cards(EFarmPage::Modes)[Mode].Available) return;
    if (!FarmRestart::LocalMap(Map)) return;
    Applied = Options;
    Applied.Value[FFarmSettings::Renderer] = FarmRendererIndex();
    Selected[0] = Scene;
    Selected[1] = ModelIndex;
    Selected[2] = Mode;
    MapPath = Map;
    State->TryGetBoolField(TEXT("realtime"), bRealtimeReplay);
    if (State->HasField(TEXT("lights"))) Resume = State;
    else bSettingsUnsaved = !Applied.Write(SettingsPath); // Home, no pending scene.
    Record(TEXT("renderer_resume"));
}

bool FFarmExplore::RestoreView()
{
    const auto& State = Resume;
    FString Layout, Binding;
    int32 Revision, Mode, At = INDEX_NONE, View = INDEX_NONE;
    if (!State->TryGetNumberField(TEXT("mode"),Mode) || Mode != ActiveMode ||
        !State->TryGetStringField(TEXT("binding"),Binding) || Binding.IsEmpty()) return false;
    if ((!Site || !Site->bExternal) &&
        (!State->TryGetNumberField(TEXT("step"),At) || !Farm.Replay.IsValidIndex(At) ||
         !State->TryGetNumberField(TEXT("camera"),View) || View < 0 || View >= int32(EFarmCamera::Count))) return false;
    if (Binding != FarmRestart::Binding(Site.Get(),DataRoot(),Farm.Replay,Farm.Sparse,At)) return false;
    double Remainder = 0.;
    if (State->HasField(TEXT("remainder_s")))
    {
        FString Next;
        if ((!Lab && (!bRealtimeReplay || !Site || Site->bExternal || !Site->bRecorded || View == int32(EFarmCamera::Stroll))) ||
            !Farm.Replay.IsValidIndex(At + 1) || !State->TryGetNumberField(TEXT("remainder_s"),Remainder) ||
            !(Remainder > 0. && Remainder < .1 && Remainder < Farm.Replay[At + 1].Time - Farm.Replay[At].Time) ||
            !State->TryGetStringField(TEXT("next_binding"),Next) || Next.IsEmpty() ||
            Next != FarmRestart::Binding(Site.Get(),DataRoot(),Farm.Replay,Farm.Sparse,At + 1)) return false;
    }
    const TArray<TSharedPtr<FJsonValue>>* Values;
    if (!State->TryGetStringField(TEXT("layout"),Layout) || Layout != Farm.LayoutHash ||
        !State->TryGetNumberField(TEXT("revision"),Revision) || Revision != (Site ? Site->Map.Revision : 0) ||
        !State->TryGetArrayField(TEXT("lights"),Values)) return false;
    int32 Count = 0;
    const int32 Aisles = Site ? Site->Map.Aisles.Num() : 1;
    for (int32 A = 0; A < Aisles; ++A) Count += Site ? Site->Lights.Count(A) : FFarmLighting::Roof+1;
    if (Count != Values->Num()) return false;
    for (const auto& V : *Values)
    {
        double Power;
        if (!V || !V->TryGetNumber(Power) || !(Power >= 0 && Power <= 1)) return false;
    }
    FVector Point = FVector::ZeroVector, PreviousPoint = FVector::ZeroVector;
    FRotator Direction = FRotator::ZeroRotator, PreviousDirection = FRotator::ZeroRotator;
    int32 Reference = 0;
    if (View == int32(EFarmCamera::Free))
    {
        auto Pose = [&State](const TCHAR* EyeKey, const TCHAR* LookKey, FVector& P, FRotator& D)
        {
            FString Location, Rotation;
            return State->TryGetStringField(EyeKey,Location) && P.InitFromString(Location) && !P.ContainsNaN() &&
                   State->TryGetStringField(LookKey,Rotation) && D.InitFromString(Rotation) && !D.ContainsNaN();
        };
        if (!Pose(TEXT("eye"),TEXT("look"),Point,Direction) ||
            !State->TryGetNumberField(TEXT("reference"),Reference) ||
            (Reference && ((Reference != 1 && Reference != 3) ||
             !Pose(TEXT("return_eye"),TEXT("return_look"),PreviousPoint,PreviousDirection)))) return false;
    }
    int32 Index = 0;
    for (int32 A = 0; A < Aisles; ++A)
        for (int32 I = 0; I < (Site ? Site->Lights.Count(A) : FFarmLighting::Roof+1); ++I)
        {
            const float Power = (*Values)[Index++]->AsNumber();
            if (Site) Site->Lights.Set(A,I,Power);
            else Farm.Lighting.Set(FFarmLighting::Name(I),Power);
        }
    Record(TEXT("lights_restored"));
    if (Site && Site->bExternal) return true;
    Farm.Step = At;
    Farm.LastIndex = INDEX_NONE;
    Camera = EFarmCamera(View);
    Budget = Remainder;
    ApplyPose(Budget);
    if (Farm.bFinished || (Budget > 0. && BodyFraction <= 0.)) return false;
    State->TryGetBoolField(TEXT("paused"), bPaused);
    State->TryGetBoolField(TEXT("ended"), bEnded);
    double Elapsed;
    if (Site && State->TryGetNumberField(TEXT("tour"),Elapsed))
        Site->Time = FMath::Clamp(Elapsed, 0., Site->Walk.Duration());
    SetCamera(EFarmCamera(View));
    State->TryGetNumberField(TEXT("angle"),Angle);
    if (View == int32(EFarmCamera::Free))
    {
        Eye = Point;
        Look = Direction;
        if (Reference && CanFrameAisle())
        {
            ReturnEye = PreviousPoint;
            ReturnLook = PreviousDirection;
            FramedAisle = Reference;
        }
    }
    Farm.ResetViewHistory();
    return true;
}
