// Session for local exploration only. Time and camera control are independent.
#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "FarmSettings.h"
#include "FarmSpotlight.h"
#include "FarmTurntable.h"
#include "InputCoreTypes.h"

class AFarmMode;
class APlayerController;
class SFarmMenu;
class FFarmTour;
class SFarmMapEditor;
class SFarmRigEditor;
class FFarmRigPreview;
class FFarmSite;
class FFarmRecording;
struct FFarmWalkShot;
class FReceiver;

enum class EFarmPage
{
    Home, Scenes, Aircraft, Modes, Settings, Quit, Pause, Lights, Loading, World,
    Inspect, KeepDisplay, Details, KeepRenderer, LabEditor
};
enum class EFarmCamera { Free, Follow, Stroll, Orbit, Count };
enum class EFarmAction
{
    Tab, Card, Start, Continue, Camera, Pause, Replay, Lights, Home, Back, Quit,
    Category, Setting, Apply, Defaults, Circuit, ResetLights, LightAll,
    Inspect, AutoSpin, ResetSpin, Keep, Info, Spin, Map, Rig, Bank, BankPage, LabPart
};

struct FFarmCard
{
    const TCHAR* Id;
    const TCHAR* Label;
    const TCHAR* Subtitle;
    const TCHAR* Image;
    bool Available;
    EFarmCamera Camera = EFarmCamera::Free;
    const TCHAR* Description = nullptr;
};

// Only the observation viewport contributes to the frame-time history.
struct FFarmTimings
{
    static constexpr int32 Capacity = 90;
    float History[Capacity] = {};
    int32 Size = 0, Next = 0;
    float Smooth = 0, P95 = 0, Elapsed = 0;
    void Reset() { *this = FFarmTimings{}; }
    void Sample(float Seconds);
};

class FFarmExplore
{
public:
    explicit FFarmExplore(AFarmMode& Owner) : Farm(Owner) {}
    void Open();
    void Close();
    void Update(float Delta);
    void Act(EFarmAction Action, int32 Index = 0, int32 Direction = 1);
    void Back();
    void Key(FKey Button);
    static const TArray<FFarmCard>& Cards(EFarmPage Collection);
    static const TCHAR* CameraName(EFarmCamera View);
    float Level(int32 Index) const;
    float Progress() const;
    int32 SourceIndex() const;
    double SourceTime() const;
    double ViewTime() const;
    bool WalkingRoute() const;
    bool LocalPlayback() const;
    bool CanFrameAisle() const;
    bool SpotlightEye(FVector& Position) const { return Spotlight.Eye(Position); }
    void SetLevel(int32 Index, float Value);
    int32 ConfirmSeconds() const;
    const FFarmCard& Info() const;
    const FFarmCard& Aircraft() const { return Cards(EFarmPage::Aircraft)[Selected[1]]; }
    FFarmTurntable Model;
    TSharedPtr<FFarmSite> Site, PendingSite;
    TFuture<TSharedPtr<FFarmRecording>> PendingIndex;
    FString MapPath;
    FString DataRoot() const;
    FString SceneName() const;
    bool CanContinue() const;
    FString SourceStatus() const;
    static constexpr int32 LabIndex = 3;
    bool LabSelected() const { return Selected[0] == LabIndex && MapPath.IsEmpty(); }
    bool LabVisible(int32 Index) const { return !(LabHidden & (1 << Index)); }
    static const TCHAR* LabLabel(int32 Index);
    bool CanObserve() const { return !LabSelected() && (Selected[0] != 0 || !MapPath.IsEmpty()); }
    TSharedPtr<class FLabRoom> Lab;
    FString StreamStatus() const;
    double Duration() const;
    int32 LightAisle = INDEX_NONE, LightPage = 0;

    EFarmPage Page = EFarmPage::Home;
    EFarmCamera Camera = EFarmCamera::Free;
    int32 Selected[3] = {0, 1, 0}; // Free exploration with 03. CLI playback stays on 01.
    int32 Category = 0;
    FFarmSettings Applied, Draft;
    bool bSettingsUnsaved = false;
    bool bPlaying = false, bPaused = false, bEnded = false, bHUD = false;
    bool bRealtimeReplay = false;
    float Speed = 1.2f; // m/s, an indoor walking pace.
    FFarmTimings Timings;
    float SincePage = 0, MessageTime = 0;
    FString Message;
    FString LightingStatus;
    float LightingProgress = -1.f;
    bool bCanCancelLighting = false;
    // QPC at the end of Slate element generation for the opt-in menu test.
    uint64 MenuPaintQPC = 0;

private:
    friend class FFarmTour;
    TSharedPtr<class FFarmBenchmark> Benchmark;
    bool PrepareBenchmark();
    void ApplyBenchmarkVigor(FFarmSite& Next) const;
    void UpdateBenchmark();
    TSharedPtr<struct FFarmMenuBenchmark> MenuBenchmark;
    void RunMenuBenchmark(bool Home);
    void UpdateMenuBackdrop();
    FFarmSpotlight Spotlight;
    TSharedPtr<class FFarmDimmerCheck> Dimmer;
    void CheckDimmer();
    void CheckReplayLenses();
    TSharedPtr<struct FFarmPreviewStress> PreviewStress;
    void CheckPreviewStress(const FString& Kind);
    friend class FFarmSite;
    void CheckSpotlight();
    AFarmMode& Farm;
    APlayerController* Controller = nullptr;
    TSharedPtr<SFarmMenu> Menu;
    TSharedPtr<FFarmTour> Tour;
    TSharedPtr<SFarmMapEditor> MapEditor;
    TSharedPtr<SFarmRigEditor> RigEditor;
    TSharedPtr<FFarmRigPreview> Preview;
    TSharedPtr<struct FFarmRigJourney> RigJourney;
    bool BeginRigJourney(const FString& Phase, const FString& Root);
    bool CheckRigJourney();
    FString UserRoot, CheckMode, ActivePath, ActiveMapPath;
    int32 ActiveMode = 0;
    int32 CheckStep = 0, CheckWait = 0, Photographed = INDEX_NONE;
    struct FReferenceView
    {
        FVector Eye;
        FRotator Look;
        float Fov, Focus, Aperture;
        int32 Frame;
    };
    TArray<FReferenceView> ReferenceViews;
    int32 ReferenceGap = 0;
    bool ReadReferenceViews(const TCHAR* Cmd);
    bool bApplyMap = false, bEnterRig = false, bCloseRig = false;
    bool bRigInScene = false, bShowRig = false;
    void OpenRig(bool bInScene, bool bPreview = false);
    void CloseRig();
    void UpdateRig(float Dt);
    void OpenMap();
    int32 LabHidden = 0, LabView = 0;
    void NextLabView();
    void ReadLab();
    void ToggleLab(int32 Index);
    void CheckLab();
    void MeasureLab();
    TArray<double> LabFrameTimes;
    double LabFrameStart = 0;
    int32 LabFrame = 0;
    void CloseMap();
    void UpdateMap();
    void FocusEditor(TSharedRef<SWidget> Widget);
    EFarmPage QuitFrom = EFarmPage::Home;
    EFarmPage InfoFrom = EFarmPage::Home;
    int32 InfoIndex = 0;
    double ConfirmUntil = 0;
    FString SettingsPath;
    TSharedPtr<FJsonObject> Resume;
    void RestartRenderer();
    void CancelRenderer();
    void ReadResume();
    bool RestoreView();
    bool bResumeVerified = false;
    TArray<float> InitialLight;
    bool bLoaded = false, bHoldVelocity = false, bFallback = false;
    int32 LoadDelay = 0;
    double Budget = 0, Angle = 0;
    double BodyFraction = 0;
    FVector Eye, Velocity = FVector::ZeroVector;
    FRotator Look;
    int32 FramedAisle = 0;
    bool bOpenAisle = false;
    FVector ReturnEye = FVector::ZeroVector;
    FRotator ReturnLook = FRotator::ZeroRotator;
    void FrameAisle(bool ThirdOnEntry = false);
    void Show(EFarmPage To);
    void Start();
    void RestoreSelection();
    void PrepareLighting(TSharedPtr<FFarmSite> Next);
    void UpdateLighting();
    void CheckLightingJourney();
    void CheckLightingRetry();
    TSharedPtr<struct FFarmLightingJob> LightingJob;
    TFuture<bool> LightingTask;
    void EnterSite(TSharedPtr<FFarmSite> Next);
    void PlaySelection();
    void Unload();
    TSharedPtr<class FFarmEventLog> Events;
    void Record(const TCHAR* Name);
    bool bMenuReady = false, bFirstView = false, bPreviewTiming = false;
    void FinishCheck();
    void CheckSite();
    void CheckSamplePlayback();
    void CheckDensity();
    TSharedPtr<class FFarmFilm> Film;
    bool CheckFilm();
    void PollObserver();
    TSharedPtr<FReceiver> Live;
    TFuture<TSharedPtr<FReceiver>> PendingLink;
    double LiveStart = 0, LiveFirst = 0, LiveRetry = 0, LiveLast = 0;
    bool bCheckedHold = false;
    int32 LiveConnections = 0, LiveFrames = 0, LiveEvents = 0;
    bool bLinked = false;
    FString LiveLog;
    TSet<TWeakObjectPtr<UActorComponent>> PersistentComponents;
    bool FitAircraft();
    void Load();
    void Configure();
    void CommitSettings();
    void RevertDisplay();
    void Notice(const FString& Label);
    void Restart();
    void SetCamera(EFarmCamera Next);
    void Move(float Dt, const FVector& Axis, const FVector2D& Mouse, bool Fast);
    void Observe(float Dt);
    void Advance(float Dt);
    double ReplayFraction(double Remainder) const;
    FFarmWalkShot TrackedView();
    void ApplyPose(double Remainder = 0., bool bBodyOnly = false);
};
