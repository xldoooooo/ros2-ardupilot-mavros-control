// Session for local exploration only. Time and camera control are independent.
#pragma once

#include "CoreMinimal.h"
#include "FarmSettings.h"
#include "FarmTurntable.h"
#include "InputCoreTypes.h"

class AFarmMode;
class APlayerController;
class SFarmMenu;
class FFarmTour;

enum class EFarmPage
{
    Home, Scenes, Aircraft, Modes, Settings, Quit, Pause, Lights, Loading, World,
    Inspect, KeepDisplay, Details
};
enum class EFarmCamera { Free, Follow, Stroll, Orbit, Count };
enum class EFarmAction
{
    Tab, Card, Start, Continue, Camera, Pause, Replay, Lights, Home, Back, Quit,
    Category, Setting, Apply, Defaults, Circuit, ResetLights, LightAll,
    Inspect, AutoSpin, ResetSpin, Keep, Info, Spin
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
    void SetLevel(int32 Index, float Value);
    int32 ConfirmSeconds() const;
    const FFarmCard& Info() const;
    const FFarmCard& Aircraft() const { return Cards(EFarmPage::Aircraft)[Selected[1]]; }
    FFarmTurntable Model;

    EFarmPage Page = EFarmPage::Home;
    EFarmCamera Camera = EFarmCamera::Free;
    int32 Selected[3] = {0, 1, 0}; // Free exploration with 03. CLI playback stays on 01.
    int32 Category = 0;
    FFarmSettings Applied, Draft;
    bool bPlaying = false, bPaused = false, bEnded = false, bHUD = false;
    float Speed = 1.2f; // m/s, an indoor walking pace.
    FFarmTimings Timings;
    float SincePage = 0, MessageTime = 0;
    FString Message;

private:
    friend class FFarmTour;
    AFarmMode& Farm;
    APlayerController* Controller = nullptr;
    TSharedPtr<SFarmMenu> Menu;
    TSharedPtr<FFarmTour> Tour;
    EFarmPage QuitFrom = EFarmPage::Home;
    EFarmPage InfoFrom = EFarmPage::Home;
    int32 InfoIndex = 0;
    double ConfirmUntil = 0;
    FString SettingsPath;
    TArray<float> InitialLight;
    bool bLoaded = false, bHoldVelocity = false, bFallback = false;
    int32 LoadDelay = 0;
    double Budget = 0, Angle = 0;
    FVector Eye, Velocity = FVector::ZeroVector;
    FRotator Look;
    void Show(EFarmPage To);
    void Start();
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
    void ApplyPose();
};
