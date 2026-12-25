// Opt-in offscreen acceptance test. Activate visible Slate targets, exercise
// the observer and record real UI + world captures through the UE viewport.
#include "FarmTour.h"
#include "FarmExplore.h"
#include "FarmMode.h"
#include "SFarmMenu.h"
#include "Camera/CameraActor.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "InputKeyEventArgs.h"
#include "UnrealClient.h"

namespace
{
// Drag in the widget's design coordinates, including scaled viewports.
void Gesture(SFarmMenu& Menu, FVector2f Begin, FVector2f End, float Wheel = 0)
{
    const auto& G = Menu.GetCachedGeometry();
    const FVector2f Size(G.GetLocalSize());
    const float Scale = FMath::Min(Size.X / 1920.f, Size.Y / 1080.f);
    const auto A = G.LocalToAbsolute(Size * .5f + Scale * (Begin - FVector2f(960,540)));
    const auto B = G.LocalToAbsolute(Size * .5f + Scale * (End - FVector2f(960,540)));
    const TSet<FKey> Down = {EKeys::LeftMouseButton};
    const TSet<FKey> Up;
    Menu.OnMouseButtonDown(G, FPointerEvent(0,A,A,Down,EKeys::LeftMouseButton,0,FModifierKeysState()));
    Menu.OnMouseMove(G, FPointerEvent(0,B,A,Down,EKeys::Invalid,0,FModifierKeysState()));
    Menu.OnMouseButtonUp(G, FPointerEvent(0,B,B,Up,EKeys::LeftMouseButton,0,FModifierKeysState()));
    if (Wheel) Menu.OnMouseWheel(G, FPointerEvent(0,B,B,Up,EKeys::MouseWheelAxis,Wheel,FModifierKeysState()));
}

bool OptionIs(const TCHAR* Name, float Value)
{
    auto* C = IConsoleManager::Get().FindConsoleVariable(Name);
    return C && FMath::IsNearlyEqual(C->GetFloat(), Value, UE_KINDA_SMALL_NUMBER);
}
}

void FFarmTour::Tick(FFarmExplore& S)
{
    using A = EFarmAction;
    using P = EFarmPage;
    using G = FFarmSettings;
    auto& Farm = S.Farm;
    if (S.Page == P::Loading || FScreenshotRequest::IsScreenshotRequested()) return;
    if (++Wait < 6 || S.SincePage < .27f) return;
    auto Shot = [&](const TCHAR* Name)
    {
        FScreenshotRequest::RequestScreenshot(Farm.Output / (FString(Name) + TEXT(".png")), true, false);
    };
    auto Click = [&](A Action, int32 Id = 0, int32 Direction = 1)
    {
        return S.Menu->Activate(Action,Id,Direction);
    };
    FViewport* Viewport = Farm.GetWorld()->GetGameViewport()->Viewport;
    const FInputDeviceId Device = FInputDeviceId::CreateFromInternalId(0);
    auto Key = [&](FKey Button, EInputEvent Event = IE_Pressed)
    {
        S.Controller->InputKey(FInputKeyEventArgs(Viewport,Device,Button,Event,FPlatformTime::Cycles64()));
    };
    bool Ok = true;
    switch (Stage)
    {
    case 0: Shot(TEXT("home")); break;
    case 1: Ok = Click(A::Tab,int32(P::Scenes)); break;
    case 2: Shot(TEXT("scene")); break;
    case 3: Ok = Click(A::Tab,int32(P::Aircraft)); break;
    case 4: Shot(TEXT("aircraft")); break;
    case 5: Ok = Click(A::Inspect); break;
    case 6: Ok = S.Model.Image() && !S.bLoaded; Shot(TEXT("model")); break;
    case 7: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 8: Shot(TEXT("graphics")); break;
    case 9: Ok = Click(A::Setting,FFarmSettings::Preset,-1); break;
    case 10: Ok = Click(A::Apply) && S.Applied.Value[FFarmSettings::Scale] == 2; break;
    case 11: Ok = Click(A::Start); break;
    case 12:
        if (Farm.Step < 55) return;
        Key(EKeys::SpaceBar);
        break;
    case 13:
        Ok = S.bPaused;
        Held = Farm.Step;
        Key(EKeys::SpaceBar,IE_Released);
        Key(EKeys::F1);
        Key(EKeys::MouseScrollUp);
        Key(EKeys::W);
        Key(EKeys::LeftShift);
        S.Controller->InputKey(FInputKeyEventArgs(Viewport,Device,EKeys::MouseX,33.f,.025f,1,FPlatformTime::Cycles64()));
        break;
    case 14:
        Key(EKeys::W,IE_Released);
        Key(EKeys::LeftShift,IE_Released);
        Ok = Farm.Step == Held && S.bHUD && S.Timings.P95 > 0 && S.Speed > 1.2f &&
             Farm.Observer->GetActorLocation().X > 437 && Farm.Observer->GetActorRotation().Yaw > 1;
        UE_LOG(LogFarm, Display, TEXT("Controller test: X=%.2f yaw=%.2f HUD=%d speed=%.2f"),
               S.Eye.X, S.Look.Yaw, S.bHUD, S.Speed);
        Shot(TEXT("free"));
        break;
    case 15: Key(EKeys::Escape); break;
    case 16: Ok = S.Page == P::Pause; Shot(TEXT("pause")); break;
    case 17: Ok = Click(A::Lights); break;
    case 18: Shot(TEXT("lights")); break;
    case 19:
    {
        // Compare the displayed percentages. Optimized Win64 can replace /100
        // by multiplication with a reciprocal and differ by one float ULP.
        auto Percent = [](float Level) { return FMath::RoundToInt(Level * 100); };
        for (int32 I = 0; I < S.InitialLight.Num(); ++I)
            Ok &= Click(A::Circuit,I,-1) && Percent(S.Level(I)) == Percent(S.InitialLight[I]) - 5;
        Gesture(*S.Menu,{271,355},{298,355});
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck slider L1=%.9f, target=%.9f"), S.Level(0), .73f);
        Ok &= Percent(S.Level(0)) == 73;
        break;
    }
    case 20:
        Shot(TEXT("dimmer"));
        break;
    case 21:
        for (int32 Level : {0,1})
        {
            Ok &= Click(A::LightAll,Level);
            for (int32 I = 0; I < S.InitialLight.Num(); ++I) Ok &= S.Level(I) == Level;
        }
        Ok &= Click(A::ResetLights);
        for (int32 I = 0; I < S.InitialLight.Num(); ++I) Ok &= S.Level(I) == S.InitialLight[I];
        S.Back();
        break;
    case 22: Ok = Click(A::Camera,int32(EFarmCamera::Follow)); break;
    case 23: Ok = Farm.Step == Held && S.Camera == EFarmCamera::Follow; Shot(TEXT("follow")); break;
    case 24: Key(EKeys::F2); break;
    case 25:
        Key(EKeys::F2,IE_Released);
        Ok = Farm.Step == Held && S.Camera == EFarmCamera::Stroll;
        Shot(TEXT("stroll")); break;
    case 26: S.Key(EKeys::F2); break;
    case 27: Ok = Farm.Step == Held && S.Camera == EFarmCamera::Orbit; Shot(TEXT("orbit")); break;
    case 28: S.Key(EKeys::SpaceBar); break;
    case 29: Ok = Farm.Step > Held; S.Back(); break;
    case 30: Ok = Click(A::Replay) && Farm.Step == 0; break;
    case 31: S.Back(); break;
    case 32: Ok = Click(A::Home); break;
    case 33: Shot(TEXT("resume")); break;
    case 34: Ok = Click(A::Continue); break;
    case 35: Ok = S.Page == P::World; S.Back(); break;
    case 36: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 37: Ok = Click(A::Defaults); break;
    case 38: Ok = Click(A::Apply) && S.Applied.Value[FFarmSettings::Scale] == 4; break;
    case 39: Ok = Click(A::Home); break;
    case 40: Ok = Click(A::Tab,int32(P::Scenes)); break;
    case 41: Ok = Click(A::Card); break;
    case 42: Ok = Click(A::Card,1); break;
    case 43:
        if (!S.bEnded) return;
        Ok = Farm.Step == Farm.Replay.Num()-1 && S.Camera == EFarmCamera::Stroll && S.Page == P::World;
        Shot(TEXT("finished"));
        break;
    case 44: S.Key(EKeys::SpaceBar); Ok = !S.bEnded && Farm.Step == 0; break;
    case 45: S.Back(); break;
    case 46: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 47: Ok = Click(A::Category,1); break;
    case 48: Shot(TEXT("display")); break;
    case 49: Ok = Click(A::Category,2); break;
    case 50: Ok = Click(A::Setting,FFarmSettings::Bloom) && !S.Draft.Value[FFarmSettings::Bloom]; break;
    case 51: Ok = Click(A::Back) && S.Applied.Value[FFarmSettings::Bloom]; break;
    case 52: Ok = Click(A::Tab,int32(P::Settings)) && S.Draft.Value[FFarmSettings::Bloom]; break;
    case 53: Ok = Click(A::Category,3); break;
    case 54: Shot(TEXT("controls")); break;
    case 55: Ok = Click(A::Back); break;
    case 56: Ok = Click(A::Tab,int32(P::Quit)); break;
    case 57: Shot(TEXT("quit")); break;
    case 58:
    {
        FFarmSettings Saved;
        Ok = Click(A::Back) && S.Page == P::Pause && Saved.Read(S.SettingsPath);
        for (int32 I = 0; I < FFarmSettings::Count; ++I)
            Ok &= Saved.Value[I] == S.Applied.Value[I];
        break;
    }
    // Visit the detached model again after loading the room, without advancing it.
    case 59: Held = Farm.Step; Ok = Click(A::Home); break;
    case 60: Ok = Click(A::Tab,int32(P::Aircraft)); break;
    case 61: Ok = Click(A::Inspect); break;
    case 62:
        Gesture(*S.Menu,{630,498},{840,368},1);
        Ok = S.Model.Image() && S.Model.Azimuth < -40 && S.Model.Elevation < 0 && S.Model.Distance < 130;
        break;
    case 63: Shot(TEXT("rotated")); break;
    case 64: Ok = Click(A::AutoSpin); break;
    case 65: Ok = S.Model.bAuto && S.Model.Azimuth > -41 && Click(A::Tab,int32(P::Quit)); break;
    case 66: Ok = Click(A::Back) && S.Model.Image(); break;
    case 67: Ok = Click(A::ResetSpin) && !S.Model.bAuto && S.Model.Azimuth == 32; break;
    case 68: Ok = Click(A::Back) && !S.Model.Image() && Farm.Step == Held; break;
    case 69: Ok = Click(A::Card); break;
    case 70: Shot(TEXT("modes")); break;
    // Locked entries can only show a description. They must preserve selection.
    case 71: Ok = Click(A::Info,2); break;
    case 72: Ok = S.Page == P::Details; Shot(TEXT("pilot")); break;
    case 73: Ok = Click(A::Back); break;
    case 74: Ok = Click(A::Info,3); break;
    case 75: Shot(TEXT("sitl")); break;
    case 76: Ok = Click(A::Back) && S.Page == P::Modes && S.Selected[2] == 1; break;
    case 77: Ok = Click(A::Tab,int32(P::Scenes)); break;
    case 78: case 83: Ok = Click(A::Info,1); break;
    case 79: case 81: case 84: case 86: case 91: case 94: case 96:
        Ok = S.Page == P::Details && Click(A::Back); break;
    case 80: case 85: case 95: Ok = Click(A::Info,2); break;
    case 82: Ok = Click(A::Tab,int32(P::Aircraft)); break;
    case 87: Ok = Click(A::Tab,int32(P::Settings)) && S.Selected[0] == 0 && S.Selected[1] == 0; break;
    case 88: Ok = Click(A::Category,4); break;
    case 89: Shot(TEXT("extensions")); break;
    case 90: Ok = Click(A::Info,0); break;
    case 92: Ok = Click(A::Info,1); break;
    case 93: Shot(TEXT("environment")); break;
    // Offscreen mode tests the transaction, never a physical monitor mode switch.
    case 97: Ok = Click(A::Category,1) && Farm.Step == Held; break;
    case 98: Ok = Click(A::Setting,G::Resolution,-1) && Click(A::Apply); break;
    case 99: Ok = S.Page == P::KeepDisplay && S.ConfirmSeconds() > 0; Shot(TEXT("confirm")); break;
    case 100: S.ConfirmUntil = FPlatformTime::Seconds() - 1; break;
    case 101: Ok = S.Page == P::Settings && S.Draft.Value[G::Resolution] == 2 && Click(A::Setting,G::Display)
                   && Click(A::Apply); break;
    case 102: Ok = Click(A::Back) && S.Draft.Value[G::Display] == 0; break;
    case 103:
        for (int32 I = G::Resolution; I <= G::Stats; ++I) Ok &= Click(A::Setting,I,-1);
        Ok &= Click(A::Category,2);
        break;
    case 104: Shot(TEXT("lens")); break;
    case 105:
        for (int32 I = G::Focus; I <= G::Fog; ++I) Ok &= Click(A::Setting,I);
        Ok &= Click(A::Category,0);
        break;
    case 106:
        for (int32 I = G::Scale; I <= G::Plants; ++I) Ok &= Click(A::Setting,I,-1);
        break;
    case 107: Shot(TEXT("custom")); break;
    case 108: Ok = Click(A::Apply); break;
    case 109:
        Ok = Click(A::Keep) && S.Applied.Value[G::Resolution] == 1 && S.Applied.Value[G::Preset] == 3 &&
             OptionIs(TEXT("r.ScreenPercentage"),90) && OptionIs(TEXT("r.DynamicGlobalIlluminationMethod"),0) &&
             OptionIs(TEXT("r.Lumen.HardwareRayTracing"),0) && OptionIs(TEXT("r.ReflectionMethod"),2) &&
             OptionIs(TEXT("r.MegaLights.DownsampleMode"),1) && OptionIs(TEXT("r.VolumetricFog"),0) &&
             OptionIs(TEXT("r.DepthOfFieldQuality"),0) && OptionIs(TEXT("r.BloomQuality"),0);
        break;
    case 110: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 111: Ok = Click(A::Defaults) && Click(A::Apply); break;
    case 112:
        Ok = Click(A::Keep) && OptionIs(TEXT("r.ScreenPercentage"),100) &&
             OptionIs(TEXT("r.Lumen.ScreenProbeGather.MaxRayIntensity"),.42f) &&
             OptionIs(TEXT("r.Lumen.Reflections.DownsampleFactor"),2) && OptionIs(TEXT("r.ReflectionMethod"),1);
        break;
    case 113:
    {
        FFarmSettings Saved, Defaults;
        Ok = FPaths::FileExists(S.SettingsPath) && Saved.Read(S.SettingsPath) && Farm.Step == Held;
        for (int32 I = 0; I < G::Count; ++I) Ok &= Saved.Value[I] == Defaults.Value[I];
        Ok &= Click(A::Continue);
        break;
    }
    case 114: Ok = S.Page == P::World && Farm.Step > Held; Shot(TEXT("restored")); break;
    default:
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, final source index=%d"), Farm.Step);
        return Farm.Stop(true);
    }
    UE_LOG(LogFarm, Display, TEXT("ExploreCheck stage=%d page=%d frame=%d ok=%d"), Stage,int32(S.Page),Farm.Step,Ok);
    if (!Ok) return Farm.Stop(false);
    Wait = 0;
    ++Stage;
}
