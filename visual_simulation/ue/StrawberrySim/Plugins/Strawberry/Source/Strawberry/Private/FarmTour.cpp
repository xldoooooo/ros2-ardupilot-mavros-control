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

void FFarmTour::Tick(FFarmExplore& S)
{
    using A = EFarmAction;
    using P = EFarmPage;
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
    case 5: Ok = Click(A::Card); break;
    case 6: Shot(TEXT("modes")); break;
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
        Ok = Farm.Step == Held && S.bHUD && S.Speed > 1.2f &&
             Farm.Observer->GetActorLocation().X > 437 && Farm.Observer->GetActorRotation().Yaw > 1;
        UE_LOG(LogFarm, Display, TEXT("Controller test: X=%.2f yaw=%.2f HUD=%d speed=%.2f"),
               S.Eye.X, S.Look.Yaw, S.bHUD, S.Speed);
        Shot(TEXT("free"));
        break;
    case 15: Key(EKeys::Escape); break;
    case 16: Ok = S.Page == P::Pause; Shot(TEXT("pause")); break;
    case 17: Ok = Click(A::Lights); break;
    case 18: Shot(TEXT("lights")); break;
    case 19: Ok = Click(A::Circuit,2,-1) && S.Level(2) < S.InitialLight[2]; break;
    case 20: Ok = Click(A::ResetLights) && S.Level(2) == S.InitialLight[2]; break;
    case 21: S.Back(); break;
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
    default:
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, final source index=%d"), Farm.Step);
        return Farm.Stop(true);
    }
    UE_LOG(LogFarm, Display, TEXT("ExploreCheck stage=%d page=%d frame=%d ok=%d"), Stage,int32(S.Page),Farm.Step,Ok);
    if (!Ok) return Farm.Stop(false);
    Wait = 0;
    ++Stage;
}
