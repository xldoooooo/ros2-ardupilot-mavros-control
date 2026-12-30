// Opt-in offscreen acceptance test. Activate visible Slate targets, exercise
// the observer and record real UI + world captures through the UE viewport.
#include "FarmTour.h"
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "SFarmMenu.h"
#include "Camera/CameraActor.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/GameViewportClient.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "ImageUtils.h"
#include "GameFramework/PlayerController.h"
#include "InputKeyEventArgs.h"
#include "Misc/FileHelper.h"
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

// Capture unadorned catalogue stills from the same live model used by Slate.
void FFarmTour::Photograph(FFarmExplore& S)
{
    using A = EFarmAction;
    struct FPose { const TCHAR* Label; float Yaw, Pitch, Distance; };
    const FPose Views[] = {
        {TEXT("card"),28,26,130}, {TEXT("nose"),11,9,68}, {TEXT("side"),90,3,103},
        {TEXT("rear"),176,-14,65}, {TEXT("base"),0,-85,146}, {TEXT("top"),0,85,146},
        {TEXT("guard"),33,15,147}, {TEXT("ports"),165,30,73}, {TEXT("aft"),148,37,132},
        {TEXT("motor"),28,18,59}, {TEXT("motorSide"),29,-14,59},
        {TEXT("boom"),62,27,129}, {TEXT("hero"),37,32,130}
    };
    const int32 Span = UE_ARRAY_COUNT(Views) + 3;
    const int32 Index = Stage / Span, Step = Stage % Span;
    if (Index == 3)
    {
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, photographed 3 aircraft"));
        return S.FinishCheck();
    }
    if (Step == 0) S.Act(A::Tab,int32(EFarmPage::Aircraft));
    else if (Step == 1)
    {
        S.Act(A::Card,Index);
        if (!S.Model.Image()) return S.Farm.Stop(false);
    }
    else if (Step == Span - 1)
    {
        const auto Name = FString::Printf(TEXT("inspect%s.png"), S.Aircraft().Id);
        FScreenshotRequest::RequestScreenshot(S.Farm.Output / Name, true, false);
    }
    if (Step >= 2 && Step < Span-1)
    {
        FImage Still;
        auto* Target = Cast<UTextureRenderTarget2D>(S.Model.Image()->GetResourceObject());
        if (!Target || !FImageUtils::GetRenderTargetImage(Target,Still)) return S.Farm.Stop(false);
        for (FColor& Pixel : Still.AsBGRA8()) Pixel.A = 255;
        const auto Name = FString::Printf(TEXT("quad%s-%s.png"),S.Aircraft().Id,Views[Step-2].Label);
        if (!FImageUtils::SaveImageByExtension(*(S.Farm.Output / Name),Still,-1)) return S.Farm.Stop(false);
    }
    if (Step > 0 && Step < Span-2)
    {
        const auto& View = Views[Step-1];
        S.Model.Azimuth = View.Yaw;
        S.Model.Elevation = View.Pitch;
        S.Model.Distance = View.Distance;
        S.Model.Rotate(0,0);
    }
    ++Stage;
    Wait = 0;
}

void FFarmTour::Tick(FFarmExplore& S)
{
    using A = EFarmAction;
    using P = EFarmPage;
    using G = FFarmSettings;
    auto& Farm = S.Farm;
    if (S.Page == P::Loading || FScreenshotRequest::IsScreenshotRequested()) return;
    if (++Wait < 6 || S.SincePage < .27f) return;
    if (FParse::Param(FCommandLine::Get(),TEXT("HangarCheck")))
    {
        if (S.Page == P::Inspect && S.Model.Pending()) return;
        return Photograph(S);
    }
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
    {
        // Check the actual screen projection, not just the azimuth convention.
        FVector2f Nose;
        if (!S.Model.Project(FVector(20,0,0), Nose)) return Farm.Stop(false);
        const FVector2f Origin(630,498);
        const FVector2f Shifts[] = {{80,0}, {-80,0}, {0,-80}, {0,80}};
        const TCHAR* Shots[] = {TEXT("drag-right"), TEXT("drag-left"), TEXT("drag-up"), TEXT("drag-down")};
        if (DragStep == 0)
        {
            StartU = Nose.X;
            StartV = Nose.Y;
            DragCsv = TEXT("step,azimuth,elevation,distance,u,v\n");
        }
        DragCsv.Appendf(TEXT("%d,%.4f,%.4f,%.4f,%.7f,%.7f\n"), DragStep, S.Model.Azimuth,
                        S.Model.Elevation, S.Model.Distance, Nose.X, Nose.Y);
        const FVector2f Motion(Nose.X - StartU, Nose.Y - StartV);
        if (DragStep < 3 * int32(UE_ARRAY_COUNT(Shifts)))
        {
            const auto Shift = Shifts[DragStep / 3];
            if (DragStep % 3 == 0)
            {
                if (Motion.Size() > .001f) return Farm.Stop(false);
                Gesture(*S.Menu, Origin, Origin + Shift);
            }
            else if (DragStep % 3 == 1)
            {
                if (Motion.X * Shift.X + Motion.Y * Shift.Y <= 0 || S.Model.Distance != 139 ||
                    (Shift.X != 0 && !FMath::IsNearlyEqual(S.Model.Elevation, 31.f, .001f)) ||
                    (Shift.Y != 0 && !FMath::IsNearlyEqual(S.Model.Azimuth, 32.f, .001f)))
                    return Farm.Stop(false);
                Shot(Shots[DragStep / 3]);
            }
            else Gesture(*S.Menu, Origin + Shift, Origin);
            ++DragStep;
            Wait = 0;
            return;
        }
        Ok = Motion.Size() <= .001f && FFileHelper::SaveStringToFile(DragCsv, *(Farm.Output / TEXT("drag.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        Gesture(*S.Menu,{630,498},{840,368},1);
        Ok &= S.Model.Image() && S.Model.Azimuth > 105 && S.Model.Elevation < 0 && S.Model.Distance < 130;
        break;
    }
    case 63: Shot(TEXT("rotated")); break;
    case 64: Ok = Click(A::AutoSpin); break;
    case 65: Ok = S.Model.bAuto && S.Model.Azimuth > 106 && Click(A::Tab,int32(P::Quit)); break;
    case 66: Ok = Click(A::Back) && S.Model.Image(); break;
    case 67: Ok = Click(A::ResetSpin) && !S.Model.bAuto && S.Model.Azimuth == 32; break;
    case 68: Ok = Click(A::Back) && !S.Model.Image() && Farm.Step == Held; break;
    case 69: Ok = Click(A::Tab,int32(P::Modes)); break;
    case 70: Shot(TEXT("modes")); break;
    // Locked entries can only show a description. They must preserve selection.
    case 71: Ok = Click(A::Info,2); break;
    case 72: Ok = S.Page == P::Details; Shot(TEXT("pilot")); break;
    case 73: Ok = Click(A::Back); break;
    case 74: Ok = Click(A::Info,3); break;
    case 75: Shot(TEXT("sitl")); break;
    case 76: Ok = Click(A::Back) && S.Page == P::Modes && S.Selected[2] == 1; break;
    case 77: Ok = Click(A::Tab,int32(P::Scenes)); break;
    case 78: Ok = Click(A::Card,1) && S.Page == P::Modes && S.Selected[0] == 1; break;
    case 79: Ok = Click(A::Tab,int32(P::Scenes)); break;
    case 80: Ok = Click(A::Card,2) && S.Page == P::Modes && S.Selected[0] == 2; break;
    case 81:
        // Wait for the scene cards to be painted after changing tabs.
        if (S.Page == P::Modes && Click(A::Tab,int32(P::Scenes)) && S.Page == P::Scenes)
        {
            Wait = 0;
            return;
        }
        Ok = S.Page == P::Scenes && Click(A::Card,0) && S.Selected[0] == 0 && S.Page == P::Modes;
        break;
    case 84: case 94: case 96:
        Ok = S.Page == P::Details && Click(A::Back); break;
    case 95: Ok = Click(A::Info,2); break;
    case 82: Ok = Click(A::Tab,int32(P::Aircraft)); break;
    case 83: Ok = Click(A::Info,3); break;
    case 85: Ok = Click(A::Inspect); break;
    case 86: Ok = S.Page == P::Inspect && Click(A::Back); break;
    case 87: Ok = Click(A::Tab,int32(P::Settings)) && S.Selected[0] == 0 && Farm.AirframeId == S.Aircraft().Id; break;
    case 88: Ok = Click(A::Category,4); break;
    case 89: Shot(TEXT("extensions")); break;
    case 90: Ok = Click(A::Info,2); break;
    case 91: Ok = S.Page == P::Details && Click(A::Back); break;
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
             (FarmRaster() ? OptionIs(TEXT("r.MegaLights.Allowed"),0) && OptionIs(TEXT("r.Farm.Probes"),0) &&
                             OptionIs(TEXT("r.SSR.Quality"),3) : OptionIs(TEXT("r.MegaLights.DownsampleMode"),1)) &&
             OptionIs(TEXT("r.VolumetricFog"),0) &&
             OptionIs(TEXT("r.DepthOfFieldQuality"),0) && OptionIs(TEXT("r.BloomQuality"),0);
        break;
    case 110: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 111: Ok = Click(A::Defaults) && Click(A::Apply); break;
    case 112:
        Ok = Click(A::Keep) && OptionIs(TEXT("r.ScreenPercentage"),100);
        if (FarmRaster())
            Ok &= OptionIs(TEXT("r.DynamicGlobalIlluminationMethod"),0) &&
                  OptionIs(TEXT("r.Lumen.HardwareRayTracing"),0) && OptionIs(TEXT("r.ReflectionMethod"),0) &&
                  OptionIs(TEXT("r.Farm.Probes"),1) && OptionIs(TEXT("r.SSR.Quality"),0) &&
                  OptionIs(TEXT("r.MegaLights.EnableForProject"),0) && OptionIs(TEXT("r.RayTracing.Shadows"),0);
        else
            Ok &= OptionIs(TEXT("r.Lumen.ScreenProbeGather.MaxRayIntensity"),.42f) &&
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
    case 115:
        if (Farm.Step < 146 && !S.bEnded) return;
        Held = Farm.Step;
        S.Key(EKeys::SpaceBar);
        S.SetCamera(EFarmCamera::Free);
        S.bHUD = false;
        break;
    case 116: case 125: case 134: S.Back(); break;
    case 117: case 126: case 135: Ok = Click(A::Home); break;
    case 118: case 127: case 136: Ok = Click(A::Tab,int32(P::Aircraft)); break;
    case 119: Ok = Click(A::Card,2); break;
    case 128: Ok = Click(A::Card,0); break;
    case 137: Ok = Click(A::Card,1); break;
    case 120: case 129: case 138: Ok = S.Model.Image() && Click(A::Back); break;
    case 121: case 130: case 139: Ok = Click(A::Tab,int32(P::Home)); break;
    case 122: case 131: case 140: Ok = Click(A::Continue); break;
    // Refit on the held source state, then compare all three at one camera pose.
    case 123: case 132: case 141:
    {
        const bool Twin = Stage == 123;
        const auto& Frame = Farm.Replay[Held];
        Ok = Farm.Step == Held && S.bPaused && S.Page == P::World &&
             Farm.AirframeId == (Twin ? TEXT("04") : Stage == 132 ? TEXT("01") : TEXT("03")) &&
             Farm.Body.Num() == (Twin ? 7 : 6) && Farm.Body.Contains(TEXT("gimbal2")) == Twin;
        for (const auto& Part : Farm.Body)
        {
            if (!Part.Key.StartsWith(TEXT("gimbal"))) continue;
            const auto Pivot = Frame.Position + Frame.Rotation.RotateVector(Farm.Pivots[Part.Key]);
            Ok &= Part.Value->GetComponentLocation().Equals(Pivot,.001) &&
                  Part.Value->GetComponentQuat().Equals(Frame.Rotation * Frame.Gimbal,1.e-5);
        }
        S.Eye = Frame.Position + Frame.Rotation.RotateVector(FVector(64,30,33));
        S.Look = (Frame.Position + FVector(0,0,3) - S.Eye).Rotation();
        S.MessageTime = 0;
        break;
    }
    case 124: case 133: case 142: Shot(*(FString(TEXT("world")) + Farm.AirframeId)); break;
    case 143: S.Key(EKeys::SpaceBar); break;
    case 144: Ok = !S.bPaused && Farm.Step > Held; break;
    // Compare real menu changes at a fixed exposure and paused source pose.
    case 145:
        Held = Farm.Step;
        S.Key(EKeys::SpaceBar);
        Farm.View = TEXT("uplook");
        Farm.PositionObserver(Farm.Replay[Held]);
        S.SetCamera(EFarmCamera::Free);
        S.MessageTime = 0;
        break;
    case 146: case 151: case 156: case 161:
    {
        if (Wait < 56) return; // Settle the Lumen and exposure histories after switching.
        Ok = S.Page == P::World && S.bPaused && Farm.Step == Held;
        const TCHAR* Name = Stage == 146 ? TEXT("rack-default") : Stage == 151 ? TEXT("rack-full") :
                            Stage == 156 ? TEXT("rack-off") : TEXT("rack-restored");
        for (int32 I = 0; I < S.InitialLight.Num(); ++I)
            Ok &= S.Level(I) == (Stage == 151 ? 1.f : Stage == 156 ? 0.f : S.InitialLight[I]);
        Farm.Lighting.Save(Farm.Output / (FString(Name) + TEXT(".csv")));
        Shot(Name);
        break;
    }
    case 147: case 152: case 157: S.Back(); break;
    case 148: case 153: case 158: Ok = Click(A::Lights); break;
    case 149: case 154: Ok = Click(A::LightAll,Stage == 149 ? 1 : 0); break;
    case 159: Ok = Click(A::ResetLights); break;
    case 150: case 155: case 160: Ok = Click(A::Continue); break;
    // Exercise the real confirmation and cancellation without launching a
    // desktop child from the offscreen tour or changing the saved preset.
    case 162: S.Back(); break;
    case 163: Ok = Click(A::Tab,int32(P::Settings)); break;
    case 164:
        Ok = Click(A::Setting,G::Renderer) && S.Draft.Value[G::Renderer] != S.Applied.Value[G::Renderer] &&
             S.Draft.Value[G::Preset] == S.Applied.Value[G::Preset] && Click(A::Apply);
        break;
    case 165:
        Ok = S.Page == P::KeepRenderer && Farm.Step == Held;
        Shot(TEXT("renderer-confirm"));
        break;
    case 166:
    {
        FFarmSettings Saved, Legacy;
        FJsonObject A7;
        S.Applied.Write(A7);
        A7.RemoveField(TEXT("renderer"));
        Ok = Click(A::Back) && S.Page == P::Settings && S.Draft.Value[G::Renderer] == FarmRendererIndex() &&
             FPaths::FileExists(S.SettingsPath) && Saved.Read(S.SettingsPath) && Legacy.Read(A7) &&
             S.bPaused && Farm.Step == Held;
        for (int32 I = 0; I < G::Count; ++I)
            Ok &= Saved.Value[I] == S.Applied.Value[I] && Legacy.Value[I] == S.Applied.Value[I];
        break;
    }
    case 167: Ok = Click(A::Back); break;
    case 168: Ok = Click(A::Continue); break;
    default:
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, final source index=%d"), Farm.Step);
        return S.FinishCheck();
    }
    UE_LOG(LogFarm, Display, TEXT("ExploreCheck stage=%d page=%d frame=%d ok=%d"), Stage,int32(S.Page),Farm.Step,Ok);
    if (!Ok) return Farm.Stop(false);
    Wait = 0;
    ++Stage;
}
