#include "FarmExplore.h"
#include "FarmMode.h"
#include "LabRoom.h"
#include "SFarmMenu.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "UnrealClient.h"

// Run the same Slate controls and component changes used by a packaged desktop session.
void FFarmExplore::CheckLab()
{
    using A = EFarmAction;
    using P = EFarmPage;
    if (FScreenshotRequest::IsScreenshotRequested() || ++CheckWait < 18) return;
    CheckWait = 0;
    auto Shot = [&](const TCHAR* Name, bool UI = false)
    {
        FScreenshotRequest::RequestScreenshot(Farm.Output / Name, UI, false);
    };
    auto Aim = [&](FVector From, FVector To, float Fov)
    {
        Farm.Observer->SetActorLocationAndRotation(From,(To-From).Rotation());
        Farm.Observer->GetCameraComponent()->SetFieldOfView(Fov);
        Farm.ResetViewHistory();
    };
    UE_LOG(LogFarm,Display,TEXT("LabCheck step=%d page=%d"),CheckStep,int32(Page));
    bool Ok = true;
    switch (CheckStep++)
    {
    case 0: Shot(TEXT("scenes.png"),true); break;
    case 1: Ok = Menu->Activate(A::Card,LabIndex) && Page == P::Modes; break;
    case 2: Ok = Menu->Activate(A::Card,0); break;
    case 3:
        Ok = Page == P::World && Lab && Farm.Body.Num()>=6 && Farm.Replay.Num()==1801;
        if (Ok) for (int I=0;I<540;++I) Advance(1.f/60);
        break;
    case 4: Shot(TEXT("lab.png")); break;
    case 5: Aim({1580,234,159},{620,473,102},85); break;
    case 6: Shot(TEXT("reverse.png")); break;
    case 7: Aim({277,664,111},{310,729,101},70); break;
    case 8: Shot(TEXT("pc.png")); break;
    case 9: Shot(TEXT("pulse.png")); break;
    case 10: Aim({176,420,157},{319,522,102},94); break;
    case 11: Shot(TEXT("desk.png")); break;
    case 12: Aim({558,288,180},{1000,680,68},84); break;
    case 13: Shot(TEXT("pool.png")); break;
    case 14: Back(); break;
    case 15: Ok = Menu->Activate(A::Map,0) && Page==P::LabEditor; break;
    case 16: Shot(TEXT("editor.png"), true); break;
    case 17: Ok = Menu->Activate(A::LabPart,0) && !Lab->Visible(0) && Lab->Visible(1); break;
    case 18: Ok = Menu->Activate(A::LabPart,1) && !Lab->Visible(0) && !Lab->Visible(1); break;
    case 19: Ok = Menu->Activate(A::Continue,0) && Page==P::World; break;
    case 20: Shot(TEXT("mats.png")); break;
    case 21: OpenMap(); break;
    case 22:
        for (int I=2;I<12;++I) if (Lab->Visible(I))
            Ok &= Menu->Activate(A::LabPart,I) && !Lab->Visible(I);
        Ok &= LabHidden == 4095;
        break;
    case 23:
        Ok = Menu->Activate(A::LabPart,12);
        for (int I=0;I<12;++I) Ok &= Lab->Visible(I);
        Act(A::Continue);
        SetCamera(EFarmCamera::Follow);
        break;
    case 24: Shot(TEXT("lab-follow.png")); break;
    case 25: SetCamera(EFarmCamera::Stroll); break;
    case 26: Shot(TEXT("lab-stroll.png")); break;
    case 27: SetCamera(EFarmCamera::Orbit); break;
    case 28: Shot(TEXT("lab-orbit.png")); break;
    case 29: Aim({818,182,186},{1005,54,151},79); break;
    case 30: Shot(TEXT("rack.png")); break;
    case 31:
        for (int I=0; I<1300; ++I) Advance(1.f/60);
        Ok = bEnded && Farm.Step==1800;
        Key(EKeys::SpaceBar);
        Ok &= !bEnded && Farm.Step==0;
        break;
    case 32: Key(EKeys::F3); Ok = Camera==EFarmCamera::Free && LabView==1; break;
    case 33: Shot(TEXT("tower.png")); break;
    case 34:
        for (int I=0;I<4;++I) Key(EKeys::F3);
        Ok = LabView==5;
        break;
    case 35: Shot(TEXT("workshop.png")); break;
    case 36: Aim({740,356,46},{822,355,2},72); break;
    case 37: Shot(TEXT("floor.png")); break;
    case 38: Aim({1097,456,202},{1110,654,51},89); break;
    case 39: Shot(TEXT("water.png")); break;
    case 40: return FinishCheck();
    }
    if (!Ok) Farm.Stop(false);
}