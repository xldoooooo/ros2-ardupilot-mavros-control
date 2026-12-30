#include "FarmExplore.h"
#include "FarmMode.h"
#include "LabRoom.h"
#include "LabPlan.h"
#include "SFarmMenu.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "UnrealClient.h"
#include "Engine/GameViewportClient.h"
#include "Misc/FileHelper.h"

// Run the same Slate controls and component changes used by a packaged desktop session.
void FFarmExplore::CheckLab()
{
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    if ((CheckStep == 4 && FParse::Param(FCommandLine::Get(), TEXT("LabBenchOnly"))) ||
        (CheckStep == 57 && FParse::Param(FCommandLine::Get(), TEXT("LabBench"))))
        return MeasureLab();
    using A = EFarmAction;
    using P = EFarmPage;
    if (++CheckWait < 18) return;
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
    case 40: Aim({1456,772,164},{1450,1240,80},86); break;
    case 41: Shot(TEXT("window.png")); break;
    case 42: Aim({1456,782,164},{1430,1190,-216},88); break;
    case 43: Shot(TEXT("street.png")); break;
    case 44: Key(EKeys::F3); Ok = LabView==6; break;
    case 45: Shot(TEXT("console.png")); break;
    case 46: Aim({1282,140,151},{1415,27,138},69); break;
    case 47: Shot(TEXT("mesh.png")); break;
    case 48: Aim({490,336,153},{782,465,306},92); break;
    case 49: Shot(TEXT("ceiling.png")); break;
    case 50: Aim({1456,772,167},{1478,1270,243},94); break;
    case 51: Shot(TEXT("sky.png")); break;
    case 52: Aim({165,411,125},{301,465,75},57); break;
    case 53: Shot(TEXT("wood.png")); break;
    case 54: Aim({1683,277,157},{1871,332,130},87); break;
    case 55: Shot(TEXT("end-view.png")); break;
    case 56:
        Key(EKeys::F3);
        Ok = LabView==7 && LabPlan::Inside(Eye).Equals(Eye);
        Eye = {1790,790,150};
        Move(.016f,FVector::ZeroVector,FVector2D::ZeroVector,false);
        Ok &= Eye.X+Eye.Y < LabPlan::Line && FMath::IsNearlyEqual(Eye.Z,150.,.01);
        Key(EKeys::F3);
        Ok &= LabView==0;
        break;
    case 57: return FinishCheck();
    }
    if (!Ok) Farm.Stop(false);
}

// A repeatable, uncapped camera traverse. No frame grabs or disk writes in the timed section.
void FFarmExplore::MeasureLab()
{
    struct FView { const TCHAR* Name; FVector From, Travel, Target; };
    static const FView Views[] = {
        {TEXT("window"),{1442,770,164},{41,0,0},{1450,1240,80}},
        {TEXT("room"),{375,448,152},{280,-96,0},{1230,391,128}},
        {TEXT("office"),{138,397,159},{70,143,-26},{305,635,96}}
    };
    constexpr int Warm = 60, Count = 240, Span = Warm + Count;
    const double Now = FPlatformTime::Seconds();
    const int Index = LabFrame / Span;
    const int Frame = LabFrame++ % Span;
    const auto& View = Views[Index];
    if (!LabFrameStart)
    {
        IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"))->Set(0,ECVF_SetByCode);
        IConsoleManager::Get().FindConsoleVariable(TEXT("r.VSync"))->Set(0,ECVF_SetByCode);
    }
    if (!Frame)
    {
        Farm.ResetViewHistory();
        LabFrameTimes.Reset(Count);
    }
    if (Frame >= Warm) LabFrameTimes.Add((Now-LabFrameStart)*1000.);
    LabFrameStart = Now;
    const FVector At = View.From + View.Travel * (double(Frame)/Span);
    Farm.Observer->SetActorLocationAndRotation(At,(View.Target-At).Rotation());
    Farm.Observer->GetCameraComponent()->SetFieldOfView(86);
    if (Frame != Span-1) return;
    const FIntPoint Size = Farm.GetWorld()->GetGameViewport()->Viewport->GetSizeXY();
    const int Scale = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage"))->GetInt();
    double Sum = 0;
    for (double Ms : LabFrameTimes) Sum += Ms;
    LabFrameTimes.Sort();
    const int History = IConsoleManager::Get().FindConsoleVariable(TEXT("r.TSR.History.ScreenPercentage"))->GetInt();
    const FString Line = FString::Printf(TEXT("%s,%d,%d,%d,%d,%d,%.2f,%.3f,%.3f,%.3f\n"),
        View.Name, Size.X, Size.Y, Scale, History, Count, Count*1000./Sum, Sum/Count,
        LabFrameTimes[Count*95/100-1],LabFrameTimes.Last());
    UE_LOG(LogFarm,Display,TEXT("LabBench %s"),*Line);
    const FString Header = Index ? TEXT("") : TEXT("view,width,height,scale,history,frames,fps,mean_ms,p95_ms,max_ms\n");
    if (!FFileHelper::SaveStringToFile(Header+Line,*(Farm.Output / TEXT("lab-bench.csv")),
        FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,&IFileManager::Get(),Index ? FILEWRITE_Append : 0))
        return Farm.Stop(false);
    if (Index+1 == int32(UE_ARRAY_COUNT(Views))) FinishCheck();
}