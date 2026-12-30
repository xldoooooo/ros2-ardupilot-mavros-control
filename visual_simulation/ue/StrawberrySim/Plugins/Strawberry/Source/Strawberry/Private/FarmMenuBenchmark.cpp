// Timed, repeatable UI path at the same fixed pose as the 4K flight benchmark.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmSite.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "SFarmMenu.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "UnrealClient.h"

struct FFarmMenuBenchmark
{
    FString Output, Csv;
    uint64 Begin = 0;
    int32 Phase = 0, Ordinal = 0, Held = INDEX_NONE;
    bool bPhotos = false, bShot = false;
};

void FFarmExplore::RunMenuBenchmark(bool Home)
{
    using P = EFarmPage;
    using A = EFarmAction;
    const uint64 Now = FPlatformTime::Cycles64();
    if (!MenuBenchmark)
    {
        const TCHAR* Cmd = FCommandLine::Get();
        MenuBenchmark = MakeShared<FFarmMenuBenchmark>();
        auto& Test = *MenuBenchmark;
        FParse::Value(Cmd, TEXT("FarmOutput="), Test.Output);
        Test.bPhotos = FParse::Param(Cmd, TEXT("BenchMenuShots"));
        Test.Csv = TEXT("qpc,qpc_hz,ordinal,stage,elapsed_s,previous_paint_qpc,page,source,world,limit,level,azimuth,width,height,quality,renderer\n");
        Farm.Timing.Begin(Test.Output);
    }
    auto& T = *MenuBenchmark;
    static const TCHAR* Names[] = {TEXT("home"), TEXT("world"), TEXT("pause"), TEXT("settings"),
        TEXT("confirm"), TEXT("pause2"), TEXT("lights"), TEXT("changed"), TEXT("lights2"),
        TEXT("restored"), TEXT("inspect"), TEXT("resume")};
    const P Pages[] = {P::Home, P::World, P::Pause, P::Settings, P::KeepRenderer, P::Pause,
                       P::Lights, P::Pause, P::Lights, P::Pause, P::Inspect, P::World};
    static_assert(UE_ARRAY_COUNT(Names) == UE_ARRAY_COUNT(Pages));
    if (T.Phase == UE_ARRAY_COUNT(Names))
    {
        if (!Farm.Timing.Finished()) return;
        if (!FFileHelper::SaveStringToFile(T.Csv, *(T.Output / TEXT("menu.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_NoReplaceExisting))
            return Farm.Stop(false);
        return FinishCheck();
    }
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    if (!T.Begin)
    {
        T.Begin = Now;
        T.bShot = false;
        switch (T.Phase)
        {
        case 1:
            T.Held = Farm.Step;
            if (bHoldVelocity) { Farm.SettleMotion(); bHoldVelocity = false; }
            break;
        case 2: Back(); break;
        case 3: Act(A::Tab, int32(P::Settings)); break;
        case 4: Act(A::Setting, FFarmSettings::Renderer); Act(A::Apply); break;
        case 5: Back(); Back(); break;
        case 6: case 8: Act(A::Lights); break;
        case 7: case 9: Back(); break;
        case 10:
            Act(A::Tab, int32(P::Aircraft));
            Act(A::Inspect);
            // Timed tests rotate continuously. Photos use the same fixed pose.
            if (!T.bPhotos && !Model.bAuto) Act(A::AutoSpin);
            break;
        case 11: Act(A::Continue); break;
        default: break;
        }
    }
    if (Home != (T.Phase == 0) || Page != Pages[T.Phase] || (!Home && Farm.Step != T.Held))
    {
        UE_LOG(LogFarm, Error, TEXT("Menu test stopped at %s on page %d"), Names[T.Phase], int32(Page));
        return Farm.Stop(false);
    }
    const double Age = FPlatformTime::ToSeconds64(Now - T.Begin);
    if (T.Phase == 6)
    {
        const float LevelNow = FMath::Lerp(1.f, .15f, float(FMath::Clamp((Age - .5) / 2., 0., 1.)));
        if (!FMath::IsNearlyEqual(Site->Lights.Level(INDEX_NONE, INDEX_NONE), LevelNow))
        {
            Site->Lights.Set(INDEX_NONE, INDEX_NONE, LevelNow);
            Farm.ResetViewHistory();
        }
    }
    if (T.Phase == 8 && Age >= .5 && Site->Lights.Level(INDEX_NONE, INDEX_NONE) < .9f)
        Act(A::ResetLights);
    if (!Home && Page != P::World && Site->Lights.GuardsTurns())
        Site->Lights.UpdateSampling(*Farm.Observer->GetCameraComponent());
    auto* V = Farm.GetWorld()->GetGameViewport();
    const auto Size = V->Viewport->GetSizeXY();
    const int32 Limit = IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"))->GetInt();
    const float LevelNow = Home ? -1.f : Site->Lights.Level(INDEX_NONE, INDEX_NONE);
    T.Csv.Appendf(TEXT("%llu,%.0f,%d,%s,%.6f,%llu,%d,%d,%d,%d,%.6f,%.5f,%d,%d,%d,%d\n"),
        Now, 1. / FPlatformTime::GetSecondsPerCycle64(), T.Ordinal, Names[T.Phase], Age, MenuPaintQPC, int32(Page),
        Home ? -1 : SourceIndex(), int32(!V->bDisableWorldRendering), Limit, LevelNow, Model.Azimuth, Size.X, Size.Y,
        Applied.Value[FFarmSettings::Preset], Applied.Value[FFarmSettings::Renderer]);
    Record(TEXT("frame"));
    Farm.Timing.Mark(T.Ordinal++);
    if (T.bPhotos && !T.bShot && Age >= (T.Phase == 6 ? 2.8 : 1.))
    {
        FScreenshotRequest::RequestScreenshot(T.Output / (FString(Names[T.Phase]) + TEXT(".png")),true,false);
        T.bShot = true;
        return;
    }
    if (Age < (T.Phase == 6 ? 3.5 : T.bPhotos ? 1.4 : 3.)) return;
    ++T.Phase;
    T.Begin = 0;
    if (Home) Start();
}
