// Explicit offscreen diagnostic. Only the local display, its real Slate tiles and
// the demo recording participate. Never issue sensor requests or image readbacks.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmRigPreview.h"
#include "FarmSite.h"
#include "SFarmRigEditor.h"
#include "Camera/CameraActor.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineModule.h"
#include "Misc/FileHelper.h"
#include "RendererInterface.h"
#include "RenderCommandFence.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "UnrealClient.h"

namespace
{
// Timestamp the actual pre-upscale views. Same-K side lenses are identified
// independently by world-space direction, not by the requested tile count.
struct FPreviewStressTrace
{
    struct FView
    {
        int32 Ordinal;
        uint64 QPC;
        FIntPoint Rect;
        double M00, M11;
        FVector Forward;
    };
    TArray<FView> Views;
    int32 Ordinal = INDEX_NONE;
    FDelegateHandle Handle;

    void Capture(FPostOpaqueRenderParameters& V)
    {
        if (Ordinal != INDEX_NONE)
            Views.Add({Ordinal, FPlatformTime::Cycles64(), V.ViewportRect.Size(),
                V.ProjMatrix.M[0][0], V.ProjMatrix.M[1][1], V.ViewMatrix.GetColumn(2)});
    }
};
}

struct FFarmPreviewStress
{
    static constexpr int32 Count = 600;
    static constexpr int32 Settle = 24;
    using FTrace = FPreviewStressTrace;
    TSharedRef<FTrace, ESPMode::ThreadSafe> Trace = MakeShared<FTrace, ESPMode::ThreadSafe>();
    struct FFrame
    {
        uint64 Begin = 0, Updated = 0, Confirmed = 0;
        int32 Pending = 0, Subscriptions = 0, Source = 0, Organs = 0;
        int64 TileNs[3] = {-1,-1,-1};
        double Time = 0, PlantTime = 0;
        FVector Eye = FVector::ZeroVector;
        bool Spot = false;
    };
    TArray<FFrame> Frames;
    TArray<FGPUFenceRHIRef> Fences;
    FGPUFenceRHIRef Previous;
    int32 Confirmed = 0, Tick = 0, Pass = 0, Warm = Settle;
    bool Static = false, Spot = false, Closing = false;
    int32 Lenses = 0;
    FString Layout;
    uint64 End[2] = {};

    void StartTrace()
    {
        Trace->Views.Reserve(Count * 5);
        Frames.Reserve(Count * 2);
        Fences.Reserve(Count);
        ENQUEUE_RENDER_COMMAND(PreviewStressBegin)([Data=Trace, Renderer=&GetRendererModule()](FRHICommandListImmediate&)
        {
            Data->Handle = Renderer->RegisterPostOpaqueRenderDelegate(
                FPostOpaqueRenderDelegate::CreateSP(Data, &FTrace::Capture));
        });
    }

    void Mark(int32 Index)
    {
        ENQUEUE_RENDER_COMMAND(PreviewStressMark)([Data=Trace,Index](FRHICommandListImmediate&)
        {
            Data->Ordinal = Index;
        });
    }

    // CaptureObserver writes the viewport fence after all the preview draws
    // and limits outstanding work with its normal two-frame offscreen policy.
    // Only block at pass boundaries. Completion time is an upper bound.
    void Drain(FGPUFenceRHIRef Tail, bool Final)
    {
        ENQUEUE_RENDER_COMMAND(PreviewStressDrain)([Data=Trace,Tail,Final,Renderer=&GetRendererModule()](FRHICommandListImmediate& Cmd)
        {
            Data->Ordinal = INDEX_NONE;
            Tail->Wait(Cmd, Cmd.GetGPUMask());
            if (Final) Renderer->RemovePostOpaqueRenderDelegate(Data->Handle);
        });
        FRenderCommandFence Barrier;
        Barrier.BeginFence();
        Barrier.Wait();
    }

    void Poll()
    {
        while (Confirmed < Fences.Num() && Fences[Confirmed]->Poll())
        {
            Frames[Pass*Count + Confirmed].Confirmed = FPlatformTime::Cycles64();
            Fences[Confirmed++].SafeRelease();
        }
    }

    bool Write(const FString& Output, const FString& Kind, const FString& AircraftId) const
    {
        FString Csv(TEXT("ordinal,pass,case,airframe,layout,step,frame,source_s,plant_s,organs,")
            TEXT("qpc_hz,begin_qpc,updated_qpc,confirmed_qpc,pass_end_qpc,unconfirmed_before,")
            TEXT("subscriptions,down_ns,gimbal_or_left_ns,right_ns,eye_x_cm,eye_y_cm,eye_z_cm,spot\n"));
        Csv.Reserve(Frames.Num()*240);
        for (int32 I = 0; I < Frames.Num(); ++I)
        {
            const auto& F = Frames[I];
            Csv.Appendf(TEXT("%d,%s,%s,%s,%s,%d,%d,%.9f,%.9f,%d,%.0f,%llu,%llu,%llu,%llu,%d,")
                TEXT("%d,%lld,%lld,%lld,%.6f,%.6f,%.6f,%d\n"),
                I, I < Count ? TEXT("active") : TEXT("closed"), *Kind, *AircraftId, *Layout, I%Count,
                F.Source, F.Time, F.PlantTime, F.Organs, 1./FPlatformTime::GetSecondsPerCycle64(),
                F.Begin, F.Updated, F.Confirmed, End[I/Count], F.Pending, F.Subscriptions,
                F.TileNs[0], F.TileNs[1], F.TileNs[2], F.Eye.X, F.Eye.Y, F.Eye.Z, int32(F.Spot));
        }
        FString Views(TEXT("ordinal,qpc,width,height,m00,m11,forward_x,forward_y,forward_z\n"));
        Views.Reserve(Trace->Views.Num()*120);
        for (const auto& V : Trace->Views)
            Views.Appendf(TEXT("%d,%llu,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f\n"),
                V.Ordinal, V.QPC, V.Rect.X, V.Rect.Y, V.M00, V.M11, V.Forward.X, V.Forward.Y, V.Forward.Z);
        constexpr auto Encoding = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
        return FFileHelper::SaveStringToFile(Csv, *(Output / TEXT("stress.csv")), Encoding,
                   &IFileManager::Get(), FILEWRITE_NoReplaceExisting) &&
               FFileHelper::SaveStringToFile(Views, *(Output / TEXT("stress-views.csv")), Encoding,
                   &IFileManager::Get(), FILEWRITE_NoReplaceExisting);
    }
};

void FFarmExplore::CheckPreviewStress(const FString& Kind)
{
    using FTest = FFarmPreviewStress;
    using EView = SFarmRigEditor::EView;
    auto Fail = [&](const TCHAR* Reason)
    {
        UE_LOG(LogFarm, Error, TEXT("PreviewStress case=%s step=%d: %s"), *Kind,
            PreviewStress ? PreviewStress->Tick : -1, Reason);
        Farm.Stop(false);
    };
    if (!PreviewStress)
    {
        const TCHAR* Cmd = FCommandLine::Get();
        const bool Single = Kind == TEXT("single"), Dual = Kind == TEXT("dual");
        const bool Triple = Kind == TEXT("triple"), Overlay = Kind == TEXT("overlay"), Mixed = Kind == TEXT("mixed");
        const bool Dense = Kind == TEXT("dense"), Static = Dense || Kind == TEXT("full");
        const bool Spot = Kind == TEXT("spot");
        if (!(Single || Dual || Triple || Overlay || Mixed || Static || Spot) || !bLoaded || bFallback ||
            CheckMode != TEXT("site") || Page != EFarmPage::World || !Events ||
            !FParse::Param(Cmd,TEXT("SiteCheck")) || !FParse::Param(Cmd,TEXT("RenderOffscreen")) ||
            !FParse::Param(Cmd,TEXT("ExploreDefaults")) || !FParse::Param(Cmd,TEXT("ExploreViewTrace")) ||
            !FParse::Param(Cmd,TEXT("SiteFullLights")) || FParse::Param(Cmd,TEXT("DensityLegacy")) == Static ||
            Farm.bResearch || Farm.Port || Farm.Receiver || Farm.Optics || Farm.ViewportWriter || Farm.bQueuePair ||
            Farm.AirframeId != (Single || Dual ? TEXT("01") : TEXT("04")) || Spotlight.bOn != Spot ||
            !FPaths::IsSamePath(UserRoot,Farm.Output) || FPaths::DirectoryExists(UserRoot / TEXT("Rigs")) ||
            Farm.GetWorld()->GetGameViewport()->Viewport->GetSizeXY() != FIntPoint(1920,1080))
            return Fail(TEXT("requires an isolated 1080p offline display test with matching aircraft"));
        if (Static)
        {
            if (!Site || Site->bExternal || Site->bRecorded || Site->Recording || Farm.Replay.Num() != 1 ||
                Farm.Replay[0].SourceKind != TEXT("parked") || Site->Map.Farm != TEXT("fuyang") ||
                Site->Map.PlantsPerM != (Dense ? 8. : 5.) || Site->Map.Display.Vigor != (Dense ? 1. : .5) ||
                Site->Lights.Level(INDEX_NONE,INDEX_NONE) != 1.f) return Fail(TEXT("wrong static fixture"));
        }
        else
        {
            if (Site || Farm.Replay.Num() != 661) return Fail(TEXT("requires 08 demo"));
            Farm.Lighting.Set(TEXT("All"),1);
            for (int32 I = 0; I <= FFarmLighting::Roof; ++I)
                if (Farm.Lighting.Level(I) != 1.f) return Fail(TEXT("not all sample lights are on"));
        }
        Applied.SelectPreset(2);
        Applied.Value[FFarmSettings::Limit] = 5;
        Applied.Value[FFarmSettings::VSync] = Applied.Value[FFarmSettings::Stats] = 0;
        Configure();
        bHUD = false;
        bPaused = true;
        SetCamera(EFarmCamera::Stroll);
        MessageTime = 0;
        PreviewStress = MakeShared<FTest>();
        auto& S = *PreviewStress;
        S.Static = Static;
        S.Spot = Spot;
        S.Layout = Static ? Site->Map.LayoutId : TEXT("demo");
        S.Lenses = Static || Spot ? 0 : Single ? 1 : Dual ? 2 : 3;
        if (S.Lenses)
        {
            OpenRig(true,false);
            if (!RigEditor || !RigEditor->Validation.IsEmpty()) return Fail(TEXT("cannot open the local rig"));
            auto& UI = *RigEditor;
            auto& Rig = UI.Draft;
            FString Error;
            if (Single || Mixed)
            {
                // Only edit this detached instance. Solo alone would still render all feeds.
                Rig.Selected = Rig.Find(Single ? TEXT("gimbal") : TEXT("down"));
                if (Rig.Selected == INDEX_NONE) return Fail(TEXT("missing demo lens"));
                const auto Fields = Rig.Fields(Single ? FFarmRigEdit::Output : FFarmRigEdit::Exposure, UI.Objects);
                const auto* Field = Fields.FindByPredicate([Single](const FFarmRigField& F)
                {
                    return F.Key == (Single ? TEXT("outputs.preview") : TEXT("fps"));
                });
                if (!Field || !Rig.Set(*Field, Single ? TEXT("关闭") : TEXT("60"), Error))
                    return Fail(TEXT("cannot set local preview subscription"));
                Rig.Selected = Rig.Find(TEXT("down"));
                if (Rig.Selected == INDEX_NONE) return Fail(TEXT("missing down camera"));
                UI.Refresh();
            }
            if (UI.Streams.Num() != S.Lenses || !UI.Install(false,Error) ||
                !Rig.Save(Farm.Output / TEXT("stress-rig.json"),false,Error)) return Fail(*Error);
            UI.SetView(Single ? EView::Solo : Dual ? EView::Pair : Overlay ? EView::Overlay : EView::Grid);
            if (!UI.IsPreviewing() || !UI.Host.Tile || !Preview) return Fail(TEXT("preview did not open"));
        }
        Farm.Timing.Begin(Farm.Output);
        Farm.bQueuePair = true;
        UGameViewportClient::OnViewportRendered().AddUObject(&Farm,&AFarmMode::CaptureObserver);
        S.StartTrace();
    }

    auto& S = *PreviewStress;
    if (S.Closing)
    {
        if (!Farm.Timing.Finished()) return;
        if (!S.Write(Farm.Output,Kind,Farm.AirframeId)) return Fail(TEXT("cannot write timing"));
        return FinishCheck();
    }
    if (S.Warm)
    {
        // A distinct held source pose primes the actual feeds without
        // consuming the first [0,10) exposure. Rewind at the measured cut.
        if (S.Warm == FTest::Settle)
        {
            bPaused = true;
            Farm.Step = S.Static ? 0 : 630;
            ApplyPose();
            if (Farm.bFinished) return;
        }
        if (RigEditor) UpdateRig(0);
        else Observe(0);
        --S.Warm;
        return;
    }
    if (!Farm.PreviousViewport || Farm.PreviousViewport == S.Previous) return Fail(TEXT("missing viewport fence"));
    S.Previous = Farm.PreviousViewport;
    if (!S.Tick) S.Drain(S.Previous,false);
    else
    {
        S.Fences.Add(S.Previous);
        S.Poll();
    }
    if (S.Tick == FTest::Count)
    {
        const bool Final = S.Static || S.Pass == 1;
        S.Drain(S.Previous,Final);
        S.Poll();
        S.End[S.Pass] = FPlatformTime::Cycles64();
        if (S.Confirmed != S.Tick) return Fail(TEXT("tail GPU work not confirmed"));
        Record(TEXT("stress_end"));
        if (Final)
        {
            S.Closing = true;
            return;
        }
        if (S.Spot) Key(EKeys::L);
        else CloseRig();
        MessageTime = 0;
        if (Spotlight.bOn || RigEditor || Preview) return Fail(TEXT("subscription or beam survived close"));
        ++S.Pass;
        S.Warm = FTest::Settle;
        S.Tick = S.Confirmed = 0;
        S.Fences.Reset();
        return;
    }

    const int32 Ordinal = S.Frames.Num();
    auto& F = S.Frames.AddDefaulted_GetRef();
    F.Begin = FPlatformTime::Cycles64();
    F.Pending = S.Tick - S.Confirmed;
    S.Mark(Ordinal);
    if (!S.Tick) Restart();
    if (Farm.bFinished) return;
    const float Dt = S.Tick ? 1.f/60.f : 0.f;
    if (RigEditor) UpdateRig(Dt);
    else
    {
        if (S.Static) Site->Time = S.Tick/60.;
        else Advance(Dt);
        Observe(Dt);
    }
    if (Farm.bFinished) return;
    const auto& State = Farm.Replay[Farm.Step];
    F.Source = State.Index;
    F.Time = State.Time;
    F.PlantTime = State.Source;
    F.Organs = State.Count;
    F.Eye = Farm.Observer->GetActorLocation();
    FVector LightEye;
    F.Spot = Spotlight.Eye(LightEye);
    if (F.Spot != (S.Spot && !S.Pass) || (!S.Static &&
        (F.Source != S.Tick || !FMath::IsNearlyEqual(F.Time,S.Tick/60.,1.e-8))))
        return Fail(TEXT("wrong source or beam state"));
    if (RigEditor)
    {
        F.Subscriptions = Preview->Eyes().Num();
        if (F.Subscriptions != S.Lenses || !RigEditor->IsPreviewing()) return Fail(TEXT("subscription count"));
        const TCHAR* Names[] = {TEXT("down"), Farm.AirframeId == TEXT("01") ? TEXT("gimbal") : TEXT("gimbal_left"),
                                TEXT("gimbal_right")};
        const UObject* Targets[3] = {};
        for (int32 I = 0; I < 3; ++I)
        {
            const auto Tile = RigEditor->Host.Tile(Names[I]);
            if (!Tile.Image)
            {
                if (I < S.Lenses) return Fail(TEXT("missing active tile"));
                continue;
            }
            Targets[I] = Tile.Image->GetResourceObject();
            if (I >= S.Lenses || !Targets[I] || (I && Targets[I] == Targets[0]) ||
                (I == 2 && Targets[I] == Targets[1])) return Fail(TEXT("extra or shared tile"));
            F.TileNs[I] = FMath::RoundToInt64(Tile.SourceSeconds * 1.e9);
        }
    }
    F.Updated = FPlatformTime::Cycles64();
    Record(TEXT("frame"));
    Farm.Timing.Mark(Ordinal);
    ++S.Tick;
}
