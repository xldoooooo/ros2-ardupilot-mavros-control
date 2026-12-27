// Collect UE frame counters and graphics-queue timestamps without image readbacks.
// Capture starts before warmup so the profiler can initialise off the measured path.
#include "FarmTiming.h"
#include "GPUProfiler.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "ProfilingDebugging/CsvProfiler.h"
#include "RenderTimer.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#if PLATFORM_WINDOWS && !UE_BUILD_SHIPPING
#include "IRenderCaptureProvider.h"
#include "Misc/CoreDelegates.h"
#include "Modules/ModuleManager.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#endif

void FFarmTiming::Begin(const FString& Output)
{
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FParse::Param(Cmd, TEXT("FarmTiming")))
    {
#if PLATFORM_WINDOWS && !UE_BUILD_SHIPPING
        // Separate offline display diagnostics. No sensor or external session.
        FString Index, Stream;
        const bool Trace = FParse::Param(Cmd, TEXT("FarmInsights"));
        if ((Trace || FParse::Value(Cmd, TEXT("FarmRenderDoc="), Index)) && !FParse::Param(Cmd, TEXT("Research")) &&
            (FParse::Param(Cmd, TEXT("Sample")) || FParse::Param(Cmd, TEXT("Explore"))) &&
            !FParse::Param(Cmd, TEXT("Observe")) && !FParse::Param(Cmd, TEXT("ObserveCheck")) &&
            !FParse::Value(Cmd, TEXT("Sensors="), Stream) && !FParse::Value(Cmd, TEXT("StatePort="), Stream))
        {
            if (Trace)
            {
                bTraceStep = FParse::Param(Cmd, TEXT("RenderOffscreen"));
                return;
            }
            const int32 Requested = FCString::Atoi(*Index);
            const FString File = FPaths::ConvertRelativePathToFull(Output / TEXT("frame.rdc"));
            if (Requested < 0 || FString::FromInt(Requested) != Index || !FParse::Param(Cmd, TEXT("RenderOffscreen")) ||
                !FParse::Param(Cmd, TEXT("AttachRenderDoc")) || !IRenderCaptureProvider::IsAvailable() ||
                !FModuleManager::Get().IsModuleLoaded(TEXT("RenderDocPlugin")) || FPaths::FileExists(File))
            {
                UE_LOG(LogTemp, Error, TEXT("FarmRenderDoc requires an offline frame, loaded RenderDoc and a fresh output"));
                return;
            }
            CaptureStep = Requested;
            CaptureFile = File;
            return;
        }
#endif
#if WITH_PROFILEGPU
        if (FParse::Value(Cmd, TEXT("FarmPassTree="), TreeStep))
        {
            TreeFile = Output / TEXT("pass-tree.json");
            if (auto* UI = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ProfileGPU.ShowUI")))
                UI->Set(0, ECVF_SetByCode);
        }
#endif
        return;
    }
#if CSV_PROFILER_STATS
    FCsvProfiler* Csv = FCsvProfiler::Get();
    if (FCsvProfiler::IsCapturing() || Csv->IsWritingFile())
    {
        UE_LOG(LogTemp, Warning, TEXT("FarmTiming skipped: another UE CSV capture is running"));
        return;
    }
    auto Set = [](const TCHAR* Name, int32 Value)
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Name))
            Var->Set(Value, ECVF_SetByCode);
        else
            UE_LOG(LogTemp, Warning, TEXT("FarmTiming: missing %s"), Name);
    };
    Set(TEXT("r.GPUCsvStatsEnabled"), 1);
    Set(TEXT("csv.Benchmark"), 0);
    Set(TEXT("csv.ContinuousWrites"), 0); // Serialize the recorded rows only after the run.
    Set(TEXT("csv.CompressionMode"), 0);
    // UE 5.9 RayTracingGeometryManager emits ReferencedSizeMB as both int and float,
    // which the CSV writer rejects. GPU pass timings and GPUMem use separate categories.
    const int32 Geometry = FCsvProfiler::GetCategoryIndex(TEXT("RayTracingGeometry"));
    if (Geometry != INDEX_NONE && Csv->IsCategoryEnabled(Geometry))
    {
        ExcludedCategory = Geometry;
        Csv->EnableCategoryByIndex(Geometry, false);
        UE_LOG(LogTemp, Display, TEXT("FarmTiming: excluded UE 5.9 RayTracingGeometry memory counters"));
    }
    Csv->BeginCapture(-1, Output, TEXT("passes"));
    bEnabled = true;
#else
    UE_LOG(LogTemp, Warning, TEXT("FarmTiming requires a build with CSV profiler statistics"));
#endif
}

// The engine records FrameTime, GPUTime, per-thread work and GPU/* passes.
void FFarmTiming::Mark(int32 Step) const
{
#if PLATFORM_WINDOWS && !UE_BUILD_SHIPPING
    // One marker per source row. Align the game-frame intervals without
    // guessing the length of map loading, cuts, or renderer warmup.
    TRACE_CPUPROFILER_EVENT_SCOPE_CONDITIONAL(FarmSourceStep, bTraceStep);
    if (Step == CaptureStep)
    {
        // Bracket the normal rendering work without redrawing the viewport
        // inside the actor tick or opening the capture UI.
        UE_LOG(LogTemp, Display, TEXT("FarmRenderDoc step=%d output=%s"), Step, *CaptureFile);
        ENQUEUE_RENDER_COMMAND(BeginFarmCapture)([File = CaptureFile](FRHICommandListImmediate& Cmd)
        {
            const bool Emit = GetEmitDrawEvents();
            SetEmitDrawEvents(true);
            IRenderCaptureProvider::Get().BeginCapture(&Cmd, 0, File);
            const auto End = MakeShared<FDelegateHandle>();
            *End = FCoreDelegates::OnEndFrameRT.AddLambda([End, Emit]()
            {
                IRenderCaptureProvider::Get().EndCapture(&FRHICommandListImmediate::Get());
                SetEmitDrawEvents(Emit);
                FCoreDelegates::OnEndFrameRT.Remove(*End);
            });
        });
    }
#endif
#if WITH_PROFILEGPU
    // Capture the next RHI frame, separately from sustained CSV timing. Include compute queues.
    if (Step == TreeStep)
    {
        UE_LOG(LogTemp, Display, TEXT("Requesting GPU tree at source step %d"), Step);
        UE::RHI::GPUProfiler::SetProfileCaptureCallback([File = TreeFile](FString&& Json)
        {
            if (!FFileHelper::SaveStringToFile(Json, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
                UE_LOG(LogTemp, Warning, TEXT("Could not save GPU tree to %s"), *File);
        });
        UE::RHI::GPUProfiler::ProfileNextFrame();
    }
#endif
#if CSV_PROFILER_STATS
    if (!bEnabled) return;
    CSV_CUSTOM_STAT_GLOBAL(FarmOrdinal, Step + 1, ECsvCustomStatOp::Set);
    CSV_CUSTOM_STAT_GLOBAL(FarmGameWait, FPlatformTime::ToMilliseconds(GGameThreadWaitTime), ECsvCustomStatOp::Set);
    CSV_CUSTOM_STAT_GLOBAL(FarmRenderWait, FPlatformTime::ToMilliseconds(GRenderThreadWaitTime), ECsvCustomStatOp::Set);
#endif
}

// EndCapture completes on a subsequent engine tick. Waiting on this thread would deadlock.
bool FFarmTiming::Finished()
{
#if CSV_PROFILER_STATS
    if (bEnabled && FCsvProfiler::IsCapturing())
    {
        if (!Write.IsValid()) Write = FCsvProfiler::Get()->EndCapture();
        else
        {
            // UE gives the render thread one tick to catch up. Drain delayed timestamp
            // queries on that tick only, after the final source sample has been recorded.
            ENQUEUE_RENDER_COMMAND(DrainFarmTimestamps)([](FRHICommandListImmediate& Cmd)
            {
                Cmd.SubmitAndBlockUntilGPUIdle();
            });
            FlushRenderingCommands();
        }
    }
    if (Write.IsValid() && !Write.IsReady()) return false;
    if (ExcludedCategory != INDEX_NONE)
    {
        FCsvProfiler::Get()->EnableCategoryByIndex(ExcludedCategory, true);
        ExcludedCategory = INDEX_NONE;
    }
#endif
    return true;
}
