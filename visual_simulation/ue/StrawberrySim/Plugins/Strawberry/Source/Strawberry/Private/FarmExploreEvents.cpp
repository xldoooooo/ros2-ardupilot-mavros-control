// Opt-in game-thread markers. Join to Windows presentation events by QPC.
// Only a profiling run stores the trace. No per-frame disk I/O.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "RenderUtils.h"
#include "FarmSite.h"
#include "Camera/CameraActor.h"
#include "Misc/FileHelper.h"
#include "RHI.h"
#include "EngineModule.h"
#include "RenderCommandFence.h"
#include "RendererInterface.h"
#include "RenderingThread.h"

#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#include "Windows/AllowWindowsPlatformTypes.h"
#include <dxgi1_4.h>
#include <d3d12.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

// Optional audit of actual pre-upscale rects, including any additional views.
// The renderer writes plain samples only. No per-frame GPU readback or I/O.
struct FFarmViewTrace
{
    struct FSample
    {
        uint64 Stamp;
        FIntPoint Size;
        double M00, M11;
    };
    TArray<FSample> Rows;
    FDelegateHandle Handle;
    FString Options = TEXT("qpc,gi,hwrt,cache,cache_side,cache_updates,world_grid,probe_spacing,probe_side,")
                      TEXT("megalights,light_downsample,light_spp,mirror_divisor,")
                      TEXT("sort_probe_tiles,async_light_samples,trace_group,async_rdg,async_lumen,async_diffuse,")
                      TEXT("grid_z,grid_hzb,grid_rect,light_temporal,light_spatial,gi_temporal,hit_lighting,")
                      TEXT("world_extent_cm,world_levels,world_capacity,screen_first,screen_quality,")
                      TEXT("ao_hw,ao_divisor,ao_history,grid_pixels,rt_feedback,gi_screen,skip_foliage,")
                      TEXT("light_level,light_min,light_max,light_count,plants_per_m,vigor,")
                      TEXT("raster,no_ray_tracing,rhi_rt,rhi_inline,rhi_shaders,rt_active,rt_shadows,reflections,mega_project,vsm,")
                      TEXT("local_probes,ssr_quality,upload_pool_bytes,instance_occlusion,instance_queries,")
                      TEXT("rt_nanite_mode,rt_async_build,reflection_tiles\n");

    void Capture(FPostOpaqueRenderParameters& View)
    {
        Rows.Add({FPlatformTime::Cycles64(), View.ViewportRect.Size(), View.ProjMatrix.M[0][0], View.ProjMatrix.M[1][1]});
    }

    void Save(const FString& File) const
    {
        FString Views(TEXT("qpc,width,height,m00,m11\n"));
        Views.Reserve(Rows.Num() * 60);
        for (const FSample& V : Rows)
            Views += FString::Printf(TEXT("%llu,%d,%d,%.8f,%.8f\n"), V.Stamp, V.Size.X, V.Size.Y, V.M00, V.M11);
        auto Write = [&](const TCHAR* Name, const FString& Csv)
        {
            const FString Path = FPaths::GetPath(File) / FPaths::GetCleanFilename(File).Replace(TEXT("explore-events"), Name);
            if (!FFileHelper::SaveStringToFile(Csv, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
                UE_LOG(LogFarm, Error, TEXT("Could not write render trace %s"), *Path);
        };
        Write(TEXT("explore-views"), Views);
        Write(TEXT("explore-cvars"), Options);
    }
};

class FFarmEventLog
{
public:
    FString Buffer = TEXT("qpc,event,scene,aisle,camera,frame,eye_x_cm,eye_y_cm,eye_z_cm,scale,aa,vsync,max_fps,dynamic_res,quality,lights,budget_mib,usage_mib,shared_budget_mib,shared_mib,source_s\n");
    FString File;
    TSharedPtr<FFarmViewTrace, ESPMode::ThreadSafe> Trace;
    int32 Scale = 0, AA = 0, VSync = 0, Rate = 0, Dynamic = 0;
    double Budget = -1, Local = -1, OtherBudget = -1, Shared = -1, Last = -1;
#if PLATFORM_WINDOWS
    TRefCountPtr<IDXGIAdapter3> Adapter;
#endif

    explicit FFarmEventLog(const FString& Folder)
    {
        IFileManager::Get().MakeDirectory(*Folder,true);
        File = Folder / TEXT("explore-events.csv");
        if (FPaths::FileExists(File))
            File = Folder / FString::Printf(TEXT("explore-events-%llu.csv"), FPlatformTime::Cycles64());
        Buffer.Reserve(512 * 1024);
        if (FParse::Param(FCommandLine::Get(), TEXT("ExploreViewTrace")))
        {
            Trace = MakeShared<FFarmViewTrace>();
            Trace->Rows.Reserve(8192);
            ENQUEUE_RENDER_COMMAND(StartFarmViewTrace)([Data=Trace, Renderer=&GetRendererModule()](FRHICommandListImmediate&)
            {
                Data->Handle = Renderer->RegisterPostOpaqueRenderDelegate(
                    FPostOpaqueRenderDelegate::CreateSP(Data.ToSharedRef(), &FFarmViewTrace::Capture));
            });
        }
#if PLATFORM_WINDOWS
        // Some drivers enumerate the same PCI ID more than once. Ask the
        // rendering device for its actual locally unique adapter identifier.
        if (!GDynamicRHI || GDynamicRHI->GetInterfaceType() != ERHIInterfaceType::D3D12) return;
        auto* Device = static_cast<ID3D12Device*>(GDynamicRHI->RHIGetNativeDevice());
        TRefCountPtr<IDXGIFactory4> Factory;
        if (!Device || FAILED(CreateDXGIFactory1(__uuidof(IDXGIFactory4), (void**)Factory.GetInitReference()))) return;
        Factory->EnumAdapterByLuid(Device->GetAdapterLuid(), __uuidof(IDXGIAdapter3), (void**)Adapter.GetInitReference());
        UE_LOG(LogFarm, Display, TEXT("ExploreTiming DXGI=%d, adapter=%s, output=%s"),
               Adapter.IsValid(), *GRHIAdapterName, *File);
#endif
    }
    ~FFarmEventLog()
    {
        if (!Trace) return;
        ENQUEUE_RENDER_COMMAND(EndFarmViewTrace)([Data=Trace, Renderer=&GetRendererModule()](FRHICommandListImmediate&)
        {
            Renderer->RemovePostOpaqueRenderDelegate(Data->Handle);
        });
        FRenderCommandFence Fence;
        Fence.BeginFence();
        Fence.Wait();
        Trace->Save(File);
    }

    void Sample(bool Force, const FFarmSite* Site)
    {
        const double Now = FPlatformTime::Seconds();
        if (!Force && Now-Last < .25) return;
        Last = Now;
        auto Read = [](const TCHAR* Name)
        {
            auto* Variable = IConsoleManager::Get().FindConsoleVariable(Name);
            return Variable ? Variable->GetInt() : -1;
        };
        Scale = Read(TEXT("r.ScreenPercentage"));
        AA = Read(TEXT("r.AntiAliasingMethod"));
        VSync = Read(TEXT("r.VSync"));
        Rate = Read(TEXT("t.MaxFPS"));
        Dynamic = Read(TEXT("r.DynamicRes.OperationMode"));
        if (Trace)
        {
            Trace->Options += FString::Printf(TEXT("%llu"), FPlatformTime::Cycles64());
            for (const TCHAR* CVar : {
                 TEXT("r.DynamicGlobalIlluminationMethod"), TEXT("r.Lumen.HardwareRayTracing"),
                 TEXT("r.Lumen.ScreenProbeGather.RadianceCache"),
                 TEXT("r.Lumen.ScreenProbeGather.RadianceCache.ProbeResolution"),
                 TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"),
                 TEXT("r.Forward.WorldLightGrid.Resolution"),
                 TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"),
                 TEXT("r.Lumen.ScreenProbeGather.TracingOctahedronResolution"),
                 TEXT("r.MegaLights.Allowed"), TEXT("r.MegaLights.DownsampleMode"),
                 TEXT("r.MegaLights.NumSamplesPerPixel"), TEXT("r.Lumen.Reflections.DownsampleFactor"),
                 TEXT("r.Lumen.RadianceCache.SortTraceTiles"),
                 TEXT("r.MegaLights.AsyncCompute.GenerateSamples"),
                 TEXT("r.MegaLights.TraceCompaction.ThreadGroupSize"),
                 TEXT("r.RDG.AsyncCompute"), TEXT("r.Lumen.AsyncCompute"),
                 TEXT("r.Lumen.DiffuseIndirect.AsyncCompute"), TEXT("r.Forward.LightGridSizeZ"),
                 TEXT("r.Forward.LightGridHZBCull"), TEXT("r.Forward.LightGridDebug.RectLightBounds"),
                 TEXT("r.MegaLights.Temporal"), TEXT("r.MegaLights.Spatial"),
                 TEXT("r.Lumen.ScreenProbeGather.Temporal"), TEXT("r.Lumen.HardwareRayTracing.LightingMode"),
                 TEXT("r.Forward.WorldLightGrid.ClipmapWorldExtent"), TEXT("r.Forward.WorldLightGrid.NumClipmaps"),
                 TEXT("r.Forward.WorldLightGrid.MaxCount"), TEXT("r.MegaLights.ScreenTraces"),
                 TEXT("r.MegaLights.ScreenTraces.Quality"),
                 TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.HardwareRayTracing"),
                 TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.DownsampleFactor"),
                 TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.Temporal"),
                 TEXT("r.Forward.LightGridPixelSize"), TEXT("r.RayTracing.Scene.UseTracingFeedback"),
                 TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"),
                 TEXT("r.Lumen.ScreenProbeGather.ScreenTraces.HZBTraversal.SkipFoliageHits")})
                Trace->Options += FString::Printf(TEXT(",%d"), Read(CVar));
            // Read actual dimmer values. The event's lights field is only the UI selection.
            int32 Count = 0;
            double Sum = 0, Min = 1., Max = 0.;
            if (Site)
            {
                for (int32 A = 0; A < Site->Map.Aisles.Num(); ++A)
                {
                    const int32 Circuits = Site->Lights.Count(A);
                    for (int32 I = 0; I < Circuits; ++I)
                    {
                        const double Level = Site->Lights.Level(A, I);
                        Sum += Level;
                        Min = FMath::Min(Min, Level);
                        Max = FMath::Max(Max, Level);
                        ++Count;
                    }
                }
            }
            Trace->Options += FString::Printf(TEXT(",%.6f,%.6f,%.6f,%d,%.6f,%.6f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n"),
                Count ? Sum / Count : -1., Count ? Min : -1., Count ? Max : -1., Count,
                Count ? Site->Map.PlantsPerM : -1., Count ? Site->Map.Display.Vigor : -1.,
                int32(FarmRaster()), int32(FParse::Param(FCommandLine::Get(),TEXT("noraytracing"))),
                int32(GRHISupportsRayTracing), int32(GRHISupportsInlineRayTracing), int32(GRHISupportsRayTracingShaders),
                int32(IsRayTracingEnabled()), Read(TEXT("r.RayTracing.Shadows")), Read(TEXT("r.ReflectionMethod")),
                Read(TEXT("r.MegaLights.EnableForProject")), Read(TEXT("r.Shadow.Virtual.Enable")),
                FarmRaster() ? Read(TEXT("r.Farm.Probes")) : 0, Read(TEXT("r.SSR.Quality")),
                Read(TEXT("d3d12.UploadHeap.BigBlock.PoolSize")), Read(TEXT("r.InstanceCulling.OcclusionCull")),
                Read(TEXT("r.InstanceCulling.OcclusionQueries")), Read(TEXT("r.RayTracing.Nanite.Mode")),
                Read(TEXT("r.RayTracing.AsyncBuild")), Read(TEXT("r.Lumen.Reflections.TraceCompaction.GroupSizeInTraceTiles")));
        }
#if PLATFORM_WINDOWS
        if (Adapter)
        {
            auto Query = [&](DXGI_MEMORY_SEGMENT_GROUP Group, double& Limit, double& Used)
            {
                DXGI_QUERY_VIDEO_MEMORY_INFO Info{};
                Limit = Used = -1;
                if (SUCCEEDED(Adapter->QueryVideoMemoryInfo(0, Group, &Info)))
                {
                    Limit = Info.Budget / 1048576.;
                    Used = Info.CurrentUsage / 1048576.;
                }
            };
            Query(DXGI_MEMORY_SEGMENT_GROUP_LOCAL, Budget, Local);
            Query(DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, OtherBudget, Shared);
        }
#endif
    }
};

void FFarmExplore::Record(const TCHAR* Name)
{
    const uint64 Stamp = FPlatformTime::Cycles64();
    if (!Events)
    {
        if (FCString::Strcmp(Name,TEXT("app_open")) || !FParse::Param(FCommandLine::Get(),TEXT("ExploreTiming"))) return;
        FString Folder = FPaths::ProjectSavedDir() / TEXT("Profiling");
        FParse::Value(FCommandLine::Get(),TEXT("FarmOutput="),Folder);
        Events = MakeShared<FFarmEventLog>(Folder);
    }
    auto& T = *Events;
    T.Sample(FCString::Strcmp(Name,TEXT("frame")) != 0, bLoaded ? Site.Get() : nullptr);
    const bool Valid = bLoaded && Farm.Replay.IsValidIndex(Farm.Step);
    const FVector P = Farm.Observer ? Farm.Observer->GetActorLocation() : FVector::ZeroVector;
    const FString Scene = Site ? Site->Map.LayoutId.Replace(TEXT(","),TEXT("_")) :
        Lab ? TEXT("lab") : bLoaded ? TEXT("sample") : Cards(EFarmPage::Scenes)[Selected[0]].Id;
    const FString Aisle = Site ? Site->Aisle.Replace(TEXT(","),TEXT("_")) : TEXT("");
    T.Buffer += FString::Printf(TEXT("%llu,%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.9f\n"),
        Stamp, Name, *Scene, *Aisle, int32(Camera), Valid ? SourceIndex() : -1, P.X, P.Y, P.Z, T.Scale,
        T.AA, T.VSync, T.Rate, T.Dynamic, Applied.Value[FFarmSettings::Preset], LightAisle, T.Budget,
        T.Local, T.OtherBudget, T.Shared, Valid ? SourceTime() : 0.);
    if (FCString::Strcmp(Name,TEXT("close")) == 0)
    {
        if (!FFileHelper::SaveStringToFile(T.Buffer,*T.File,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
            UE_LOG(LogFarm, Error, TEXT("Could not write timing trace %s"), *T.File);
        Events.Reset();
    }
}
