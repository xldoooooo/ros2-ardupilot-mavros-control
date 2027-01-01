// Standalone viewer. A fixed sequence advances by source sample, a live viewer
// consumes one complete message at a time and never integrates a new state.
#include "FarmMode.h"
#include "FarmRaster.h"
#include "Misc/ScopeExit.h"
#include "Components/StaticMeshComponent.h"
#include "FarmExplore.h"
#include "FarmTwin.h"
#include "FarmProfile.h"
#include "FarmState.h"
#include "FarmOptics.h"
#include "FarmMesh.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformMemory.h"
#include "Kismet/GameplayStatics.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "RHIGlobals.h"
#include "RenderUtils.h"
#include "UnrealClient.h"
#if WITH_EDITOR
#include "ShaderCompiler.h"
#endif

DEFINE_LOG_CATEGORY(LogFarm);

AFarmMode::AFarmMode()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    DefaultPawnClass = nullptr;
    HUDClass = nullptr;
}

// The observer can run interactively or offscreen on the real RHI.
void AFarmMode::StartPlay()
{
    Super::StartPlay();
    SetActorHiddenInGame(false);
    SetActorTickEnabled(true);
    const TCHAR* Cmd = FarmArguments();
    if (Cmd && FParse::Param(Cmd, TEXT("DigitalTwin")))
    {
        Twin = MakeShared<FFarmTwin>(*this);
        if (!Twin->Configure(Cmd)) return Stop(false);
    }
    if (Cmd && FParse::Param(Cmd, TEXT("Explore")))
    {
        Explore = MakeShared<FFarmExplore>(*this);
        Explore->Open();
        return;
    }
    InitializeScene();
}

void AFarmMode::InitializeScene()
{
    const TCHAR* Cmd = FarmArguments();
    if (!Cmd) return Stop(false);
#if !WITH_EDITOR
    if (FParse::Param(Cmd, TEXT("PathReference")))
    {
        UE_LOG(LogFarm, Error, TEXT("PathReference requires UnrealEditor."));
        return Stop(false);
    }
#endif
    FString Folder = FPaths::ProjectDir() / (Explore ? TEXT("../data") : TEXT("FarmData"));
    Farm = TEXT("fuyang");
    View = TEXT("follow");
    Output = FPaths::ProjectSavedDir() / TEXT("Farm");
    FParse::Value(Cmd, TEXT("Farm="), Farm);
    FParse::Value(Cmd, TEXT("FarmData="), Folder);
    FParse::Value(Cmd, TEXT("FarmOutput="), Output);
    FParse::Value(Cmd, TEXT("View="), View);
    FString Series;
    if (FParse::Value(Cmd, TEXT("Shots="), Series, false))
        Series.ParseIntoArray(Shots, TEXT("+"), true);
    FParse::Value(Cmd, TEXT("StartFrame="), Start);
    FParse::Value(Cmd, TEXT("RunFrames="), Frames);
    FParse::Value(Cmd, TEXT("SaveEvery="), Still);
    FParse::Value(Cmd, TEXT("Stride="), Stride);
    if (Frames < 0 || Still < 0) return Stop(false);
    Warmup = 36;
    FParse::Value(Cmd, TEXT("Warmup="), Warmup);
    if (Warmup < 0) return Stop(false);
    bPaced = FParse::Param(Cmd, TEXT("Paced"));
    bResearch = FParse::Param(Cmd, TEXT("Research"));
    bSample = FParse::Param(Cmd, TEXT("Sample")) || FParse::Param(Cmd, TEXT("Slice"));
    bShowcase = bSample || FParse::Param(Cmd, TEXT("Detail"));
    const bool Raster = bShowcase && FarmRaster();
    if (Raster && (IsRayTracingEnabled() ||
        (GRHISupportsRayTracing && FParse::Param(FCommandLine::Get(), TEXT("noraytracing")))))
    {
        // The DX12 device must be created without DXR, even on capable hardware.
        UE_LOG(LogFarm, Error, TEXT("Raster requested with active DXR. Restart with -noraytracing."));
        return Stop(false);
    }
    bLightTest = FParse::Param(Cmd, TEXT("LightTest"));
    if (bShowcase)
    {
        Exposure = -7.1;  // One manual observer exposure for all lamps and all shots.
        ShutterSeconds = .01f;  // 1/100 s exposure integrates a full revolution near 6000 rpm.
    }
    FParse::Value(Cmd, TEXT("Shutter="), ShutterSeconds);
    if (ShutterSeconds < 0 || (bSample && Farm != TEXT("fuyang"))) return Stop(false);
    if (bResearch && bShowcase)
    {
        UE_LOG(LogFarm, Error, TEXT("Research sensors require the original geometry. Remove -Detail."));
        return Stop(false);
    }
    FPaths::NormalizeDirectoryName(Folder);
    if (Explore) Folder = FPaths::ConvertRelativePathToFull(Folder);
    IFileManager::Get().MakeDirectory(*Output, true);
    UE_LOG(LogFarm, Display, TEXT("Site=%s view=%s data=%s output=%s"), *Farm, *View, *Folder, *Output);
    auto Set = [](const TCHAR* Key, int32 Value)
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Key)) Var->Set(Value, ECVF_SetByCode);
    };
    Set(TEXT("r.VSync"), 0);
    // Keep the observer's lighting work off the independently clocked sensor's budget.
    const bool Concurrent = Twin && FParse::Param(Cmd, TEXT("TwinShared"));
    Set(TEXT("t.MaxFPS"), Twin ? Twin->ViewportRate() : 0);
    if (Concurrent)
    {
        Set(TEXT("r.MegaLights.NumSamplesPerPixel"), 1);
        Set(TEXT("r.AmbientOcclusionLevels"), 0);
        Set(TEXT("r.TranslucentLightingVolume"), 0);
        Set(TEXT("r.RayTracing.Geometry.StaticMeshes.WPO.CullingRadius"), 220);
    }
    if (FParse::Param(Cmd, TEXT("LowQueue"))) Set(TEXT("r.OneFrameThreadLag"), 0);
    Set(TEXT("r.DynamicRes.OperationMode"), 0);
    if (Raster)
    {
        Set(TEXT("r.DynamicGlobalIlluminationMethod"), 0);
        FarmRasterReflections(2);
        Set(TEXT("r.Lumen.HardwareRayTracing"), 0);
        Set(TEXT("r.MegaLights.Allowed"), 0);
        Set(TEXT("r.MegaLights.HardwareRayTracing"), 0);
        Set(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.HardwareRayTracing"), 0);
    }
    // A cold driver cache can otherwise render an entire capture with fallback hit shaders.
    if (bShowcase && !Raster)
    {
        Set(TEXT("r.RayTracing.NonBlockingPipelineCreation"), 0);
        // Overlapping strips and reflectors can overflow the shared light-link pool
        // even with just six metres of shelves. A dropped tile shows as a dark block.
        Set(TEXT("r.Forward.MaxCulledLightsPerCell"), 128);
        // Switching aircraft and LODs in the six-metre sample can keep more
        // than 1.5 GiB resident. This is a cache budget, not a reservation.
        if (bSample && GRHIGlobals.GpuInfo.DedicatedVideoMemory >= (12ull << 30))
        {
            constexpr auto Pool = TEXT("r.RayTracing.ResidentGeometryMemoryPoolSizeInMB");
            constexpr int32 SampleBudgetMiB = 2048;
            auto* Size = IConsoleManager::Get().FindConsoleVariable(Pool);
            if (Size && Size->GetInt() < SampleBudgetMiB) Set(Pool, SampleBudgetMiB);
        }
    }
    int32 Scale = 100;
    FParse::Value(Cmd, TEXT("Scale="), Scale);
    if (Scale < 25 || Scale > 200 || (bResearch && Scale != 100)) return Stop(false);
    Set(TEXT("r.ScreenPercentage"), Scale);
    if (bShowcase) Set(TEXT("r.MaxAnisotropy"), 16);
    if (FParse::Param(Cmd, TEXT("Overlap")) && !bResearch) Set(TEXT("r.NumBufferedOcclusionQueries"), 2);
    Set(TEXT("r.Shadow.Virtual.Enable"), int32(FParse::Param(Cmd, TEXT("VSM"))));
    Set(TEXT("r.Shadow.Virtual.MarkCoarsePagesLocal"), 0);
    if (FParse::Param(Cmd, TEXT("VSM")))
    {
        Set(TEXT("r.Shadow.Virtual.MaxPhysicalPages"), 12288);
        // Full-density LED shadows overflow the page pool even in the short bay.
        int32 Bias = 1;
        FParse::Value(Cmd, TEXT("ShadowBiasLOD="), Bias);
        Set(TEXT("r.Shadow.Virtual.ResolutionLodBiasLocal"), Bias);
        Set(TEXT("r.Shadow.Virtual.OnePassProjection.MaxLightsPerPixel"), 32);
        if (FParse::Param(Cmd, TEXT("SeparatePasses"))) Set(TEXT("r.Shadow.Virtual.OnePassProjection"), 0);
    }
    const bool Mega = !Raster && FParse::Param(Cmd, TEXT("Mega"));
    // Stage unreferenced BLAS builds during startup. Visible requests are still immediate.
    if (bShowcase && !Raster && Warmup && !FParse::Param(Cmd, TEXT("ImmediateBuild")))
    {
        if (auto* Budget = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Geometry.MaxBuiltPrimitivesPerFrame")))
        {
            SavedBuildBudget = Budget->GetInt();
            Budget->Set(2000000, ECVF_SetByCode);
        }
    }
    Set(TEXT("r.MegaLights.EnableForProject"), Mega);
    if (Mega)
    {
        int32 Grid = FParse::Param(Cmd, TEXT("Realtime")) ? 2 : 0;
        FParse::Value(Cmd, TEXT("LightDownsample="), Grid);
        if (Grid < 0 || Grid > 2) return Stop(false);
        Set(TEXT("r.MegaLights.Allowed"), 1);
        Set(TEXT("r.MegaLights.DownsampleMode"), Grid);
        if (FParse::Param(Cmd, TEXT("WorldShadows")))
            Set(TEXT("r.MegaLights.ScreenTraces"), 0);
        if (bShowcase)
        {
            // The shutter integrates a diffuse resin blade. Specular alone goes dark while spinning.
            if (!bResearch) Set(TEXT("r.MegaLights.FrontLayerTranslucency.SpecularOnly"), 0);
            // Newly revealed leaves and walls have no valid temporal lighting history.
            int32 Samples = 12;
            FParse::Value(Cmd, TEXT("LightFilter="), Samples);
            Set(TEXT("r.MegaLights.Spatial.NumSamples"), Samples);
            Set(TEXT("r.MegaLights.Spatial.MaxDisocclusionFrames"), 4);
        }
        Set(TEXT("r.MegaLights.HardwareRayTracing.MeshSectionVisibilityTest"), 1);
        // A centimetre bias loses contact at the calyx and around thin leaves.
        auto& CVars = IConsoleManager::Get();
        if (auto* Bias = CVars.FindConsoleVariable(TEXT("r.MegaLights.HardwareRayTracing.Bias")))
            Bias->Set(.045f, ECVF_SetByCode);
        if (auto* Bias = CVars.FindConsoleVariable(TEXT("r.MegaLights.HardwareRayTracing.NormalBias")))
            Bias->Set(.02f, ECVF_SetByCode);
    }
    Set(TEXT("r.RayTracing.Shadows"), int32(!Raster && FParse::Param(Cmd, TEXT("RayShadows"))));
    if (!Raster && FParse::Param(Cmd, TEXT("SSGI")))
    {
        Set(TEXT("r.DynamicGlobalIlluminationMethod"), 2);
        Set(TEXT("r.SSGI.Quality"), 4);
        Set(TEXT("r.SSGI.HalfRes"), 0);
    }
    if (FParse::Param(Cmd, TEXT("Temporal")) || FParse::Param(Cmd, TEXT("SensorTemporal")))
        Set(TEXT("r.AntiAliasingMethod"), 4);
    if (bShowcase && FParse::Param(Cmd, TEXT("Compact")))
    {
        // Do not allocate a persistent 8K history for a native UHD film. Keep the
        // short history and the actual optical output at the requested dimensions.
        int32 Height = 0;
        FParse::Value(Cmd, TEXT("ResY="), Height);
        if (Height > 1440)
        {
            Set(TEXT("r.TSR.History.ScreenPercentage"), 100);
            Set(TEXT("r.VolumetricFog.GridPixelSize"), 16);
        }
        Set(TEXT("r.TSR.Resurrection"), 0);
        // Reserve surface cache pages only for the rigid modules with Lumen cards.
        Set(TEXT("r.LumenScene.SurfaceCache.AtlasSize"), FParse::Param(Cmd, TEXT("SurfaceCards")) ? 2048 : 1024);
    }
    const bool FineGI = !Raster && bShowcase && FParse::Param(Cmd, TEXT("Lumen")) && FParse::Param(Cmd, TEXT("FineGI"));
    if (!Raster && (FParse::Param(Cmd, TEXT("Lumen")) || FParse::Param(Cmd, TEXT("LumenReflections"))))
    {
        Set(TEXT("r.DynamicGlobalIlluminationMethod"), FParse::Param(Cmd, TEXT("Lumen")));
        Set(TEXT("r.ReflectionMethod"), FParse::Param(Cmd, TEXT("SSR")) ? 2 : 1);
        Set(TEXT("r.Lumen.HardwareRayTracing"), !FParse::Param(Cmd, TEXT("Software")));
        // UE 5.9's CVar uses EHitLightingMode, not the post-process override enum.
        if (FParse::Param(Cmd, TEXT("HitLighting")))
            Set(TEXT("r.Lumen.HardwareRayTracing.LightingMode"), FParse::Param(Cmd, TEXT("Lumen")) ? 1 : 2);
        else if (FParse::Param(Cmd, TEXT("HitReflections")))
            Set(TEXT("r.Lumen.HardwareRayTracing.LightingMode"), 2);
        if (FineGI)
        {
            // The entire hit-lighting pass is one DXR dispatch. Its cost scales with
            // screen probes times rays per probe, not with the number of saved frames.
            int32 Height = 1080;
            FParse::Value(Cmd, TEXT("ResY="), Height);
            int32 Spacing = Height > 1440 ? 32 : 16, Directions = 4;
            FParse::Value(Cmd, TEXT("ProbeSpacing="), Spacing);
            FParse::Value(Cmd, TEXT("ProbeSide="), Directions);
            if (Spacing < 4 || Spacing > 64 || (Directions != 4 && Directions != 8)) return Stop(false);
            // In a small aisle a random hit on an LED strip can overpower an
            // entire probe. This clamp is in pre-exposed units and only affects GI.
            float Limit = .42f;
            FParse::Value(Cmd, TEXT("ProbeLimit="), Limit);
            if (!FMath::IsFinite(Limit) || Limit <= 0) return Stop(false);
            if (auto* Intensity = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.MaxRayIntensity")))
                Intensity->Set(Limit, ECVF_SetByCode);
            Set(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), Spacing);
            Set(TEXT("r.Lumen.ScreenProbeGather.TracingOctahedronResolution"), Directions);
            Set(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.HardwareRayTracing"), 1);
        }
        if (FParse::Param(Cmd, TEXT("SerialGI"))) Set(TEXT("r.Lumen.AsyncCompute"), 0);
        if (FParse::Param(Cmd, TEXT("HalfMirror"))) Set(TEXT("r.Lumen.Reflections.DownsampleFactor"), 2);
        if (FParse::Param(Cmd, TEXT("RackGrid")))
        {
            // The default 2 m cell spans four tiers. Use 20 cm cells near the viewer
            // and retain light coverage through the far end of a 30 m aisle.
            Set(TEXT("r.Forward.WorldLightGrid.ClipmapWorldExtent"), 160);
            Set(TEXT("r.Forward.WorldLightGrid.NumClipmaps"), 6);
            Set(TEXT("r.Forward.WorldLightGrid.MaxCount"), 256);
        }
        float Mirror = 0.f;
        if (FParse::Value(Cmd, TEXT("Mirror="), Mirror))
            if (auto* R = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.Reflections.MaxRoughnessToTrace")))
                R->Set(Mirror, ECVF_SetByCode);
        if (FParse::Param(Cmd, TEXT("ProbeRays")))
        {
            Set(TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), 0);
            Set(TEXT("r.Lumen.ScreenProbeGather.RadianceCache"), 0);
            Set(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.HardwareRayTracing"), 1);
            Set(TEXT("r.Lumen.ScreenProbeGather.MaxRayIntensity"), 40);
            Set(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), 8);
        }
    }
    // Apply diagnostic overrides last, so a selected GI path cannot undo them.
    if (FParse::Param(Cmd, TEXT("NoReflections"))) Set(TEXT("r.ReflectionMethod"), 0);
    if (FParse::Param(Cmd, TEXT("NoLightHistory"))) Set(TEXT("r.MegaLights.Temporal"), 0);
    if (FParse::Param(Cmd, TEXT("NoLightSpatial"))) Set(TEXT("r.MegaLights.Spatial"), 0);
    if (FParse::Param(Cmd, TEXT("NoGIHistory"))) Set(TEXT("r.Lumen.ScreenProbeGather.Temporal"), 0);
    if (FParse::Param(Cmd, TEXT("NoScreenGI"))) Set(TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), 0);
    if (FParse::Param(Cmd, TEXT("NoProbeCache"))) Set(TEXT("r.Lumen.ScreenProbeGather.RadianceCache"), 0);
    if (FineGI && FParse::Param(Cmd, TEXT("NoBackGI")))
        Set(TEXT("r.Lumen.ScreenProbeGather.TwoSidedFoliageBackfaceDiffuse"), 0);
    for (const TCHAR* Name : {TEXT("r.DynamicGlobalIlluminationMethod"), TEXT("r.AntiAliasingMethod"),
                              TEXT("d3d12.UploadHeap.BigBlock.PoolSize"),
                              TEXT("r.MegaLights.Temporal"), TEXT("r.MegaLights.Spatial"),
                              TEXT("r.Lumen.ScreenProbeGather.Temporal"),
                              TEXT("r.ReflectionMethod"), TEXT("r.Farm.Probes"), TEXT("r.SSR.Quality"),
                              TEXT("r.ScreenPercentage"), TEXT("r.MaxAnisotropy"), TEXT("r.Nanite"),
                              TEXT("r.Shadow.Virtual.Enable"), TEXT("r.RayTracing.Shadows"),
                              TEXT("r.Shadow.Virtual.MaxPhysicalPages"), TEXT("r.Shadow.Virtual.ResolutionLodBiasLocal"),
                              TEXT("r.MegaLights.EnableForProject"), TEXT("r.MegaLights.Supported"),
                              TEXT("r.MegaLights.ScreenTraces"), TEXT("r.MegaLights.GuideByHistory"),
                              TEXT("r.MegaLights.DownsampleMode"), TEXT("r.MegaLights.NumSamplesPerPixel"),
                              TEXT("r.MegaLights.Spatial.NumSamples"), TEXT("r.MegaLights.Spatial.MaxDisocclusionFrames"),
                              TEXT("r.RayTracing.Geometry.StaticMeshes.WPO"), TEXT("r.RayTracing.UseReferenceBasedResidency"),
                              TEXT("r.RayTracing.ResidentGeometryMemoryPoolSizeInMB"), TEXT("r.RayTracing.ShowOnScreenWarnings"),
                              TEXT("r.RayTracing.NonBlockingPipelineCreation"),
                              TEXT("r.Forward.MaxCulledLightsPerCell"),
                              TEXT("r.Forward.WorldLightGrid.ClipmapWorldExtent"),
                              TEXT("r.Forward.WorldLightGrid.MaxCount"), TEXT("r.Forward.WorldLightGrid.NumClipmaps"),
                              TEXT("r.Lumen.Reflections.MaxRoughnessToTrace"),
                              TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"),
                              TEXT("r.Lumen.AsyncCompute"), TEXT("r.OneFrameThreadLag"),
                              TEXT("r.TSR.History.ScreenPercentage"), TEXT("r.TSR.Resurrection"),
                              TEXT("r.LumenScene.SurfaceCache.AtlasSize"), TEXT("r.VolumetricFog.GridPixelSize"),
                              TEXT("r.Lumen.Reflections.DownsampleFactor"),
                              TEXT("r.Lumen.ScreenProbeGather.RadianceCache"),
                              TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"),
                              TEXT("r.Lumen.ScreenProbeGather.MaxRayIntensity"),
                              TEXT("r.Lumen.ScreenProbeGather.TwoSidedFoliageBackfaceDiffuse"),
                              TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.HardwareRayTracing"),
                              TEXT("r.Lumen.ScreenProbeGather.TracingOctahedronResolution"),
                              TEXT("r.NumBufferedOcclusionQueries"), TEXT("r.Shadow.Virtual.OnePassProjection"),
                              TEXT("r.Lumen.HardwareRayTracing"), TEXT("r.Lumen.HardwareRayTracing.LightingMode"),
                              TEXT("r.Lumen.HardwareRayTracing.HitLighting.Allowed"),
                              TEXT("r.Lumen.HardwareRayTracing.HitLighting.DirectLighting"),
                              TEXT("t.MaxFPS"), TEXT("r.VSync"), TEXT("r.DynamicRes.OperationMode")})
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Name))
            UE_LOG(LogFarm, Display, TEXT("%s = %s"), Name, *Var->GetString());
    }
    Observer = GetWorld()->SpawnActor<ACameraActor>();
    auto* Camera = Observer->GetCameraComponent();
    Camera->bConstrainAspectRatio = false;
    auto& Post = Camera->PostProcessSettings;
    Post.bOverride_bMegaLights = true;
    Post.bMegaLights = Mega;
    Post.bOverride_AutoExposureMethod = true;
    Post.AutoExposureMethod = AEM_Manual;
    Post.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Post.AutoExposureApplyPhysicalCameraExposure = false;
    Post.bOverride_AutoExposureBias = true;
    FParse::Value(Cmd, TEXT("Exposure="), Exposure);
    Post.AutoExposureBias = float(Exposure);
    UE_LOG(LogFarm, Display, TEXT("Fixed manual EV offset=%.3f, shutter=%.7f s"), Exposure, ShutterSeconds);
    Post.bOverride_BloomIntensity = true;
    Post.BloomIntensity = bShowcase ? .29f : .13f;
    FParse::Value(Cmd, TEXT("LensBloom="), Post.BloomIntensity);
    Post.bOverride_VignetteIntensity = true;
    Post.VignetteIntensity = .18f;
    if (bShowcase && FParse::Param(Cmd, TEXT("Film")))
    {
        // Preserve the black point while easing the transition into the bright LED panels.
        Post.bOverride_FilmSlope = true;
        Post.FilmSlope = .81f;
        Post.bOverride_FilmToe = true;
        Post.FilmToe = .59f;
        Post.bOverride_FilmShoulder = true;
        Post.FilmShoulder = .30f;
        Post.bOverride_ColorSaturation = true;
        Post.ColorSaturation = FVector4(1., 1., 1., .91);
    }
    Post.bOverride_AmbientOcclusionIntensity = true;
    Post.AmbientOcclusionIntensity = .9f;
    Post.bOverride_AmbientOcclusionRadius = true;
    Post.AmbientOcclusionRadius = 14;
    Post.bOverride_DepthOfFieldFocalDistance = true;
    Post.bOverride_DepthOfFieldFstop = true;
    Post.bOverride_LumenSceneLightingUpdateSpeed = true;
    Post.LumenSceneLightingUpdateSpeed = 4;
    if (FineGI)
    {
        Post.bOverride_LumenSceneLightingQuality = true;
        Post.LumenSceneLightingQuality = 2;
        float DiffuseBoost = 1.f;
        if (FParse::Value(Cmd, TEXT("DiffuseBoost="), DiffuseBoost))
        {
            Post.bOverride_LumenDiffuseColorBoost = true;
            Post.LumenDiffuseColorBoost = FMath::Clamp(DiffuseBoost, 1.f, 2.f);
        }
        Post.bOverride_LumenSceneDetail = true;
        Post.LumenSceneDetail = 2;
        Post.bOverride_LumenFinalGatherQuality = true;
        Post.LumenFinalGatherQuality = 1;
        Post.bOverride_LumenReflectionQuality = true;
        Post.LumenReflectionQuality = 2;
        Post.bOverride_LumenMaxReflectionBounces = true;
        Post.LumenMaxReflectionBounces = 2;
        UE_LOG(LogFarm, Display, TEXT("Fine Lumen GI. Final gather quality=%.2f"), Post.LumenFinalGatherQuality);
    }
    Post.bOverride_LumenFinalGatherLightingUpdateSpeed = true;
    Post.LumenFinalGatherLightingUpdateSpeed = 4;
    auto* Player = GetWorld()->GetFirstPlayerController();
    if (FParse::Param(Cmd, TEXT("TraceLOD"))) LodTrace = FSceneViewExtensions::NewExtension<FFarmLodTrace>();
    if (!Player || (Farm != TEXT("fuyang") && Farm != TEXT("jiande")) || !Import(Folder / Farm))
        return Stop(false);
    if (LayoutHash.IsEmpty()) LayoutHash = TEXT("legacy-") + Farm + TEXT("-v1");
    AircraftFolder = Folder / Farm;
    FString Model;
    if (!Explore && !Twin && FParse::Value(Cmd,TEXT("Airframe="),Model) && !SelectAirframe(Model))
    {
        UE_LOG(LogFarm, Error, TEXT("Airframe %s unavailable for this sample"), *Model);
        return Stop(false);
    }
#if WITH_EDITOR
    // Regenerated materials may still have a default grey shader on the first shot.
    if (GShaderCompilingManager) GShaderCompilingManager->FinishAllCompilation();
#endif
    Player->bAutoManageActiveCameraTarget = false;
    Player->SetViewTarget(Observer);
    if (Twin)
    {
        // No exposure pipeline, file player, command receiver or sensor replies.
        SetLens();
        if (!Twin->Open(Player)) return Stop(false);
        UGameViewportClient::OnViewportRendered().AddUObject(this, &AFarmMode::CaptureObserver);
        return;
    }
#if WITH_EDITOR
    if (FParse::Param(Cmd, TEXT("PathReference")))
    {
        // Offline reference only. Each lamp is already represented by its rect emitter.
        Set(TEXT("r.PathTracing.EnableEmissive"), 0);
        Set(TEXT("r.PathTracing.ProgressDisplay"), 0);
        Set(TEXT("r.PathTracing.MaxBounces"), 5);
        int32 Samples = Warmup;
        FParse::Value(Cmd, TEXT("PathSamples="), Samples);
        if (Samples < 1 || Samples > Warmup) return Stop(false);
        Set(TEXT("r.PathTracing.SamplesPerPixel"), Samples);
        // Keep the full sample count but give WDDM a submission boundary every tile.
        Set(TEXT("r.PathTracing.DispatchSize"), 384);
        Set(TEXT("r.PathTracing.FlushDispatch"), 2);
        Player->ConsoleCommand(TEXT("viewmode pathtracing"), true);
        const bool Enabled = GetWorld()->GetGameViewport()->EngineShowFlags.PathTracing;
        UE_LOG(LogFarm, Display, TEXT("Path tracing reference=%d samples=%d"), Enabled, Samples);
        if (!Enabled) return Stop(false);
    }
#endif
    SetLens();
    if (Explore && !Replay.IsEmpty()) return;
    FString Sensors, RigFile;
    const bool HasRig = FParse::Value(Cmd, TEXT("CameraRig="), RigFile);
    if (FParse::Value(Cmd, TEXT("Sensors="), Sensors, false))
    {
        Optics = MakeShared<FOptics>(this, Output);
        if (HasRig)
        {
            CameraRig = MakeShared<FFarmRig>();
            if (bShowcase || !CameraRig->Load(RigFile, Sensors))
            {
                UE_LOG(LogFarm, Error, TEXT("Use a frozen camera_rig.json, enabled IDs and native data: %s"), *RigFile);
                return Stop(false);
            }
            for (const auto& Pair : CameraRig->Cameras)
                if (!Optics->Add(Pair.Value, Body)) return Stop(false);
            UE_LOG(LogFarm, Display, TEXT("Camera protocol 2, %d lenses, rig=%s layout=%s"),
                CameraRig->Cameras.Num(), *CameraRig->Hash, *LayoutHash);
        }
        else
        {
            if (Sensors == TEXT("down") || Sensors == TEXT("both")) Optics->Add(true, Body);
            if (Sensors == TEXT("gimbal") || Sensors == TEXT("both")) Optics->Add(false, Body);
            if (Sensors != TEXT("down") && Sensors != TEXT("gimbal") && Sensors != TEXT("both")) return Stop(false);
        }
        if (bResearch) GetWorld()->GetGameViewport()->bDisableWorldRendering = true;
    }
    else if (bResearch || HasRig) return Stop(false);
    FString Sample, Samples = Explore ? FPaths::ProjectDir() / TEXT("../samples") : FString();
    if (FParse::Value(Cmd, TEXT("StatePort="), Port))
    {
        if (Port < 1 || Port > 65535) return Stop(false);
    }
    else if (FParse::Value(Cmd, TEXT("FarmReplay="), Sample))
    {
        FParse::Value(Cmd, TEXT("Samples="), Samples);
        if (Explore) Samples = FPaths::ConvertRelativePathToFull(Samples);
        if (!OpenReplay(Samples / Sample)) return Stop(false);
        if (Stride < 1 || !Replay.IsValidIndex(Start)) return Stop(false);
        if (Frames == 0) Frames = FMath::DivideAndRoundUp(Replay.Num() - Start, Stride);
    }
    else if (HasRig)
    {
        UE_LOG(LogFarm, Error, TEXT("A camera rig requires -StatePort or a version 2 -FarmReplay."));
        return Stop(false);
    }
    if (Explore)
    {
        if (Replay.IsEmpty()) return Stop(false);
        return;
    }
    FString List;
    if (FParse::Value(Cmd, TEXT("Sequence="), List, false))
    {
        TArray<FString> Tokens;
        List.ParseIntoArray(Tokens, TEXT("+"), true);
        for (const FString& Token : Tokens) Sequence.Add(FCString::Atoi(*Token));
        Frames = Sequence.Num();
    }
    if (!Shots.IsEmpty() || bLightTest)
    {
        if (Port || !Replay.IsEmpty() || (bLightTest && !Shots.IsEmpty())) return Stop(false);
        Frames = bLightTest ? 53 : Shots.Num();
        Still = 1;
        Settle = Warmup;
    }
    FParse::Value(Cmd, TEXT("Settle="), Settle);
    if (Settle < 0) return Stop(false);
    bPriming = FParse::Param(Cmd, TEXT("Prime"));
    if (bPriming)
    {
        // Seeing the idle aircraft alone does not create the spinning rotor and WPO PSOs.
        if (Replay.IsEmpty() || Optics || !Sequence.IsEmpty() || Still || Settle) return Stop(false);
        Rewarm = Warmup;
        UE_LOG(LogFarm, Display, TEXT("First playback primes %d source states before measurement."), Frames);
    }
    const bool Offline = !Port && !bResearch && FParse::Param(Cmd, TEXT("RenderOffscreen"));
    bRepeatPose = FParse::Param(Cmd, TEXT("RepeatPose"));
    if (bRepeatPose)
    {
        // One frozen optical state, independent render samples. Keep the real
        // source index and timestamp in frames.csv and number the PNGs by step.
        if (!Offline || !Still || Replay.IsEmpty() || Optics || !Sequence.IsEmpty() || bPaced) return Stop(false);
        if (!FParse::Value(Cmd, TEXT("RunFrames="), Frames) || Frames <= 0) return Stop(false);
        UE_LOG(LogFarm, Display, TEXT("Repeated pose %d, files numbered by step"), Start);
    }
    // Initial BLAS builds and uploads are still alive for the first ~25 ticks.
    // Leave at least 16 full warmup states after enabling wind for the first shot.
    if (Offline && !Optics && bShowcase && !Replay.IsEmpty() && FParse::Param(Cmd, TEXT("StageWind")))
    {
        const int32 FirstFrame = Sequence.IsEmpty() ? Start : Sequence[0];
        if (Replay.IsValidIndex(FirstFrame) && Replay[FirstFrame].Count > 0 && Warmup >= 44)
        {
            StaticWarmup = 28;
            UE_LOG(LogFarm, Display, TEXT("Staging wind after %d of %d warmup ticks"), StaticWarmup, Warmup);
        }
    }
    bQueuePair = Offline && !Optics && FParse::Param(Cmd, TEXT("QueuePair"));
    // Bound staging memory during file-only exports. Live streams and desktop
    // screenshots keep their existing behavior, including platform HDR support.
    if (Offline && Still && !FParse::Param(Cmd, TEXT("SyncScreenshot")))
    {
        ViewportWriter = MakeShared<FOptics>(this, Output);
        bVerifyReadback = FParse::Param(Cmd, TEXT("VerifyReadback"));
    }
    if (ViewportWriter || bQueuePair)
        UGameViewportClient::OnViewportRendered().AddUObject(this, &AFarmMode::CaptureObserver);
    Timing.Begin(Output);
    Metrics = TEXT("step,frame,t,source_s,wall_s,interval_ms,apply_ms,rss_mib,cpu_pct,organs,")
              TEXT("rpm1,phase1,rpm2,phase2,rpm3,phase3,rpm4,phase4,x_cm,y_cm,z_cm,qx,qy,qz,qw,qpc\n");
}

// Focus distances are in centimetres. The two research captures have separate optics.
void AFarmMode::SetLens()
{
    auto* Camera = Observer->GetCameraComponent();
    auto& Post = Camera->PostProcessSettings;
    // UE normally crops horizontal FOV in portrait. At macro distances this can
    // make the computed focal length exceed the object distance and invert CoC.
    const bool Macro = View == TEXT("calyx") || View == TEXT("seeds");
    Camera->bOverrideAspectRatioAxisConstraint = Macro;
    if (Macro) Camera->SetAspectRatioAxisConstraint(AspectRatio_MaintainXFOV);
    Post.bOverride_DepthOfFieldSensorWidth = Macro;
    Post.DepthOfFieldSensorWidth = 11.6f; // mm. The macro pair uses a smaller filmback.
    Post.DepthOfFieldFocalDistance = 0;
    Post.DepthOfFieldFstop = 5.6f;
    auto Focus = [&](float Distance, float Stop)
    {
        Post.DepthOfFieldFocalDistance = Distance;
        Post.DepthOfFieldFstop = Stop;
    };
    if (View == TEXT("berries")) Focus(29.73f, 10);
    if (View == TEXT("portrait")) Focus(31, 11);
    if (View == TEXT("truss")) Focus(34, 8);
    if (View == TEXT("lens")) Focus(39, 5.6f);
    if (View == TEXT("harvest")) Focus(27, 10);
    if (View == TEXT("blossom")) Focus(22.7f, 9);
    if (View == TEXT("calyx")) Focus(15.25f, 6);
    if (View == TEXT("seeds")) Focus(16.02f, 13);
    if (View == TEXT("row") || View == TEXT("reverse")) Focus(165, 5.6f);
    if (View == TEXT("walk")) Focus(330, 5.6f);
    if (View == TEXT("arrival") || View == TEXT("return")) Focus(184, 4);
    if (View == TEXT("bench")) Focus(116, 6.3f);
    if (View == TEXT("fruitrow")) Focus(119, 3.5f);
    if (View == TEXT("crossing")) Focus(142, 4);
    if (View == TEXT("upstage")) Focus(183, 3.5f);
    // Keep the aircraft in the scene for moving shots, including out-of-frame shadows.
    const bool Hidden = View == TEXT("canopy") || View == TEXT("berries") || View == TEXT("skin") ||
                        View == TEXT("portrait") || View == TEXT("truss") || View == TEXT("harvest") ||
                        View == TEXT("blossom") || View == TEXT("calyx") || View == TEXT("lights") ||
                        View == TEXT("diodes") || View == TEXT("tubes") || View == TEXT("seeds") ||
                        View == TEXT("row") || View == TEXT("bench") || View == TEXT("reverse") ||
                        View == TEXT("fruitrow") || View == TEXT("upstage");
    for (auto& Pair : Body) Pair.Value->SetVisibility(!Hidden);
    ResetViewHistory();
}

// Actor notification alone does not discard the preceding exposure's TSR and lighting history.
void AFarmMode::ResetViewHistory()
{
    if (!Observer) return; // A console dimmer may run while the menu is open.
    Observer->GetCameraComponent()->NotifyCameraCut();
    auto* Player = GetWorld()->GetFirstPlayerController();
    if (Player && Player->PlayerCameraManager) Player->PlayerCameraManager->SetGameCameraCutThisFrame();
}

void AFarmMode::CaptureObserver(FViewport* Viewport)
{
    if (Viewport != GetWorld()->GetGameViewport()->Viewport) return;
    if (Twin) return Twin->Rendered(Viewport->GetSizeXY());
    if (PendingShot != INDEX_NONE)
    {
        ViewportWriter->SaveViewport(Viewport, PendingShot, PendingTime);
        PendingShot = INDEX_NONE;
    }
    if (!bQueuePair) return;
    // Offscreen D3D12 has no swap chain to pace submissions. Send the current
    // frame before waiting for the previous one, leaving work for the GPU.
    FGPUFenceRHIRef Current = RHICreateGPUFence(TEXT("FarmViewport"));
    ENQUEUE_RENDER_COMMAND(FarmBoundQueue)(
        [Current, Prior = PreviousViewport](FRHICommandListImmediate& Cmd)
        {
            Cmd.WriteGPUFence(Current);
            Cmd.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
            if (Prior) Prior->Wait(Cmd, Cmd.GetGPUMask());
        });
    PreviousViewport = Current;
}

void AFarmMode::SubmitSampleShadows(TConstArrayView<FVector> Cameras)
{
    if (!Lighting.Raster || !Observer || bFinished) return;
    TArray<FVector, TInlineAllocator<6>> Also;
    Also.Append(Cameras.GetData(), Cameras.Num());
    FVector Lamp;
    if (Explore && Explore->SpotlightEye(Lamp)) Also.Add(Lamp);
    if (const auto* Mount = Body.FindRef(TEXT("airframe")).Get())
        Also.Add(Mount->GetComponentLocation());
    Lighting.Raster->Aircraft(Body, Blades);
    Lighting.Raster->Shadow.FinishFrame(Observer->GetActorLocation(), Also);
    bSampleShadowsReady = true;
}

void AFarmMode::Tick(float Delta)
{
    Super::Tick(Delta);
    if (LodTrace) LodTrace->Frame = INDEX_NONE;
    if (bFinished) return;
    bSampleShadowsReady = false;
    ON_SCOPE_EXIT
    {
        // An open local monitor already submitted the same state before
        // rendering its first lens. All other sample views submit here.
        if (!bSampleShadowsReady) SubmitSampleShadows();
    };
    if (Twin)
    {
        Twin->Tick(Delta);
        return;
    }
    if (Explore)
    {
        Explore->Update(Delta);
        return;
    }
    if (Optics && !Optics->Pump()) return Stop(false);
    if (ViewportWriter && !ViewportWriter->Pump()) return Stop(false);
    if (PendingShot != INDEX_NONE) return;
    if (bStopping)
    {
        if ((!Optics || !Optics->Pending()) && (!ViewportWriter || !ViewportWriter->Pending()) &&
            Timing.Finished()) Stop(true);
        return;
    }
    // Leave queued V2 packets on the socket until a whole exposure group fits.
    // Only the image worker sees this backpressure. The flight clock runs independently.
    if (((!Port || CameraRig) && Optics && Optics->Backlogged()) ||
        (ViewportWriter && ViewportWriter->Backlogged()))
    {
        ++ReadbackWaitTicks;
        return;
    }
    const double Now = FPlatformTime::Seconds();
    FFarmFrame Frame;
    // Start the producer clock only once both render targets have warmed up.
    if (Port && !Warmup && !Receiver)
    {
        Receiver = MakeShared<FReceiver>();
        if (!Receiver->Connect(Port)) return Stop(false);
        if (CameraRig && !Receiver->Announce(Farm, LayoutHash, CameraRig)) return Stop(false);
    }
    if (Receiver)
    {
        int32 Result = Receiver->Poll(Farm, Frame, Sparse);
        if (Result == 0) return;
        if (Result == -1 && Step > 0) {bStopping = true; return;}
        if (Result < 0 || (!Frame.Sensor.IsEmpty() && !Optics)) return Stop(false);
        if (Frame.LayoutHash.IsEmpty() ? !LayoutHash.StartsWith(TEXT("legacy-")) : Frame.LayoutHash != LayoutHash)
        {
            UE_LOG(LogFarm, Error, TEXT("State layout '%s' does not match '%s'"), *Frame.LayoutHash, *LayoutHash);
            return Stop(false);
        }
    }
    else if (!Replay.IsEmpty())
    {
        const int32 Index = bRepeatPose ? Start : (Sequence.IsEmpty() ? Start + Step * Stride : Sequence[Step]);
        if (!Replay.IsValidIndex(Index)) return Stop(false);
        Frame = Replay[Index];
        // In paced playback, wait for the source timestamp. Never generate an extra
        // exposure or skip a recorded state to make up for a slow render.
        if (bPaced && !bPriming && Step > 0 && Sequence.IsEmpty() && Now - PlaybackStart < Frame.Time - Replay[Start].Time) return;
    }
    else
    {
        Frame.Index = Step;
        if (Hold == 0 && (bLightTest || !Shots.IsEmpty()))
        {
            if (bLightTest)
            {
                Lighting.Test(Step);
                Lighting.Save(Output / FString::Printf(TEXT("lighting_%02d.csv"), Step));
            }
            else View = Shots[Step];
            SetLens();
            Hold = 1;
            UE_LOG(LogFarm, Display, TEXT("Shot %d %s"), Step, *View);
        }
        if (View == TEXT("drone") || View == TEXT("lens"))
            Frame.Position = FVector(bSample ? 630 : -10, 0, 125);
        if (View == TEXT("aisle")) Frame.Position = FVector(bSample ? 625 : 300, 0, 175);
        if (View == TEXT("uplook")) Frame.Position = FVector(668, 0, 161);
        if (View == TEXT("canopy")) Frame.Position = FVector(610, 0, 225);
    }
    if (CameraRig && Warmup > 0 && !Frame.bMulti)
    {
        Frame.bMulti = true;
        Frame.Captures = CameraRig->Neutral;
        for (FFarmCapture& Shot : Frame.Captures)
        {
            Shot.Position = Frame.Position + Frame.Rotation.RotateVector(Shot.Position);
            Shot.Rotation = Frame.Rotation * Shot.Rotation;
        }
    }
    const bool Static = StaticWarmup > 0;
    if (Static) Frame.Count = 0;
    if ((!bRepeatPose || LastIndex == INDEX_NONE) &&
        !Apply(Frame, MakeArrayView(Sparse).Slice(Frame.Offset, Frame.Count * 20))) return Stop(false);
    if (Static && --StaticWarmup == 0) LastIndex = INDEX_NONE;
    if (LodTrace && !Warmup && !bPriming) LodTrace->Frame = Frame.Index;
    if (Optics && !Optics->Expose(Frame, Warmup > 0, Still > 0 && Step % Still == 0,
                                  Frame.bMulti || !Frame.Sensor.IsEmpty() ? Receiver : nullptr)) return Stop(false);
    CpuMs = (FPlatformTime::Seconds() - Now) * 1000;
    if (Warmup > 0)
    {
        WarmupStep();
        return;
    }
    if (bPriming)
    {
        if (++Step == Frames)
        {
            bPriming = false;
            Step = 0;
            LastIndex = INDEX_NONE;
            for (auto& Patch : WindPatches) Patch.ActiveThrough = INDEX_NONE;
            Warmup = Rewarm;
        }
        return;
    }
    Record(Frame);
    if (Still > 0 && Step % Still == 0 && !bResearch)
    {
        const int32 FileNumber = bRepeatPose ? Step : Frame.Index;
        if (ViewportWriter)
        {
            PendingShot = FileNumber;
            PendingTime = Frame.Time;
        }
        if (!ViewportWriter || bVerifyReadback)
        {
            const FString File = FString::Printf(TEXT("%s_%06d.png"), bVerifyReadback ? TEXT("check") : TEXT("main"), FileNumber);
            FScreenshotRequest::RequestScreenshot(Output / File, false, false);
        }
    }
    ++Step;
    Warmup = Settle;
    Hold = 0;
    if (Frames > 0 && Step >= Frames) bStopping = true;
}

void AFarmMode::WarmupStep()
{
    if (Warmup == 1 && SavedBuildBudget.IsSet())
    {
        auto* Budget = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Geometry.MaxBuiltPrimitivesPerFrame"));
        Budget->Set(SavedBuildBudget.GetValue(), ECVF_SetByCode);
        SavedBuildBudget.Reset();
    }
    --Warmup;
}

void AFarmMode::Record(const FFarmFrame& Frame)
{
    Timing.Mark(Step);
    const double Now = FPlatformTime::Seconds();
    if (!Step)
    {
        if (FParse::Param(FCommandLine::Get(), TEXT("DumpCards")))
            if (auto* Dump = IConsoleManager::Get().FindConsoleVariable(TEXT("r.LumenScene.DumpStats")))
                Dump->Set(1, ECVF_SetByCode);
        PlaybackStart = Now;
        const FIntPoint Size = GetWorld()->GetGameViewport()->Viewport->GetSizeXY();
        UE_LOG(LogFarm, Display, TEXT("Observer viewport=%dx%d enabled=%d"), Size.X, Size.Y, !bResearch);
    }
    const double Ms = Step ? (Now - LastTime) * 1000 : 0;
    LastTime = Now;
    const double Rss = FPlatformMemory::GetStats().UsedPhysical / 1048576.;
    Metrics += FString::Printf(TEXT("%d,%d,%.9f,%.9f,%.9f,%.5f,%.5f,%.2f,%.2f,%d,")
        TEXT("%.5f,%.9f,%.5f,%.9f,%.5f,%.9f,%.5f,%.9f,%.5f,%.5f,%.5f,%.9f,%.9f,%.9f,%.9f,%llu\n"),
        Step, Frame.Index, Frame.Time, Frame.Source, Now - PlaybackStart, Ms, CpuMs, Rss, FPlatformTime::GetCPUTime().CPUTimePct, Frame.Count,
        Frame.RPM.X, Frame.Phase.X, Frame.RPM.Y, Frame.Phase.Y, Frame.RPM.Z, Frame.Phase.Z,
        Frame.RPM.W, Frame.Phase.W, Frame.Position.X, Frame.Position.Y, Frame.Position.Z,
        Frame.Rotation.X, Frame.Rotation.Y, Frame.Rotation.Z, Frame.Rotation.W, (unsigned long long)FPlatformTime::Cycles64());
    if (Frame.Index == 192 || Step == 0)
        UE_LOG(LogFarm, Display, TEXT("Step=%d frame=%d t=%.6f source=%.6f organs=%d rpm=%.2f phase=%.7f"),
               Step, Frame.Index, Frame.Time, Frame.Source, Frame.Count, Frame.RPM.X, Frame.Phase.X);
}

void AFarmMode::Stop(bool Success)
{
    bFinished = true;
    if (!Success) UE_LOG(LogFarm, Error, TEXT("Invalid assets, source state or connection at step %d"), Step);
    UE_LOG(LogFarm, Display, TEXT("Completed %d rendered source states, readback wait ticks=%d"), Step, ReadbackWaitTicks);
    FPlatformMisc::RequestExitWithStatus(false, Success ? 0 : 2);
}

void AFarmMode::EndPlay(const EEndPlayReason::Type Reason)
{
    Lighting.Close();
    if (Twin)
    {
        UGameViewportClient::OnViewportRendered().RemoveAll(this);
        Twin->Close();
        Twin.Reset();
    }
    if (Explore)
    {
        Explore->Close();
        Explore.Reset();
    }
    if (!Metrics.IsEmpty())
        FFileHelper::SaveStringToFile(Metrics, *(Output / TEXT("frames.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    if (Optics) Optics->Finish();
    if (ViewportWriter || bQueuePair) UGameViewportClient::OnViewportRendered().RemoveAll(this);
    if (ViewportWriter) ViewportWriter->Finish();
    if (LodTrace)
    {
        FFileHelper::SaveStringToFile(LodTrace->Rows, *(Output / TEXT("lod.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        LodTrace.Reset();
    }
    Receiver.Reset();
    Super::EndPlay(Reason);
}
