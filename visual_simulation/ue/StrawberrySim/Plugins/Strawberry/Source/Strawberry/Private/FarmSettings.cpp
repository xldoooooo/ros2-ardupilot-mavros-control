// Per-session visual controls. Service is the unmodified six-metre lighting baseline.
#include "FarmSettings.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "GameFramework/GameUserSettings.h"
#include "RHIGlobals.h"
#include "Serialization/JsonSerializer.h"
#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

const FFarmChoice& FFarmSettings::Field(int32 Id)
{
    static const TArray<FString> Toggle = {TEXT("关闭"), TEXT("开启")};
    static const FFarmChoice Fields[] = {
        {TEXT("preset"), TEXT("画质预设"), TEXT("最高画质使用全分辨率反射和精细植被。\n巡检原画保留原版照明，自动调整植被细节。"),
         {TEXT("流畅"), TEXT("均衡"), TEXT("巡检原画"), TEXT("自定义"), TEXT("最高画质")}, 2},
        {TEXT("scale"), TEXT("渲染比例"), TEXT("只调整三维画面的渲染分辨率。\n菜单和文字保持输出分辨率。"),
         {TEXT("50%"), TEXT("67%"), TEXT("80%"), TEXT("90%"), TEXT("100%")}, 4},
        {TEXT("gi"), TEXT("Lumen 全局光照"), TEXT("间接光照影响层架下方的明暗。\n关闭后，阴影中的细节会减少。"), Toggle, 1},
        {TEXT("hardware"), TEXT("Lumen 硬件光追"), TEXT("只切换 Lumen 的光线追踪路径。\n动态网格建议开启。灯具仍使用光追。"), Toggle, 1},
        {TEXT("reflection"), TEXT("反射质量"), TEXT("巡检原画使用半分辨率光追反射。\n全分辨率需要更多显存和算力。"),
         {TEXT("关闭"), TEXT("屏幕空间"), TEXT("Lumen 标准"), TEXT("Lumen 精细")}, 2},
        {TEXT("shadows"), TEXT("灯光与阴影"), TEXT("调整植物灯直接光和阴影的采样密度。\n高档保留原画的全分辨率采样。"),
         {TEXT("低"), TEXT("中"), TEXT("高")}, 2},
        {TEXT("plants"), TEXT("植被细节"), TEXT("自动按距离切换细节，适合长廊。\n精细固定最高细节，精简固定低细节。"),
         {TEXT("精简"), TEXT("自动"), TEXT("精细")}, 1},
        {TEXT("display"), TEXT("显示模式"), TEXT("无边框全屏跟随桌面分辨率。\n切换显示模式时画面可能短暂变黑。"),
         {TEXT("窗口"), TEXT("无边框全屏"), TEXT("全屏")}, 0},
        {TEXT("resolution"), TEXT("分辨率"), TEXT("窗口和全屏模式下生效。\n高分辨率建议搭配较低渲染比例。"),
         {TEXT("1280 × 720"), TEXT("1600 × 900"), TEXT("1920 × 1080"), TEXT("2560 × 1440"), TEXT("3840 × 2160")}, 2},
        {TEXT("limit"), TEXT("帧率上限"), TEXT("限制每秒绘制的帧数。\n实际帧率取决于场景和硬件负载。"),
         {TEXT("30 FPS"), TEXT("45 FPS"), TEXT("60 FPS"), TEXT("90 FPS"), TEXT("120 FPS"), TEXT("不限")}, 2},
        {TEXT("vsync"), TEXT("垂直同步"), TEXT("将画面提交与显示器刷新同步，\n减少撕裂，可能增加输入延迟。"), Toggle, 0},
        {TEXT("stats"), TEXT("显示帧率与帧时间"), TEXT("在场景右上角常驻显示帧率和帧时间。\nF1 可查看最近 90 帧的曲线与 P95。"), Toggle, 0},
        {TEXT("focus"), TEXT("景深"), TEXT("巡检和环绕镜头对焦于观察目标。\n自由视角保持清晰，便于检查细节。"), Toggle, 1},
        {TEXT("bloom"), TEXT("泛光"), TEXT("控制 LED 灯条和反光表面周围的光晕。"), Toggle, 1},
        {TEXT("fog"), TEXT("体积雾"), TEXT("模拟厂房空气对光线的散射。\n关闭可降低部分渲染负载。"), Toggle, 1},
        {TEXT("renderer"), TEXT("渲染模式"), TEXT("高帧率光追在富阳整厂使用灯光缓存。\n切换需重启，保留画质、地图和灯路。"),
         {TEXT("硬件光追"), TEXT("实时光栅"), TEXT("高帧率光追")}, 0}
    };
    static_assert(UE_ARRAY_COUNT(Fields) == Count);
    return Fields[Id];
}

FFarmSettings::FFarmSettings()
{
    for (int32 I = 0; I < Count; ++I) Value[I] = Field(I).Default;
    Value[Renderer] = FarmRendererIndex(); // Resetting a quality preset never switches the device.
}

// PostConfigInit reads the preference before the DX12 device exists.
int32 FFarmSettings::SavedRenderer()
{
    const FString Path = FPaths::ProjectSavedDir() / TEXT("Explore.json");
    FString Json;
    TSharedPtr<FJsonObject> Object;
    double Choice;
    if (FPaths::FileExists(Path) && FFileHelper::LoadFileToString(Json, *Path) &&
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Object) && Object &&
        Object->TryGetNumberField(TEXT("renderer"), Choice) && (Choice == 1. || Choice == 2.)) return int32(Choice);
    return 0;
}

bool FFarmSettings::HardwareUnavailable()
{
    return FarmRaster() && !FParse::Param(FCommandLine::Get(), TEXT("noraytracing"));
}

void FFarmSettings::SelectPreset(int32 Level)
{
    // Index 3 remains the custom state in existing Explore.json files.
    if (Level < 0 || Level == 3 || Level > 4) return;
    Value[Preset] = Level;
    for (int32 I = Scale; I <= Plants; ++I) Value[I] = Field(I).Default;
    for (int32 I = Focus; I <= Fog; ++I) Value[I] = Field(I).Default;
    Value[Scale] = Level >= 2 ? 4 : Level + 1;
    Value[Shadows] = FMath::Min(Level, 2);
    if (!Level) Value[Reflections] = 1;
    if (Level == 4)
    {
        Value[Reflections] = 3;
        Value[Plants] = 2;
    }
}

void FFarmSettings::Change(int32 Id, int32 Direction)
{
    const int32 N = Field(Id).Options.Num();
    int32 Next = (Value[Id] + N + Direction) % N;
    if (Id == Preset)
    {
        if (Next == 3) Next += Direction;
        return SelectPreset(Next);
    }
    Value[Id] = Next;
    if (Id <= Plants || (Id >= Focus && Id <= Fog)) Value[Preset] = 3;
}

bool FFarmSettings::Read(const FString& Path)
{
    FString Json;
    TSharedPtr<FJsonObject> Object;
    if (!FPaths::FileExists(Path)) return true;
    if (!FFileHelper::LoadFileToString(Json, *Path) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Object) || !Object) return false;
    return Read(*Object);
}

bool FFarmSettings::Read(const FJsonObject& Object)
{
    bool Valid = true;
    for (int32 I = 0; I < Count; ++I)
    {
        int32 Index;
        if (I == Renderer && !Object.HasField(Field(I).Key)) continue; // A7
        if (Object.TryGetNumberField(Field(I).Key, Index) && Field(I).Options.IsValidIndex(Index))
            Value[I] = Index;
        else Valid = false;
    }
    return Valid;
}

void FFarmSettings::Write(FJsonObject& Object) const
{
    for (int32 I = 0; I < Count; ++I) Object.SetNumberField(Field(I).Key, Value[I]);
}

bool FFarmSettings::Write(const FString& Path) const
{
    auto Root = MakeShared<FJsonObject>();
    Write(*Root);
    FString Json;
    if (!FJsonSerializer::Serialize(Root, TJsonWriterFactory<>::Create(&Json))) return false;
#if PLATFORM_WINDOWS
    // Keep the old profile intact on a failed write, including after an RHI restart.
    const FString Temp = FPaths::CreateTempFilename(*FPaths::GetPath(Path), TEXT("Explore-"));
    IFileManager& Files = IFileManager::Get();
    if (FFileHelper::SaveStringToFile(Json, *Temp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) &&
        ::MoveFileExW(*Files.ConvertToAbsolutePathForExternalAppForWrite(*Temp),
                      *Files.ConvertToAbsolutePathForExternalAppForWrite(*Path),
                      MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) return true;
    Files.Delete(*Temp);
    return false;
#else
    return FFileHelper::SaveStringToFile(Json, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
#endif
}

void FFarmSettings::ApplyDisplay() const
{
    static constexpr int32 Width[] = {1280, 1600, 1920, 2560, 3840};
    static constexpr EWindowMode::Type Modes[] = {EWindowMode::Windowed, EWindowMode::WindowedFullscreen,
                                                  EWindowMode::Fullscreen};
    int32 W = Width[Value[Resolution]];
    UGameUserSettings::RequestResolutionChange(W, W * 9 / 16, Modes[Value[Display]], false);
}

// Keep the GI probe clamp, surface cache, exposure, ray visibility and light levels intact.
void FFarmSettings::ApplyRendering() const
{
    auto Set = [](const TCHAR* Name, int32 V)
    {
        if (auto* C = IConsoleManager::Get().FindConsoleVariable(Name)) C->Set(V, ECVF_SetByCode);
        else UE_LOG(LogFarm, Warning, TEXT("No interactive renderer option %s"), Name);
    };
    static constexpr int32 Rates[] = {30, 45, 60, 90, 120, 0};
    static constexpr int32 Scales[] = {50, 67, 80, 90, 100};
    Set(TEXT("t.MaxFPS"), Rates[Value[Limit]]);
    Set(TEXT("r.VSync"), Value[VSync]);
    Set(TEXT("r.ScreenPercentage"), Scales[Value[Scale]]);
    const bool Raster = FarmRaster();
    Set(TEXT("r.DynamicGlobalIlluminationMethod"), Raster ? 0 : Value[GI]);
    Set(TEXT("r.Lumen.HardwareRayTracing"), Raster ? 0 : Value[Hardware]);
    if (Raster)
    {
        FarmRasterReflections(Value[Reflections]);
        Set(TEXT("r.MegaLights.EnableForProject"), 0);
        Set(TEXT("r.MegaLights.Allowed"), 0);
        Set(TEXT("r.RayTracing.Shadows"), 0);
    }
    else
    {
        Set(TEXT("r.ReflectionMethod"), !Value[Reflections] ? 0 : Value[Reflections] == 1 ? 2 : 1);
        Set(TEXT("r.Lumen.Reflections.DownsampleFactor"), Value[Reflections] == 3 ? 1 : 2);
        Set(TEXT("r.MegaLights.DownsampleMode"), 2 - Value[Shadows]);
    }
    Set(TEXT("r.DepthOfFieldQuality"), Value[Focus] * 2);
    Set(TEXT("r.BloomQuality"), Value[Bloom] * 5);
    Set(TEXT("r.VolumetricFog"), Value[Fog]);
    if (Raster)
    {
        UE_LOG(LogFarm, Display, TEXT("Interactive raster preset=%d scale=%d GI=0 HW=0 MegaLights=0 reflection=%d plants=%d"),
               Value[Preset], Scales[Value[Scale]], Value[Reflections], Value[Plants]);
        return;
    }
    // The optional viewer budget lasts for this process only. It never
    // changes the saved preset, screen percentage or scientific cameras.
    const TCHAR* Cmd = FCommandLine::Get();
    int32 Updates;
    if (FarmRendererIndex() == 2)
    {
        // Restore ordinary Lumen and MegaLights when moving to a sample or external site.
        const bool Fast = FarmFastSite();
        Set(TEXT("r.MegaLights.Allowed"), Fast ? 0 : 1);
        Set(TEXT("r.Lumen.HardwareRayTracing.LightingMode"), Fast ? 2 : 1);
        if (Fast)
        {
            Set(TEXT("r.DynamicGlobalIlluminationMethod"), 0);
            Set(TEXT("r.Lumen.HardwareRayTracing"), 1);
            Set(TEXT("r.ReflectionMethod"), FarmTraceTrial(TEXT("FarmFastNoReflections")) ? 0 : 1);
            Set(TEXT("r.Lumen.Reflections.DownsampleFactor"), Value[Reflections] == 3 ? 1 : 2);
        }
    }
    else if (FarmTransferTrial())
    {
        // FFarmSiteLights routes all circuits into the transfer field. Keep
        // standalone ray-traced reflections, but no second diffuse solution.
        Set(TEXT("r.DynamicGlobalIlluminationMethod"), 0);
        if (FarmTraceTrial(TEXT("FarmCircuitCache"))) Set(TEXT("r.MegaLights.Allowed"), 0);
        Set(TEXT("r.Lumen.HardwareRayTracing.LightingMode"), 2);
    }
    else if (FarmTraceTrial(TEXT("FarmSurfaceGI")))
    {
        // Keep hardware visibility and reflection hit shading. Reuse Lumen
        // surface lighting only for GI rays in this diagnostic.
        Set(TEXT("r.Lumen.HardwareRayTracing.LightingMode"), 2);
    }
    if (FarmTraceTrial(TEXT("FarmAOReuse")))
        Set(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.DownsampleFactor"), 2);
    // Test only indirect screen-probe hits on the front of two-sided
    // foliage. Keep shadow rays, the off-screen fallback and reflections.
    if (FarmTraceTrial(TEXT("FarmFoliageHits")) && !FarmTransferTrial())
        Set(TEXT("r.Lumen.ScreenProbeGather.ScreenTraces.HZBTraversal.SkipFoliageHits"), 0);
    if (FarmTraceTrial(TEXT("FarmFineTiles")))
        Set(TEXT("r.Forward.LightGridPixelSize"), 32);
    // Leave all instances in the ray scene. This diagnostic lets UE
    // schedule dynamic geometry refits using previous ray hit feedback.
    if (FarmTraceTrial(TEXT("FarmHitFeedback")) && GRHISupportsInlineRayTracing)
        Set(TEXT("r.RayTracing.Scene.UseTracingFeedback"), 1);
    if (FarmTraceTrial(TEXT("FarmLayerGrid")))
    {
        // Finer Z bins for the HZB and rect-light planes at shelf boundaries.
        // World-space light lists for off-screen hits are unchanged.
        Set(TEXT("r.Forward.LightGridSizeZ"), 64);
    }
    if (FarmTraceTrial(TEXT("FarmHalfSamples")))
        Set(TEXT("r.MegaLights.NumSamplesPerPixel"), 2);
    if (FarmTraceTrial(TEXT("FarmScreenFirst")))
    {
        // Test close blockers in current full-resolution depth first.
        // Leave world tracing enabled for unresolved and off-screen rays.
        Set(TEXT("r.MegaLights.ScreenTraces.Quality"), 1);
        Set(TEXT("r.MegaLights.ScreenTraces"), 1);
    }
    if (FarmTraceTrial(TEXT("FarmShelfGrid")))
    {
        // RackGrid starts at 160 cm. Prepend a 5 cm cell level at
        // resolution 32. Keep the original six levels and per-cell budget.
        Set(TEXT("r.Forward.WorldLightGrid.ClipmapWorldExtent"), 80);
        Set(TEXT("r.Forward.WorldLightGrid.NumClipmaps"), 7);
    }
    if (FParse::Param(Cmd, TEXT("Explore")) && !FParse::Param(Cmd, TEXT("Research")) &&
        FParse::Value(Cmd, TEXT("ExploreProbeUpdates="), Updates) && Updates >= 8 && Updates <= 350)
        Set(TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"), Updates);
    // Refine the hit-lighting light list without changing its world extent,
    // light budget, sample count or the saved quality preset.
    if (FParse::Param(Cmd, TEXT("Explore")) && !FParse::Param(Cmd, TEXT("Research")) &&
        FParse::Param(Cmd, TEXT("ExploreGrid32")))
        Set(TEXT("r.Forward.WorldLightGrid.Resolution"), 32);
    // Keep diagnostic overrides separate from the optional viewer budget.
    if (FParse::Param(Cmd, TEXT("ExploreTiming")))
    {
#if PLATFORM_WINDOWS
        // Per-process work ordering trials for the opt-in Windows viewer.
        if (!GIsEditor && FParse::Param(Cmd, TEXT("Explore")) && !FParse::Param(Cmd, TEXT("Research")))
        {
            if (FParse::Param(Cmd, TEXT("ExploreSortTraceTiles")))
                Set(TEXT("r.Lumen.RadianceCache.SortTraceTiles"), 1);
            if (FParse::Param(Cmd, TEXT("ExploreAsyncLumen")))
                Set(TEXT("r.Lumen.AsyncCompute"), 1);
            if (FParse::Param(Cmd, TEXT("ExploreTraceGroup16")))
                Set(TEXT("r.MegaLights.TraceCompaction.ThreadGroupSize"), 16);
            if (FParse::Param(Cmd, TEXT("ExploreAsyncLightSamples")))
                Set(TEXT("r.MegaLights.AsyncCompute.GenerateSamples"), 1);
            if (FParse::Param(Cmd, TEXT("ExploreReflectionTiles4")))
                Set(TEXT("r.Lumen.Reflections.TraceCompaction.GroupSizeInTraceTiles"), 4);
        }
#endif
        // Respect an explicit diagnostic grid after applying the preset.
        // The generated profile's implicit 4K setting is not an override.
        int32 Grid;
        if (FParse::Value(Cmd, TEXT("LightDownsample="), Grid) && Grid >= 0 && Grid <= 2)
            Set(TEXT("r.MegaLights.DownsampleMode"), Grid);
    }
    if (FarmFastSite())
    {
        UE_LOG(LogFarm, Display, TEXT("Interactive FastRT preset=%d scale=%d GI=cache HW=1 reflections=%d direct=cache+projection plants=%d"),
               Value[Preset], Scales[Value[Scale]], int32(!FarmTraceTrial(TEXT("FarmFastNoReflections"))), Value[Plants]);
        return;
    }
    UE_LOG(LogFarm, Display, TEXT("Interactive preset=%d scale=%d GI=%d HW=%d mirror=%d direct=%d plants=%d"),
           Value[Preset], Scales[Value[Scale]], Value[GI], Value[Hardware], Value[Reflections], Value[Shadows], Value[Plants]);
}
