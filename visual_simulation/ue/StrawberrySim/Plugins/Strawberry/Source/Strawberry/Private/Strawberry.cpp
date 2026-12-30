// Register the farm as an optional presentation module.
#include "Modules/ModuleManager.h"
#include "FarmSettings.h"
#include "FarmRestart.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigUtilities.h"
#include "Misc/Paths.h"
#include "ShaderCore.h"
#if PLATFORM_WINDOWS && !WITH_EDITOR && UE_GAME
#include "Interfaces/IPluginManager.h"
#include "MoviePlayer.h"
#include "Math/RandomStream.h"

namespace
{
// WindowsMoviePlayer registers its decoder in PreLoadingScreen. The farm
// module itself starts earlier, before the engine creates its movie player.
void PrepareFarmCovers(ELoadingPhase::Type Phase, bool bSuccess)
{
    if (Phase != ELoadingPhase::PreLoadingScreen || !bSuccess || !IsMoviePlayerEnabled()) return;
    const TCHAR* Cmd = FCommandLine::Get();
    for (const TCHAR* Flag : {TEXT("NoLoadingScreen"), TEXT("RenderOffscreen"), TEXT("unattended"),
                              TEXT("ExploreCheck"), TEXT("FarmBenchmark"), TEXT("Observe")})
        if (FParse::Param(Cmd, Flag)) return;

    FString Mode, Resume;
    FParse::Value(Cmd, TEXT("CoverMode="), Mode);
    if (Mode == TEXT("Off") || FParse::Param(Cmd, TEXT("server")) ||
        FParse::Value(Cmd, TEXT("FarmResume="), Resume)) return;
    FLoadingScreenAttributes Screen;
    const FString Root = FPaths::ProjectContentDir() / TEXT("Movies");
    for (const TCHAR* Name : {TEXT("Noir"), TEXT("Harvest"), TEXT("Fuyang"), TEXT("Detail"), TEXT("Flight03")})
    {
        const FString Clip = FString(TEXT("Covers/")) + Name;
        if (IFileManager::Get().FileSize(*(Root / (Clip + TEXT(".mp4")))) > 0)
            Screen.MoviePaths.Add(Clip);
    }
    if (Screen.MoviePaths.IsEmpty()) return;

    // Keep this draw independent of the simulation and replay random streams.
    FRandomStream Draw(FGuid::NewGuid().A);
    for (int32 I = Screen.MoviePaths.Num() - 1; I > 0; --I)
        Screen.MoviePaths.Swap(I, Draw.RandRange(0, I));
    // A warm start can finish before the first frame is visible. Normally
    // show one complete, skippable clip. Auto only fills actual load time.
    const bool bAuto = Mode == TEXT("Auto");
    if (!bAuto && Mode != TEXT("Slideshow")) Screen.MoviePaths.SetNum(1);
    Screen.PlaybackType = bAuto ? MT_Looped : MT_Normal;
    Screen.bAutoCompleteWhenLoadingCompletes = bAuto;
    Screen.bMoviesAreSkippable = true;
    UE_LOG(LogTemp, Display, TEXT("Explore startup covers: %s"), *FString::Join(Screen.MoviePaths, TEXT(", ")));
    GetMoviePlayer()->SetupLoadingScreen(Screen);
}
}
#endif
#if PLATFORM_LINUX
#include "FarmNvenc.h"
#endif

class FStrawberryModule final : public IModuleInterface
{
public:
    void StartupModule() override
    {
        AddShaderSourceDirectoryMapping(TEXT("/Plugin/Strawberry"),
            FPaths::ProjectPluginsDir() / TEXT("Strawberry/Shaders"));
#if PLATFORM_LINUX
        FFarmNvencLens::ConfigureVulkan();
#endif
#if PLATFORM_WINDOWS
        // PostConfigInit runs before the D3D12 adapter chooses its feature set.
        // Never apply interactive preferences to the editor, cooker or sensors.
        const TCHAR* Cmd = FCommandLine::Get();
        if (FParse::Param(Cmd, TEXT("Research"))) return;
#if WITH_EDITOR
        if (!FParse::Param(Cmd, TEXT("game"))) return;
#endif
        bool Viewer = FParse::Param(Cmd, TEXT("Explore"));
#if !WITH_EDITOR
        if (!Viewer)
        {
            const FString Launch = FString(Cmd).TrimStartAndEnd().TrimQuotes();
            Viewer = (Launch.IsEmpty() || Launch.Equals(FApp::GetProjectName(), ESearchCase::IgnoreCase)) &&
                FPaths::FileExists(FPaths::ProjectDir() / TEXT("../Explore.cmd"));
            if (Viewer) FCommandLine::Append(TEXT(" -Explore"));
        }
        if (Viewer) FarmWaitForRestart();
#if UE_GAME
        if (Viewer) IPluginManager::Get().OnLoadingPhaseComplete().AddStatic(&PrepareFarmCovers);
#endif
#endif
        // A moving view produces intermittent uploads above 64 KiB. On HZ,
        // releasing/recreating the default 32 MiB upload pool stalled the RHI
        // for 30-40 ms. 4 MiB holds either hall's entire motion texture.
        // Larger one-off uploads still get a suitably sized D3D12 allocation.
        // Install a process-local project default before the adapter is created.
        if (Viewer || FParse::Param(Cmd, TEXT("FarmRaster")) || FParse::Param(Cmd, TEXT("FarmHardware")))
            UE::ConfigUtilities::OnSetCVarFromIniEntry(TEXT("StrawberrySim"),
                TEXT("d3d12.UploadHeap.BigBlock.PoolSize"), TEXT("4194304"), ECVF_SetByProjectSetting);
        if (FParse::Param(Cmd, TEXT("noraytracing"))) return;
        const bool Fast = FParse::Param(Cmd, TEXT("FarmFastRT"));
        const int32 Saved = Viewer && !Fast && !FParse::Param(Cmd, TEXT("ExploreDefaults")) &&
                            !FParse::Param(Cmd, TEXT("FarmHardware")) ? FFarmSettings::SavedRenderer() : 0;
        if (FParse::Param(Cmd, TEXT("FarmRaster")) || Saved == 1)
        {
            FCommandLine::Append(TEXT(" -noraytracing"));
            UE_LOG(LogTemp, Display, TEXT("StrawberrySim: raster selected before RHI startup (-noraytracing)"));
        }
        else if (Viewer && (Fast || Saved == 2))
        {
            if (!Fast) FCommandLine::Append(TEXT(" -FarmFastRT"));
            if (!FParse::Param(FCommandLine::Get(), TEXT("FarmHardware"))) FCommandLine::Append(TEXT(" -FarmHardware"));
        }
#endif
    }
};

IMPLEMENT_MODULE(FStrawberryModule, Strawberry);
