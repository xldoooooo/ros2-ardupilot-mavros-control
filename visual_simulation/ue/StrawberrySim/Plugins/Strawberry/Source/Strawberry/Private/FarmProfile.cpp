// One set of optical settings for the interactive viewer and offline capture.
#include "FarmProfile.h"
#include "FarmMode.h"
#include "HAL/IConsoleManager.h"
#include "RenderUtils.h"
#include "RHIGlobals.h"

bool FarmRaster()
{
    const TCHAR* Cmd = FCommandLine::Get();
    if (FParse::Param(Cmd, TEXT("Research"))) return false;
    return FParse::Param(Cmd, TEXT("noraytracing")) || FParse::Param(Cmd, TEXT("FarmRaster")) ||
           !GRHISupportsRayTracing || !IsRayTracingEnabled();
}

int32 FarmRendererIndex()
{
    if (FarmRaster()) return 1;
    const TCHAR* Cmd = FCommandLine::Get();
    return FParse::Param(Cmd, TEXT("Explore")) && FParse::Param(Cmd, TEXT("FarmFastRT")) &&
           !FParse::Param(Cmd, TEXT("Research")) ? 2 : 0;
}

// Set on the game thread after the new room has finished preparing.
static bool GFastSite = false;

bool FarmFastSite()
{
    return GFastSite;
}

bool FarmTraceTrial(const TCHAR* Switch)
{
    const TCHAR* Cmd = FCommandLine::Get();
    FString Route;
    return FParse::Param(Cmd, Switch) && FParse::Param(Cmd, TEXT("Explore")) &&
           FParse::Param(Cmd, TEXT("ExploreTiming")) && FParse::Param(Cmd, TEXT("FarmHardware")) &&
           !FParse::Param(Cmd, TEXT("Research")) && FParse::Value(Cmd, TEXT("FarmBenchmark="), Route) && !FarmRaster();
}

bool FarmTransferTrial()
{
    return FarmTraceTrial(TEXT("FarmCircuitCache")) || FarmTraceTrial(TEXT("FarmBounceCache"));
}

void FarmRasterReflections(int32 Level)
{
    const TCHAR* Cmd = FCommandLine::Get();
    if (FParse::Param(Cmd, TEXT("FarmSSR")) || FParse::Param(Cmd, TEXT("SSR"))) Level = 1;
    if (FParse::Param(Cmd, TEXT("NoReflections")) ||
        (Level >= 2 && FParse::Param(Cmd, TEXT("NoFarmProbes")))) Level = 0;
    // Avoid a second, partially visible copy of a tube on the polished pane.
    const int32 Filters = FMath::Clamp(Level - 1, 0, 2);
    auto Set = [](const TCHAR* Key, int32 Value)
    {
        if (auto* Var = IConsoleManager::Get().FindConsoleVariable(Key)) Var->Set(Value, ECVF_SetByCode);
    };
    Set(TEXT("r.ReflectionMethod"), Level == 1 ? 2 : 0);
    Set(TEXT("r.SSR.Quality"), Level == 1 ? 3 : 0);
    Set(TEXT("r.Farm.Probes"), Filters);
    UE_LOG(LogFarm, Display, TEXT("Raster reflections SSR=%d local=%d"), Level == 1, Filters);
}

namespace
{
// UE parses the first occurrence of each value. Explicit overrides precede all defaults.
FString ExpandFarmProfile(const FString& Site = {}, bool bLog = true)
{
    FString Args = FCommandLine::Get();
    // Only a marked, portable sample has a menu on a bare EXE launch.
    // Explicit command lines (including every offline job) keep their old semantics.
#if !WITH_EDITOR
    const FString Launch = Args.TrimStartAndEnd().TrimQuotes();
    if ((Launch.IsEmpty() || Launch.Equals(FApp::GetProjectName(), ESearchCase::IgnoreCase)) &&
        FPaths::FileExists(FPaths::ProjectDir() / TEXT("../Explore.cmd")))
        Args = TEXT("-Explore");
#endif
    if (FParse::Param(*Args, TEXT("Explore")))
    {
        for (const TCHAR* Key : {TEXT("Research"), TEXT("Detail"), TEXT("LightTest"), TEXT("PathReference")})
            if (FParse::Param(*Args, Key)) return {};
        for (const TCHAR* Key : {TEXT("StatePort="), TEXT("Sensors="), TEXT("Shots="), TEXT("Sequence=")})
            if (Args.Contains(Key)) return {};
        if (Site.IsEmpty())
            Args += TEXT(" -Sample -Farm=fuyang -FarmProfile=Service -View=stroll -FarmReplay=demo -Warmup=48");
        else
        {
            // A test archive may have -Sample for the launcher's data lookup.
            // Local site selection still owns the geometry and replay binding.
            Args = Args.Replace(TEXT("-Sample "), TEXT(" "), ESearchCase::IgnoreCase);
            if (Args.EndsWith(TEXT("-Sample"))) Args.LeftChopInline(7);
            Args = TEXT("-Detail -Farm=") + Site + TEXT(" ") + Args +
                   TEXT(" -FarmProfile=Service -View=stroll -Warmup=48");
        }
    }
    const TCHAR* Cmd = *Args;
    FString Profile;
    if (!FParse::Value(Cmd, TEXT("FarmProfile="), Profile)) return Cmd;
    const bool Live = Profile.Equals(TEXT("Live"), ESearchCase::IgnoreCase);
    const bool Service = Profile.Equals(TEXT("Service"), ESearchCase::IgnoreCase);
    if (!Live && !Service && !Profile.Equals(TEXT("Gallery"), ESearchCase::IgnoreCase))
    {
        UE_LOG(LogFarm, Error, TEXT("Unknown FarmProfile '%s'. Use Live, Gallery or Service."), *Profile);
        return {};
    }
    if (FParse::Param(Cmd, TEXT("Research")) || !(FParse::Param(Cmd, TEXT("Sample")) ||
        FParse::Param(Cmd, TEXT("Slice")) || FParse::Param(Cmd, TEXT("Detail"))))
    {
        UE_LOG(LogFarm, Error, TEXT("FarmProfile requires -Detail or -Sample presentation geometry."));
        return {};
    }
    FString Defaults = TEXT(" -Film -Shutter=.01 -InnerThrow=2.4 -Throw=4.2 -SmoothLeaves")
                       TEXT(" -Wear=1.18 -Compact -StageWind -QueuePair");
    if (Service)
    {
        // Full halls initialise the circuits in FarmSiteLight::FSettings.
        // Only the six-metre sample uses the original inspection dimmers.
        if (!Site.IsEmpty())
        {
            // Match the open aisle under ceiling lights, then the planted
            // tiers under LEDs. Both banks use the same fixed exposure.
            if (Site == TEXT("fuyang"))
                Defaults += TEXT(" -TopCd=1550 -RackCd=80 -Opal=.135 -LeafPaleScatter=.8 -LeafScatter=2.5")
                            TEXT(" -SiteToe=.53 -SiteSlope=.755");
            else
                Defaults += TEXT(" -TopCd=2150 -RackCd=72 -Opal=.215 -LeafScatter=3.5");
            Defaults += TEXT(" -Exposure=-6.77 -RedMix=.26 -LeafCool=.52")
                        TEXT(" -LeafSpecular=.22 -LensBloom=.33 -Haze=.048 -Shoulder=.029");
        }
        else
            Defaults += TEXT(" -RackCd=88 -Opal=.25 -Shoulder=.021 -TopCd=575 -Exposure=-6.72 -LensBloom=.52 -Haze=.10")
                        TEXT(" -LeafScatter=2.65 -LeafCool=1 -LeafSpecular=.125 -RedMix=.68")
                        TEXT(" -Levels=.49+.61+.69+.74+.65+.53+.55+.50+.65+.55+.46+.41+.79");
        // Local driver grouping is part of the service-light demonstration only.
        Defaults += Site.IsEmpty() ? TEXT(" -ProbeLimit=.42") : TEXT(" -ProbeLimit=.6");
        Defaults += TEXT(" -WorkBay=6.89 -RayLamp=.48");
    }
    else
    {
        Defaults += TEXT(" -RackCd=94 -Opal=.30 -Shoulder=.021 -TopCd=760 -Exposure=-7.16 -LensBloom=.55 -Haze=.045")
                    TEXT(" -LeafScatter=5 -LeafCool=.88 -LeafSpecular=.205 -RedMix=.50");
    }
    if (FParse::Param(Cmd, TEXT("PathReference")))
    {
        Defaults += TEXT(" -Warmup=310 -PathSamples=256 -Settle=272 -LowQueue");
    }
    else
    {
        Defaults += TEXT(" -Temporal -Overlap");
        if (!FarmRaster() && Live)
        {
            Defaults += TEXT(" -Mega -Realtime -Bounce -FloorOcclusion -BedOcclusion -LightDownsample=1");
        }
        else if (!FarmRaster())
        {
            Defaults += TEXT(" -Mega -Lumen -HitLighting -WorldShadows -FineGI -SerialGI -RackGrid")
                        TEXT(" -HalfMirror -Mirror=.22 -LowQueue -SurfaceCards");
            if (!Service) Defaults += TEXT(" -DiffuseBoost=1.38");
            else Defaults += Site.IsEmpty() ? TEXT(" -DiffuseBoost=1.045") : TEXT(" -DiffuseBoost=1.16");
            int32 Height = 1080;
            FParse::Value(Cmd, TEXT("ResY="), Height);
            if (Height > 1440) Defaults += TEXT(" -LightDownsample=1");
        }
        if (FParse::Param(Cmd, TEXT("RenderOffscreen"))) Defaults += TEXT(" -Warmup=90");
    }
    if (bLog) UE_LOG(LogFarm, Display, TEXT("Profile %s defaults%s"), *Profile, *Defaults);
    return FString(Cmd) + Defaults;
}
}

FVector2f FarmExploreThrow(const FString& Site)
{
    check(IsInGameThread());
    // Every Explore profile supplies both values after the explicit overrides.
    const FString Args = ExpandFarmProfile(Site, false);
    FVector2f Metres(0, 0);
    FParse::Value(*Args, TEXT("Throw="), Metres.X);
    FParse::Value(*Args, TEXT("InnerThrow="), Metres.Y);
    return Metres;
}

static FString& CurrentFarmProfile()
{
    static FString Args = ExpandFarmProfile();
    return Args;
}

void SelectFarmSite(const FString& Name, bool Fast)
{
    check(IsInGameThread());
    GFastSite = Fast;
    CurrentFarmProfile() = ExpandFarmProfile(Name);
    if (Fast) CurrentFarmProfile() += TEXT(" -FarmNanitePlants -ExploreGrid32 -FarmAsyncBuild -SiteMotionBatch=1");
}

const TCHAR* FarmArguments()
{
    const FString& Args = CurrentFarmProfile();
    return Args.IsEmpty() ? nullptr : *Args;
}
