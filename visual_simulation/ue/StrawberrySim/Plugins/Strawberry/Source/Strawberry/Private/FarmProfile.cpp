// One set of optical settings for the interactive viewer and offline capture.
#include "FarmProfile.h"
#include "FarmMode.h"

namespace
{
// UE parses the first occurrence of each value. Explicit overrides precede all defaults.
FString ExpandFarmProfile(const FString& Site = {})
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
        // Calibrated against the full-height aisle. This does not change the
        // six-metre Service profile, research capture or individual dimmer levels.
        if (!Site.IsEmpty())
        {
            // Keep the actual rack illumination. Calibrate the visible diffuser,
            // ceiling contribution and reflected light separately for each hall.
            if (Site == TEXT("fuyang"))
                Defaults += TEXT(" -TopCd=130 -Opal=.135 -LeafPaleScatter=.8 -LeafScatter=2.5")
                            TEXT(" -SiteToe=.53 -SiteSlope=.755");
            else
                Defaults += TEXT(" -TopCd=575 -Opal=.27 -LeafScatter=3.5");
            Defaults += TEXT(" -Exposure=-6.77 -RackCd=82 -RedMix=.46 -LeafCool=.52")
                        TEXT(" -LeafSpecular=.22 -LensBloom=.33 -Haze=.048 -Shoulder=.029");
        }
        else
            Defaults += TEXT(" -RackCd=88 -Opal=.25 -Shoulder=.021 -TopCd=575 -Exposure=-6.72 -LensBloom=.52 -Haze=.10")
                        TEXT(" -LeafScatter=2.65 -LeafCool=1 -LeafSpecular=.125 -RedMix=.68");
        // Local driver grouping is part of the service-light demonstration only.
        Defaults += Site == TEXT("fuyang") ? TEXT(" -ProbeLimit=.6") : TEXT(" -ProbeLimit=.42");
        Defaults += TEXT(" -WorkBay=6.89 -RayLamp=.48")
                    TEXT(" -Levels=.49+.61+.69+.74+.65+.53+.55+.50+.65+.55+.46+.41+.79");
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
        Defaults += TEXT(" -Temporal -Mega -Overlap");
        if (Live)
        {
            Defaults += TEXT(" -Realtime -Bounce -FloorOcclusion -BedOcclusion -LightDownsample=1");
        }
        else
        {
            Defaults += TEXT(" -Lumen -HitLighting -WorldShadows -FineGI -SerialGI -RackGrid")
                        TEXT(" -HalfMirror -Mirror=.22 -LowQueue -SurfaceCards");
            if (!Service) Defaults += TEXT(" -DiffuseBoost=1.38");
            else if (Site == TEXT("fuyang")) Defaults += TEXT(" -DiffuseBoost=1.52");
            else Defaults += Site.IsEmpty() ? TEXT(" -DiffuseBoost=1.045") : TEXT(" -DiffuseBoost=1.23");
            int32 Height = 1080;
            FParse::Value(Cmd, TEXT("ResY="), Height);
            if (Height > 1440) Defaults += TEXT(" -LightDownsample=1");
        }
        if (FParse::Param(Cmd, TEXT("RenderOffscreen"))) Defaults += TEXT(" -Warmup=90");
    }
    UE_LOG(LogFarm, Display, TEXT("Profile %s defaults%s"), *Profile, *Defaults);
    return FString(Cmd) + Defaults;
}
}

static FString& CurrentFarmProfile()
{
    static FString Args = ExpandFarmProfile();
    return Args;
}

void SelectFarmSite(const FString& Name)
{
    check(IsInGameThread());
    CurrentFarmProfile() = ExpandFarmProfile(Name);
}

const TCHAR* FarmArguments()
{
    const FString& Args = CurrentFarmProfile();
    return Args.IsEmpty() ? nullptr : *Args;
}
