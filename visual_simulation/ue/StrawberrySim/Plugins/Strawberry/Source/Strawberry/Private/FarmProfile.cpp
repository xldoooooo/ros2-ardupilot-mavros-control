// One set of optical settings for the interactive viewer and offline capture.
#include "FarmProfile.h"
#include "FarmMode.h"

namespace
{
// UE parses the first occurrence of each value. Explicit overrides precede all defaults.
FString ExpandFarmProfile()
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
        Args += TEXT(" -Sample -Farm=fuyang -FarmProfile=Service -View=stroll -FarmReplay=demo -Warmup=48");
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
        // Local driver grouping is part of the service-light demonstration only.
        Defaults += TEXT(" -RackCd=88 -Opal=.25 -Shoulder=.021 -TopCd=575 -Exposure=-6.72 -LensBloom=.52 -Haze=.10")
                    TEXT(" -LeafScatter=2.65 -LeafCool=1 -LeafSpecular=.125 -RedMix=.68")
                    TEXT(" -WorkBay=6.89 -RayLamp=.48 -ProbeLimit=.42")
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
            Defaults += Service ? TEXT(" -DiffuseBoost=1.045") : TEXT(" -DiffuseBoost=1.38");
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

const TCHAR* FarmArguments()
{
    static const FString Args = ExpandFarmProfile();
    return Args.IsEmpty() ? nullptr : *Args;
}
