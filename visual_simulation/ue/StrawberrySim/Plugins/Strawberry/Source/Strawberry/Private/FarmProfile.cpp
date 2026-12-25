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
                       TEXT(" -LeafSpecular=.205 -Wear=1.18 -Compact -StageWind -QueuePair");
    if (Service)
    {
        // Local driver grouping is part of the service-light demonstration only.
        Defaults += TEXT(" -RackCd=116 -TopCd=838 -Exposure=-6.72 -LensBloom=.74 -Haze=.136")
                    TEXT(" -LeafScatter=3.19 -LeafCool=1.26 -RedMix=.82 -WorkBay=6.89 -RayLamp=1 -ProbeLimit=.42")
                    TEXT(" -Levels=0.47+0.63+0.88+1+0.71+0.56+0.51+0.46+0.7+0.54+0.39+0.33+0.82");
    }
    else
    {
        Defaults += TEXT(" -RackCd=94 -TopCd=760 -Exposure=-7.16 -LensBloom=.55 -Haze=.045")
                    TEXT(" -LeafScatter=5 -LeafCool=.88 -RedMix=.50");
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
                        TEXT(" -HalfMirror -Mirror=.22 -LowQueue -SurfaceCards -DiffuseBoost=1.38");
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
