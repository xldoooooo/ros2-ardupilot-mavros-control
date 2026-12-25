// UE 5.9 native Game target for the standalone farm simulator.
using UnrealBuildTool;

public class StrawberrySimTarget : TargetRules
{
    public StrawberrySimTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("StrawberrySim");
    }
}
