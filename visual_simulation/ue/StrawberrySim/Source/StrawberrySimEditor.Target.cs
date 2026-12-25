// UE 5.9 native Editor target for the standalone farm simulator.
using UnrealBuildTool;

public class StrawberrySimEditorTarget : TargetRules
{
    public StrawberrySimEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("StrawberrySim");
    }
}
