// The game shell delegates rendering and replay to the runtime plugin.
using UnrealBuildTool;

public class StrawberrySim : ModuleRules
{
    public StrawberrySim(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PrivateDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "Strawberry" });
    }
}
