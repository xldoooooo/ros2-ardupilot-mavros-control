// Presentation only. The solver and sensor consumers run on Ubuntu.
using UnrealBuildTool;

public class Strawberry : ModuleRules
{
    public Strawberry(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.AddRange(new[] {
            "ProceduralMeshComponent", "Json", "ImageWrapper", "ImageCore", "Sockets",
            "Networking", "RenderCore", "RHI", "MeshDescription", "StaticMeshDescription",
            "Slate", "SlateCore", "InputCore"
        });
    }
}
