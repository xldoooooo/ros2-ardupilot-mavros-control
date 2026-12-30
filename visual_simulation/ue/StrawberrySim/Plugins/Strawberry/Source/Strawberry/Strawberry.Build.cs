// Presentation only. The solver and sensor consumers run on Ubuntu.
using UnrealBuildTool;

public class Strawberry : ModuleRules
{
    public Strawberry(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        // UE 5.9 exposes the previous instance-culling HZB only on FSceneViewState.
        PrivateIncludePaths.Add(System.IO.Path.Combine(GetModuleDirectory("Renderer"), "Private"));
        PrivateIncludePaths.Add(System.IO.Path.Combine(GetModuleDirectory("Renderer"), "Internal"));
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            PublicSystemLibraries.Add("dxgi.lib");
            if (Target.Type == TargetType.Game)
                PrivateDependencyModuleNames.AddRange(new[] { "MoviePlayer", "Projects" });
        }
        if (Target.Platform == UnrealTargetPlatform.Linux)
        {
            PrivateDependencyModuleNames.Add("VulkanRHI");
            AddEngineThirdPartyPrivateStaticDependencies(Target, "Vulkan");
        }
        PrivateDependencyModuleNames.AddRange(new[] {
            "ProceduralMeshComponent", "Json", "ImageWrapper", "ImageCore", "Sockets",
            "Networking", "RenderCore", "Renderer", "RHI", "MeshDescription", "StaticMeshDescription",
            "Slate", "SlateCore", "InputCore", "ApplicationCore", "OpenSSL"
        });
    }
}
