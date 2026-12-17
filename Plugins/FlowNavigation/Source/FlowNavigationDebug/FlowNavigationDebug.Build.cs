using UnrealBuildTool;

public class FlowNavigationDebug : ModuleRules
{
    public FlowNavigationDebug(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        bUseUnity = false;
        CppStandard = CppStandardVersion.Cpp20;
        bUseRTTI = false;
        bEnableExceptions = true;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.AddRange(new[] { "FlowNavigationRuntime", "RenderCore", "RHI", "Projects" });
    }
}
