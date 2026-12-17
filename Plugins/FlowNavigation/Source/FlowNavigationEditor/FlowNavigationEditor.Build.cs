using UnrealBuildTool;

public class FlowNavigationEditor : ModuleRules
{
    public FlowNavigationEditor(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        bUseUnity = false;
        CppStandard = CppStandardVersion.Cpp20;
        bUseRTTI = false;
        bEnableExceptions = true;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.AddRange(new[] { "FlowNavigationRuntime", "FlowNavigationDebug", "NavigationSystem", "Landscape", "PhysicsCore", "Chaos", "GeometryCore", "UnrealEd", "AssetRegistry", "LevelEditor", "ToolMenus", "PropertyEditor", "Slate", "SlateCore", "PlacementMode", "EditorFramework" });
        if (Target.WithAutomationTests)
            PrivateDependencyModuleNames.AddRange(new[] { "Blutility", "BlueprintGraph", "KismetCompiler" });
    }
}
