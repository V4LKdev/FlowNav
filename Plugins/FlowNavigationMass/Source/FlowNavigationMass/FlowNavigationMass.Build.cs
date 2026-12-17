using UnrealBuildTool;

public class FlowNavigationMass : ModuleRules
{
    public FlowNavigationMass(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        bUseUnity = false;
        CppStandard = CppStandardVersion.Cpp20;
        PublicDependencyModuleNames.AddRange(new[] {
            "Core", "CoreUObject", "Engine", "MassCore", "MassEntity", "MassSpawner",
            "MassRepresentation", "FlowNavigationRuntime"
        });
        PrivateDependencyModuleNames.AddRange(new[] {
            "MassCommon", "MassMovement", "MassActors", "MassLOD", "MassSimulation"
        });
    }
}
