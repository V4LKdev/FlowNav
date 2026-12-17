using UnrealBuildTool;

public class FlowNavigationMassEditor : ModuleRules
{
    public FlowNavigationMassEditor(ReadOnlyTargetRules Target) : base(Target)
    {
        PrivateDependencyModuleNames.AddRange(new[] {
            "Core", "CoreUObject", "Engine", "UnrealEd", "MassCore", "MassEntity", "MassCommon", "FlowNavigationRuntime", "FlowNavigationDebug", "FlowNavigationMass", "PropertyEditor", "Slate", "SlateCore"
        });
    }
}
