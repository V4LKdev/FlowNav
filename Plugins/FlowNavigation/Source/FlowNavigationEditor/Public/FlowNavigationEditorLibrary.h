#pragma once

#include "Kismet/BlueprintFunctionLibrary.h"
#include "FlowNavigationEditorLibrary.generated.h"

class AFlowNavigationBoundsVolume;

UCLASS()
class FLOWNAVIGATIONEDITOR_API UFlowNavigationEditorLibrary : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()

public:
    /** Bake terrain for a placed bounds volume in the editor world. Returns true on success, or an actionable Error on failure. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Editor", meta=(DisplayName="Build Flow Navigation Terrain", UnsafeDuringActorConstruction="true"))
    static bool BuildFlowNavigationTerrain(AFlowNavigationBoundsVolume* Bounds, FString& Error);
};
