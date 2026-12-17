#pragma once
#include "CoreMinimal.h"
class AFlowNavigationBoundsVolume;
namespace UE::FlowNavigation
{
void RegisterEditorTools();
void UnregisterEditorTools();
bool BuildTerrain(AFlowNavigationBoundsVolume& Volume, FString& Error, TFunctionRef<bool()> ShouldCancel);
bool ValidateTerrainSource(const AFlowNavigationBoundsVolume& Volume, FString& Error);
}
