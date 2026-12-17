#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationDebugSnapshot.h"
class FFlowNavigationFieldSnapshot;
struct FFlowNavigationChunkInspectionTile;
namespace UE::FlowNavigation
{
/** Builds field texels only. The component retains the domain's terrain geometry. */
FLOWNAVIGATIONDEBUG_API bool MakeFieldSnapshot(const FFlowNavigationFieldSnapshot& Field,
    FFlowNavigationDebugSnapshot& OutSnapshot, FString& OutError);
FLOWNAVIGATIONDEBUG_API bool MakeChunkFieldSnapshot(const FFlowNavigationChunkInspectionTile& Tile,
    double IntegrationMaxSeconds, FFlowNavigationDebugSnapshot& OutSnapshot, FString& OutError);
}
