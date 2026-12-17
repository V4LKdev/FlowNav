#pragma once
#include "CoreMinimal.h"
struct FEngineShowFlags;
class UCanvas;
class UFlowFormationSubsystem;
struct FFlowFormationHandle;

enum class EFlowNavigationDebugMode : uint8 { Domain, Integration, Directions };
enum class EFlowNavigationDebugLayer : uint8 { Domain, Field, Grid, Arrows, Tiles };

namespace UE::FlowNavigation
{
FLOWNAVIGATIONDEBUG_API bool IsShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API bool SetShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API const TCHAR* GetShowFlagName();
FLOWNAVIGATIONDEBUG_API EFlowNavigationDebugMode GetMode(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetMode(FEngineShowFlags& ShowFlags, EFlowNavigationDebugMode Mode);
FLOWNAVIGATIONDEBUG_API bool IsGridShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetGridShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API bool AreArrowsShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetArrowsShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API bool AreTilesShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetTilesShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API void DrawFormationDestination(UCanvas& Canvas, FVector Center, const FLinearColor& Color);
FLOWNAVIGATIONDEBUG_API void DrawFormationOrderMarker(UCanvas& Canvas, const UFlowFormationSubsystem& Formations,
    FFlowFormationHandle Handle, FVector GroupLocation);
FLOWNAVIGATIONDEBUG_API bool IsFormationShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetFormationShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API bool AreRoutesShown(const FEngineShowFlags& ShowFlags);
FLOWNAVIGATIONDEBUG_API void SetRoutesShown(FEngineShowFlags& ShowFlags, bool bShown);
FLOWNAVIGATIONDEBUG_API bool IsLayerShown(const FEngineShowFlags& ShowFlags, EFlowNavigationDebugLayer Layer);
}
