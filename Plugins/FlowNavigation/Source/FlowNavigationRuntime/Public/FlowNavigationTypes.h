#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationTypes.generated.h"

UENUM(BlueprintType)
enum class EFlowNavigationBuildState : uint8 { NotBuilt, Building, Ready, Stale, Failed };
UENUM(BlueprintType)
enum class EFlowNavigationCellReason : uint8 { Free, NoSupport, TooSteep, Discontinuity, Clearance, AmbiguousLayer, Unsupported, NavigationExclusion };
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationProfileValues
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(Units="cm", ClampMin="0.1")) double RadiusCm = 25;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(Units="cm", ClampMin="0.2")) double HeightCm = 100;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(Units="deg", ClampMin="0", ClampMax="89.9")) double MaxSlopeDegrees = 45;
};
