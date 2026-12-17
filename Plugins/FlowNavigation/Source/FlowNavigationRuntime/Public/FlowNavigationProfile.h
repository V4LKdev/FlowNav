#pragma once
#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "FlowNavigationTypes.h"
#include "FlowNavigationProfile.generated.h"
UCLASS(BlueprintType, Blueprintable)
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationProfile : public UDataAsset
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ShowOnlyInnerProperties)) FFlowNavigationProfileValues Agent;
};
