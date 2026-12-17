#pragma once
#include "CoreMinimal.h"
class AFlowNavigationBoundsVolume;
#if WITH_EDITOR
DECLARE_DELEGATE_RetVal_ThreeParams(bool, FFlowNavigationBuildDomainDelegate, AFlowNavigationBoundsVolume&, FString&, TFunctionRef<bool()>);
DECLARE_DELEGATE_RetVal_TwoParams(bool, FFlowNavigationValidateDomainDelegate, const AFlowNavigationBoundsVolume&, FString&);
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationEditorBridge
{
    static FFlowNavigationBuildDomainDelegate& Build();
    static FFlowNavigationValidateDomainDelegate& Validate();
};
#endif
