#pragma once

#include "CoreMinimal.h"
#include "FlowNavigationDebugSnapshot.h"

struct FFlowNavigationDomainView;

namespace UE::FlowNavigation
{
/** Builds domain-local retained geometry. The renderer component uses Domain.OriginCm as its world location. */
FLOWNAVIGATIONDEBUG_API bool MakeDomainSnapshot(const FFlowNavigationDomainView& View,
    FFlowNavigationDebugSnapshot& OutSnapshot, FString& OutError);
}
