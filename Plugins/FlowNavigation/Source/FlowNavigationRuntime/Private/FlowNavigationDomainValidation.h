#pragma once
#include "CoreMinimal.h"
class AFlowNavigationBoundsVolume;
struct FFlowNavigationPreparedDomain;
namespace UnrealFlow::Runtime
{
bool MatchesSettings(const AFlowNavigationBoundsVolume& Volume, const FFlowNavigationPreparedDomain& Domain, FString& Error);
bool ValidateChunkedVolume(const AFlowNavigationBoundsVolume& Volume, FString& Error);
bool ValidateBakedVolume(const AFlowNavigationBoundsVolume& Volume, FString& Error,
    const FFlowNavigationPreparedDomain* Prepared = nullptr);
}
