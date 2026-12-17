#pragma once
#include "CoreMinimal.h"
class UMaterialInterface;
/** Game-thread only. Loads and validates the private plugin material. Null leaves navigation unaffected. */
UMaterialInterface* LoadFlowNavigationOverlayMaterial();
