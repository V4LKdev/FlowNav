#pragma once

#include "CoreMinimal.h"
#include <limits>

namespace UE::FlowNavigation::Crowd
{
inline float OrcaContactMargin(double CoordinateSpan)
{
    return float(FMath::Max(.1,8.*std::numeric_limits<float>::epsilon()*CoordinateSpan));
}
}
