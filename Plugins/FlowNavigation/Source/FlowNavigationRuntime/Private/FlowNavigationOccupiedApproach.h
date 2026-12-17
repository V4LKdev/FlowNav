#pragma once

#include "FlowFormationCrowd.h"

namespace UE::FlowNavigation::Crowd
{
void SteerAroundArrivals(TArrayView<FOrcaAgent> Bodies,FVector2D Origin,double MaxRadius,double MaxSpeed,double Padding);
}
