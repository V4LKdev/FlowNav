#pragma once

#include "FlowNavigationDomain.h"
#include <flow_navigation/eikonal.hpp>

namespace UE::FlowNavigation::Core
{
inline constexpr double CentimetresPerMetre = 100.0;

// The current Unreal binding uses domain-local XY metres and neutral seconds
// per metre. Call after structural domain validation. Identities belong to the
// caller's validation/request lifetime. Portable types stay in Runtime/Private.
flow_navigation::IsotropicGrid MakeIsotropicGrid(const FFlowNavigationPreparedDomain& Domain,
    flow_navigation::DomainIdentity Identity);
}
