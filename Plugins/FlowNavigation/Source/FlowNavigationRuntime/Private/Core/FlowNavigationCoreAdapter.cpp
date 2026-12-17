#include "Core/FlowNavigationCoreAdapter.h"

flow_navigation::IsotropicGrid UE::FlowNavigation::Core::MakeIsotropicGrid(
    const FFlowNavigationPreparedDomain& Domain, flow_navigation::DomainIdentity Identity)
{
    flow_navigation::IsotropicGrid Grid;
    Grid.geometry = {size_t(Domain.Width), size_t(Domain.Height), Domain.CellSizeCm / CentimetresPerMetre, {0, 0}};
    Grid.identity = Identity;
    Grid.blocked.assign(Domain.Blocked.GetData(), Domain.Blocked.GetData() + Domain.Blocked.Num());
    Grid.slowness.assign(Grid.blocked.size(), 1.0);
    return Grid;
}
