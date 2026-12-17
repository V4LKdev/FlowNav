#pragma once
#include "FlowNavigationChunkRuntime.h"
#include <flow_navigation/isotropic_field.hpp>

namespace UE::FlowNavigation::Chunked
{
struct FStageSolveInput
{
    std::shared_ptr<const flow_navigation::IsotropicGrid> Grid;
    FRouteStage Stage;
    flow_navigation::FieldIdentity FieldIdentity;
    std::vector<flow_navigation::BoundarySeed> TerminalBoundaries; // Final stage only.
};
struct FRouteSuffixBuild
{
    flow_navigation::FieldBuildStatus Status = flow_navigation::FieldBuildStatus::invalid_input;
    FString Error;
    std::vector<std::shared_ptr<const flow_navigation::IsotropicField>> Fields;
};

// Literal finite-chain fixture utility. It builds from the last stage backward,
// every non-final action reads its destination value from the already-complete
// next field, then becomes one continuation seed in the current field.
FRouteSuffixBuild BuildRouteSuffix(std::span<const FStageSolveInput> Inputs, std::stop_token Stop = {});
}
