#pragma once

#include "CoreMinimal.h"
#include "FlowNavigationHierarchyTypes.h"
#include <span>
#include <stop_token>

struct FFlowNavigationPreparedDomain;

// Worker-only plain-value validation. Callers reserve tile/graph scratch before
// copying inputs or invoking these helpers. No UObject or asset access occurs.
namespace UE::FlowNavigation::HierarchicalValidation
{
namespace H = UE::FlowNavigation::Hierarchy;

struct FTileReferenceShape
{
    H::FTileKey Tile;
    uint16 MinX = 0, MinY = 0, Width = 0, Height = 0;
};

// Exact canonical field comparisons, including floating-point representations
// after the codec's signed-zero normalization. Native structure padding and
// vector capacity never participate in the certificate.
bool SameSummary(const H::FTileSummary& A, const H::FTileSummary& B);

// References must be in canonical tile order. The graph must already have
// passed bounded canonical decode. This binds its complete coverage/profile to
// the independently copied manifest references without loading terrain.
bool ValidateGraphReferences(const H::FGraph& Graph,
    std::span<const FTileReferenceShape> References, double CellSizeMetres,
    double MaximumSlopeDegrees, FString& Error);

// Regenerate the canonical base topology from prepared free cells/heights and
// unit slowness. Both its bytes and the decoded object must agree exactly.
// Apply dynamic influences only after this base certificate is accepted.
bool ValidatePreparedTopology(const FFlowNavigationPreparedDomain& Domain,
    const H::FTileTopology& Topology, TConstArrayView<uint8> CanonicalBytes,
    FString& Error, std::stop_token Stop = {});
}
