#include "FlowNavigationHierarchicalValidation.h"

#include "Core/FlowNavigationHierarchyAlgorithms.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationHierarchy.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <exception>

namespace UE::FlowNavigation::HierarchicalValidation
{
namespace
{
bool SameReal(const double A, const double B)
{
    // EncodeTile/EncodeGraph canonically write either signed zero as +0.
    return std::bit_cast<uint64>(A == 0. ? 0. : A) == std::bit_cast<uint64>(B == 0. ? 0. : B);
}

bool SameComponent(const H::FComponent& A, const H::FComponent& B)
{ return A.Anchor == B.Anchor && A.Hub == B.Hub && A.CellCount == B.CellCount; }

bool SameComponents(const std::vector<H::FComponent>& A, const std::vector<H::FComponent>& B)
{ return A.size() == B.size() && std::equal(A.begin(), A.end(), B.begin(), SameComponent); }

bool SameReals(const std::vector<double>& A, const std::vector<double>& B)
{ return A.size() == B.size() && std::equal(A.begin(), A.end(), B.begin(), SameReal); }

bool OwnedRectangle(const FTileReferenceShape& R)
{
    // Subtract only after minima are bounded. Avoid wrapped corrupted extents.
    return R.MinX < H::TileSide && R.MinY < H::TileSide
        && R.Width > 0 && R.Height > 0
        && R.Width <= H::TileSide - R.MinX && R.Height <= H::TileSide - R.MinY;
}
}

bool SameSummary(const H::FTileSummary& A, const H::FTileSummary& B)
{
    if (!(A.Tile == B.Tile) || A.MinX != B.MinX || A.MinY != B.MinY
        || A.Width != B.Width || A.Height != B.Height
        || !SameReal(A.CellSizeMetres, B.CellSizeMetres)
        || !SameReal(A.MaximumSlopeDegrees, B.MaximumSlopeDegrees)
        || !SameComponents(A.BorderComponents, B.BorderComponents)
        || A.Borders.size() != B.Borders.size()
        || A.bAnchorsPrepared != B.bAnchorsPrepared
        || A.PortalDistances.size() != B.PortalDistances.size()) return false;
    for (size_t I = 0; I < A.Borders.size(); ++I)
    {
        const auto& L = A.Borders[I]; const auto& R = B.Borders[I];
        if (L.Side != R.Side || L.Offset != R.Offset || L.Cell != R.Cell || L.Component != R.Component
            || !SameReal(L.FromHub, R.FromHub) || !SameReal(L.ToHub, R.ToHub)
            || !SameReal(L.Height, R.Height) || !SameReal(L.Slowness, R.Slowness)) return false;
    }
    for (size_t I = 0; I < A.PortalDistances.size(); ++I)
    {
        const auto& L = A.PortalDistances[I]; const auto& R = B.PortalDistances[I];
        if (L.Component != R.Component || L.Cells != R.Cells || !SameReals(L.Values, R.Values)) return false;
    }
    return true;
}

bool ValidateGraphReferences(const H::FGraph& Graph,
    const std::span<const FTileReferenceShape> References, const double CellSizeMetres,
    const double MaximumSlopeDegrees, FString& Error)
{
    Error.Reset();
    if (Graph.Version != H::ModelVersion || References.empty()
        || References.size() > H::FLimits{}.MaximumTiles || Graph.Tiles.size() != References.size()
        || !std::isfinite(CellSizeMetres) || CellSizeMetres <= 0
        || !std::isfinite(MaximumSlopeDegrees) || MaximumSlopeDegrees < 0 || MaximumSlopeDegrees >= 90)
    { Error = TEXT("Coarse topology coverage or profile is invalid."); return false; }
    for (size_t I = 0; I < References.size(); ++I)
    {
        const auto& R = References[I]; const auto& T = Graph.Tiles[I];
        if (!OwnedRectangle(R) || !T.bAnchorsPrepared || (I && !(References[I - 1].Tile < R.Tile))
            || !(T.Tile == R.Tile) || T.MinX != R.MinX || T.MinY != R.MinY
            || T.Width != R.Width || T.Height != R.Height
            || !SameReal(T.CellSizeMetres, CellSizeMetres)
            || !SameReal(T.MaximumSlopeDegrees, MaximumSlopeDegrees))
        { Error = TEXT("Coarse topology tile membership, shape or profile disagrees with its manifest."); return false; }
    }
    return true;
}

bool ValidatePreparedTopology(const FFlowNavigationPreparedDomain& Domain,
    const H::FTileTopology& Topology, const TConstArrayView<uint8> CanonicalBytes,
    FString& Error, const std::stop_token Stop) try
{
    Error.Reset();
    if (Stop.stop_requested()) { Error = TEXT("Prepared topology validation cancelled."); return false; }
    // A fixed-pitch tile has a bounded canonical representation. Reject a bad
    // caller's view before allocating the regeneration/encoding scratch.
    if (CanonicalBytes.Num() <= 0 || CanonicalBytes.Num() > 1024 * 1024)
    { Error = TEXT("Prepared topology payload size is invalid."); return false; }
    const auto& S = Topology.Summary;
    const FTileReferenceShape Shape{S.Tile, S.MinX, S.MinY, S.Width, S.Height};
    if (!OwnedRectangle(Shape) || Domain.Width != S.Width || Domain.Height != S.Height
        || Topology.ComponentByCell.size() != H::TileSide * H::TileSide
        || Topology.FromHub.size() != H::TileSide * H::TileSide
        || Topology.ToHub.size() != H::TileSide * H::TileSide
        || Topology.Components.size() > H::TileSide * H::TileSide
        || S.BorderComponents.size() > H::TileSide * 4 || S.Borders.size() > H::TileSide * 4
        || !S.bAnchorsPrepared || S.PortalDistances.size() > S.BorderComponents.size())
    { Error = TEXT("Prepared topology dimensions are invalid."); return false; }
    std::vector<H::FAnchorKey> Anchors;
    uint64 DistanceValues = 0;
    for (const auto& Distances : S.PortalDistances)
    {
        if (Distances.Cells.size() > H::TileSide * 4
            || Distances.Values.size() != Distances.Cells.size() * Distances.Cells.size()
            || Distances.Values.size() > H::FLimits{}.MaximumTileDistanceValues - DistanceValues)
        { Error = TEXT("Prepared anchor matrix exceeds its bounded dimensions."); return false; }
        DistanceValues += Distances.Values.size();
        for (const auto Cell : Distances.Cells) Anchors.push_back({{S.Tile, Distances.Component}, Cell});
    }
    H::FTileTopology Expected;
    // Local regeneration certifies these persisted keys and their exact costs.
    // The graph validator separately derives the required keys from neighbors.
    const auto Built = H::PrepareAnchoredTile(Domain, S.Tile, S.MinX, S.MinY, Anchors, Expected, {}, Stop);
    if (!Built) { Error = UTF8_TO_TCHAR(Built.Error.c_str()); return false; }
    if (!SameSummary(Expected.Summary, S) || !SameComponents(Expected.Components, Topology.Components)
        || Expected.ComponentByCell != Topology.ComponentByCell
        || !SameReals(Expected.FromHub, Topology.FromHub) || !SameReals(Expected.ToHub, Topology.ToHub))
    { Error = TEXT("Decoded topology does not match its prepared terrain."); return false; }
    if (Stop.stop_requested()) { Error = TEXT("Prepared topology validation cancelled."); return false; }
    std::vector<uint8> ExpectedBytes;
    const auto Encoded = H::EncodeTile(Expected, ExpectedBytes);
    if (!Encoded) { Error = UTF8_TO_TCHAR(Encoded.Error.c_str()); return false; }
    if (ExpectedBytes.size() != size_t(CanonicalBytes.Num())
        || !std::equal(ExpectedBytes.begin(), ExpectedBytes.end(), CanonicalBytes.GetData()))
    { Error = TEXT("Canonical topology bytes do not match their prepared terrain."); return false; }
    if (Stop.stop_requested()) { Error = TEXT("Prepared topology validation cancelled."); return false; }
    return true;
}
catch (const std::exception&)
{
    Error = TEXT("Prepared topology validation allocation failed.");
    return false;
}
}
