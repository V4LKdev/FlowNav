#pragma once
#include "FlowNavigationHierarchyTypes.h"
#include <memory>
#include <span>
#include <stop_token>

namespace UE::FlowNavigation::Hierarchy
{
// Worker-safe algorithms. Atomic result replacement: on error/cancellation the
// caller's output is unchanged. Cardinal edge cost is h*mean endpoint slowness.
FStatus BuildTile(const FTileInput& Input, FTileTopology& Output, std::stop_token Stop = {});
// Phase one above supplies component/border facts. Paired physical windows
// determine selected anchors before phase two computes bounded exact matrices.
FStatus SelectPortalAnchors(std::span<const FTileSummary> Tiles,
    std::vector<FTileAnchorSet>& Output, const FLimits& Limits = {}, std::stop_token Stop = {});
FStatus BuildAnchoredTile(const FTileInput& Input, std::span<const FAnchorKey> Anchors,
    FTileTopology& Output, const FLimits& Limits = {}, std::stop_token Stop = {});
// CurrentSummary is the coherent graph summary, which can differ in selected
// anchors from the independently resident terrain's prepared summary.
FStatus BuildGoals(const FTileInput& Input, const FTileSummary& CurrentSummary,
    std::span<const std::uint16_t> GoalCells, std::vector<FGoal>& Output, std::stop_token Stop = {});
FStatus BuildGraph(std::span<const FTileSummary> Tiles, FGraph& Output,
    const FLimits& Limits = {}, std::stop_token Stop = {});
FStatus ValidateGraph(const FGraph& Graph, const FLimits& Limits = {});
FStatus ReversePolicy(const FGraph& Graph, std::span<const FGoal> Goals, FPolicy& Output,
    std::stop_token Stop = {});

// Only factories that validate serialized input or construct the canonical graph may
// publish this immutable type. Each order still validates its own goal attachments.
class FPublishedGraph final : public FGraph
{
public:
    FPublishedGraph(const FPublishedGraph&) = delete;
    FPublishedGraph& operator=(const FPublishedGraph&) = delete;
    static FStatus Decode(std::span<const std::uint8_t> Bytes, std::shared_ptr<const FPublishedGraph>& Out);
    static FStatus Build(std::span<const FTileSummary> Tiles, std::shared_ptr<const FPublishedGraph>& Out, std::stop_token Stop);
    // The runtime has already verified the physical topology against these
    // immutable terrain arrays. A changed graph may select different anchors.
    FStatus AttachGoalsForTerrain(const FTileTopology& Topology, std::span<const std::uint8_t> Blocked,
        std::span<const double> Slowness, std::span<const std::uint16_t> GoalCells,
        std::vector<FGoal>& Output, std::stop_token Stop = {}) const;
    FStatus Solve(std::span<const FGoal> Goals, FPolicy& Out, std::stop_token Stop) const;
private:
    FPublishedGraph() = default;
};

// Canonical, bounded, little-endian persistence. No native-struct/padding dump.
FStatus EncodeTile(const FTileTopology& Tile, std::vector<std::uint8_t>& Output);
FStatus DecodeTile(std::span<const std::uint8_t> Bytes, FTileTopology& Output);
FStatus EncodeGraph(const FGraph& Graph, std::vector<std::uint8_t>& Output, const FLimits& Limits = {});
FStatus DecodeGraph(std::span<const std::uint8_t> Bytes, FGraph& Output, const FLimits& Limits = {});
std::uint64_t OwnedBytes(const FTileTopology& Tile);
std::uint64_t OwnedBytes(const FTileSummary& Summary);
std::uint64_t OwnedBytes(const FGraph& Graph);
std::uint64_t OwnedBytes(const FPolicy& Policy);
}
