#pragma once

// Plain owned values shared by preparation, workers and immutable runtime views.
// This header intentionally has no UObject or portable-backend dependency.
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

namespace UE::FlowNavigation::Hierarchy
{
inline constexpr std::uint32_t ModelVersion = 2;
inline constexpr std::uint16_t TileSide = 64;
inline constexpr std::uint16_t NoCell = std::numeric_limits<std::uint16_t>::max();
inline constexpr std::uint32_t NoIndex = std::numeric_limits<std::uint32_t>::max();
inline constexpr double Infinity = std::numeric_limits<double>::infinity();

struct FTileKey
{
    std::int64_t X = 0, Y = 0;
    friend bool operator==(const FTileKey&, const FTileKey&) = default;
    friend bool operator<(const FTileKey& A, const FTileKey& B)
    { return std::tie(A.Y, A.X) < std::tie(B.Y, B.X); }
};

// Anchor is the lowest row-major owned cell in this connected component.
// Local cell IDs always use the full 64-cell pitch, including partial tiles.
struct FComponentKey
{
    FTileKey Tile;
    std::uint16_t Anchor = NoCell;
    friend bool operator==(const FComponentKey&, const FComponentKey&) = default;
    friend bool operator<(const FComponentKey& A, const FComponentKey& B)
    { return std::tie(A.Tile, A.Anchor) < std::tie(B.Tile, B.Anchor); }
};

// Physical component membership and routing anchor identity are distinct.
struct FAnchorKey
{
    FComponentKey Component;
    std::uint16_t Cell = NoCell;
    friend bool operator==(const FAnchorKey&, const FAnchorKey&) = default;
    friend bool operator<(const FAnchorKey& A, const FAnchorKey& B)
    { return std::tie(A.Component, A.Cell) < std::tie(B.Component, B.Cell); }
};

struct FTileAnchorSet
{
    FTileKey Tile;
    std::vector<FAnchorKey> Anchors; // Unique, canonical component/cell order.
};

enum class ESide : std::uint8_t { West, East, South, North };

struct FLimits
{
    std::uint32_t MaximumTiles = 4096;
    std::uint32_t MaximumNodes = 131072;
    std::uint32_t MaximumWindows = 262144;
    std::uint32_t MaximumCrossings = 1048576;
    std::uint32_t MaximumGoals = 64;
    std::uint32_t MaximumPolicyExits = 1048576;
    std::uint32_t MaximumTileDistanceValues = 65536;
    std::uint64_t MaximumDistanceValues = 4194304;
    std::uint64_t MaximumSerializedBytes = 64ull * 1024ull * 1024ull;
};

struct FTileInput
{
    FTileKey Tile;
    std::uint16_t MinX = 0, MinY = 0, Width = 0, Height = 0;
    double CellSizeMetres = 0;
    double MaximumSlopeDegrees = 0;
    // Fixed 4096 entries. Outside the owned rectangle must be blocked. Heights
    // are stable world heights in metres. No UObject/level transform is needed.
    std::vector<std::uint8_t> Blocked;
    std::vector<double> Slowness;
    std::vector<double> Heights;
};

struct FComponent
{
    std::uint16_t Anchor = NoCell, Hub = NoCell;
    std::uint32_t CellCount = 0;
};

struct FBorderCell
{
    ESide Side = ESide::West;
    std::uint16_t Offset = 0, Cell = NoCell, Component = NoCell;
    double FromHub = Infinity, ToHub = Infinity;
    double Height = 0, Slowness = 1;
};

struct FComponentDistances
{
    std::uint16_t Component = NoCell;
    std::vector<std::uint16_t> Cells; // Sorted selected portal anchors.
    std::vector<double> Values; // Row-major Cells.size() squared. Exact costs.
};

struct FTileSummary
{
    FTileKey Tile;
    std::uint16_t MinX = 0, MinY = 0, Width = 0, Height = 0;
    double CellSizeMetres = 0, MaximumSlopeDegrees = 0;
    // Only components represented on a traversable tile border are global.
    std::vector<FComponent> BorderComponents;
    std::vector<FBorderCell> Borders;
    // Phase-one summaries are deliberately incomplete for persistence/routing.
    bool bAnchorsPrepared = false;
    std::vector<FComponentDistances> PortalDistances;
};

struct FTileTopology
{
    FTileSummary Summary;
    std::vector<FComponent> Components;
    std::vector<std::uint16_t> ComponentByCell; // 4096, NoCell for blockers.
    std::vector<double> FromHub, ToHub;        // exact directed-grid distances.
};

struct FCrossing
{
    std::uint16_t SourceCell = NoCell, DestinationCell = NoCell;
    double PhysicalCost = 0;
    double SourceHubCost = 0, DestinationHubCost = 0;
};

// A full tuple is the persistent identity. Window/node indices are only local
// handles in one validated graph generation and cannot identify another graph.
struct FWindowKey
{
    FComponentKey Source, Destination;
    ESide Side = ESide::West;
    std::uint16_t FirstOffset = 0, LastOffset = 0;
    friend bool operator==(const FWindowKey&, const FWindowKey&) = default;
    friend bool operator<(const FWindowKey& A, const FWindowKey& B)
    { return std::tie(A.Source, A.Destination, A.Side, A.FirstOffset, A.LastOffset)
        < std::tie(B.Source, B.Destination, B.Side, B.FirstOffset, B.LastOffset); }
};

struct FWindow
{
    FWindowKey Key;
    // Retained hub estimate for diagnostics. Anchor routing does not use it.
    double CoarseCost = Infinity;
    std::vector<FCrossing> Crossings;
};

struct FAnchorCrossing
{
    std::uint32_t Window = NoIndex, Crossing = NoIndex;
    std::uint32_t SourceNode = NoIndex, DestinationNode = NoIndex;
    friend bool operator==(const FAnchorCrossing&, const FAnchorCrossing&) = default;
};

struct FGraph
{
    std::uint32_t Version = ModelVersion;
    std::vector<FTileSummary> Tiles;
    std::vector<FAnchorKey> Nodes;
    std::vector<FWindow> Windows;
    std::vector<FAnchorCrossing> CrossingArcs;
};

struct FGoalDistance
{
    std::uint16_t Cell = NoCell;
    double Cost = Infinity;
};

struct FGoal
{
    FComponentKey Component;
    std::uint16_t Cell = NoCell;
    // Complete exact attachments to selected anchors and canonical goals in
    // this component, including this goal's zero self-distance. Sorted by cell.
    std::vector<FGoalDistance> Distances;
};

struct FPolicyExit
{
    std::uint32_t Window = NoIndex, DestinationContext = NoIndex;
    friend bool operator==(const FPolicyExit&, const FPolicyExit&) = default;
    friend bool operator<(const FPolicyExit& A, const FPolicyExit& B)
    { return std::tie(A.Window, A.DestinationContext) < std::tie(B.Window, B.DestinationContext); }
};

struct FPolicyContext
{
    FComponentKey Component;
    std::uint16_t RepresentativeCell = NoCell;
    double Potential = Infinity;
    std::uint32_t Rank = NoIndex;
    std::vector<FPolicyExit> Exits;
    std::vector<std::uint16_t> TerminalCells;
};

struct FPolicy
{
    // Persistent anchors plus transient goal nodes, canonical by full key.
    // These raw potentials are estimates. Canonical minima below certify only
    // progress and must not be substituted into raw attachment estimates.
    std::vector<FAnchorKey> RawNodes;
    std::vector<double> RawPotentials;
    std::vector<std::uint32_t> RawToContext;
    // Contexts canonicalize identical complete terminal/physical-exit vectors.
    // Graph-node indices are NOT route-stage/context indices.
    std::vector<FPolicyContext> Contexts;
    std::vector<std::uint32_t> BuildOrder; // finite contexts, downstream first.
};

struct FStatus
{
    bool bOk = false, bCancelled = false;
    std::string Error;
    explicit operator bool() const { return bOk; }
};
}
