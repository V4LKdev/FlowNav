#include "FlowNavigationHierarchy.h"
#include "Core/FlowNavigationHierarchyAlgorithms.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationChunkData.h"

namespace UE::FlowNavigation::Hierarchy
{
static_assert(ModelVersion == FlowNavigationHierarchySchemaVersion,
    "Hierarchy model and persisted UObject schema must advance together.");
namespace
{
FStatus PreparedInput(const FFlowNavigationPreparedDomain& Domain, FTileKey Tile,
    const uint16 LocalMinX, const uint16 LocalMinY, FTileInput& Input)
{
    FString Error;
    if (!ValidateFlowNavigationDomain(Domain, Error))
        return {false, false, TCHAR_TO_UTF8(*Error)};
    if (LocalMinX >= TileSide || LocalMinY >= TileSide || Domain.Width <= 0 || Domain.Height <= 0
        || Domain.Width > TileSide - LocalMinX || Domain.Height > TileSide - LocalMinY)
        return {false, false, "Prepared tile is outside fixed 64-cell ownership."};
    Input.Tile = Tile;
    Input.MinX = LocalMinX; Input.MinY = LocalMinY;
    Input.Width = uint16(Domain.Width); Input.Height = uint16(Domain.Height);
    Input.CellSizeMetres = Domain.CellSizeCm / 100.;
    Input.MaximumSlopeDegrees = Domain.Profile.MaxSlopeDegrees;
    Input.Blocked.assign(TileSide * TileSide, 1);
    Input.Slowness.assign(TileSide * TileSide, 1.);
    Input.Heights.assign(TileSide * TileSide, 0.);
    for (int32 Y = 0; Y < Domain.Height; ++Y)
        for (int32 X = 0; X < Domain.Width; ++X)
        {
            const int32 Source = Y * Domain.Width + X;
            const int32 Destination = (Y + LocalMinY) * TileSide + X + LocalMinX;
            Input.Blocked[Destination] = Domain.Blocked[Source];
            Input.Heights[Destination] = (Domain.OriginCm.Z + Domain.GroundHeightCm[Source]) / 100.;
        }
    return {true, false, {}};
}
}

FStatus PrepareTile(const FFlowNavigationPreparedDomain& Domain, FTileKey Tile,
    const uint16 LocalMinX, const uint16 LocalMinY, FTileTopology& Output,
    const std::stop_token Stop)
{
    FTileInput Input;
    if (auto Status = PreparedInput(Domain, Tile, LocalMinX, LocalMinY, Input); !Status) return Status;
    return BuildTile(Input, Output, Stop);
}

FStatus PrepareAnchorSets(const std::span<const FTileSummary> Tiles,
    std::vector<FTileAnchorSet>& Output, const FLimits& Limits, const std::stop_token Stop)
{ return SelectPortalAnchors(Tiles, Output, Limits, Stop); }

FStatus PrepareAnchoredTile(const FFlowNavigationPreparedDomain& Domain, FTileKey Tile,
    const uint16 LocalMinX, const uint16 LocalMinY, const std::span<const FAnchorKey> Anchors,
    FTileTopology& Output, const FLimits& Limits, const std::stop_token Stop)
{
    FTileInput Input;
    if (auto Status = PreparedInput(Domain, Tile, LocalMinX, LocalMinY, Input); !Status) return Status;
    return BuildAnchoredTile(Input, Anchors, Output, Limits, Stop);
}

FStatus PrepareGoals(const FFlowNavigationPreparedDomain& Domain, const FTileSummary& CurrentSummary,
    const std::span<const uint16> GoalCells, std::vector<FGoal>& Output, const std::stop_token Stop)
{
    FTileInput Input;
    if (auto Status = PreparedInput(Domain, CurrentSummary.Tile, CurrentSummary.MinX, CurrentSummary.MinY, Input); !Status) return Status;
    return BuildGoals(Input, CurrentSummary, GoalCells, Output, Stop);
}

FStatus PrepareGraph(const std::span<const FTileSummary> Tiles, FGraph& Output,
    const FLimits& Limits, const std::stop_token Stop)
{ return BuildGraph(Tiles, Output, Limits, Stop); }

FStatus PreparePolicy(const FGraph& Graph, const std::span<const FGoal> Goals,
    FPolicy& Output, const std::stop_token Stop)
{ return ReversePolicy(Graph, Goals, Output, Stop); }

namespace
{
bool CopyEncoded(FStatus Status, const std::vector<std::uint8_t>& Bytes, TArray<uint8>& Output, FString& Error)
{
    Error = UTF8_TO_TCHAR(Status.Error.c_str());
    if (!Status || Bytes.size() > size_t(MAX_int32)) return false;
    TArray<uint8> Candidate;
    Candidate.Append(Bytes.data(), int32(Bytes.size()));
    Output = MoveTemp(Candidate);
    return true;
}
}

bool SerializeTileTopology(const FTileTopology& Tile, TArray<uint8>& Output, FString& Error)
{
    std::vector<std::uint8_t> Bytes;
    const FStatus Status = EncodeTile(Tile, Bytes);
    return CopyEncoded(Status, Bytes, Output, Error);
}

bool DeserializeTileTopology(const TConstArrayView<uint8> Bytes, FTileTopology& Output, FString& Error)
{
    const FStatus Status = DecodeTile({Bytes.GetData(), size_t(Bytes.Num())}, Output);
    Error = UTF8_TO_TCHAR(Status.Error.c_str());
    return Status.bOk;
}

bool SerializeCoarseTopology(const FGraph& Graph, TArray<uint8>& Output, FString& Error)
{
    std::vector<std::uint8_t> Bytes;
    const FStatus Status = EncodeGraph(Graph, Bytes);
    return CopyEncoded(Status, Bytes, Output, Error);
}

bool DeserializeCoarseTopology(const TConstArrayView<uint8> Bytes, FGraph& Output, FString& Error)
{
    const FStatus Status = DecodeGraph({Bytes.GetData(), size_t(Bytes.Num())}, Output);
    Error = UTF8_TO_TCHAR(Status.Error.c_str());
    return Status.bOk;
}
}
