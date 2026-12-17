#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationRequestTypes.generated.h"
class UFlowNavigationRequestSubsystem;

USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationRequestHandle
{
    GENERATED_BODY()
public:
    // Structural validity only. The owning world's subsystem checks liveness.
    bool IsValid() const { return WorldId.IsValid() && Id > 0; }
    friend bool operator==(const FFlowNavigationRequestHandle& A, const FFlowNavigationRequestHandle& B)
    { return A.WorldId == B.WorldId && A.Id == B.Id; }
    friend uint32 GetTypeHash(const FFlowNavigationRequestHandle& H)
    { return HashCombine(GetTypeHash(H.WorldId), GetTypeHash(H.Id)); }
private:
    UPROPERTY() FGuid WorldId;
    UPROPERTY() int64 Id = 0;
    friend class UFlowNavigationRequestSubsystem;
};

UENUM(BlueprintType)
enum class EFlowNavigationRequestState : uint8
{ Invalid, Pending, Ready, InvalidGoal, StaleDomain, StaleRequest, Failed, Cancelled };

UENUM(BlueprintType)
enum class EFlowNavigationSampleStatus : uint8
{
    Unavailable, Pending, Guidance, Arrived, Blocked, Unreachable, Outside,
    InvalidGoal, StaleDomain, StaleRequest, Failed, Cancelled,
    // Additive chunked-mode states. Existing values above intentionally retain
    // their ordinals for saved Blueprint and dense-path compatibility.
    ContinuationAvailable,
    WaitingTerrainChunk,
    WaitingLocalField,
    WaitingDownstreamDependency,
    UnavailableCoverage,
    WaitingForBudget,
    WaitingCoarsePolicy
};

// Stable signed tile address. Chunked domains use mathematical floor division,
// so negative coordinates are ordinary addresses rather than sentinel values.
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationTileCoord
{
    GENERATED_BODY()
    FFlowNavigationTileCoord() = default;
    FFlowNavigationTileCoord(int64 InX, int64 InY) : X(InX), Y(InY) {}
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 X = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 Y = 0;
    friend bool operator==(const FFlowNavigationTileCoord& A, const FFlowNavigationTileCoord& B)
    { return A.X == B.X && A.Y == B.Y; }
    friend uint32 GetTypeHash(const FFlowNavigationTileCoord& Value)
    { return HashCombine(GetTypeHash(Value.X), GetTypeHash(Value.Y)); }
};

// A continuation is a proposed certified crossing, not permission to teleport.
// Consumers must revalidate every identity and physical condition before moving.
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationContinuationAction
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") bool bAvailable = false;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 ActionId = 0;
    // Stable manager-owned cohort/route context. Tile and stage are not enough
    // to identify a plan when several cohorts share a suffix tile.
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 RouteContextId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 DomainGeneration = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 GridGeneration = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 ObjectiveGeneration = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 InfluenceGeneration = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 RouteGeneration = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 SourceStageId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 DestinationStageId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FFlowNavigationTileCoord SourceTile;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FFlowNavigationTileCoord DestinationTile;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 SourceCell = INDEX_NONE;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 DestinationCell = INDEX_NONE;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 SourceTerrainPublication = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 DestinationTerrainPublication = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 DownstreamFieldPublication = 0;
    // Centre of the paired destination cell for inspection. Any supported crossing of its shared face is admissible.
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FVector DestinationWorldPosition = FVector::ZeroVector;
};

// Aggregated simulation demand. It is deliberately not a designer setting and
// carries no cache key, asset reference, job, or worker policy.
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkDemand
{
    FFlowNavigationChunkDemand() = default;
    FFlowNavigationChunkDemand(FFlowNavigationTileCoord InTile, int64 InStageId, bool bInImminentCrossing)
        : Tile(InTile), StageId(InStageId), bImminentCrossing(bInImminentCrossing) {}
    FFlowNavigationTileCoord Tile;
    int64 StageId = 0;
    bool bImminentCrossing = false;
    friend bool operator==(const FFlowNavigationChunkDemand& A, const FFlowNavigationChunkDemand& B)
    { return A.Tile == B.Tile && A.StageId == B.StageId && A.bImminentCrossing == B.bImminentCrossing; }
    friend uint32 GetTypeHash(const FFlowNavigationChunkDemand& Demand)
    { return HashCombine(HashCombine(GetTypeHash(Demand.Tile), GetTypeHash(Demand.StageId)), GetTypeHash(Demand.bImminentCrossing)); }
};

USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationRequestInfo
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") EFlowNavigationRequestState State = EFlowNavigationRequestState::Invalid;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FString Status = TEXT("Unavailable");
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 Revision = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 GoalCells = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 ReachableCells = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 UnreachableCells = 0;
};

// Guidance is a preference in prepared XY space, not a movement/sweep certificate.
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationSample
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
    // Local field heading for Guidance, or the outgoing face normal for a ready partition crossing.
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FVector Direction = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") bool bHasTravelTime = false;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") double TravelTimeSeconds = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 Cell = INDEX_NONE;
    // Zero/default for dense samples. Chunked samples identify exactly which
    // route stage and immutable publication produced the answer.
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FFlowNavigationTileCoord Tile;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 RouteStageId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 RouteContextId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int64 FieldPublication = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FFlowNavigationContinuationAction Continuation;
};

/** Result of an advisory terrain corridor probe. Missing publications remain unknown. */
enum class EFlowFormationCorridor : uint8 { Clear, Closed, Unknown };
