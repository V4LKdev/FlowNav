#pragma once

#include "CoreMinimal.h"
#include "MassEntityTypes.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationMassFragments.generated.h"

class AFlowNavigationGoal;
class AFlowNavigationMassGroup;
class FFlowNavigationFieldSnapshot;
struct FFlowNavigationChunkReadContext;

USTRUCT()
struct FLOWNAVIGATIONMASS_API FFlowNavigationMassMovementFragment : public FMassFragment
{
    GENERATED_BODY()
    int64 Generation = 0;
    int32 RecoveryCell = INDEX_NONE;
    EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
    float OrcaQuietSeconds = 0;
    float CrowdProgressDistanceCm = -1.f;
    float CrowdPathSinceProgressCm = 0.f;
    bool bBrakingAtOccupiedGoal = false;
    // Runtime-observed formation state. Rank persists across ordinary retargets.
    FGuid FormationId;
    int32 FormationRank = INDEX_NONE;
    int32 FormationColumns = 0;
    FVector2D FormationSlot = FVector2D::ZeroVector;
    FVector2D FormationTerminalSlot = FVector2D::ZeroVector;
    FVector2D FormationFacing = FVector2D::ZeroVector;
    float FormationQuietSeconds = 0.f;
    bool bFormationParked = false;
    // Dormant in dense mode. In chunked mode this state belongs to the entity,
    // never the shared group, so one accepted crossing cannot advance peers.
    bool bHasRouteStage = false;
    FFlowNavigationTileCoord CurrentTile;
    FFlowNavigationTileCoord ImminentTile;
    int64 RouteStageId = 0;
    int64 RouteContextId = 0;
    int64 FieldPublication = 0;
    int64 ImminentStageId = 0;
};

// One native shared fragment per group, never a request/field per entity.
// Mutable state is game-thread-only and excluded from the initial sharing hash.
USTRUCT()
struct FLOWNAVIGATIONMASS_API FFlowNavigationMassGroupFragment : public FMassSharedFragment
{
    GENERATED_BODY()
    UPROPERTY() FGuid GroupId;
    UPROPERTY() TWeakObjectPtr<AFlowNavigationMassGroup> Owner;
    UPROPERTY() TWeakObjectPtr<AFlowNavigationGoal> Goal;
    UPROPERTY() float SpeedCmPerSecond = 200;
    UPROPERTY() double GroundOffsetCm = 50;
    UPROPERTY() int32 TrafficGroup = 0;
    UPROPERTY() double AgentRadiusCm = 0;
    UPROPERTY() FGuid AvoidanceDomainGuid;

    FFlowNavigationRequestHandle Handle;
    TSharedPtr<const FFlowNavigationFieldSnapshot> Field;
    uint64 LastFrame = MAX_uint64;
    int64 Generation = 0;
    EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
    FVector InitialGoalPosition = FVector::ZeroVector;

    // Chunked mode is enabled by the Runtime request binding. The default is
    // deliberately false so existing groups retain the dense path unchanged.
    bool bChunked = false;
    bool bHierarchical = false;
    uint64 ChunkReadFrame = MAX_uint64;
    uint64 ChunkPinFrame = MAX_uint64;
    uint64 RouteGeneration = 0;
    TSharedPtr<const FFlowNavigationChunkReadContext> ChunkReadContext;
    TSharedPtr<const FFlowNavigationChunkReadContext> BrakingTerrain;
    double BrakingTerrainUntil = 0;
    static constexpr double BrakingSeconds = .35;
    TArray<FFlowNavigationChunkDemand> ChunkDemands;
};
