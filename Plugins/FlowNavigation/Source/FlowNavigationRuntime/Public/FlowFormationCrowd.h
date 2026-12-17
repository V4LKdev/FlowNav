#pragma once

#include "FlowFormationSubsystem.h"

namespace RVO { class RVOSimulator; }
struct FFlowNavigationChunkReadContext;
class FFlowNavigationFieldSnapshot;
class UFlowNavigationRequestSubsystem;

namespace UE::FlowNavigation::Crowd
{
struct FOrcaAgent;
struct FPassageTraffic;

/** Frame-owned, allocated only for members with a formation order. */
struct FFormationBody
{
    const FFlowFormationOrder* Order = nullptr;
    FGuid PreviousId;
    const UObject* RecoveryCohort = nullptr;
    FName RecoveryRole;
    int32 Rank = INDEX_NONE;
    int32 Columns = 0;
    FVector2D Slot = FVector2D::ZeroVector;
    FVector2D Terminal = FVector2D::ZeroVector;
    FVector2D Facing = FVector2D::ZeroVector;
    FVector2D FileHeadwayDirection = FVector2D::ZeroVector;
    float FileHeadwaySpeed = MAX_flt;
    float QuietSeconds = 0.f;
    float CrossingClearance = 0.f;
    bool bParked = false;
    bool bTerminal = false;
    bool bCrossingTraffic = false;
    bool bNearbyForeignBody = false;
#if WITH_DEV_AUTOMATION_TESTS
    // Recorded behaviour of the retired held-formation reference controller.
    bool bYielding = false;
    bool bFootprintBlocked = false;
#endif
};

/** Per-order working state owned by the shared crowd steering scene. */
struct FMovingFormation
{
    TArray<FVector2D> Layout;
    TBitArray<> ExchangedRanks;
    FVector2D Anchor = FVector2D::ZeroVector;
    FVector2D Facing = FVector2D::ZeroVector;
    FVector2D FinalFacing = FVector2D::ZeroVector;
    FVector2D RequestedDestination = FVector2D::ZeroVector;
    FVector2D Destination = FVector2D::ZeroVector;
    double Pitch = 0.;
    double LandingDelay = 0.;
    EFlowFormationLanding Landing = EFlowFormationLanding::AwaitingTerrain;
    int64 Revision = 0;
    EFlowFormationShape Shape = EFlowFormationShape::Loose;
    int32 Width = 0;
    bool bHasHeldRoster = false;
    bool bHasAssembled = false;
    bool bRecoveredAfterTraffic = false;
    bool bSeen = false;
};

class FLOWNAVIGATIONRUNTIME_API FFormationSteering
{
public:
    void BeginFrame();
    void Apply(TArray<FOrcaAgent>& Agents, double Delta);
    void ApplyPassageTraffic(FGuid Domain, TArray<FOrcaAgent>& Agents, double Delta, UFlowNavigationRequestSubsystem& Requests);
    void EndFrame();
    bool IsEmpty() const { return Poses.IsEmpty() && PassageDomains.IsEmpty(); }

private:
    TMap<FGuid, FMovingFormation> Poses;
    TMap<FGuid, TSharedPtr<FPassageTraffic>> PassageDomains;
    TSet<FGuid> ObservedPassageDomains;
    int32 PassageSearchWork=0;
};

struct FOrcaRouteCursor
{
    FFlowNavigationTileCoord Tile, NextTile;
    int64 Stage = 0, Context = 0, Publication = 0, NextStage = 0;
    explicit FOrcaRouteCursor(const FFlowNavigationSample& S)
        : Tile(S.Tile), NextTile(S.Continuation.bAvailable ? S.Continuation.DestinationTile : S.Tile),
          Stage(S.RouteStageId), Context(S.RouteContextId), Publication(S.FieldPublication),
          NextStage(S.Continuation.bAvailable ? S.Continuation.DestinationStageId : 0) {}
    FOrcaRouteCursor() = default;
};
struct FOrcaAgent
{
    uint64 BodyId = 0;
    int32 TrafficGroup = 0;
    FFormationBody* Formation = nullptr;
    TOptional<FFlowNavigationChunkDemand> MissingCrossing;
    FFlowNavigationRequestHandle GoalHandle;
    const FFlowNavigationFieldSnapshot* Field = nullptr;
    const FFlowNavigationChunkReadContext* ChunkRead = nullptr;
    const FFlowNavigationChunkReadContext* BrakingTerrain = nullptr;
    FOrcaRouteCursor SourceCursor, EndCursor;
    FBox2D VelocityBounds{ForceInit};
    EFlowNavigationSampleStatus EndStatus = EFlowNavigationSampleStatus::Unavailable;
    FVector Start = FVector::ZeroVector;
    FVector End = FVector::ZeroVector;
    FVector Destination = FVector::ZeroVector;
    FVector2D Velocity = FVector2D::ZeroVector;
    FVector2D Preferred = FVector2D::ZeroVector;
    FVector2D FieldVelocity = FVector2D::ZeroVector;
    FVector2D IngressDirection = FVector2D::ZeroVector;
    double Radius = 0;
    double MaxSpeed = 0;
    double TrafficSpeed = 0;
    int8 PassingSide = 0;
    double IngressAllowance = 0;
    double GroundOffset = 0;
    int32 RecoveryCell = INDEX_NONE;
    float QuietSeconds = 0;
    float CrowdProgressDistanceCm = -1.f;
    float CrowdPathSinceProgressCm = 0.f;
    float TurnRate = 0;
    bool bCanSettle = false;
    bool bBrakingAtOccupiedGoal = false;
    bool bPassArrivedBodies = false;
    bool bTrafficControlled = false;
    /** A current order in the optional Mass doorway controller. GoalHandle identifies the navigation request. */
    bool bHasOrder = false;
    bool bWaitingForDoor = false;
    bool bUsingPassage = false;
    bool bGuardRejected = false;
    bool bExternallyCommitted = false;
    bool bShortened = false;
    EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
};

inline constexpr double BrakingSeconds = .35;
inline constexpr double WallHorizon = .18;
inline constexpr float OrcaTimeHorizon = .5f;

#if WITH_DEV_AUTOMATION_TESTS
struct FOrcaStepTrace
{
    FVector2D ChosenVelocity = FVector2D::ZeroVector;
    FVector2D PostTerrainVelocity = FVector2D::ZeroVector;
    bool bTerrainRejected = false;
};
DECLARE_MULTICAST_DELEGATE_ThreeParams(FOrcaStepTraceEvent, const TArray<FOrcaAgent>&, const TArray<FOrcaStepTrace>&, double);
FLOWNAVIGATIONRUNTIME_API FOrcaStepTraceEvent& OnOrcaStepForTests();
#endif

FLOWNAVIGATIONRUNTIME_API void SolveOrca(TArray<FOrcaAgent>& Agents, double Delta, TSharedPtr<RVO::RVOSimulator>& Cache,
    TFunctionRef<void(TArray<FOrcaAgent>&)> Preflight = [](TArray<FOrcaAgent>&) {});
FLOWNAVIGATIONRUNTIME_API void ReconcileExecutedSweeps(TArray<FOrcaAgent>& Agents);
FLOWNAVIGATIONRUNTIME_API void SteerOrcaForTraffic(FOrcaAgent& Agent, const FVector2D& Offset, double Delta);
FLOWNAVIGATIONRUNTIME_API int8 ChoosePassingSide(const FOrcaAgent& Agent, const FVector2D& Heading);
FLOWNAVIGATIONRUNTIME_API bool ClearDenseMotion(const FOrcaAgent& Agent, FVector2D Offset, FVector2D* Accepted = nullptr);
void FinishFormationStep(FOrcaAgent& Agent, double Delta);
}
