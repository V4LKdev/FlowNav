#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Templates/PimplPtr.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationChunkRuntime.h"
#include "FlowNavigationRequestSubsystem.generated.h"
namespace UE::FlowNavigation::Crowd { struct FOrcaAgent; }
class AFlowNavigationBoundsVolume;
class AFlowNavigationGoal;
class AFlowNavigationInfluence;
struct FFlowNavigationChunkReadContext;
struct FFlowNavigationChunkInspectionLease;

struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationInfluenceView
{
    FGuid DomainGuid;
    TArray<FVector> Corners;
    bool bEnabled = false;
    bool bExclusion = false;
};

/** Passive, owner-thread diagnostics. Values are copied and never retain terrain, fields, or asset handles. */
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkDiagnostic
{
    FGuid DomainGuid;
    int64 TileX = 0, TileY = 0;
    FBox WorldBounds = FBox(ForceInit);
    EFlowNavigationRequestState State = EFlowNavigationRequestState::Pending;
    uint64 StageId = 0, FieldPublication = 0, TerrainRevision = 0;
    bool bTerrainResident = false, bFieldResident = false;
    uint64 ObjectiveId = 0, PolicyId = 0, InfluenceId = 0;
    bool bInfluenceDirty = false, bWaitingForBudget = false;
    bool bHasPolicyNode = false;
    FVector PolicyNode = FVector::ZeroVector;
    double PolicyPotentialSeconds = 0;
    uint32 MergedAnchorCount = 0;
    TArray<FVector> CertifiedExitWorldPositions;
    TArray<FVector> CrossingWindows;
    TArray<FVector> PolicyEdges;
};

struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkDiagnostics
{
    uint64 Revision = 0;
    double IntegrationMinSeconds = 0, IntegrationMaxSeconds = 1;
    TArray<FFlowNavigationChunkDiagnostic> Tiles;
    uint64 AccountedBytes = 0, BudgetBytes = 0;
    int32 OmittedTiles = 0;
    // Cumulative owner-thread measurements. Never updated by entity sampling.
    uint64 TerrainLoadRequests = 0, TerrainAssetCompletions = 0, TerrainPublications = 0;
    uint64 GraphLoadRequests = 0, GraphPublications = 0, LocalFieldSolveCompletions = 0, LocalFieldReuses = 0;
    uint64 BoundarySolves = 0, BoundaryReuses = 0, BoundaryMaterializations = 0, BatchedDependentFieldSteps = 0;
    uint64 FieldEvictions = 0, TerrainEvictions = 0;
    uint64 ReadViewCacheHits = 0, ReadViewCacheMisses = 0;
    uint64 FieldDemandCacheHits = 0, FieldDemandCacheMisses = 0;
    uint64 BudgetWaitTransitions = 0, ObjectiveRequests = 0, FirstDemandedFieldPublications = 0;
    // Actual worker execution state. Queued/completed futures are not running.
    int32 InFlightChunkLoads = 0, RunningGraphDecodes = 0, RunningCoarsePolicies = 0;
    int32 RunningTerrainDecodes = 0, RunningGraphRebuilds = 0, RunningLocalFields = 0;
};

// Owner-thread API. Jobs use owned immutable portable input and never capture
// this subsystem or an actor. Dense requests have one active solve. Chunked
// objectives share the bounded world scheduler. Queued edits coalesce.
UCLASS()
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationRequestSubsystem : public UTickableWorldSubsystem
{
    GENERATED_BODY()
public:
    UFlowNavigationRequestSubsystem();
    virtual ~UFlowNavigationRequestSubsystem() override;
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;
    virtual bool DoesSupportWorldType(EWorldType::Type WorldType) const override;
    virtual void OnWorldComponentsUpdated(UWorld& World) override;
    virtual void OnWorldBeginPlay(UWorld& World) override;
    virtual void Tick(float DeltaTime) override;
    virtual bool IsTickable() const override;
    virtual bool IsTickableInEditor() const override { return true; }
    virtual bool IsTickableWhenPaused() const override { return true; }
    virtual TStatId GetStatId() const override;

    // World XY positions select whole terminal cells, Z does not affect a field
    // after its bounds are selected. Duplicate goal cells collapse.
    // A valid handle can still have an InvalidGoal/StaleDomain result: inspect
    // Error/GetRequestInfo and ReleaseRequest when its owner no longer needs it.
    UFUNCTION(BlueprintCallable, Category="Flow Navigation")
    FFlowNavigationRequestHandle CreateRequest(AFlowNavigationBoundsVolume* Bounds, const TArray<FVector>& Goals, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation")
    bool UpdateRequestGoals(FFlowNavigationRequestHandle Handle, const TArray<FVector>& Goals, FString& Error);
    // Cancel retains the request record for resubmission. Release invalidates it
    // immediately. Any running worker is cancelled and reaped independently.
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") bool CancelRequest(FFlowNavigationRequestHandle Handle);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") bool ReleaseRequest(FFlowNavigationRequestHandle Handle);
    UFUNCTION(BlueprintPure, Category="Flow Navigation") bool IsRequestValid(FFlowNavigationRequestHandle Handle) const;
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FFlowNavigationRequestInfo GetRequestInfo(FFlowNavigationRequestHandle Handle) const;
    FGuid GetRequestDomainGuid(FFlowNavigationRequestHandle Handle) const;
    TOptional<FFlowNavigationProfileValues> GetRequestProfile(FFlowNavigationRequestHandle Handle) const;
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FFlowNavigationSample SampleRequest(FFlowNavigationRequestHandle Handle, FVector WorldPosition) const;

    // Chunked Mass integration. Demand submission only records aggregate need,
    // entity sampling never initiates asset I/O, allocation, or worker work.
    bool IsChunkedRequest(FFlowNavigationRequestHandle Handle) const;
    bool IsHierarchicalRequest(FFlowNavigationRequestHandle Handle) const;
    TSharedPtr<const FFlowNavigationChunkReadContext> PinChunkReadContext(FFlowNavigationRequestHandle Handle) const;
    // Passive temporary copy source. Never caches a simulation pin or evicts data.
    TSharedPtr<const FFlowNavigationChunkReadContext> PinChunkInspectionContext(FFlowNavigationRequestHandle Handle) const;
    void ObserveMovingBodies(FGuid Domain, TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta);
    void SubmitChunkRegion(FFlowNavigationRequestHandle Handle, const FBox& Bounds, uint64 ConsumerId = 0, bool bRequireGuidance = false) const;
    void ReleaseChunkRegion(FFlowNavigationRequestHandle Handle, uint64 ConsumerId = 0) const;
    // Independent ordinary actors can share a request with the Mass batch. An empty view releases this follower.
    void SetFollowerTiles(FFlowNavigationRequestHandle Handle, uint32 Consumer, TConstArrayView<FFlowNavigationTileCoord> Tiles) const;
    void SubmitChunkDemand(FFlowNavigationRequestHandle Handle, TConstArrayView<FFlowNavigationChunkDemand> Demands) const;
    void SubmitChunkPositions(FFlowNavigationRequestHandle Handle, TConstArrayView<FVector> Positions) const;
    FFlowNavigationSample SampleChunkRequest(FFlowNavigationRequestHandle Handle, FVector WorldPosition,
        int64 RouteStageId, int64 RouteContextId = 0) const;
    bool TryChunkGuidanceStep(FFlowNavigationRequestHandle Handle, int64 RouteStageId, int64 RouteContextId,
        FVector CurrentPosition, FVector Direction, double MaximumDistance, FVector& OutPosition) const;
    bool TryChunkGuidanceStep(FFlowNavigationRequestHandle Handle, int64 RouteStageId,
        FVector CurrentPosition, FVector Direction, double MaximumDistance, FVector& OutPosition) const
    { return TryChunkGuidanceStep(Handle, RouteStageId, 0, CurrentPosition, Direction, MaximumDistance, OutPosition); }
    bool TryCertifiedChunkCrossing(FFlowNavigationRequestHandle Handle,
        const FFlowNavigationContinuationAction& Action, FVector CurrentPosition, FVector& OutPosition, FString& Error) const;
    UE::FlowNavigation::Chunked::FMemorySnapshot GetChunkMemorySnapshot() const;
    // Optional formation routing yields to existing physical navigation demand on pressure.
    TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> ReserveTrafficRoute(uint64 Bytes) const;
    FFlowNavigationChunkDiagnostics GetChunkDiagnostics() const;
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> TryReserveChunkInspection(
        uint64 CpuBytes, uint64 GpuBytes) const;
    TSharedPtr<const FFlowNavigationPreparedDomain> PinChunkSpawnTerrain(
        FFlowNavigationRequestHandle Handle, FVector Position) const;
    TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> PinChunkSpawnTerrains(
        FFlowNavigationRequestHandle Handle, const FBox& Bounds, uint64 ConsumerId = 0) const;

    // Historical pins remain readable after withdrawal. Without bAllowStale,
    // the pin belongs to the ready request/domain at the point of capture.
    TSharedPtr<const FFlowNavigationFieldSnapshot> PinField(FFlowNavigationRequestHandle Handle, bool bAllowStale = false) const;
    TArray<FFlowNavigationRequestView> GetRequestViews() const;
    FSimpleMulticastDelegate OnRequestsChanged;

    bool ApplyInfluence(AFlowNavigationInfluence& Influence, FString& Error);
    void InfluenceChanged(AFlowNavigationBoundsVolume* Domain);
    TArray<FFlowNavigationInfluenceView> GetInfluenceViews() const;

    // Goal lifecycle adapter. No terrain gathering. Auto bounds selection must be
    // unambiguous, otherwise the actor displays a short reason and waits.
    void RegisterGoal(AFlowNavigationGoal& Goal);
    void UnregisterGoal(AFlowNavigationGoal& Goal);
    bool RefreshGoal(AFlowNavigationGoal& Goal, bool bForce = false);
    void InvalidateGoal(AFlowNavigationGoal& Goal);
    /** Fork a shared request on the first independent order. Subsequent orders reuse the owned request. */
    bool MoveIndependentRequest(FFlowNavigationRequestHandle Source, FFlowNavigationRequestHandle& Owned,
        const FVector& Destination, FString& Error, FVector2D HalfFront = FVector2D::ZeroVector);
private:
    FFlowNavigationRequestHandle CreateRequestWithFront(AFlowNavigationBoundsVolume* Bounds,
        const TArray<FVector>& Goals, FString& Error, FVector2D HalfFront, AFlowNavigationGoal* Marker = nullptr);
    friend class AFlowNavigationGoal;
    bool TryMoveGoal(AFlowNavigationGoal& Goal, const FVector& Destination, FString& Error, bool bDenseOnly = false);
    bool TrySetDestination(FFlowNavigationRequestHandle Reference, const FVector& Destination, FString& Error,
        AFlowNavigationGoal* Marker, bool bDenseOnly, FFlowNavigationRequestHandle* Fork,
        FVector2D HalfFront = FVector2D::ZeroVector);
    struct FImpl;
    TPimplPtr<FImpl> Impl;
};
