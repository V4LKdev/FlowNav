#pragma once

#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationChunkRuntime.h"
#include "FlowNavigationChunkInput.h"
#include "Templates/SharedPointer.h"

namespace UE::FlowNavigation::Crowd { struct FOrcaAgent; }
class AFlowNavigationBoundsVolume;
class UFlowNavigationRequestSubsystem;
struct FFlowNavigationPreparedDomain;
struct FFlowNavigationChunkDiagnostics;
struct FFlowNavigationChunkReadContext;
struct FFlowNavigationChunkInspectionLease;

enum class EFlowNavigationChunkAdmission : uint8 { Accepted, WaitingForBudget, Invalid };

// Game-thread facade for the experimental chunk path. Asset callbacks only
// copy validated UObject data. Decoding and solving use owned values.
class FFlowNavigationChunkRequestManager : public TSharedFromThis<FFlowNavigationChunkRequestManager>
{
public:
    explicit FFlowNavigationChunkRequestManager(UFlowNavigationRequestSubsystem& InOwner);
    ~FFlowNavigationChunkRequestManager();
    EFlowNavigationChunkAdmission CreateOrUpdate(int64 RequestId, int64 Revision, AFlowNavigationBoundsVolume& Bounds,
        const TArray<FVector>& Goals, FString& Error, FVector2D HalfFront = FVector2D::ZeroVector);
    void Cancel(int64 RequestId, bool bRelease, bool bReplacing = false);
    bool IsChunked(int64 RequestId) const;
    void ObserveMovingBodies(FGuid Domain, TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta);
    void SubmitDemand(int64 RequestId, TConstArrayView<FFlowNavigationChunkDemand> Demands);
    void SubmitPositions(int64 RequestId, TConstArrayView<FVector> Positions);
    void SetFollowerTiles(int64 Id, uint32 Consumer, TConstArrayView<FFlowNavigationTileCoord> Tiles);
    void SubmitRegion(int64 RequestId, const FBox& Bounds, uint64 Consumer = 0, bool bRequireGuidance = false);
    void ReleaseRegion(int64 RequestId, uint64 Consumer = 0);
    TSharedPtr<const FFlowNavigationChunkReadContext> PinReadContext(int64 RequestId, bool bCache = true) const;
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> ReserveInspection(
        uint64 CpuBytes, uint64 GpuBytes);
    FFlowNavigationSample Sample(int64 RequestId, FVector WorldPosition, int64 StageId,
        int64 RouteContextId = 0) const;
    bool TryGuidanceStep(int64 RequestId, int64 StageId, int64 RouteContextId, FVector CurrentPosition,
        FVector Direction, double MaximumDistance, FVector& OutPosition) const;
    bool TryCrossing(int64 RequestId, const FFlowNavigationContinuationAction& Action,
        FVector CurrentPosition, FVector& OutPosition, FString& Error) const;
    TSharedPtr<const FFlowNavigationPreparedDomain> PinSpawnTerrain(int64 RequestId, FVector Position) const;
    TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> PinSpawnTerrains(
        int64 RequestId, const FBox& Bounds, uint64 Consumer = 0) const;
    EFlowNavigationRequestState RequestState(int64 RequestId, FString& Status, int32* GoalCells = nullptr) const;
    void Tick();
    bool HasWork() const;
    void Stop();
    UE::FlowNavigation::Chunked::FMemorySnapshot Memory() const;
    TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> ReserveTrafficRoute(uint64 Bytes);
    TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> ReserveTrafficBytes(uint64 Bytes,UE::FlowNavigation::Chunked::EMemoryCategory Category);
    uint64 AdmissionRevision() const;
    FFlowNavigationChunkDiagnostics Diagnostics() const;
private:
    void ProcessHierarchyCompletions();
    void DispatchAdmitted();
    struct FImpl;
    UE::FlowNavigation::Chunked::FMemoryLedger Ledger;
    UE::FlowNavigation::Chunked::FFieldAdmissionQueue Admission;
    TUniquePtr<FImpl> Impl;
};
