#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationChunkRuntime.h"
#include "FlowNavigationRequestTypes.h"
#include "Templates/SharedPointer.h"

enum class EFlowNavigationChunkAdmission : uint8;

namespace UE::FlowNavigation::Crowd { struct FOrcaAgent; }
class AFlowNavigationBoundsVolume;
class UFlowNavigationRequestSubsystem;
struct FFlowNavigationPreparedDomain;
struct FFlowNavigationChunkReadContext;
struct FFlowNavigationChunkDiagnostics;

// Private hierarchy-v2 implementation. All UObject access and publication are
// owner-thread operations. Worker inputs and read contexts are owned values.
class FFlowNavigationHierarchicalManager : public TSharedFromThis<FFlowNavigationHierarchicalManager>
{
public:
    FFlowNavigationHierarchicalManager(UFlowNavigationRequestSubsystem& Owner,
        UE::FlowNavigation::Chunked::FMemoryLedger& Ledger,
        UE::FlowNavigation::Chunked::FFieldAdmissionQueue& Admission, TUniqueFunction<void()> OnCompletion);
    ~FFlowNavigationHierarchicalManager();
    EFlowNavigationChunkAdmission CreateOrUpdate(int64 Id, int64 Revision, AFlowNavigationBoundsVolume& Bounds,
        const TArray<FVector>& Goals, FString& Error, FVector2D HalfFront = FVector2D::ZeroVector);
    bool Contains(int64 Id) const;
    void Cancel(int64 Id, bool Release, bool Replacing = false);
    void ObserveMovingBodies(FGuid Domain, TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta);
    void SubmitDemand(int64 Id, TConstArrayView<FFlowNavigationChunkDemand> Demands);
    void SubmitPositions(int64 Id, TConstArrayView<FVector> Positions);
    void SetFollowerTiles(int64 Id, uint32 Consumer, TConstArrayView<FFlowNavigationTileCoord> Tiles);
    void SubmitRegion(int64 Id, const FBox& Bounds, uint64 Consumer = 0, bool bRequireGuidance = false);
    void ReleaseRegion(int64 Id, uint64 Consumer = 0);
    TSharedPtr<const FFlowNavigationChunkReadContext> PinReadContext(int64 Id, bool bCache = true) const;
    TSharedPtr<const FFlowNavigationPreparedDomain> PinSpawnTerrain(int64 Id, FVector Position) const;
    TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> PinSpawnTerrains(int64 Id, const FBox& Bounds, uint64 Consumer = 0) const;
    EFlowNavigationRequestState RequestState(int64 Id, FString& Status, int32* GoalCells = nullptr) const;
    bool Tick(bool CompletionOnly = false); // Returns a semantic/readiness change. Facade broadcasts once.
    void Dispatch(const UE::FlowNavigation::Chunked::FFieldDemand& Demand);
    bool HasWorkerCapacity() const;
    bool HasWork() const;
    void Stop();
    FFlowNavigationChunkDiagnostics Diagnostics() const;
    uint64 MemoryExcess() const;
private:
    struct FImpl;
    TUniquePtr<FImpl> Impl;
};
