#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationRequestTypes.h"
class UFlowNavigationRequestSubsystem;

// Immutable historical view for debug/data consumers. Acquire/release on the game
// thread, matching prepared-domain pins. PinField without bAllowStale checks
// live validity at capture. SampleAt reads this publication without re-pinning.
// No core types, UObjects or borrowed result arrays cross this public boundary.
class FLOWNAVIGATIONRUNTIME_API FFlowNavigationFieldSnapshot
{
public:
    ~FFlowNavigationFieldSnapshot();
    FFlowNavigationFieldSnapshot(const FFlowNavigationFieldSnapshot&) = delete;
    FFlowNavigationFieldSnapshot& operator=(const FFlowNavigationFieldSnapshot&) = delete;
    const TSharedPtr<const FFlowNavigationPreparedDomain>& GetDomain() const;
    int64 GetRevision() const;
    int32 NumCells() const;
    FFlowNavigationSample GetCell(int32 Cell) const;
    FFlowNavigationSample SampleAt(const FVector& WorldPosition) const;
    /** Terrain-only reference from the same immutable request publication. */
    FFlowNavigationSample SampleTerrainBaseline(const FVector& WorldPosition) const;
    /** Validate a local formation maneuver of at most a quarter cell, including
     * departure from a terminal cell. OutPosition is on the prepared surface. */
    bool TryFormationStep(FVector Position, FVector2D Offset, FVector& OutPosition,
        FFlowNavigationSample& OutSample) const;
    /** Straight, profile-certified terrain corridor of at most 64 cells. As with
     * SampleAt, the caller must pin a current publication for live movement. */
    /** Immutable world bounds of the active hard exclusions in this publication. */
    TConstArrayView<FBox2D> GetFormationExclusionBounds() const;
    bool IsFormationSegmentClear(FVector From, FVector To) const;
    EFlowFormationCorridor TestFormationCorridor(FVector From, FVector To, bool bBaseCostOnly = false) const;
    // Includes live exclusions composed into this immutable field publication.
    bool IsCellBlocked(int32 Cell) const;
    // Isotropic causal predecessor for bounded movement recovery, INDEX_NONE if absent.
    int32 GetCausalParentCell(int32 Cell) const;
private:
    struct FImpl;
    explicit FFlowNavigationFieldSnapshot(TUniquePtr<FImpl> InImpl);
    TUniquePtr<FImpl> Impl;
    friend class UFlowNavigationRequestSubsystem;
};

struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationRequestView
{
    FFlowNavigationRequestHandle Handle;
    FGuid DomainGuid;
    FFlowNavigationRequestInfo Info;
    TSharedPtr<const FFlowNavigationFieldSnapshot> Field; // May be historical. Inspect Info.State.
};
