#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationRequestTypes.h"
#include <memory>

class FFlowNavigationHierarchicalManager;
struct FFlowNavigationChunkInspection;

/** Immutable simulation view pinned once per group/frame. Simulation queries read plain data
 *  without allocating, accessing UObjects, performing I/O or submitting work. */
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkReadContext
{
    FFlowNavigationSample Sample(FVector Position, int64 StageId = 0, int64 RouteContextId = 0) const;
    /** Terrain-only reference from this same pinned request and revision, for comparing traffic guidance. */
    FFlowNavigationSample SampleTerrainBaseline(FVector Position, int64 StageId = 0, int64 RouteContextId = 0) const;
    /** Nearest certified tile face touched by the current body's disc, when one exists. */
    TOptional<FFlowNavigationTileCoord> GetFootprintNeighbor(FVector Position, double RadiusCm) const;
    // Consumes at most MaximumDistanceCm horizontally, preserving lateral position at a tile face.
    // OutSample names the destination stage only after a legal
    // physical crossing. A false return preserves Position and reports readiness.
    bool TryAdvance(FVector Position, double MaximumDistanceCm, int64 StageId,
        int64 RouteContextId, FVector& OutPosition, FFlowNavigationSample& OutSample) const;
    /** Validate one horizontal displacement against the pinned route, stamped terrain
     *  and certified crossing. The maximum step length is one quarter cell. */
    bool TrySteeredStep(FVector Position, FVector2D Offset, int64 StageId,
        int64 RouteContextId, FVector& OutPosition, FFlowNavigationSample& OutSample) const;
    /** Accept a local squad maneuver, including motion away from an arrived cell.
     * Each endpoint must have current reachable guidance. A tile change requires the
     * directed physical crossing in this policy's stamped terrain and a destination
     * cursor. Maximum displacement is one quarter cell. OutPosition is ground height.
     * A missing adjacent tile or field is reported for the movement owner's sparse demand. */
    bool TryFormationStep(FVector Position, FVector2D Offset, int64 StageId,
        int64 RouteContextId, FVector& OutPosition, FFlowNavigationSample& OutSample,
        TOptional<FFlowNavigationChunkDemand>* MissingCrossing = nullptr) const;
    /** Straight, profile-certified corridor over at most 64 cells of horizontal distance.
     * Returns false for unavailable guidance/terrain. Reads resident data only. */
    /** Immutable world bounds of the active hard exclusions in this publication. */
    TConstArrayView<FBox2D> GetFormationExclusionBounds() const;
    bool IsFormationSegmentClear(FVector From, FVector To) const;
    EFlowFormationCorridor TestFormationCorridor(FVector From, FVector To, bool bBaseCostOnly = false) const;
    /** True when every local segment within this single-tile rectangle lies on the same
     * reachable, continuous, slope-certified surface. False leaves individual rays available. */
    bool IsFormationPatchClear(const FBox2D& Bounds) const;
    /** Validate residual movement while a replacement route is pending. Previous supplies physical
     *  terrain from the same bake. Current exclusions take effect immediately. No route cursor is advanced. */
    bool TryBrakingStep(const FFlowNavigationChunkReadContext& Previous, FVector Position,
        FVector2D Offset, FVector& OutPosition) const;
    /** Heading of the resident field beyond this certified face. Returns zero when no heading is available. */
    FVector2D GetContinuationHeading(const FFlowNavigationSample& Sample) const;
    /** Advisory XY velocity limits at the four adjacent terrain or closed tile edges.
     *  Use physical crossings for TryFormationStep and policy-selected crossings for TrySteeredStep. */
    FBox2D GetSteeringVelocityBounds(FVector Position, const FFlowNavigationSample& Sample,
        double MaxSpeed, double HorizonSeconds, bool bAllowPhysicalCrossings = false) const;
    bool IsCurrent() const;
    double GetCellSizeCm() const;
    /** World XY center on the authoritative terrain lattice, without submitting demand. */
    bool GetFormationCellCenter(FVector Position, FVector2D& Out) const;
    /** Classify the resident, profile-eroded centre cell. Unloaded terrain is unknown. */
    EFlowFormationCorridor GetTraversalCell(FVector Position) const;
    bool GetGroundHeight(FVector Position, double& OutHeightCm) const;
    uint64 GetBindingGeneration() const;
    uint64 GetInspectionRevision() const;
    /** Exact identities of the ordered inputs to CopyInspection. Returns INDEX_NONE if the
     * caller-provided space is too small. Contains no simulation pins or UObject pointers. */
    int32 WriteInspectionIdentity(TArrayView<uint64> Out) const;
    // Inspection only. Permitted to allocate owned copies after budget admission.
    // Never called by entity sampling, and never requests missing data.
    bool CopyInspection(int32 MaximumTiles, FFlowNavigationChunkInspection& Out) const;
    bool CopyInspection(int32 MaximumTiles, int32 MaximumCostInCells, FFlowNavigationChunkInspection& Out) const;
private:
    FFlowNavigationSample SampleField(FVector Position, int64 StageId, int64 RouteContextId, bool bTraffic) const;
    bool Advance(FVector Position, double MaximumDistanceCm, const FVector2D* Offset,
        int64 StageId, int64 RouteContextId, FVector& OutPosition, FFlowNavigationSample& OutSample) const;
    struct FImpl;
    explicit FFlowNavigationChunkReadContext(std::shared_ptr<const FImpl> InImpl)
        : Impl(std::move(InImpl)) {}
    std::shared_ptr<const FImpl> Impl;
    friend class FFlowNavigationHierarchicalManager;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FFlowNavigationFormationSeedDemand;
#endif
};
