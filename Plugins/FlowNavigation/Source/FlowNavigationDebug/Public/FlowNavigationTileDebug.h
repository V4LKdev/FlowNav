#pragma once

#include "CoreMinimal.h"

class UWorld;
struct FFlowNavigationChunkInspectionLease;

enum class EFlowNavigationTileReadiness : uint8
{
    Ready, Loading, Waiting, Failed, Stale
};

/** Plain, immutable-at-publication diagnostics. It owns no terrain/field leases. */
struct FLOWNAVIGATIONDEBUG_API FFlowNavigationTileDiagnostic
{
    FGuid DomainGuid;
    int64 TileX = 0, TileY = 0;
    FBox WorldBounds = FBox(ForceInit);
    EFlowNavigationTileReadiness State = EFlowNavigationTileReadiness::Waiting;
    uint64 StageId = 0;
    uint64 FieldPublication = 0;
    uint64 TerrainRevision = 0;
    bool bTerrainResident = false;
    bool bFieldResident = false;
    uint64 ObjectiveId = 0, PolicyId = 0, InfluenceId = 0;
    bool bInfluenceDirty = false, bWaitingForBudget = false;
    bool bHasPolicyNode = false;
    FVector PolicyNode = FVector::ZeroVector;
    double PolicyPotentialSeconds = 0;
    uint32 MergedAnchorCount = 0;
    // Optional detached fixture evidence, never inferred from a context's
    // progress potential or an Eikonal integration value. Both costs must use
    // the same movement model, start and terminal convention. Ordinary worlds
    // have no independent reference and leave this unavailable.
    bool bHasRouteCostReference = false;
    FVector RouteReferencePosition = FVector::ZeroVector;
    double ReferenceRouteCostSeconds = 0;
    double EstimatedRouteCostSeconds = 0;
    TArray<FVector> CertifiedExitWorldPositions;
    TArray<FVector> CrossingWindows;
    TArray<FVector> PolicyEdges;
};

/** One common integration range applies to every tile in this packet. */
struct FLOWNAVIGATIONDEBUG_API FFlowNavigationTileDiagnosticsSnapshot
{
    uint64 Revision = 0;
    double IntegrationMinSeconds = 0;
    double IntegrationMaxSeconds = 1;
    TArray<FFlowNavigationTileDiagnostic> Tiles;
    uint64 AccountedBytes = 0, BudgetBytes = 0;
    int32 OmittedTiles = 0;
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> Accounting;
    bool Validate(FString& Error) const;
};

/**
 * Optional passive bridge. A runtime adapter may bind this to copy its already-
 * resident diagnostics. Implementations must not load, demand, solve or pin.
 */
DECLARE_DELEGATE_RetVal_TwoParams(bool, FFlowNavigationTileDiagnosticsProvider,
    const UWorld&, FFlowNavigationTileDiagnosticsSnapshot&);
FLOWNAVIGATIONDEBUG_API FFlowNavigationTileDiagnosticsProvider& GetFlowNavigationTileDiagnosticsProvider();
