#include "FlowNavigationTileDebug.h"

namespace
{
FFlowNavigationTileDiagnosticsProvider Provider;
}

FFlowNavigationTileDiagnosticsProvider& GetFlowNavigationTileDiagnosticsProvider()
{
    return Provider;
}

bool FFlowNavigationTileDiagnosticsSnapshot::Validate(FString& Error) const
{
    Error.Reset();
    if (Revision == 0 || !FMath::IsFinite(IntegrationMinSeconds)
        || !FMath::IsFinite(IntegrationMaxSeconds) || IntegrationMinSeconds < 0
        || IntegrationMaxSeconds < IntegrationMinSeconds || Tiles.Num() > 8 || OmittedTiles < 0)
    { Error = TEXT("Tile diagnostic revision, shared integration range or count is invalid."); return false; }
    for (const FFlowNavigationTileDiagnostic& Tile : Tiles)
    {
        const auto Finite = [](const FVector& P)
        { return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && FMath::IsFinite(P.Z); };
        if (!Tile.DomainGuid.IsValid() || !Tile.WorldBounds.IsValid
            || !Finite(Tile.WorldBounds.Min) || !Finite(Tile.WorldBounds.Max)
            || Tile.WorldBounds.GetSize().X <= 0 || Tile.WorldBounds.GetSize().Y <= 0
            || Tile.CertifiedExitWorldPositions.Num() > 256
            || Tile.CrossingWindows.Num() > 512 || (Tile.CrossingWindows.Num() & 1)
            || Tile.PolicyEdges.Num() > 512 || (Tile.PolicyEdges.Num() & 1))
        { Error = TEXT("Tile diagnostic identity, bounds or exits are invalid."); return false; }
        if (Tile.bHasPolicyNode && (!Finite(Tile.PolicyNode) || !FMath::IsFinite(Tile.PolicyPotentialSeconds)
            || Tile.PolicyPotentialSeconds < 0 || Tile.MergedAnchorCount == 0))
        { Error = TEXT("Tile diagnostic policy context is invalid."); return false; }
        if (Tile.bHasRouteCostReference && (!Finite(Tile.RouteReferencePosition)
            || !Tile.WorldBounds.IsInsideOrOn(Tile.RouteReferencePosition)
            || !FMath::IsFinite(Tile.ReferenceRouteCostSeconds) || Tile.ReferenceRouteCostSeconds <= 0
            || !FMath::IsFinite(Tile.EstimatedRouteCostSeconds) || Tile.EstimatedRouteCostSeconds <= 0
            || !FMath::IsFinite(Tile.EstimatedRouteCostSeconds / Tile.ReferenceRouteCostSeconds)))
        { Error = TEXT("Tile diagnostic route reference is invalid."); return false; }
        for (const auto* Points : {&Tile.CertifiedExitWorldPositions, &Tile.CrossingWindows, &Tile.PolicyEdges})
        for (const FVector& Exit : *Points)
            if (!Finite(Exit))
            { Error = TEXT("Tile diagnostic contains a nonfinite certified exit."); return false; }
    }
    return true;
}
