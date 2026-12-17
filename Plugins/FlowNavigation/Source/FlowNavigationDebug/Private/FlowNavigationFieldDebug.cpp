#include "FlowNavigationFieldDebug.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationOverlayData.h"
#include "FlowNavigationChunkInspection.h"

namespace OverlayData = UE::FlowNavigation::OverlayData;

bool UE::FlowNavigation::MakeFieldSnapshot(const FFlowNavigationFieldSnapshot& Field,
    FFlowNavigationDebugSnapshot& Out, FString& Error)
{
    Error.Reset();
    const auto& Domain = Field.GetDomain();
    if (!Domain) { Error = TEXT("Field has no prepared terrain to display."); return false; }
    FFlowNavigationDebugSnapshot Candidate;
    if (!InitializeOverlayTexels(*Domain, Candidate, Error)) return false;
    if (Field.NumCells() != Domain->Blocked.Num())
    { Error = TEXT("Field display cells do not match the prepared terrain."); return false; }
    double MaximumTime = 0;
    for (int32 I = 0; I < Field.NumCells(); ++I)
    {
        const auto Sample = Field.GetCell(I);
        switch (Sample.Status)
        {
        case EFlowNavigationSampleStatus::Guidance:
        case EFlowNavigationSampleStatus::Arrived:
            if (!Sample.bHasTravelTime || !FMath::IsFinite(Sample.TravelTimeSeconds) || Sample.TravelTimeSeconds < 0)
            { Error = TEXT("Field display contains an invalid travel time."); return false; }
            MaximumTime = FMath::Max(MaximumTime, Sample.TravelTimeSeconds);
            break;
        case EFlowNavigationSampleStatus::Blocked:
        case EFlowNavigationSampleStatus::Unreachable: break;
        default: Error = TEXT("Field display contains an incomplete cell."); return false;
        }
    }
    Candidate.bHasField = true;
    for (int32 I = 0; I < Field.NumCells(); ++I)
    {
        const auto Sample = Field.GetCell(I);
        auto Status = OverlayData::EFieldStatus::Guidance;
        FVector2D Direction = FVector2D::ZeroVector;
        if (Sample.Status == EFlowNavigationSampleStatus::Guidance)
        {
            if (!FMath::IsFinite(Sample.Direction.X) || !FMath::IsFinite(Sample.Direction.Y)
                || !FMath::IsFinite(Sample.Direction.Z))
            { Error = TEXT("Field display contains a nonfinite guidance direction."); return false; }
            Direction = FVector2D(Sample.Direction.X, Sample.Direction.Y).GetSafeNormal();
            if (Direction.IsNearlyZero()) { Error = TEXT("Field guidance direction cannot be normalized."); return false; }
        }
        else if (Sample.Status == EFlowNavigationSampleStatus::Arrived) Status = OverlayData::EFieldStatus::Arrived;
        else if (Sample.Status == EFlowNavigationSampleStatus::Blocked) Status = OverlayData::EFieldStatus::Blocked;
        else Status = OverlayData::EFieldStatus::Unreachable;
        auto DomainClass = OverlayData::DomainClass(int32(Candidate.Texels[I].A.GetFloat()));
        // A navigation exclusion changes the current field's occupancy. The
        // immutable bake and its Domain view still describe the base terrain.
        if (Status == OverlayData::EFieldStatus::Blocked && DomainClass == OverlayData::EDomainClass::Free)
            DomainClass = OverlayData::EDomainClass::Blocked;
        const double Cost = Sample.bHasTravelTime && MaximumTime > 0
            ? FMath::Clamp(Sample.TravelTimeSeconds / MaximumTime, 0.0, 1.0) : 0;
        Candidate.Texels[I] = FFloat16Color(FLinearColor(float(Cost), float(Direction.X), float(Direction.Y),
            float(OverlayData::PackFlags(DomainClass, Status))));
    }
    if (!Candidate.Validate(Error)) return false;
    Out = MoveTemp(Candidate);
    return true;
}

bool UE::FlowNavigation::MakeChunkFieldSnapshot(const FFlowNavigationChunkInspectionTile& Tile,
    const double IntegrationMaxSeconds, FFlowNavigationDebugSnapshot& Out, FString& Error)
{
    Error.Reset();
    if (!FMath::IsFinite(IntegrationMaxSeconds) || IntegrationMaxSeconds <= 0
        || Tile.Cells.Num() != Tile.Terrain.Blocked.Num())
    { Error = TEXT("Resident inspection cells or shared integration scale are invalid."); return false; }
    FFlowNavigationDebugSnapshot Candidate;
    if (!InitializeOverlayTexels(Tile.Terrain, Candidate, Error)) return false;
    Candidate.bHasField = true; Candidate.bPartialField = true;
    for (int32 I = 0; I < Tile.Cells.Num(); ++I)
    {
        const auto& Sample = Tile.Cells[I];
        auto Status = OverlayData::EFieldStatus::Absent;
        FVector2D Direction = FVector2D::ZeroVector;
        const auto Class = OverlayData::DomainClass(int32(Candidate.Texels[I].A.GetFloat()));
        if (Class != OverlayData::EDomainClass::Free)
            Status = OverlayData::EFieldStatus::Blocked;
        else if (Sample.Status == EFlowNavigationSampleStatus::Guidance)
        {
            if (!FMath::IsFinite(Sample.Direction.X) || !FMath::IsFinite(Sample.Direction.Y))
            { Error = TEXT("Resident field direction is nonfinite."); return false; }
            Direction = FVector2D(Sample.Direction).GetSafeNormal();
            if (Direction.IsNearlyZero()) { Error = TEXT("Resident field direction is empty."); return false; }
            Status = OverlayData::EFieldStatus::Guidance;
        }
        else if (Sample.Status == EFlowNavigationSampleStatus::ContinuationAvailable)
        {
            if (!Sample.Continuation.bAvailable)
            { Error = TEXT("Resident continuation has no certified action."); return false; }
            const FVector Centre = Tile.Terrain.OriginCm + FVector(
                (I % Tile.Terrain.Width + .5) * Tile.Terrain.CellSizeCm,
                (I / Tile.Terrain.Width + .5) * Tile.Terrain.CellSizeCm, 0);
            const FVector ExitDirection = Sample.Continuation.DestinationWorldPosition - Centre;
            if (!FMath::IsFinite(ExitDirection.X) || !FMath::IsFinite(ExitDirection.Y))
            { Error = TEXT("Resident continuation direction is nonfinite."); return false; }
            Direction = FVector2D(ExitDirection).GetSafeNormal();
            if (Direction.IsNearlyZero()) { Error = TEXT("Resident continuation direction is empty."); return false; }
            Status = OverlayData::EFieldStatus::Guidance; // A seam is never final arrival.
        }
        else if (Sample.Status == EFlowNavigationSampleStatus::Arrived)
            Status = OverlayData::EFieldStatus::Arrived;
        else if (Sample.Status == EFlowNavigationSampleStatus::Unreachable)
            Status = OverlayData::EFieldStatus::Unreachable;
        // Waiting/stale/failed cells remain absent. Missing residency never
        // acquires the unreachable colour or invents a guidance arrow.
        double Cost = 0;
        if (Status == OverlayData::EFieldStatus::Guidance || Status == OverlayData::EFieldStatus::Arrived)
        {
            if (!Sample.bHasTravelTime || !FMath::IsFinite(Sample.TravelTimeSeconds) || Sample.TravelTimeSeconds < 0)
            { Error = TEXT("Resident field travel time is invalid."); return false; }
            Cost = FMath::Clamp(Sample.TravelTimeSeconds / IntegrationMaxSeconds, 0., 1.);
        }
        Candidate.Texels[I] = FFloat16Color(FLinearColor(float(Cost), float(Direction.X), float(Direction.Y),
            float(OverlayData::PackFlags(Class, Status))));
    }
    if (!Candidate.Validate(Error)) return false;
    Out = MoveTemp(Candidate); return true;
}
