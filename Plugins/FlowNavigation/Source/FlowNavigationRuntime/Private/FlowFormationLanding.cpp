#include "FlowFormationSubsystem.h"
#include "Misc/CommandLine.h"
#include "Algo/BinarySearch.h"
#include "Engine/World.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationRequestSubsystem.h"

namespace
{
using ELanding = EFlowFormationLanding;
}

void UFlowFormationSubsystem::ClearLanding(FFlowFormationHandle H)
{
    auto* Entry = Entries.Find(H.Id);
    if (!Entry) return;
    if (Entry->Landing.Request.IsValid())
        if (auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>())
            Requests->ReleaseChunkRegion(Entry->Landing.Request, Entry->LandingConsumer);
    if (Entry->Landing.IsReserved()) ++LandingChanges;
    Entry->Landing = {};
}

bool UFlowFormationSubsystem::GetFormationLanding(FFlowFormationHandle H, EFlowFormationLanding& Status, FVector& Center) const
{
    Status = ELanding::AwaitingTerrain;
    Center = FVector::ZeroVector;
    const auto* Entry = Entries.Find(H.Id);
    if (!Entry) return false;
    Center = Entry->Order->GetDestination();
    const auto& Landing = Entry->Landing;
    if (Landing.Revision == Entry->Order->Revision && Landing.Requested == Center)
    {
        Status = Landing.Status;
        if (Landing.IsReserved()) Center = FVector(Landing.Center, Center.Z);
    }
    return true;
}

EFlowFormationLanding FFlowFormationOrder::FitLanding(FVector2D Heading, TConstArrayView<FVector2D> Offsets,
    double BodyRadius, const FFlowNavigationChunkReadContext* Chunk, const FFlowNavigationFieldSnapshot* Dense,
    FVector2D& OutCenter, bool bApproaching) const
{
    check(IsInGameThread());
    const FVector Requested = GetDestination();
    const FVector2D Target(Requested);
    OutCenter = Target;
    auto* WorldRegistry = Registry.Get();
    auto* Entry = WorldRegistry ? WorldRegistry->Entries.Find(Handle.Id) : nullptr;
    if (!Entry || bStopped || Offsets.IsEmpty() || !FMath::IsFinite(BodyRadius) || BodyRadius <= 0.)
        return ELanding::InsufficientSpace;
    if ((!Chunk || !Chunk->IsCurrent()) && !Dense) return ELanding::AwaitingTerrain;
    const auto Request = GetRequest();
    // The binding changes when terrain, profile, hard stamps or the route are
    // replaced. Publishing another squad's local field cannot invalidate this fit.
    const uint64 Publication = Chunk ? Chunk->GetBindingGeneration() : uint64(Dense->GetRevision());
    auto& Saved = Entry->Landing;
    auto* Requests = WorldRegistry->GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Requests) return ELanding::AwaitingTerrain;
    const auto SetLandingDemand = [&](const FBox2D& Bounds, bool bFields)
    {
        Requests->SubmitChunkRegion(Request, FBox(FVector(Bounds.Min, Requested.Z), FVector(Bounds.Max, Requested.Z)), Entry->LandingConsumer, bFields);
    };
    const auto MaintainLanding = [&]
    {
        if (!Chunk) return;
        if (bApproaching && Saved.IsReserved()) SetLandingDemand(Saved.Bounds, true);
        else Requests->ReleaseChunkRegion(Request, Entry->LandingConsumer);
    };
    const bool bSameLayout = Saved.Request == Request && Saved.Requested == Requested && Saved.Facing == Heading
        && Saved.Revision == Revision && Saved.Count == Offsets.Num() && Saved.Radius == BodyRadius;
    const bool bRecheckTarget = bSameLayout && Saved.Status == ELanding::Adjusted
        && !bApproaching && Saved.Neighbors != WorldRegistry->LandingChanges;
    if (bSameLayout && Saved.Publication == Publication
        && ((Saved.IsReserved() && !bRecheckTarget) || Saved.Neighbors == WorldRegistry->LandingChanges)
        && Saved.Status != ELanding::AwaitingTerrain)
    {
        OutCenter = Saved.Center;
        MaintainLanding();
        return Saved.Status;
    }

    if (!bSameLayout) WorldRegistry->ClearLanding(Handle);
    const auto Domain = Requests->GetRequestDomainGuid(Request);
    const double Cell = Chunk ? Chunk->GetCellSizeCm() : Dense->GetDomain()->CellSizeCm;
    if (Cell <= 0. || !Domain.IsValid()) return ELanding::AwaitingTerrain;
    const FVector2D Side(-Heading.Y, Heading.X);
    TArray<FVector2D, TInlineAllocator<64>> Rotated;
    Rotated.Reserve(Offsets.Num());
    FBox2D Extent(ForceInit);
    for (const auto& Local : Offsets)
    {
        const auto Offset = Heading * Local.X + Side * Local.Y;
        Extent += Offset;
        Rotated.Add(Offset);
    }
    const double MaxRange = 32. * Cell;
    const double Range = FMath::Clamp(Extent.GetSize().GetMax() + 2. * BodyRadius + Cell, 2. * Cell, MaxRange);
    const auto Probe = [&](FVector A, FVector B)
    { return Chunk ? Chunk->TestFormationCorridor(A, B) : Dense->TestFormationCorridor(A, B); };
    const auto Corridor = [&](FVector2D From, FVector2D To)
    {
        // The end must itself belong to a component with a finite route to the objective.
        // This geometric proof does not require distant local integration fields.
        const FVector Endpoint(To, Requested.Z);
        const auto End = Probe(Endpoint, Endpoint);
        if (End == EFlowFormationCorridor::Unknown) return ELanding::AwaitingTerrain;
        if (End == EFlowFormationCorridor::Closed) return ELanding::InsufficientSpace;
        const double Distance = FVector2D::Distance(From, To);
        if (Distance <= UE_SMALL_NUMBER) return ELanding::Fits;
        const int32 Parts = FMath::Max(1, FMath::CeilToInt(Distance / (60. * Cell)));
        FVector A(From, Requested.Z);
        for (int32 I = 1; I <= Parts; ++I)
        {
            const FVector B(FMath::Lerp(From, To, double(I) / Parts), Requested.Z);
            const auto Ground = Probe(A, B);
            if (Ground == EFlowFormationCorridor::Unknown) return ELanding::AwaitingTerrain;
            if (Ground == EFlowFormationCorridor::Closed) return ELanding::InsufficientSpace;
            A = B;
        }
        return ELanding::Fits;
    };
    const FVector2D Approach = (ObservedCenter - Target).GetSafeNormal();
    double ApproachShift = 0.;
    const auto Available = [&](FVector2D Candidate)
    {
        const auto Access = Corridor(Target, Candidate);
        if (Access != ELanding::Fits) return Access;
        const auto Bounds = FBox2D(Candidate + Extent.Min, Candidate + Extent.Max).ExpandBy(BodyRadius);
        for (const auto& Pair : WorldRegistry->Entries)
        {
            const auto& Other = Pair.Value.Landing;
            if (Pair.Key == Handle.Id || Other.Domain != Domain || !Other.IsReserved() || !Bounds.Intersect(Other.Bounds)
                || Pair.Value.Order->GetDestination() != Other.Requested) continue;
            const double Gap = BodyRadius + Other.Radius;
            for (const auto& Offset : Rotated)
            {
                const auto Point = Candidate + Offset;
                int32 I = Algo::LowerBoundBy(Other.CentersByX, Point.X - Gap, [](const FVector2D& P){ return P.X; });
                for (; I < Other.CentersByX.Num() && Other.CentersByX[I].X <= Point.X + Gap; ++I)
                    if (FVector2D::DistSquared(Other.CentersByX[I], Point) < Gap * Gap)
                    {
                        // On an occupied click, try the near edge of the reserved
                        // ranks before asking a group to cross them to park.
                        if (Candidate == Target && !Approach.IsNearlyZero())
                        {
                            double Near = -DBL_MAX, Front = DBL_MAX;
                            for (const auto& P : Other.CentersByX) Near = FMath::Max(Near, (P - Target) | Approach);
                            for (const auto& P : Rotated) Front = FMath::Min(Front, P | Approach);
                            ApproachShift = Near - Front + FMath::Max(double(SpacingCm), Gap + 1.);
                        }
                        return ELanding::InsufficientSpace;
                    }
            }
        }
        for (const auto& Offset : Rotated)
        {
            const auto Result = Corridor(Candidate, Candidate + Offset);
            if (Result != ELanding::Fits) return Result;
        }
        return ELanding::Fits;
    };

    // Retain a still-legal adjusted footprint when terrain elsewhere changes.
    FVector2D Candidate = bSameLayout && Saved.IsReserved() && !bRecheckTarget ? Saved.Center : Target;
    ELanding Result = Available(Candidate);
    bool bWaiting = Result == ELanding::AwaitingTerrain;
    if (bRecheckTarget && Result != ELanding::Fits)
    {
        Candidate = Saved.Center;
        Result = Available(Candidate);
        bWaiting |= Result == ELanding::AwaitingTerrain;
    }
    if (!bRecheckTarget && Result != ELanding::Fits && Candidate != Target)
    {
        Candidate = Target;
        Result = Available(Candidate);
        bWaiting |= Result == ELanding::AwaitingTerrain;
    }
    if (Result == ELanding::InsufficientSpace && ApproachShift > 0. && ApproachShift <= MaxRange
        && ApproachShift < FVector2D::Distance(ObservedCenter, Target))
    {
        Candidate = Target + Approach * ApproachShift;
        Result = Available(Candidate);
        if (Result == ELanding::AwaitingTerrain) Saved.bSearchRegion = true;
        bWaiting |= Result == ELanding::AwaitingTerrain;
    }
    // Search nearby ground in increasing rings. Prefer the actual clicked location
    // while its navigation is streaming, so publication timing cannot displace a squad.
    if (Result == ELanding::InsufficientSpace)
    {
        Saved.bSearchRegion = true;
        static constexpr double Diagonal = 0.7071067811865475;
        static const FVector2D Directions[] = {{1,0},{-1,0},{0,1},{0,-1},{Diagonal,Diagonal},
            {-Diagonal,Diagonal},{Diagonal,-Diagonal},{-Diagonal,-Diagonal}};
        const double Step = FMath::Clamp(double(SpacingCm) * .5, Cell * .5, Range);
        double Distance = Step;
        for (;;)
        {
            for (const auto& Direction : Directions)
            {
                Candidate = Target + Direction * Distance;
                Result = Available(Candidate);
                if (Result == ELanding::Fits) break;
                bWaiting |= Result == ELanding::AwaitingTerrain;
            }
            if (Result == ELanding::Fits || Distance >= Range) break;
            Distance = FMath::Min(Range, Distance * 1.65);
        }
    }
    const bool bFits = Result == ELanding::Fits;
    [[maybe_unused]] const auto PriorStatus = Saved.Status;
    const bool bClaimChanged = bFits != Saved.IsReserved() || (bFits && Candidate != Saved.Center);
    if (bClaimChanged) ++WorldRegistry->LandingChanges;
    Saved.Request = Request;
    Saved.Domain = Domain;
    Saved.Requested = Requested;
    Saved.Facing = Heading;
    Saved.Center = bFits ? Candidate : Target;
    Saved.Radius = BodyRadius;
    Saved.Count = Offsets.Num();
    Saved.Revision = Revision;
    Saved.Publication = Publication;
    Saved.Neighbors = WorldRegistry->LandingChanges;
    Saved.Status = bFits ? (Candidate == Target ? ELanding::Fits : ELanding::Adjusted)
        : (bWaiting ? ELanding::AwaitingTerrain : ELanding::InsufficientSpace);
    if (bFits && (bClaimChanged || !bSameLayout))
    {
        Saved.Bounds = FBox2D(Candidate + Extent.Min, Candidate + Extent.Max).ExpandBy(BodyRadius);
        Saved.CentersByX.Reset(Offsets.Num());
        for (const auto& Offset : Rotated) Saved.CentersByX.Add(Candidate + Offset);
        Saved.CentersByX.Sort([](const FVector2D& A, const FVector2D& B){ return A.X < B.X; });
    }
    else if (!bFits)
    {
        Saved.Bounds = FBox2D(ForceInit);
        Saved.CentersByX.Reset();
    }
    OutCenter = Saved.Center;
    if (Chunk && Saved.Status == ELanding::AwaitingTerrain)
    {
        const FBox2D Needed(Extent.Min + Target, Extent.Max + Target);
        const double SearchRange = FMath::Max(Range, FMath::Min(ApproachShift, MaxRange));
        SetLandingDemand(Needed.ExpandBy(Saved.bSearchRegion ? SearchRange : BodyRadius), false);
    }
    else MaintainLanding();
#if WITH_DEV_AUTOMATION_TESTS
    if (PriorStatus != Saved.Status || !bSameLayout)
    {
        static const bool bTraceFit = FParse::Param(FCommandLine::Get(), TEXT("FlowFormationTraceLanding"));
        if (bTraceFit)
            UE_LOG(LogTemp, Display, TEXT("Formation landing %s rev %lld, requested (%.1f,%.1f), accepted (%.1f,%.1f), state %s, publication %llu"),
                *Handle.Id.ToString(), Revision, Target.X, Target.Y, OutCenter.X, OutCenter.Y, *UEnum::GetValueAsString(Saved.Status), Publication);
    }
#endif
    return Saved.Status;
}
