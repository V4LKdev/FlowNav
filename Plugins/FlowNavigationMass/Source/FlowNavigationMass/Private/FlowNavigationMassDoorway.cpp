#include "FlowNavigationMassDoorway.h"

#include "Components/SceneComponent.h"
#include "DrawDebugHelpers.h"
#include "FlowNavigationMassAvoidance.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

namespace
{
int32 Side(double Value)
{
    return Value < 0 ? -1 : 1;
}

struct FDoorBasis
{
    FVector2D Origin;
    FVector2D Forward;
    FVector2D Across;

    explicit FDoorBasis(const AActor& Door)
        : Origin(Door.GetActorLocation()), Forward(FVector2D(Door.GetActorForwardVector()).GetSafeNormal()),
          Across(-Forward.Y, Forward.X)
    {}

    FVector2D Local(const FVector& Point) const
    {
        const FVector2D Offset = FVector2D(Point) - Origin;
        return {Offset | Forward, Offset | Across};
    }
};
}

AFlowNavigationMassDoorway::AFlowNavigationMassDoorway()
{
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Doorway"));
}

bool AFlowNavigationMassDoorway::IsInClearance(const FVector& Position) const
{
    const auto Local = FDoorBasis(*this).Local(Position);
    return FMath::Abs(Local.X) < ClearanceHalfLength && FMath::Abs(Local.Y) < ClearanceHalfWidth;
}

void AFlowNavigationMassDoorway::ResetTraffic()
{
    Admissions.Reset();
    Status = {};
    LastTurn = 0;
}

void AFlowNavigationMassDoorway::PrepareTraffic(TArrayView<UE::FlowNavigation::Crowd::FOrcaAgent*> Agents, double Delta)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_DoorwayTraffic);
    if (!bYieldingEnabled || Delta <= 0)
    {
        ResetTraffic();
        return;
    }

    const FDoorBasis Basis(*this);
    if (Basis.Forward.IsNearlyZero()) return;
    Status.bConflictingBakes = false;

    struct FApproach
    {
        UE::FlowNavigation::Crowd::FOrcaAgent* Agent;
        FVector2D Local;
        int32 EntrySide;
        bool bWantsPassage;
    };
    TArray<FApproach, TInlineAllocator<128>> Approaches;
    TArray<const FApproach*, TInlineAllocator<64>> Waiting[2];
    TSet<uint64> LiveAdmissions;
    Approaches.Reserve(Agents.Num());
    Status.Occupied = 0;
    for (auto* Agent : Agents)
    {
        const FVector2D Local = Basis.Local(Agent->Start);
        const int32 EntrySide = Side(Local.X);
        const bool bInside = FMath::Abs(Local.X) < ClearanceHalfLength && FMath::Abs(Local.Y) < ClearanceHalfWidth;
        const int32 DestinationSide = Side(Basis.Local(Agent->Destination).X);
        const bool bWantsPassage = Agent->bHasOrder && EntrySide != DestinationSide;
        FAdmission* Admission = Admissions.Find(Agent->BodyId);
        if (Admission && Local.X * Admission->EntrySide <= -ClearanceHalfLength)
        {
            Admissions.Remove(Agent->BodyId);
            Admission = nullptr;
        }
        if (!Admission && bInside)
        {
            // Recover physical occupants when enabling the doorway while traffic is in it.
            const double Travel = Agent->Velocity | Basis.Forward;
            const int32 Ingress = FMath::Abs(Travel) > 1. ? -Side(Travel)
                : Agent->bHasOrder ? -DestinationSide : EntrySide;
            Admission = &Admissions.Add(Agent->BodyId, {Ingress, true});
        }
        if (Admission)
        {
            Admission->bCommitted |= bInside;
            if (!Admission->bCommitted && !bWantsPassage)
            {
                Admissions.Remove(Agent->BodyId);
                Admission = nullptr;
            }
        }
        if (Admission) LiveAdmissions.Add(Agent->BodyId);
        Status.Occupied += bInside;
        Approaches.Add({Agent, Local, EntrySide, bWantsPassage});
    }
    for (auto It = Admissions.CreateIterator(); It; ++It)
        if (!LiveAdmissions.Contains(It.Key())) It.RemoveCurrent();

    for (const auto& Approach : Approaches)
        if (Approach.bWantsPassage && !Admissions.Contains(Approach.Agent->BodyId))
            Waiting[Approach.EntrySide > 0].Add(&Approach);

    if (Admissions.IsEmpty())
    {
        Status.EntrySide = 0;
        if (!Waiting[0].IsEmpty() || !Waiting[1].IsEmpty())
        {
            const int32 Chosen = Waiting[0].IsEmpty() ? 1 : Waiting[1].IsEmpty() ? 0 : LastTurn < 0 ? 1 : 0;
            Status.EntrySide = LastTurn = Chosen ? 1 : -1;
            auto& Queue = Waiting[Chosen];
            Queue.Sort([](const FApproach& A, const FApproach& B)
            {
                const double DistanceA = A.Local.SizeSquared();
                const double DistanceB = B.Local.SizeSquared();
                return DistanceA == DistanceB ? A.Agent->BodyId < B.Agent->BodyId : DistanceA < DistanceB;
            });
            const int32 Count = FMath::Min(Queue.Num(), FMath::Max(1, MaxAgentsPerTurn));
            for (int32 Index = 0; Index < Count; ++Index)
                Admissions.Add(Queue[Index]->Agent->BodyId, {Status.EntrySide, false});
        }
    }
    else if (Status.EntrySide == 0)
    {
        // Existing occupants receive an exit before the next turn is chosen.
        Status.EntrySide = Admissions.CreateConstIterator().Value().EntrySide;
    }

    Status.WaitingNegative = Status.WaitingPositive = 0;
    Status.Admitted = Admissions.Num();
    bool bHasApproachingAdmission = false;
    for (const auto& Approach : Approaches)
    {
        auto& Agent = *Approach.Agent;
        if (const auto* Admission = Admissions.Find(Agent.BodyId))
        {
            bHasApproachingAdmission |= !Admission->bCommitted;
            const int32 ExitSide = -Admission->EntrySide;
            if (Admission->bCommitted && (!Agent.bHasOrder || Side(Basis.Local(Agent.Destination).X) != ExitSide
                || Agent.MaxSpeed == 0 || Agent.bCanSettle))
            {
                // A retarget cannot reverse a committed agent into following traffic.
                Agent.bTrafficControlled=true;
                Agent.bPassArrivedBodies=false;
                const double LaneY = FMath::Clamp(Approach.Local.Y, -ClearanceHalfWidth * .4, ClearanceHalfWidth * .4);
                const double LateralCorrection = LaneY - Approach.Local.Y;
                const double ForwardCorrection = ExitSide * (ClearanceHalfLength + 75) - Approach.Local.X;
                // Align with the aperture before advancing into the wall's baked margin.
                const FVector2D ToExit = FMath::Abs(LateralCorrection) > .1
                    ? Basis.Across * LateralCorrection : Basis.Forward * ForwardCorrection;
                UE::FlowNavigation::Mass::SteerOrcaForTraffic(Agent, ToExit, Delta);
            }
            continue;
        }
        if (!Approach.bWantsPassage) continue;
        Agent.bTrafficControlled=true;
        Agent.bWaitingForDoor = true;
        Agent.bPassArrivedBodies=false;
        if (Approach.EntrySide < 0) ++Status.WaitingNegative; else ++Status.WaitingPositive;
        // Clear the exit approach laterally before advancing toward the bay.
        // The accepted step cannot move a waiter past the bay's near edge.
        const double Depth = FMath::Abs(Approach.Local.X);
        const double BayNearEdge = ApproachLength + 100;
        const int32 BaySide = -Approach.EntrySide;
        const double BayLateral = BaySide * Approach.Local.Y;
        // Open the axial approach continuously as the waiting body clears the
        // exit lane. A binary switch at the edge reverses preference when a
        // neighbour pushes a waiter a fraction of a centimetre across it.
        const double LateralClearance = BayLateral - ApproachHalfWidth;
        const double ApproachFraction = FMath::Clamp(LateralClearance / Agent.Radius, 0., 1.);
        const double TargetDepth = FMath::Lerp(FMath::Max(Depth, BayNearEdge), BayNearEdge, ApproachFraction);
        const double ClearOffset = FMath::Max(WaitingOffset, ApproachHalfWidth + Agent.Radius);
        const double TargetLateral = BaySide * FMath::Max(BayLateral, ClearOffset);
        const FVector2D ToBay = Basis.Forward * (Approach.EntrySide * TargetDepth - Approach.Local.X)
            + Basis.Across * (TargetLateral - Approach.Local.Y);
        UE::FlowNavigation::Mass::SteerOrcaForTraffic(Agent, ToBay, Delta);
        Agent.IngressDirection = -Approach.EntrySide * Basis.Forward;
        Agent.IngressAllowance = FMath::Max(0., Depth - TargetDepth);
    }
    Status.bDraining = !Admissions.IsEmpty() && !bHasApproachingAdmission;
}

void AFlowNavigationMassDoorway::DrawTrafficDebug() const
{
#if ENABLE_DRAW_DEBUG
    auto* World = GetWorld();
    const FDoorBasis Basis(*this);
    const auto Center = [&](double X, double Y)
    {
        const FVector2D XY = Basis.Origin + X * Basis.Forward + Y * Basis.Across;
        return FVector(XY, GetActorLocation().Z + 12);
    };
    const FQuat Rotation = GetActorRotation().Quaternion();
    DrawDebugBox(World, Center(0, 0), FVector(ClearanceHalfLength, ClearanceHalfWidth, 12), Rotation,
        Status.bDraining ? FColor::Yellow : FColor::Green, false, 0, 0, 4);
    for (const double S : {-1., 1.})
    {
        const double HalfLength = FMath::Max(0., (ApproachLength - ClearanceHalfLength) * .5);
        DrawDebugBox(World, Center(S * (ClearanceHalfLength + HalfLength), 0),
            FVector(HalfLength, ApproachHalfWidth, 8), Rotation, FColor::Silver, false, 0, 0, 2);
        DrawDebugSphere(World, Center(S * (ApproachLength + 100), -S * WaitingOffset), 80, 12,
            Status.EntrySide == S ? FColor::Green : FColor::Yellow, false, 0, 0, 4);
    }
#endif
}
