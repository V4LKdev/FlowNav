#include "FlowFormationCrowd.h"
#include "FlowNavigationOrcaMargin.h"
#include "FlowNavigationOccupiedApproach.h"

#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationSurface.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Async/ParallelFor.h"

THIRD_PARTY_INCLUDES_START
#include "RVO2/RVOSimulator.h"
THIRD_PARTY_INCLUDES_END

namespace UE::FlowNavigation::Crowd
{
using Surface::CellAt;
using Surface::HeightAt;
using Surface::StepIsClear;

namespace
{
FVector FromXY(const FVector2D& XY)
{
    return FVector(XY.X, XY.Y, 0);
}

RVO::Vector2 ToRvo(const FVector2D& XY)
{
    return {float(XY.X), float(XY.Y)};
}

}

bool ClearDenseMotion(const FOrcaAgent& Agent, FVector2D Offset, FVector2D* Accepted)
{
    const auto& Domain = *Agent.Field->GetDomain();
    const int32 Pieces = FMath::Max(1, FMath::CeilToInt(Offset.Size() / (Domain.CellSizeCm * .25)));
    FVector Previous = Agent.Start;
    for (int32 I = 1; I <= Pieces; ++I)
    {
        const FVector Next = Agent.Start + FromXY(Offset * (double(I) / Pieces));
        if (!StepIsClear(Domain, Previous, Next, Agent.Field)) return false;
        // A long frame can enter and leave a terminal before its endpoint.
        // Keep the accepted prefix for the body sweep, just as a partition step does.
        if (I < Pieces && CellAt(Domain, Previous) != CellAt(Domain, Next)
            && Agent.Field->SampleAt(Next).Status == EFlowNavigationSampleStatus::Arrived)
        {
            if (Accepted) *Accepted = FVector2D(Next - Agent.Start);
            return true;
        }
        Previous = Next;
    }
    if (Accepted) *Accepted = Offset;
    return true;
}

FBox2D DenseWallBounds(const FOrcaAgent& Agent)
{
    const auto& Domain = *Agent.Field->GetDomain();
    const int32 Cell = CellAt(Domain, Agent.Start);
    if (Cell == INDEX_NONE) return FBox2D(ForceInit);
    const int32 X = Cell % Domain.Width;
    const int32 Y = Cell / Domain.Width;
    const FVector2D Within = FVector2D(Agent.Start - Domain.OriginCm)
        - FVector2D(X, Y) * Domain.CellSizeCm;
    const auto Limit = [&](int32 DX, int32 DY, double Distance)
    {
        // The prepared squares already include this agent's clearance.
        // Constrain only the normal component toward a nearby closed edge.
        const double Reach = Agent.MaxSpeed * WallHorizon;
        for (int32 CX = X + DX, CY = Y + DY; Distance < Reach; CX += DX, CY += DY, Distance += Domain.CellSizeCm)
            if (CX < 0 || CX >= Domain.Width || CY < 0 || CY >= Domain.Height
                || Agent.Field->IsCellBlocked(CY * Domain.Width + CX))
                return FMath::Max(0., Distance / WallHorizon);
        return Agent.MaxSpeed;
    };
    const FVector2D Min(-Limit(-1, 0, Within.X), -Limit(0, -1, Within.Y));
    const FVector2D Max(Limit(1, 0, Domain.CellSizeCm - Within.X), Limit(0, 1, Domain.CellSizeCm - Within.Y));
    return FBox2D(Min, Max);
}

int8 ChoosePassingSide(const FOrcaAgent& Agent, const FVector2D& Heading)
{
    if (!Agent.VelocityBounds.bIsValid) return 1;
    const FVector2D Right(-Heading.Y, Heading.X);
    const auto LateralRoom = [&Agent](FVector2D Side)
    {
        const FVector2D Feasible = Agent.VelocityBounds.GetClosestPointTo(Side * Agent.MaxSpeed);
        return (Feasible | Side) * WallHorizon;
    };
    const double RightRoom = LateralRoom(Right);
    return RightRoom < Agent.Radius && LateralRoom(-Right) > RightRoom ? -1 : 1;
}

namespace
{
// Keep the accepted prefix on the same line so a swept disc describes the entire move.
// Commit the route cursor and ground height belonging to the accepted endpoint.
bool ApplyPartitionStep(FOrcaAgent& Agent, FVector2D Step)
{
    const double Length = Step.Size();
    if (Length <= UE_DOUBLE_SMALL_NUMBER) return false;
    const double MaxStep = Agent.ChunkRead->GetCellSizeCm() * .25;
    const int32 Pieces = FMath::Clamp(FMath::CeilToInt(Length / MaxStep), 1, 16);
    const FVector2D Part = Step / Pieces;
    FVector Ground = Agent.Start;
    int64 Stage = Agent.SourceCursor.Stage;
    for (int32 I = 0; I < Pieces; ++I)
    {
        FVector Next;
        if (Agent.BrakingTerrain)
        {
            if (!Agent.ChunkRead->TryBrakingStep(*Agent.BrakingTerrain, Ground, Part, Next)) return I > 0;
            Ground = Next;
            Agent.End = Next + FVector(0, 0, Agent.GroundOffset);
            continue;
        }
        FFlowNavigationSample Sample;
        const bool bAccepted = Agent.ChunkRead->TryFormationStep(Ground, Part, Stage,
            Agent.SourceCursor.Context, Next, Sample, &Agent.MissingCrossing);
        if (!bAccepted)
            return I > 0;
        Ground = Next;
        Stage = Sample.RouteStageId;
        Agent.End = Next + FVector(0, 0, Agent.GroundOffset);
        Agent.EndCursor = FOrcaRouteCursor(Sample);
        Agent.EndStatus = Sample.Status;
    }
    return true;
}

bool SweptConflict(const FOrcaAgent& A, const FOrcaAgent& B, const FVector2D& RelativeStep)
{
    const FVector2D Start(A.Start - B.Start);
    const double StepSq = RelativeStep.SizeSquared();
    const double Time = StepSq > 0 ? FMath::Clamp(-(Start | RelativeStep) / StepSq, 0., 1.) : 0.;
    // Previously overlapping bodies may separate but must not get closer.
    const double MinimumSq = FMath::Min(Start.SizeSquared(), FMath::Square(A.Radius + B.Radius));
    return (Start + Time * RelativeStep).SizeSquared() + 1e-7 < MinimumSq;
}

// RVO2 uses local floats. In a touching queue, sub-millimetre differences
// between those positions and Unreal's doubles can invalidate many neighbours
// if the first body simply stops. Repair only physically conflicting steps.
TArray<FVector2D> RefineContactSteps(const TArray<FOrcaAgent>& Agents, const RVO::RVOSimulator& Solver)
{
    const auto Step = [&](int32 I) {
        return FVector2D(Agents[I].End - Agents[I].Start);
    };
    const int32 Count = int32(Solver.getNumStepContacts());
    int32 First = 0;
    for (; First < Count; ++First)
    {
        const auto [A,B] = Solver.getStepContact(First);
        if (SweptConflict(Agents[A], Agents[B], Step(A) - Step(B))) break;
    }
    if (First == Count) return {};

    struct FContact { int32 A, B; FVector2D Normal; double Gap, Share; };
    TArray<FContact> Contacts;
    Contacts.Reserve(Count);
    for (int32 I=0; I<Count; ++I)
    {
        const auto [A,B] = Solver.getStepContact(I);
        const FVector2D Offset(Agents[B].Start - Agents[A].Start);
        const double Distance = Offset.Size();
        if (Distance <= UE_DOUBLE_SMALL_NUMBER) continue;
        const double Share = Agents[B].MaxSpeed > 0. ? FMath::Square(Agents[B].Radius)
            / (FMath::Square(Agents[A].Radius) + FMath::Square(Agents[B].Radius)) : 1.;
        Contacts.Add({int32(A),int32(B),Offset/Distance,FMath::Max(0.,Distance-Agents[A].Radius-Agents[B].Radius),Share});
    }
    TArray<FVector2D> Steps;
    TArray<FBox2D> Limits;
    Steps.Reserve(Agents.Num());
    Limits.Reserve(Agents.Num());
    for (int32 I=0; I<Agents.Num(); ++I)
    {
        const FVector2D S = Step(I);
        Steps.Add(S);
        Limits.Emplace(S.ComponentMin(FVector2D::ZeroVector), S.ComponentMax(FVector2D::ZeroVector));
    }
    // Every component stays between its feasible proposal and rest. Free
    // components take the correction left over by axes that reached a wall.
    const auto FreeAxis = [&](int32 I, FVector2D Direction) {
        const auto& V = Steps[I];
        const auto& Bound = Limits[I];
        return FVector2D((Direction.X > 0. ? V.X < Bound.Max.X : V.X > Bound.Min.X) ? Direction.X : 0.,
                         (Direction.Y > 0. ? V.Y < Bound.Max.Y : V.Y > Bound.Min.Y) ? Direction.Y : 0.);
    };
    constexpr double Relaxation = 1.6;
    constexpr int32 MaxPasses = 256;
    for (int32 Pass=0; Pass<MaxPasses; ++Pass)
    {
        bool bConflict = false;
        for (const auto& C : Contacts)
        {
            const FVector2D Relative = Steps[C.A] - Steps[C.B];
            const double Excess = (Relative|C.Normal) - C.Gap;
            if (Excess <= 0.) continue;
            if (!SweptConflict(Agents[C.A], Agents[C.B], Relative)) continue;
            bConflict = true;
            const FVector2D A = FreeAxis(C.A, -C.Normal), B = FreeAxis(C.B, C.Normal);
            const double Weight = C.Share*A.SizeSquared() + (1.-C.Share)*B.SizeSquared();
            if (Weight <= UE_DOUBLE_SMALL_NUMBER) continue;
            const double Correction = Relaxation * Excess / Weight;
            Steps[C.A] = Limits[C.A].GetClosestPointTo(Steps[C.A] + C.Share*Correction*A);
            Steps[C.B] = Limits[C.B].GetClosestPointTo(Steps[C.B] + (1.-C.Share)*Correction*B);
        }
        if (!bConflict) break;
    }
    return Steps;
}

void RejectSweptConflicts(TArray<FOrcaAgent>& Agents, const FVector2D& Origin, double BucketSize)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_ORCASweptPairs);
    TMap<FInt64Point, int32> Heads;
    TArray<int32> Next;
    TArray<FInt64Point> Cells;
    Next.SetNumUninitialized(Agents.Num());
    Cells.SetNumUninitialized(Agents.Num());
    for (int32 I = 0; I < Agents.Num(); ++I)
    {
        const FVector2D Local = (FVector2D(Agents[I].Start) - Origin) / BucketSize;
        Cells[I] = FInt64Point(FMath::FloorToInt64(Local.X), FMath::FloorToInt64(Local.Y));
        int32& Head = Heads.FindOrAdd(Cells[I], INDEX_NONE);
        Next[I] = Head;
        Head = I;
    }

    TArray<int32> Changed;
    const auto Stop = [&](int32 Index)
    {
        auto& Agent = Agents[Index];
        if (Agent.End != Agent.Start)
        {
            Agent.End = Agent.Start;
            Agent.bGuardRejected = true;
            Changed.Add(Index);
        }
    };
    // Each accepted endpoint lies on the already traversable path. Sample the
    // shortened endpoint again for its own terrain height and route cursor.
    TArray<uint8> Corrections;
    const auto Shorten = [&](int32 Id, double Fraction)
    {
        auto& A = Agents[Id];
        if (A.End == A.Start) return;
        if (Corrections.IsEmpty()) Corrections.Init(0, Agents.Num());
        // Keep the worst-case work bounded even in a closed touching cycle.
        if (Fraction <= UE_SMALL_NUMBER || ++Corrections[Id] > 8)
        {
            Stop(Id);
            return;
        }
        const FVector2D Step = FVector2D(A.End - A.Start) * Fraction;
        A.bShortened = true;
        if (A.ChunkRead)
        {
            if (!ApplyPartitionStep(A, Step)) { Stop(Id); return; }
        }
        else
        {
            // The original straight segment already passed the dense terrain
            // and actor preflight checks. Its prefix visits the same cells.
            A.End = A.Start + FromXY(Step);
            if (A.Field)
            {
                const auto& Domain = *A.Field->GetDomain();
                A.End.Z = HeightAt(Domain, A.End, CellAt(Domain, A.End)) + A.GroundOffset;
            }
        }
        Changed.Add(Id);
    };
    const auto CheckNeighbors = [&](int32 Index, bool bRecheck)
    {
        const FInt64Point Cell = Cells[Index];
        for (int32 Y = -1; Y <= 1; ++Y)
            for (int32 X = -1; X <= 1; ++X)
            {
                const int32* Head = Heads.Find(Cell + FInt64Point(X, Y));
                for (int32 Other = Head ? *Head : INDEX_NONE; Other != INDEX_NONE; Other = Next[Other])
                {
                    if (bRecheck ? Other == Index : Other <= Index) continue;
                    const auto& A = Agents[Index];
                    const auto& B = Agents[Other];
                    const FVector2D StepA(A.End - A.Start), StepB(B.End - B.Start);
                    if (!SweptConflict(A, B, StepA - StepB)) continue;
                    if (A.bExternallyCommitted && B.bExternallyCommitted) continue;

                    // Keep the participant whose full step is already safe
                    // against the other's start. Brake both if neither can
                    // advance alone. A stationary pair is always feasible.
                    const bool bClearA = !SweptConflict(A, B, StepA);
                    const bool bClearB = !SweptConflict(A, B, -StepB);
                    // The Actor adapter may already have applied a world
                    // sweep. Only the other participant can change its step.
                    if (A.bExternallyCommitted && !bClearA) { Stop(Other); continue; }
                    if (B.bExternallyCommitted && !bClearB) { Stop(Index); continue; }
                    const bool bKeepA = A.bExternallyCommitted || (!B.bExternallyCommitted && bClearA
                        && (!bClearB || StepA.SizeSquared() >= StepB.SizeSquared()));
                    const bool bKeepB = B.bExternallyCommitted || (!bKeepA && bClearB);
                    const FVector2D Fixed = bKeepA ? StepA : bKeepB ? -StepB : FVector2D::ZeroVector;
                    const FVector2D Variable = StepA - StepB - Fixed;
                    double Safe = 0., Unsafe = 1.;
                    for (int32 N = 0; N < 12; ++N)
                    {
                        const double Fraction = .5 * (Safe + Unsafe);
                        if (SweptConflict(A, B, Fixed + Fraction * Variable)) Unsafe = Fraction;
                        else Safe = Fraction;
                    }
                    if (!bKeepA) Shorten(Index, Safe);
                    if (!bKeepB) Shorten(Other, Safe);
                }
            }
    };

    for (int32 I = 0; I < Agents.Num(); ++I)
        CheckNeighbors(I, false);
    // A shorter action can invalidate a previously safe pass. Revisit its actual path.
    for (int32 I = 0; I < Changed.Num(); ++I)
        CheckNeighbors(Changed[I], true);
}
}

void SteerOrcaForTraffic(FOrcaAgent& Agent, const FVector2D& Offset, double Delta)
{
    Agent.QuietSeconds = 0;
    Agent.bCanSettle = false;
    Agent.bBrakingAtOccupiedGoal = false;
    Agent.RecoveryCell = INDEX_NONE;
    Agent.Preferred = FVector2D::ZeroVector;
    Agent.MaxSpeed = 0;
    if (Agent.TrafficSpeed == 0 || Offset.IsNearlyZero())
    {
        Agent.Velocity = FVector2D::ZeroVector;
        return;
    }

    // A waiting bay is a rest position. Asking for an entire positional
    // correction in one tick reverses the request when neighbours jostle it.
    const double Response = Agent.bWaitingForDoor ? FMath::Max(BrakingSeconds, Delta) : Delta;
    const FVector2D Step = (Offset / Response).GetClampedToMaxSize(Agent.TrafficSpeed) * Delta;
    if (!ClearDenseMotion(Agent, Step))
    {
        Agent.Velocity = FVector2D::ZeroVector;
        return;
    }
    Agent.MaxSpeed = Agent.TrafficSpeed;
    Agent.Preferred = Step / Delta;
    Agent.Status = EFlowNavigationSampleStatus::Guidance;
}

void ReconcileExecutedSweeps(TArray<FOrcaAgent>& Agents)
{
    if (Agents.Num() < 2) return;
    double Reach = 0.;
    for (const auto& A : Agents) Reach = FMath::Max(Reach, A.Radius + FVector::DistXY(A.Start, A.End));
    RejectSweptConflicts(Agents, FVector2D(Agents[0].Start), 2. * Reach + 1.);
}

#if WITH_DEV_AUTOMATION_TESTS
FOrcaStepTraceEvent& OnOrcaStepForTests()
{
    static FOrcaStepTraceEvent Event;
    return Event;
}
#endif

void SolveOrca(TArray<FOrcaAgent>& Agents, double Delta, TSharedPtr<RVO::RVOSimulator>& Cache,
    TFunctionRef<void(TArray<FOrcaAgent>&)> Preflight)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_ORCA);
    if (Agents.IsEmpty() || Delta <= 0) return;
#if WITH_DEV_AUTOMATION_TESTS
    TArray<FOrcaStepTrace> StepTrace;
    if (OnOrcaStepForTests().IsBound()) StepTrace.SetNum(Agents.Num());
#endif

    const FVector2D Origin(Agents[0].Start);
    double MaxRadius = 0;
    double MaxSpeed = 0;
    double Span = 0;
    for (auto& Agent : Agents)
    {
        if (Agent.MaxSpeed > 0 && Agent.Field && !Agent.ChunkRead)
            Agent.VelocityBounds = DenseWallBounds(Agent);
        const FVector2D Local = FVector2D(Agent.Start) - Origin;
        Span = FMath::Max(Span, FMath::Max(FMath::Abs(Local.X), FMath::Abs(Local.Y)));
        MaxRadius = FMath::Max(MaxRadius, Agent.Radius);
        MaxSpeed = FMath::Max(MaxSpeed, Agent.MaxSpeed);
    }
    if (MaxSpeed == 0)
    {
        for (auto& Agent : Agents) if (Agent.Formation) FinishFormationStep(Agent, Delta);
#if WITH_DEV_AUTOMATION_TESTS
        if (!StepTrace.IsEmpty())
        {
            for (int32 I = 0; I < Agents.Num(); ++I) StepTrace[I].bTerrainRejected = Agents[I].bGuardRejected;
            OnOrcaStepForTests().Broadcast(Agents, StepTrace, Delta);
        }
#endif
        return;
    }

    constexpr float Horizon = OrcaTimeHorizon;
    constexpr size_t MaxNeighbors = 24;
    // Use local coordinates and reserve a small margin for RVO2's float
    // arithmetic. The acceptance check uses original UE doubles and radii.
    const float Padding = OrcaContactMargin(Span);
    SteerAroundArrivals(Agents, Origin, MaxRadius, MaxSpeed, Padding);
    const float NeighborDistance = float(2. * (MaxRadius + Padding) + 2. * MaxSpeed * Horizon);
    const bool bAllocate = !Cache || Cache->getNumAgents() != size_t(Agents.Num());
    if (bAllocate) Cache = MakeShared<RVO::RVOSimulator>();
    auto& Simulator = *Cache;
    Simulator.setTimeStep(float(FMath::Max(Delta, .001)));
    Simulator.setContactMargin(Padding);
    for (int32 I=0; I<Agents.Num(); ++I)
    {
        auto& Agent = Agents[I];
        if (Agent.bBrakingAtOccupiedGoal && Agent.bCanSettle && Agent.MaxSpeed > 0.)
        {
            // Decelerate the preference, retaining the full feasible velocity set
            // if another body still requires avoidance during braking.
            const double Speed = FMath::Max(0., Agent.Velocity.Size()
                - Agent.MaxSpeed * Delta / BrakingSeconds);
            Agent.Preferred = Agent.Velocity.GetSafeNormal() * Speed;
            Agent.PassingSide = 0;
        }
        const size_t Id = size_t(I);
        const auto Position = ToRvo(FVector2D(Agent.Start) - Origin);
        const size_t Neighbors = Agent.MaxSpeed > 0 ? MaxNeighbors : 0;
        if (bAllocate)
            Simulator.addAgent(Position, NeighborDistance, Neighbors, Horizon, Horizon,
                float(Agent.Radius), float(Agent.MaxSpeed), ToRvo(Agent.Velocity));
        else
        {
            Simulator.setAgentPosition(Id, Position);
            Simulator.setAgentVelocity(Id, ToRvo(Agent.Velocity));
            Simulator.setAgentMaxSpeed(Id, float(Agent.MaxSpeed));
            Simulator.setAgentRadius(Id, float(Agent.Radius));
            Simulator.setAgentMaxNeighbors(Id, Neighbors);
            Simulator.setAgentNeighborDist(Id, NeighborDistance);
        }
        const auto Speed = float(Agent.MaxSpeed);
        Simulator.setAgentVelocityBounds(Id, {-Speed,-Speed}, {Speed,Speed});
        const bool bNearRestPosition = Agent.Formation && Agent.Formation->bTerminal
            && FVector2D::DistSquared(FVector2D(Agent.Start), Agent.Formation->Terminal) <= FMath::Square(Agent.Radius);
        // A physically exclusive passage can ask a traveller to wait, clear
        // the bank, or take an alternate route. Its neighbours must predict
        // that local request when testing incoming traffic.
        const auto RouteVelocity = ToRvo(Agent.bUsingPassage || Agent.bTrafficControlled
            ? Agent.Preferred : Agent.FieldVelocity);
        const auto GoalDirection = ToRvo(FVector2D(Agent.Destination - Agent.Start));
        Simulator.setAgentPrefVelocity(Id, ToRvo(Agent.Preferred), Agent.BodyId, bNearRestPosition,
            !Agent.bCanSettle && !(Agent.Formation && Agent.Formation->bTerminal), &RouteVelocity,
            Agent.Formation || Agent.GoalHandle.IsValid() ? &GoalDirection : nullptr);
        if (Agent.VelocityBounds.bIsValid)
            Simulator.setAgentVelocityBounds(Id, ToRvo(Agent.VelocityBounds.Min), ToRvo(Agent.VelocityBounds.Max));
    }
    Simulator.doStep();

    // Dense snapshots expose game-thread-only accessors. Partitioned snapshots are immutable plain data.
    const bool bUsesDenseSnapshot = Agents.ContainsByPredicate([](const FOrcaAgent& Agent) { return Agent.Field != nullptr; });
    const auto ValidateStep = [&](int32 I, FVector2D Offset)
    {
        auto& Agent = Agents[I];
        if (Agent.MaxSpeed == 0) return;
        if (Agent.ChunkRead)
        {
            if (Offset.IsNearlyZero()) return;
            if (!ApplyPartitionStep(Agent, Offset))
            {
                FVector2D First(Offset.X, 0), Second(0, Offset.Y);
                if (FMath::Abs(Offset.Y) > FMath::Abs(Offset.X)) Swap(First, Second);
                if (!ApplyPartitionStep(Agent, First) && !ApplyPartitionStep(Agent, Second))
                {
                    Agent.bGuardRejected = true;
                    return;
                }
            }
            return;
        }
        if (Agent.Formation && Agent.Field)
        {
            const double Length = Offset.Size();
            const int32 Count = FMath::Clamp(FMath::CeilToInt(Length / (Agent.Field->GetDomain()->CellSizeCm * .25)), 1, 16);
            const FVector2D Part = Offset / Count;
            for (int32 N = 0; N < Count; ++N)
            {
                FVector Next;
                FFlowNavigationSample After;
                if (!Agent.Field->TryFormationStep(Agent.End, Part, Next, After))
                {
                    Agent.bGuardRejected = true;
                    break;
                }
                Agent.End = Next + FVector(0, 0, Agent.GroundOffset);
            }
            return;
        }
        if (!ClearDenseMotion(Agent, Offset, &Offset))
        {
            // Keep the legal tangential component when ORCA steers into the
            // prepared wall margin. The pair sweep also checks this variant.
            FVector2D First(Offset.X, 0), Second(0, Offset.Y);
            if (FMath::Abs(Offset.Y) > FMath::Abs(Offset.X)) Swap(First, Second);
            if (!ClearDenseMotion(Agent, First, &Offset) && !ClearDenseMotion(Agent, Second, &Offset))
                Offset = FVector2D::ZeroVector;
            Agent.bGuardRejected = Offset.IsNearlyZero();
        }
        const double Ingress = Offset | Agent.IngressDirection;
        if (Ingress > Agent.IngressAllowance)
        {
            Offset -= (Ingress - Agent.IngressAllowance) * Agent.IngressDirection;
            if (!ClearDenseMotion(Agent, Offset, &Offset))
            {
                Offset = FVector2D::ZeroVector;
                Agent.bGuardRejected = true;
            }
        }
        Agent.End = Agent.Start + FromXY(Offset);
    };
    const auto Flags = bUsesDenseSnapshot ? EParallelForFlags::ForceSingleThread : EParallelForFlags::None;
    ParallelFor(TEXT("FlowORCAValidateSteps"), Agents.Num(), 128, [&](int32 I)
    {
        const auto V = Simulator.getAgentVelocity(I);
        const FVector2D Chosen(V.x(), V.y());
        if (!Chosen.ContainsNaN()) ValidateStep(I, Chosen.GetClampedToMaxSize(Agents[I].MaxSpeed) * Delta);
    }, Flags);
    // At a corner, terrain can clip one axis of an otherwise safe reciprocal
    // move. Reconcile what those bodies can actually execute, then check the
    // adjusted paths against the same terrain before the Actor sweep.
    const auto Refined = RefineContactSteps(Agents, Simulator);
    if (!Refined.IsEmpty())
        ParallelFor(TEXT("FlowORCARecheckContactTerrain"), Agents.Num(), 128, [&](int32 I)
        {
            auto& A = Agents[I];
            if (FVector2D(A.End - A.Start) == Refined[I]) return;
            A.End = A.Start;
            A.EndCursor = A.SourceCursor;
            A.EndStatus = A.Status;
            ValidateStep(I, Refined[I]);
        }, Flags);

#if WITH_DEV_AUTOMATION_TESTS
    for (int32 I = 0; I < StepTrace.Num(); ++I)
    {
        const auto& Agent = Agents[I];
        const auto V = Simulator.getAgentVelocity(I);
        StepTrace[I] = {FVector2D(V.x(), V.y()), FVector2D(Agent.End - Agent.Start) / Delta, Agent.bGuardRejected};
    }
#endif
    Preflight(Agents);
    RejectSweptConflicts(Agents, Origin, 2. * (MaxRadius + MaxSpeed * Delta) + 1.);
    for (int32 I = 0; I < Agents.Num(); ++I)
    {
        auto& Agent = Agents[I];
        if (Agent.ChunkRead && Agent.End != Agent.Start)
        {
            Agent.Status = Agent.EndStatus;
        }
        if (Agent.Formation) FinishFormationStep(Agent, Delta);
        else if (Agent.bCanSettle && (Agent.Status == EFlowNavigationSampleStatus::Guidance
            || Agent.Status == EFlowNavigationSampleStatus::ContinuationAvailable))
        {
            constexpr double QuietSpeed = 15.;
            constexpr float RequiredQuietSeconds = .5f;
            const bool bQuiet = FVector::DistSquaredXY(Agent.Start, Agent.End) <= FMath::Square(QuietSpeed * Delta);
            Agent.QuietSeconds = bQuiet ? Agent.QuietSeconds + float(Delta) : 0;

            // Avoid circling an occupied destination. A stopped body closer to the
            // same goal anchors the crowd from the inside, leaving room for arrivals.
            const double Distance = FVector::DistXY(Agent.End, Agent.Destination);
            if (Agent.CrowdProgressDistanceCm < 0.f || Distance < Agent.CrowdProgressDistanceCm - Agent.Radius * .25)
            {
                Agent.CrowdProgressDistanceCm = Distance;
                Agent.CrowdPathSinceProgressCm = 0.f;
            }
            else Agent.CrowdPathSinceProgressCm += FVector::DistXY(Agent.Start, Agent.End);
            // The field can keep driving into a parked crowd while the ORCA
            // solution slides along its edge. Give a body room to pass a
            // neighbor before treating the obstructed approach as occupied.
            const bool bWasBraking = Agent.bBrakingAtOccupiedGoal;
            Agent.bBrakingAtOccupiedGoal = false;
            if (bWasBraking || Agent.CrowdPathSinceProgressCm >= 2. * UE_PI * Agent.Radius)
            {
                for (size_t J = 0; J < Simulator.getAgentNumAgentNeighbors(I); ++J)
                {
                    const auto& Other = Agents[Simulator.getAgentAgentNeighbor(I, J)];
                    if (Other.MaxSpeed > 0. || Other.Status != EFlowNavigationSampleStatus::Arrived
                        || !Agent.GoalHandle.IsValid() || Agent.GoalHandle != Other.GoalHandle
                        || !Agent.Destination.Equals(Other.Destination, UE_SMALL_NUMBER)
                        || FVector::DistSquaredXY(Other.End, Agent.Destination) >= FMath::Square(Distance)) continue;
                    const double CombinedRadius = Agent.Radius + Other.Radius;
                    const double Contact = CombinedRadius + .25 * FMath::Min(Agent.Radius, Other.Radius);
                    const bool bObstructedApproach = (bWasBraking || Agent.CrowdPathSinceProgressCm >= 2. * UE_PI * CombinedRadius)
                        && SweptConflict(Agent, Other, Agent.FieldVelocity * Horizon);
                    const bool bCirclingInContact = (bWasBraking || Agent.CrowdPathSinceProgressCm >= 2. * UE_PI * FMath::Max(Agent.Radius, Distance))
                        && FVector::DistSquaredXY(Agent.End, Other.End) <= FMath::Square(Contact);
                    if (bObstructedApproach || bCirclingInContact)
                    {
                        Agent.bBrakingAtOccupiedGoal = true;
                        break;
                    }
                }
            }
            if (Agent.QuietSeconds >= RequiredQuietSeconds)
                Agent.Status = EFlowNavigationSampleStatus::Arrived;
        }
        else
        {
            Agent.bBrakingAtOccupiedGoal = false;
            Agent.CrowdProgressDistanceCm = -1.f;
            Agent.CrowdPathSinceProgressCm = 0.f;
        }
        if (Agent.End == Agent.Start || Agent.ChunkRead) continue;
        const auto& Domain = *Agent.Field->GetDomain();
        Agent.End.Z = HeightAt(Domain, Agent.End, CellAt(Domain, Agent.End)) + Agent.GroundOffset;
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (!StepTrace.IsEmpty()) OnOrcaStepForTests().Broadcast(Agents, StepTrace, Delta);
#endif
}
}
