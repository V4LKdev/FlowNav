#include "FlowNavigationMassAvoidance.h"
#include "FlowFormationActorScene.h"
#include "Engine/World.h"

#include "CoreGlobals.h"
#include "DrawDebugHelpers.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationMassDoorway.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationMassFragments.h"
#include "FlowNavigationMassGroup.h"
#include "MassCommonFragments.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"

namespace UE::FlowNavigation::Mass
{
void AddSampleDemand(const FFlowNavigationSample& Sample, TSet<FFlowNavigationChunkDemand>& Demands)
{
    if (Sample.Status!=EFlowNavigationSampleStatus::Outside
        && Sample.Status!=EFlowNavigationSampleStatus::UnavailableCoverage
        && Sample.Status!=EFlowNavigationSampleStatus::StaleRequest
        && Sample.Status!=EFlowNavigationSampleStatus::StaleDomain)
        Demands.Add({Sample.Tile,Sample.RouteStageId,false});
    if (Sample.Continuation.bAvailable)
        Demands.Add({Sample.Continuation.DestinationTile,Sample.Continuation.DestinationStageId,true});
}

bool FOrcaFrame::Gather(FMassExecutionContext& Chunk, const FFlowNavigationMassGroupFragment& Group,
    TSet<FFlowNavigationChunkDemand>* Demands)
{
    auto* Owner = Group.Owner.Get();
    const auto* Goal = Group.Goal.Get();
    if (!Owner || !Owner->UsesFlowAvoidance() || !Group.AvoidanceDomainGuid.IsValid() || Group.AgentRadiusCm <= 0)
        return false;

    const FFlowFormationOrder* Order = Owner->GetFormationOrder();
    if (Order && Order->Shape == EFlowFormationShape::Loose) Order = nullptr;
    if (!Order && !Goal) return false;
    if (Order) OrderPins.Add(Owner->GetWorld()->GetSubsystem<UFlowFormationSubsystem>()->Pin(Order->Handle));
    auto* Doorway = Group.bChunked || Order ? nullptr : Owner->TrafficDoorway.Get();
    if (!IsValid(Doorway) || Doorway->GetWorld() != Owner->GetWorld()) Doorway = nullptr;
    if (Doorway && !Doorway->bYieldingEnabled)
    {
        Doorway->ResetTraffic();
        Doorway = nullptr;
    }
    const FVector Destination = Order ? Owner->GetFormationDestination() : Goal->GetActorLocation();
    const bool bHasOrder = Doorway && !Goal->IsRequestSuppressed() && (Group.Field
        || Group.Status == EFlowNavigationSampleStatus::Pending || Group.Status == EFlowNavigationSampleStatus::StaleRequest);
    const double Radius = Order ? 0. : FMath::Clamp<double>(Owner->OrcaArrivalRadiusCm, 0., 2000.);
    const auto Transforms = Chunk.GetFragmentView<FTransformFragment>();
    const auto Velocities = Chunk.GetFragmentView<FMassVelocityFragment>();
    const auto States = Chunk.GetFragmentView<FFlowNavigationMassMovementFragment>();
    auto& Agents = Batches.FindOrAdd(Group.AvoidanceDomainGuid);
    for (FMassExecutionContext::FEntityIterator I = Chunk.CreateEntityIterator(); I; ++I)
    {
        const FVector Position = Transforms[I].GetTransform().GetLocation();
        if (Position.ContainsNaN()) continue;
        FFlowNavigationSample Sample;
        if (Group.ChunkReadContext && Demands)
        {
            const auto& State = States[I];
            const bool bBound = State.Generation == Group.Generation && State.bHasRouteStage;
            Sample = Group.ChunkReadContext->Sample(Position, bBound ? State.RouteStageId : 0,
                bBound ? State.RouteContextId : 0);
            AddSampleDemand(Sample, *Demands);
            if (Order && State.FormationId == Order->Handle.Id && State.FormationRank != INDEX_NONE)
            {
                const double Reach = 24. * Group.ChunkReadContext->GetCellSizeCm();
                const auto DemandSlot = [&](FVector2D XY)
                {
                    if (FVector2D::DistSquared(XY, FVector2D(Position)) > FMath::Square(Reach)) return;
                    const auto Slot = Group.ChunkReadContext->Sample(FVector(XY, Position.Z));
                    if (Slot.Tile != Sample.Tile || Slot.RouteStageId != Sample.RouteStageId)
                        AddSampleDemand(Slot, *Demands);
                };
                DemandSlot(State.FormationSlot);
                if (State.FormationSlot != State.FormationTerminalSlot) DemandSlot(State.FormationTerminalSlot);
            }
        }
        auto& Agent = Agents.Add_GetRef(PrepareOrcaAgent(Chunk.GetEntity(I), Position, Velocities[I].Value,
            Group, States[I], Destination, Doorway, bHasOrder, Radius, Delta, Group.ChunkReadContext ? &Sample : nullptr, Order != nullptr));
        if (Order)
        {
            FFormationBody& Body = FormationBodies[FormationBodies.Emplace()];
            Body.Order = Order;
            Body.RecoveryCohort = Owner;
            Body.PreviousId = States[I].FormationId;
            Body.Rank = States[I].FormationRank;
            Body.QuietSeconds = States[I].FormationQuietSeconds;
            Body.bParked = States[I].bFormationParked;
            Agent.Formation = &Body;
            Agent.TrafficGroup = Order->TrafficGroup;
        }
        Agent.bPassArrivedBodies = Radius > 0. && !Agent.bCanSettle && !Agent.BrakingTerrain;
        Agent.TurnRate = FMath::IsFinite(Owner->FacingTurnRate) ? Owner->FacingTurnRate : 0;
        if (Owner->bCaptureMovementDebug || Owner->bDrawMovementDebug) DebugOwners.Add(Agent.BodyId, Owner);
        if (Doorway) TrafficOwners.Add(Agent.BodyId, Doorway);
    }
    return true;
}

void FOrcaFrame::Solve(UWorld* World, TMap<FFlowNavigationRequestHandle,TSet<FFlowNavigationChunkDemand>>& Demands)
{
    auto* Registry = World ? World->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    auto* Actors = Registry ? Registry->GetActorScene() : nullptr;
    if (Actors && !Actors->HasMembers()) Actors = nullptr;
    if (Actors)
    {
        Actors->Gather(Batches, Delta);
        FormationSteering = Actors->ShareSteering(FormationSteering);
    }
    struct FTrafficBatch
    {
        FGuid Domain;
        TArray<FOrcaAgent*, TInlineAllocator<128>> Agents;
        bool bConflictingBakes = false;
    };

    for (auto It=Solvers.CreateIterator(); It; ++It)
        if (!Batches.Contains(It.Key())) It.RemoveCurrent();
    TMap<AFlowNavigationMassDoorway*, FTrafficBatch> Traffic;
    for (auto& Batch : Batches)
    {
        Batch.Value.Sort([](const auto& A, const auto& B) { return A.BodyId < B.BodyId; });
        for (auto& Agent : Batch.Value)
        {
            const auto* Doorway = TrafficOwners.Find(Agent.BodyId);
            if (!Doorway) continue;
            auto& Queue = Traffic.FindOrAdd(*Doorway);
            if (Queue.Agents.IsEmpty()) Queue.Domain = Batch.Key;
            Queue.bConflictingBakes |= Queue.Domain != Batch.Key;
            Queue.Agents.Add(&Agent);
        }
    }
    for (auto& Pair : Traffic)
    {
        if (Pair.Value.bConflictingBakes)
        {
            Pair.Key->ResetTraffic();
            Pair.Key->Status.bConflictingBakes = true;
            continue;
        }
        Pair.Key->PrepareTraffic(Pair.Value.Agents, Delta);
    }
    auto* Requests = World ? World->GetSubsystem<UFlowNavigationRequestSubsystem>() : nullptr;
    bool bNeedsSteering = FormationBodies.Num() || Actors;
    for (const auto& Batch : Batches)
        if (!bNeedsSteering && Batch.Value.Num() > 1)
            bNeedsSteering = Batch.Value.ContainsByPredicate([&](const auto& A) { return A.GoalHandle != Batch.Value[0].GoalHandle; });
    if (!FormationSteering && bNeedsSteering) FormationSteering = MakeShared<FFormationSteering>();
    if (FormationSteering) FormationSteering->BeginFrame();
    for (auto& Batch : Batches)
    {
        if (FormationBodies.Num() || Actors) FormationSteering->Apply(Batch.Value, Delta);
        if (FormationSteering && Requests) FormationSteering->ApplyPassageTraffic(Batch.Key, Batch.Value, Delta, *Requests);
        SolveOrca(Batch.Value, Delta, Solvers.FindOrAdd(Batch.Key), [Actors](auto& Bodies)
        { if (Actors) Actors->Preflight(Bodies); });
        for (const auto& Agent : Batch.Value)
        {
            Steps.Add(Agent.BodyId, &Agent);
            if (Agent.MissingCrossing)
                if (auto* Occupied = Demands.Find(Agent.GoalHandle))
                    Occupied->Add(*Agent.MissingCrossing);
            if (const auto* Owner = DebugOwners.Find(Agent.BodyId)) CaptureDebug(Agent, **Owner);
        }
    }
    if (Actors) Actors->Commit(Batches, Delta);
    if (Requests)
        for (const auto& Batch : Batches) Requests->ObserveMovingBodies(Batch.Key, Batch.Value, Delta);
    if (FormationSteering)
    {
        FormationSteering->EndFrame();
        if (FormationSteering->IsEmpty()) FormationSteering.Reset();
    }
}

bool FOrcaFrame::Commit(FMassEntityHandle Entity, FTransform& Transform, FMassVelocityFragment& Velocity,
    FMassDesiredMovementFragment& Intent, FFlowNavigationMassMovementFragment& State) const
{
    const auto* Step = Steps.Find(MassBodyId(Entity));
    if (!Step) return false;

    const auto& Agent = **Step;
    State.Status = Agent.Status;
    if (const auto* F = Agent.Formation)
    {
        State.FormationId = F->Order->Handle.Id;
        State.FormationRank = F->Rank;
        State.FormationSlot = F->Slot;
        State.FormationTerminalSlot = F->Terminal;
        State.FormationFacing = F->Facing;
        State.FormationColumns = F->Columns;
        State.FormationQuietSeconds = F->QuietSeconds;
        State.bFormationParked = F->bParked;
    }
    else if (State.FormationRank != INDEX_NONE)
    {
        State.FormationId.Invalidate();
        State.FormationRank = INDEX_NONE;
        State.FormationColumns = 0;
        State.FormationQuietSeconds = 0.f;
        State.bFormationParked = false;
    }
    if (Agent.ChunkRead)
    {
        // The swept-disc veto rolls back both position and route cursor together.
        const auto& Cursor = Agent.Start == Agent.End ? Agent.SourceCursor : Agent.EndCursor;
        if (Cursor.Stage > 0 && Agent.Status != EFlowNavigationSampleStatus::StaleRequest
            && Agent.Status != EFlowNavigationSampleStatus::StaleDomain)
        {
            State.bHasRouteStage = true;
            State.RouteStageId = Cursor.Stage;
            State.RouteContextId = Cursor.Context;
            State.FieldPublication = Cursor.Publication;
            State.CurrentTile = Cursor.Tile;
        }
        State.ImminentTile = Cursor.NextTile;
        State.ImminentStageId = Cursor.NextStage;
    }
    State.RecoveryCell = Agent.RecoveryCell;
    State.OrcaQuietSeconds = Agent.QuietSeconds;
    State.bBrakingAtOccupiedGoal = Agent.bBrakingAtOccupiedGoal;
    State.CrowdProgressDistanceCm = Agent.CrowdProgressDistanceCm;
    State.CrowdPathSinceProgressCm = Agent.CrowdPathSinceProgressCm;
    const FVector Moved = Agent.End - Agent.Start;
    Transform.SetLocation(Agent.End);
    const auto Face = [&](const FVector2D& Direction)
    {
        const double Heading = FMath::RadiansToDegrees(FMath::Atan2(Direction.Y, Direction.X));
        const double Yaw = Agent.TurnRate > 0 ? FMath::FixedTurn(Transform.Rotator().Yaw, Heading, Agent.TurnRate * Delta) : Heading;
        Transform.SetRotation(FRotator(0, Yaw, 0).Quaternion());
    };
    if (Delta > 0 && Moved.SizeSquared2D() > 0)
    {
        Velocity.Value = Moved / Delta;
        Intent.DesiredVelocity = FVector(Moved.X, Moved.Y, 0) / Delta;
        const double Speed = Moved.Size2D() / Delta;
        if (Speed >= (Agent.TurnRate > 0 ? 12. : UE_DOUBLE_SMALL_NUMBER)) Face(FVector2D(Moved));
    }
    // Once settled, look along the rank again after a sideways avoidance step.
    // Use the ordinary visual turn limit and leave the physical step untouched.
    if (Agent.Formation && State.bFormationParked && Agent.TurnRate > 0 && Delta > 0
        && !State.FormationFacing.IsNearlyZero()
        && (FVector2D(Transform.GetRotation().GetForwardVector()) | State.FormationFacing) < 1. - 1.e-6)
        Face(State.FormationFacing);
    Intent.DesiredFacing = Transform.GetRotation();
    return true;
}

void FOrcaFrame::CaptureDebug(const FOrcaAgent& Agent, AFlowNavigationMassGroup& Owner) const
{
    auto& Snapshot = Owner.MovementDebug;
    if (Snapshot.Frame != GFrameCounter)
    {
        Snapshot.Frame = GFrameCounter;
        Snapshot.Agents = Snapshot.Moving = Snapshot.Arrived = Snapshot.WaitingForDoor = Snapshot.GuardRejected = 0;
        Snapshot.Samples.Reset(FFlowNavigationMassMovementDebug::MaxSamples);
    }

    const FVector2D Applied = Delta > 0 ? FVector2D(Agent.End - Agent.Start) / Delta : FVector2D::ZeroVector;
    Snapshot.Moving += Applied.SizeSquared() > 1.;
    Snapshot.Arrived += Agent.Status == EFlowNavigationSampleStatus::Arrived;
    Snapshot.WaitingForDoor += Agent.bWaitingForDoor;
    Snapshot.GuardRejected += Agent.bGuardRejected;
    const int32 Stride = FMath::Max(1, FMath::DivideAndRoundUp(Owner.GetSpawnedCount(),
        FFlowNavigationMassMovementDebug::MaxSamples));
    bool bSample = Snapshot.Agents++ % Stride == 0;
#if WITH_DEV_AUTOMATION_TESTS
    if (Owner.bCaptureUnsettledForTest) bSample = Agent.Status != EFlowNavigationSampleStatus::Arrived;
#endif
    if (bSample && Snapshot.Samples.Num() < FFlowNavigationMassMovementDebug::MaxSamples)
    {
        if (Owner.bDrawMovementDebug)
        {
            auto* World = Owner.GetWorld();
            const FVector Start = Agent.End + FVector(0,0,36);
            DrawDebugDirectionalArrow(World, Start, Start+FVector(Agent.FieldVelocity*.35,0), 18, FColor(65,165,255),false,0,0,2);
            const FVector Raised = Start + FVector(0,0,8);
            if (!Applied.IsNearlyZero())
                DrawDebugDirectionalArrow(World, Raised, Raised+FVector(Applied*.35,0), 18, FColor(76,235,148),false,0,0,2);
            if (Agent.bGuardRejected) DrawDebugPoint(World, Raised, 8, FColor::Red, false, 0);
        }
        Snapshot.Samples.Add({Agent.End, Agent.FieldVelocity, Agent.Preferred, Applied,
            Agent.Status, Agent.bWaitingForDoor, Agent.bGuardRejected});
    }
}
}
