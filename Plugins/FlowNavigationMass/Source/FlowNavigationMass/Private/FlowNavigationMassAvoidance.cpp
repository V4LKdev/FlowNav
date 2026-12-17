#include "FlowNavigationMassAvoidance.h"

#include "FlowNavigationMassFragments.h"
#include "FlowNavigationMassDoorway.h"
#include "FlowNavigationMassSurface.h"
#include "FlowNavigationChunkReadContext.h"

namespace UE::FlowNavigation::Mass
{
FOrcaAgent PrepareOrcaAgent(FMassEntityHandle Entity, const FVector& Position, const FVector& Velocity,
    const FFlowNavigationMassGroupFragment& Group, const FFlowNavigationMassMovementFragment& State,
    const FVector& Destination, AFlowNavigationMassDoorway* Doorway, bool bHasOrder, double ArrivalRadius, double Delta,
    const FFlowNavigationSample* ChunkSample, bool bFormation)
{
    FOrcaAgent Agent;
    Agent.BodyId = MassBodyId(Entity);
    Agent.GoalHandle = Group.Handle;
    Agent.Start = Agent.End = Position;
    Agent.Radius = Group.AgentRadiusCm;
    Agent.TrafficGroup = Group.TrafficGroup;
    Agent.GroundOffset = Group.GroundOffsetCm;
    Agent.Status = Group.Status;
    if (Group.Generation == State.Generation)
    {
        Agent.CrowdProgressDistanceCm = State.CrowdProgressDistanceCm;
        Agent.CrowdPathSinceProgressCm = State.CrowdPathSinceProgressCm;
    }
    Agent.Field = Group.Field.Get();
    Agent.Destination = Destination;
    Agent.bHasOrder = bHasOrder;
    if (Group.bHierarchical)
    {
        Agent.ChunkRead = Group.ChunkReadContext.Get();
        if (!Agent.ChunkRead || !ChunkSample) return Agent;
        const bool bBound = Group.Generation == State.Generation && State.bHasRouteStage;
        const auto& Sample = *ChunkSample;
        Agent.SourceCursor = FOrcaRouteCursor(Sample);
        Agent.Status = Sample.Status;
        if (Delta <= 0) return Agent;
        if (Sample.Status != EFlowNavigationSampleStatus::Guidance && Sample.Status != EFlowNavigationSampleStatus::ContinuationAvailable
            && !(bFormation && Sample.Status == EFlowNavigationSampleStatus::Arrived))
        {
            const bool Waiting = Sample.Status == EFlowNavigationSampleStatus::WaitingCoarsePolicy
                || Sample.Status == EFlowNavigationSampleStatus::WaitingLocalField || Sample.Status == EFlowNavigationSampleStatus::WaitingTerrainChunk
                || Sample.Status == EFlowNavigationSampleStatus::WaitingDownstreamDependency;
            if (Waiting && Group.BrakingTerrain)
            {
                Agent.BrakingTerrain = Group.BrakingTerrain.Get();
                Agent.SourceCursor = {};
                Agent.EndStatus = Sample.Status;
                Agent.Velocity = FVector2D(Velocity).GetClampedToMaxSize(Group.SpeedCmPerSecond);
                Agent.MaxSpeed = FMath::Max(0., Agent.Velocity.Size() - Group.SpeedCmPerSecond * Delta / Group.BrakingSeconds);
                Agent.FieldVelocity = Agent.Preferred = Agent.Velocity.GetSafeNormal() * Agent.MaxSpeed;
            }
            return Agent;
        }
        const double Speed = FMath::Min<double>(Group.SpeedCmPerSecond, Agent.ChunkRead->GetCellSizeCm() * 4. / Delta);
        FVector2D Direction(Sample.Direction);
        if (Sample.Continuation.bAvailable)
        {
            // Preserve an incoming diagonal through the certified face when there is room.
            // Limit only the tangent component that would clip the end of this cell pair.
            const FVector2D Incoming = FVector2D(Velocity).GetSafeNormal();
            const FVector2D ExitHeading = Agent.ChunkRead->GetContinuationHeading(Sample);
            const bool HasIncoming = bBound && (Incoming | Direction) > .35 && FVector2D(Velocity).SizeSquared() > 25. * 25.;
            const bool HasExit = (ExitHeading | Direction) > .25;
            const FVector2D Heading = HasIncoming && HasExit ? (Incoming + ExitHeading).GetSafeNormal()
                : HasExit ? ExitHeading : HasIncoming ? Incoming : Direction;
            const double Forward = Heading | Direction;
            if (HasIncoming || HasExit)
            {
                const FVector2D Tangent(-Direction.Y, Direction.X);
                const FVector2D ToCell(Sample.Continuation.DestinationWorldPosition - Position);
                const double HalfCell = Agent.ChunkRead->GetCellSizeCm() * .5;
                const double ToFace = FMath::Max(0., (ToCell | Direction) - HalfCell);
                const double Lead = FMath::Max(Speed * Delta, ToFace + 1.);
                const double Offset = ToCell | Tangent;
                const double Slope = FMath::Clamp((Heading | Tangent) / Forward,
                    (Offset - HalfCell + .05) / Lead, (Offset + HalfCell - .05) / Lead);
                Direction = (Direction + Tangent * Slope).GetSafeNormal();
            }
        }
        Agent.FieldVelocity = Agent.Preferred = Direction * Speed;
        Agent.bCanSettle = ArrivalRadius > 0 && Sample.bHasTravelTime
            && Sample.TravelTimeSeconds * 100 <= ArrivalRadius + Agent.ChunkRead->GetCellSizeCm() * .5
            && FVector::DistSquaredXY(Position, Destination) <= FMath::Square(ArrivalRadius);
        if (bBound && Agent.bCanSettle)
        {
            Agent.QuietSeconds = State.OrcaQuietSeconds;
            Agent.bBrakingAtOccupiedGoal = State.bBrakingAtOccupiedGoal;
            if (State.Status == EFlowNavigationSampleStatus::Arrived)
            {
                Agent.Status = EFlowNavigationSampleStatus::Arrived;
                return Agent;
            }
        }
        Agent.MaxSpeed = Speed;
        Agent.VelocityBounds = Agent.ChunkRead->GetSteeringVelocityBounds(Position, Sample, Speed, WallHorizon, true);
        Agent.Velocity = FVector2D(Velocity).GetClampedToMaxSize(Speed);
        return Agent;
    }
    if (!Agent.Field || !Agent.Field->GetDomain()) return Agent;

    const auto& Domain = *Agent.Field->GetDomain();
    const auto Sample = Agent.Field->SampleAt(Position);
    Agent.Status = Sample.Status;
    if (Delta <= 0 || (Sample.Status != EFlowNavigationSampleStatus::Guidance
        && Sample.Status != EFlowNavigationSampleStatus::Arrived)) return Agent;
    if (Agent.Radius > Domain.Profile.RadiusCm + .001)
    {
        Agent.Status = EFlowNavigationSampleStatus::Blocked;
        return Agent;
    }
    const double Speed = FMath::Min<double>(Group.SpeedCmPerSecond, Domain.CellSizeCm * 4. / Delta);
    Agent.TrafficSpeed = Speed;
    Agent.FieldVelocity = FVector2D(Sample.Direction) * Speed;
    if (bFormation)
    {
        Agent.Preferred = Agent.FieldVelocity;
        Agent.MaxSpeed = Speed;
        Agent.Velocity = FVector2D(Velocity).GetClampedToMaxSize(Speed);
        return Agent;
    }
    if (Sample.Status != EFlowNavigationSampleStatus::Guidance) return Agent;

    // Bound the effective travel cost too, so a nearby goal behind a wall
    // cannot turn an agent on a long detour into an arrival.
    Agent.bCanSettle = ArrivalRadius > 0 && Sample.bHasTravelTime
        && Sample.TravelTimeSeconds * 100. <= ArrivalRadius + Domain.CellSizeCm * .5
        && FVector::DistSquaredXY(Position, Destination) <= FMath::Square(ArrivalRadius);
    if (Agent.bCanSettle && State.Generation == Group.Generation)
    {
        Agent.QuietSeconds = State.OrcaQuietSeconds;
        Agent.bBrakingAtOccupiedGoal = State.bBrakingAtOccupiedGoal;
        if (State.Status == EFlowNavigationSampleStatus::Arrived)
        {
            Agent.Status = EFlowNavigationSampleStatus::Arrived;
            return Agent;
        }
    }

    const int32 PreviousRecovery = State.Generation == Group.Generation ? State.RecoveryCell : INDEX_NONE;
    if (PreviousRecovery != INDEX_NONE)
    {
        const FVector2D Difference(CellCenter(Domain, PreviousRecovery) - Position);
        if (Difference.SizeSquared() > FMath::Square(.001))
        {
            Agent.RecoveryCell = PreviousRecovery;
            Agent.Preferred = (Difference / Delta).GetClampedToMaxSize(Speed);
        }
    }
    if (Agent.RecoveryCell == INDEX_NONE)
        Agent.Preferred = Agent.FieldVelocity;

    if (!ClearDenseMotion(Agent, Agent.Preferred * Delta))
    {
        const FVector2D ToCenter(CellCenter(Domain, Sample.Cell) - Position);
        const int32 Recovery = ToCenter.SizeSquared() > FMath::Square(.001)
            ? Sample.Cell : Agent.Field->GetCausalParentCell(Sample.Cell);
        if (!Agent.Field->IsCellBlocked(Recovery))
        {
            Agent.RecoveryCell = Recovery;
            const FVector2D Difference(CellCenter(Domain, Recovery) - Position);
            Agent.Preferred = (Difference / Delta).GetClampedToMaxSize(Speed);
        }
        if (Agent.Field->IsCellBlocked(Recovery) || !ClearDenseMotion(Agent, Agent.Preferred * Delta))
        {
            Agent.Status = EFlowNavigationSampleStatus::Blocked;
            Agent.bCanSettle = false;
            Agent.bGuardRejected = true;
            return Agent;
        }
    }
    if (Agent.RecoveryCell == INDEX_NONE && Agent.bCanSettle && IsValid(Doorway) && Doorway->bYieldingEnabled)
    {
        // Ease into the crowd at the goal, reaching full flow speed at its radius.
        const double Fraction = FVector::DistXY(Position,Destination) / ArrivalRadius;
        Agent.Preferred *= FMath::Lerp(.45,1.,Fraction);
    }
    Agent.MaxSpeed = Speed;
    Agent.Velocity = FVector2D(Velocity).GetClampedToMaxSize(Speed);
    return Agent;
}

}
