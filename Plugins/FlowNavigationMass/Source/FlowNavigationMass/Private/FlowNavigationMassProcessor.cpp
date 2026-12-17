#include "FlowNavigationMassProcessor.h"
#include "Misc/CommandLine.h"
#include "FlowNavigationMassFragments.h"
#include "FlowNavigationMassGroup.h"
#include "FlowNavigationMassAvoidance.h"
#include "FlowNavigationMassSurface.h"
#include "FlowNavigationMassExecutionObserver.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationChunkReadContext.h"
#include "Engine/World.h"
#include "MassCommonFragments.h"
#include "MassCommonTypes.h"
#include "MassExecutionContext.h"
#include "MassMovementFragments.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

namespace Surface = UE::FlowNavigation::Mass;

namespace
{
EFlowNavigationSampleStatus WaitingStatus(EFlowNavigationRequestState State)
{
    switch (State)
    {
    case EFlowNavigationRequestState::Pending: return EFlowNavigationSampleStatus::Pending;
    case EFlowNavigationRequestState::Cancelled: return EFlowNavigationSampleStatus::Cancelled;
    case EFlowNavigationRequestState::InvalidGoal: return EFlowNavigationSampleStatus::InvalidGoal;
    case EFlowNavigationRequestState::StaleDomain: return EFlowNavigationSampleStatus::StaleDomain;
    case EFlowNavigationRequestState::StaleRequest: return EFlowNavigationSampleStatus::StaleRequest;
    case EFlowNavigationRequestState::Failed: return EFlowNavigationSampleStatus::Failed;
    default: return EFlowNavigationSampleStatus::Unavailable;
    }
}

EFlowNavigationSampleStatus CrossingFailureStatus(const FString& Error)
{
    if (Error.Contains(TEXT("Stale"),ESearchCase::IgnoreCase)
        || Error.Contains(TEXT("altered"),ESearchCase::IgnoreCase))
        return EFlowNavigationSampleStatus::StaleRequest;
    if (Error.Contains(TEXT("support"),ESearchCase::IgnoreCase)
        || Error.Contains(TEXT("physically"),ESearchCase::IgnoreCase))
        return EFlowNavigationSampleStatus::Blocked;
    if (Error.Contains(TEXT("unavailable"),ESearchCase::IgnoreCase))
        return EFlowNavigationSampleStatus::WaitingDownstreamDependency;
    return EFlowNavigationSampleStatus::Failed;
}
}

UFlowNavigationMassProcessor::UFlowNavigationMassProcessor() : Query(*this)
{
    bAutoRegisterWithProcessingPhases = true;
    bRequiresGameThreadExecution = true; // Runtime API and its shared pins are owner-thread-only.
    ExecutionFlags = int32(EProcessorExecutionFlags::AllNetModes);
    ExecutionOrder.ExecuteInGroup = UE::Mass::ProcessorGroupNames::Movement;
}

void UFlowNavigationMassProcessor::ConfigureQueries(const TSharedRef<FMassEntityManager>&)
{
    Query.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadWrite);
    Query.AddRequirement<FMassVelocityFragment>(EMassFragmentAccess::ReadWrite);
    Query.AddRequirement<FMassDesiredMovementFragment>(EMassFragmentAccess::ReadWrite);
    Query.AddRequirement<FFlowNavigationMassMovementFragment>(EMassFragmentAccess::ReadWrite);
    Query.AddSharedRequirement<FFlowNavigationMassGroupFragment>(EMassFragmentAccess::ReadWrite);
    Query.AddTagRequirement<FMassCustomMovementTag>(EMassFragmentPresence::All);
    Query.AddSubsystemRequirement<UFlowNavigationRequestSubsystem>(EMassFragmentAccess::ReadWrite);
}

void UFlowNavigationMassProcessor::Execute(FMassEntityManager&, FMassExecutionContext& Context)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_MassMovement);
    check(IsInGameThread());
    for (auto It=GoalPositions.CreateIterator();It;++It) if (!It.Key().IsValid()) It.RemoveCurrent();

    const double FrameTime = FMath::Clamp(double(Context.GetDeltaTimeSeconds()), 0., .1);
    int32 Steps = 1;
#if WITH_DEV_AUTOMATION_TESTS
    static const bool bCompareCadence = FParse::Param(FCommandLine::Get(),TEXT("FlowCompareMotionCadence"));
    if (bCompareCadence) Steps = FMath::Max(1,FMath::RoundToInt(FrameTime*60.));
#endif
    for (int32 I=0; I<Steps; ++I) SimulateStep(Context, FrameTime/Steps);
}

void UFlowNavigationMassProcessor::SimulateStep(FMassExecutionContext& Context, double Delta)
{
    // Chunk residency demand is collected in a separate pass before any entity
    // samples or moves. The Runtime manager consumes one deduplicated batch per
    // group/frame and pins its read context at the integration seam below.
    TMap<FFlowNavigationRequestHandle,TSet<FFlowNavigationChunkDemand>> AggregatedChunkDemands;
    TMap<FFlowNavigationRequestHandle,TArray<FVector>> AggregatedPositions;
    TSet<FFlowNavigationRequestHandle> MissingReadHandles;
    Surface::FOrcaFrame Orca(Delta, AvoidanceSolvers, FormationSteering);
    Query.ForEachEntityChunk(Context,[this,&AggregatedChunkDemands,&AggregatedPositions,&MissingReadHandles,
        &Orca](FMassExecutionContext& Chunk)
    {
        auto& Group=Chunk.GetMutableSharedFragment<FFlowNavigationMassGroupFragment>();
        auto& Requests=Chunk.GetMutableSubsystemChecked<UFlowNavigationRequestSubsystem>();
        auto* Owner = Group.Owner.Get();
        const auto* Formation = Owner ? Owner->GetFormationOrder() : nullptr;
        auto* Goal = Formation ? Formation->GetSourceGoal() : Group.Goal.Get();
        const bool bGoalInWorld = IsValid(Goal) && Goal->GetWorld() == Requests.GetWorld();
        const bool bCanBind = Owner && (bGoalInWorld || (Formation && Formation->GetRequest().IsValid()));
        if (Group.LastFrame != GFrameCounter)
        {
            Group.LastFrame = GFrameCounter;
            if (bCanBind)
            {
                if (bGoalInWorld && (!Formation || Formation->GetRequest() == Goal->GetRequestHandle()))
                {
                    const FVector Current = Goal->GetActorLocation();
                    const FVector* Known = GoalPositions.Find(Goal);
                    const FVector Last = Known ? *Known : Group.InitialGoalPosition;
                    if (!Current.Equals(Last, .001) && !Goal->IsEditingGoal() && !Goal->IsRequestSuppressed())
                    {
                        const bool bResume = Requests.GetRequestInfo(Goal->GetRequestHandle()).State
                            == EFlowNavigationRequestState::Cancelled;
                        Requests.RefreshGoal(*Goal, bResume);
                    }
                    GoalPositions.Add(Goal,Current);
                }
                const auto Handle = Owner->GetMovementRequestHandle();
                Group.bChunked=Requests.IsChunkedRequest(Handle);
                Group.AvoidanceDomainGuid = Requests.GetRequestDomainGuid(Handle);
                const auto Info = Requests.GetRequestInfo(Handle);
                const auto Field = !Group.bChunked && Info.State==EFlowNavigationRequestState::Ready
                    ? Requests.PinField(Handle) : nullptr;
                // Traffic reprices the same immutable order. New terrain, goals,
                // cancellation and rebinding still reset the entity cursor.
                const bool bRebound=Handle!=Group.Handle || bool(Field)!=bool(Group.Field)
                    || (Field && Group.Field && Field->GetRevision()!=Group.Field->GetRevision());
                if (bRebound && Group.Generation==MAX_int64)
                { Group.Field.Reset(); Group.Status=EFlowNavigationSampleStatus::Failed; }
                else
                {
                    if (bRebound) ++Group.Generation;
                    Group.Handle=Handle; Group.Field=Field;
                    Group.Status=Field ? EFlowNavigationSampleStatus::Guidance
                        : Group.bChunked && Info.State==EFlowNavigationRequestState::Pending
                            ? EFlowNavigationSampleStatus::WaitingTerrainChunk : WaitingStatus(Info.State);
                }
            }
            else { Group.Field.Reset(); Group.Handle={}; Group.Status=EFlowNavigationSampleStatus::Unavailable; }
        }
        if (!bCanBind)
        {
            Group.Field.Reset(); Group.Handle={}; Group.bChunked=false; Group.bHierarchical=false;
            Group.BrakingTerrain.Reset(); Group.ChunkReadContext.Reset(); Group.ChunkDemands.Reset();
            Group.Status=EFlowNavigationSampleStatus::Unavailable;
            return;
        }
        const auto Handle=Group.Handle;
        Group.bHierarchical=Requests.IsHierarchicalRequest(Handle);
        if (!Group.bChunked)
        {
            Group.BrakingTerrain.Reset();
            Group.ChunkReadContext.Reset();
            Orca.Gather(Chunk, Group);
            return;
        }
        if (Group.ChunkPinFrame!=GFrameCounter)
        {
            Group.ChunkPinFrame=GFrameCounter;
            const double Now = Requests.GetWorld()->GetTimeSeconds();
            const auto Previous = Group.ChunkReadContext;
            if (Now >= Group.BrakingTerrainUntil) Group.BrakingTerrain.Reset();
            Group.ChunkReadContext=Requests.PinChunkReadContext(Handle);
            if (Group.bHierarchical && !Group.ChunkReadContext
                && (Requests.GetRequestInfo(Handle).State==EFlowNavigationRequestState::Pending
                    || Requests.GetRequestInfo(Handle).State==EFlowNavigationRequestState::Ready))
                Group.Status=EFlowNavigationSampleStatus::WaitingForBudget;
            const uint64 Binding=Group.ChunkReadContext ? Group.ChunkReadContext->GetBindingGeneration()
                : uint64(Requests.GetRequestInfo(Handle).Revision);
            if (Binding!=Group.RouteGeneration)
            {
                if (Previous && Group.ChunkReadContext && !Group.BrakingTerrain)
                {
                    Group.BrakingTerrain = Previous;
                    Group.BrakingTerrainUntil = Now + Group.BrakingSeconds;
                }
                Group.RouteGeneration=Binding;
                if (Group.Generation==MAX_int64)
                { Group.ChunkReadContext.Reset(); Group.Status=EFlowNavigationSampleStatus::Failed; return; }
                ++Group.Generation;
            }
        }
        const auto Transforms=Chunk.GetFragmentView<FTransformFragment>();
        auto& Demands=AggregatedChunkDemands.FindOrAdd(Group.Handle);
        const bool bGathered = Group.bHierarchical && Orca.Gather(Chunk,Group,&Demands);
        const auto States=Chunk.GetFragmentView<FFlowNavigationMassMovementFragment>();
        if (!Group.ChunkReadContext) MissingReadHandles.Add(Group.Handle);
        for (FMassExecutionContext::FEntityIterator I=Chunk.CreateEntityIterator();I;++I)
        {
            // Preserve a complete positional fallback for this shared handle.
            // If any cohort lacks a view, one replacement batch must still
            // contain occupied positions from every other cohort of that handle.
            if (Group.bHierarchical || !Group.ChunkReadContext)
                AggregatedPositions.FindOrAdd(Group.Handle).Add(Transforms[I].GetTransform().GetLocation());
            const auto& State=States[I];
            if (Group.ChunkReadContext && !bGathered)
            {
                const bool bBound=State.Generation==Group.Generation && State.bHasRouteStage;
                const auto Sample=Group.ChunkReadContext->Sample(Transforms[I].GetTransform().GetLocation(),
                    bBound ? State.RouteStageId : 0, bBound ? State.RouteContextId : 0);
                Surface::AddSampleDemand(Sample, Demands);
            }
        }
    });

    // The goals survive a formation forking its order. Retire only the old
    // aggregated Mass occupancy. Followers and other groups keep their leases.
    if (!OccupiedRequests.IsEmpty())
    {
        const auto* Requests = Context.GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
        for (auto It = OccupiedRequests.CreateIterator(); It; ++It)
            if (!AggregatedChunkDemands.Contains(*It))
            {
                if (Requests) Requests->SubmitChunkDemand(*It, {});
                It.RemoveCurrent();
            }
    }
    for (const auto& Pair : AggregatedChunkDemands) OccupiedRequests.Add(Pair.Key);
    Orca.Solve(Context.GetWorld(), AggregatedChunkDemands);

    TSet<FFlowNavigationRequestHandle> SubmittedRequests;
    Query.ForEachEntityChunk(Context,[&AggregatedChunkDemands,&AggregatedPositions,&MissingReadHandles,
        &SubmittedRequests,&Orca,Delta](FMassExecutionContext& Chunk)
    {
        auto& Group = Chunk.GetMutableSharedFragment<FFlowNavigationMassGroupFragment>();
        auto& Requests = Chunk.GetSubsystemChecked<UFlowNavigationRequestSubsystem>();
        if (Group.bChunked && Group.ChunkReadFrame!=GFrameCounter)
        {
            Group.ChunkReadFrame=GFrameCounter;
            if (const auto* Demands=AggregatedChunkDemands.Find(Group.Handle)) Group.ChunkDemands=Demands->Array();
            else Group.ChunkDemands.Reset();
            if (!SubmittedRequests.Contains(Group.Handle))
            {
                SubmittedRequests.Add(Group.Handle);
                if (MissingReadHandles.Contains(Group.Handle))
                {
                    if (const auto* Positions=AggregatedPositions.Find(Group.Handle); Positions && !Positions->IsEmpty())
                        Requests.SubmitChunkPositions(Group.Handle,*Positions);
                }
                else Requests.SubmitChunkDemand(Group.Handle,Group.ChunkDemands);
            }
        }
        const auto Transforms = Chunk.GetMutableFragmentView<FTransformFragment>();
        const auto Velocities = Chunk.GetMutableFragmentView<FMassVelocityFragment>();
        const auto Intents = Chunk.GetMutableFragmentView<FMassDesiredMovementFragment>();
        const auto States = Chunk.GetMutableFragmentView<FFlowNavigationMassMovementFragment>();
#if WITH_DEV_AUTOMATION_TESTS
        const auto* Observation = UE::FlowNavigation::Mass::ExecutionObservation::Find(Requests.GetWorld());
        const double ObservedSeconds = Observation ? Requests.GetWorld()->GetTimeSeconds() : 0;
#endif
        for (FMassExecutionContext::FEntityIterator I=Chunk.CreateEntityIterator();I;++I)
        {
            auto& State=States[I];
            auto& Transform=Transforms[I].GetMutableTransform();
#if WITH_DEV_AUTOMATION_TESTS
            const FVector ObservedFrameStart = Observation ? Transform.GetLocation() : FVector::ZeroVector;
            const auto Observe = [&](UE::FlowNavigation::Mass::ExecutionObservation::FEvent Event)
            {
                if (!Observation) return;
                Event.Entity = Chunk.GetEntity(I); Event.Group = Group.GroupId; Event.Request = Group.Handle;
                Event.Frame = GFrameCounter; Event.Binding = Group.RouteGeneration;
                Event.GroupGeneration = Group.Generation; Event.Stage = State.RouteStageId;
                Event.Context = State.RouteContextId; Event.Publication = State.FieldPublication;
                Event.SimulationSeconds = ObservedSeconds; Event.DeltaSeconds = Delta;
                Event.FrameAllowanceCm = FMath::Max(0., double(Group.SpeedCmPerSecond) * Delta);
                Event.GroundOffsetCm = Group.GroundOffsetCm; Event.Status = State.Status;
                Event.Transform = Transform.GetLocation(); Event.Velocity = Velocities[I].Value;
                Event.Intent = Intents[I].DesiredVelocity;
                Observation->Record(Observation->User, Event);
            };
#endif
            Velocities[I].Value=FVector::ZeroVector;
            Intents[I].DesiredVelocity=FVector::ZeroVector;
            Intents[I].DesiredFacing=Transform.GetRotation();
            if (State.Generation!=Group.Generation)
            {
                State.Generation=Group.Generation; State.RecoveryCell=INDEX_NONE;
                State.OrcaQuietSeconds=0;
                State.bHasRouteStage=false; State.RouteStageId=0; State.RouteContextId=0; State.FieldPublication=0;
                State.CurrentTile={}; State.ImminentTile={}; State.ImminentStageId=0;
            }
            if (Orca.Commit(Chunk.GetEntity(I), Transform, Velocities[I], Intents[I], State)) continue;
            State.OrcaQuietSeconds = 0;
            State.bBrakingAtOccupiedGoal = false;
            State.CrowdProgressDistanceCm = -1.f;
            State.CrowdPathSinceProgressCm = 0.f;
            if (Group.bChunked && Group.ChunkReadContext)
            {
                const auto& Read=*Group.ChunkReadContext;
                const FVector Before=Transform.GetLocation();
                FVector Position=Before; Position.Z-=Group.GroundOffsetCm;
                double Remaining=FMath::Max(0.,double(Group.SpeedCmPerSecond)*Delta);
                const auto Record=[&State](const FFlowNavigationSample& Sample)
                {
                    State.Status=Sample.Status;
                    if (Sample.RouteStageId>0 && Sample.Status!=EFlowNavigationSampleStatus::StaleRequest
                        && Sample.Status!=EFlowNavigationSampleStatus::StaleDomain
                        && Sample.Status!=EFlowNavigationSampleStatus::InvalidGoal
                        && Sample.Status!=EFlowNavigationSampleStatus::Cancelled
                        && Sample.Status!=EFlowNavigationSampleStatus::Failed)
                    {
                        State.bHasRouteStage=true; State.RouteStageId=Sample.RouteStageId;
                        State.RouteContextId=Sample.RouteContextId; State.CurrentTile=Sample.Tile;
                        State.FieldPublication=Sample.FieldPublication;
                    }
                    State.ImminentStageId=Sample.Continuation.bAvailable ? Sample.Continuation.DestinationStageId : 0;
                    State.ImminentTile=Sample.Continuation.bAvailable ? Sample.Continuation.DestinationTile : Sample.Tile;
                };
                Record(Read.Sample(Position,State.RouteStageId,State.RouteContextId));
                // Floating subtraction may leave a sub-resolution remainder
                // after the whole horizontal movement allowance was consumed.
                for (int32 Step=0; Step<16 && Remaining>UE_DOUBLE_SMALL_NUMBER; ++Step)
                {
                    const double Limit=FMath::Min(Remaining,Read.GetCellSizeCm()*.25);
                    if (!(Limit>0)) break;
                    FVector Candidate=Position; FFlowNavigationSample After;
#if WITH_DEV_AUTOMATION_TESTS
                    UE::FlowNavigation::Mass::ExecutionObservation::FEvent ObservedStep;
                    if (Observation)
                    {
                        ObservedStep.Before = Position; ObservedStep.Substep = Step; ObservedStep.LimitCm = Limit;
                        ObservedStep.BeforeSample = Read.Sample(Position,State.RouteStageId,State.RouteContextId);
                    }
                    const auto ObserveStep = [&](UE::FlowNavigation::Mass::ExecutionObservation::EKind Kind)
                    {
                        if (!Observation) return;
                        ObservedStep.Kind = Kind; ObservedStep.After = Candidate; ObservedStep.AfterSample = After;
                        Observe(ObservedStep);
                    };
#endif
                    if (!Read.TryAdvance(Position,Limit,State.RouteStageId,State.RouteContextId,Candidate,After))
                    {
                        Record(After);
#if WITH_DEV_AUTOMATION_TESTS
                        ObserveStep(UE::FlowNavigation::Mass::ExecutionObservation::EKind::Rejected);
#endif
                        break;
                    }
                    const double Distance=FVector::DistXY(Position,Candidate);
                    if (!FMath::IsFinite(Distance) || Distance>Limit+1.e-6)
                    {
                        State.Status=EFlowNavigationSampleStatus::Failed;
#if WITH_DEV_AUTOMATION_TESTS
                        ObserveStep(UE::FlowNavigation::Mass::ExecutionObservation::EKind::Rejected);
#endif
                        break;
                    }
                    // Do not adopt a destination cursor without committing its
                    // physical position. Negligible work waits for the next
                    // frame's allowance while retaining the current guidance.
                    if (Distance<=UE_DOUBLE_SMALL_NUMBER)
                    {
#if WITH_DEV_AUTOMATION_TESTS
                        ObserveStep(UE::FlowNavigation::Mass::ExecutionObservation::EKind::Rejected);
#endif
                        break;
                    }
                    Position=Candidate; Remaining=FMath::Max(0.,Remaining-Distance); Record(After);
#if WITH_DEV_AUTOMATION_TESTS
                    ObserveStep(UE::FlowNavigation::Mass::ExecutionObservation::EKind::Accepted);
#endif
                }
                Position.Z+=Group.GroundOffsetCm;
                const FVector Moved=Position-Before;
                Transform.SetLocation(Position);
                if (Moved.SizeSquared2D()>.000001)
                {
                    Transform.SetRotation(FRotator(0,FMath::RadiansToDegrees(FMath::Atan2(Moved.Y,Moved.X)),0).Quaternion());
                    Velocities[I].Value=Delta>0 ? Moved/Delta : FVector::ZeroVector;
                    Intents[I].DesiredVelocity=Moved.GetSafeNormal2D()*Group.SpeedCmPerSecond;
                }
                if (State.Status!=EFlowNavigationSampleStatus::Guidance
                    && State.Status!=EFlowNavigationSampleStatus::ContinuationAvailable)
                    Intents[I].DesiredVelocity=FVector::ZeroVector;
                Intents[I].DesiredFacing=Transform.GetRotation();
#if WITH_DEV_AUTOMATION_TESTS
                if (Observation)
                {
                    UE::FlowNavigation::Mass::ExecutionObservation::FEvent Event;
                    Event.Before = ObservedFrameStart; Event.Before.Z -= Group.GroundOffsetCm;
                    Event.After = Position; Event.After.Z -= Group.GroundOffsetCm;
                    Observe(Event);
                }
#endif
                continue;
            }
            if (Group.bHierarchical)
            {
                State.Status=Group.Status;
#if WITH_DEV_AUTOMATION_TESTS
                if (Observation)
                {
                    UE::FlowNavigation::Mass::ExecutionObservation::FEvent Event;
                    Event.Before = Event.After = Transform.GetLocation();
                    Event.Before.Z -= Group.GroundOffsetCm; Event.After.Z -= Group.GroundOffsetCm;
                    Observe(Event);
                }
#endif
                continue;
            } // No-view admission waits never enter legacy sampling.
            if (Group.bChunked)
            {
                const auto Sample=Requests.SampleChunkRequest(Group.Handle,Transform.GetLocation(),State.RouteStageId,State.RouteContextId);
                State.Status=Sample.Status;
                if(Sample.RouteStageId>0 && Sample.Status!=EFlowNavigationSampleStatus::StaleRequest
                    && Sample.Status!=EFlowNavigationSampleStatus::StaleDomain
                    && Sample.Status!=EFlowNavigationSampleStatus::InvalidGoal
                    && Sample.Status!=EFlowNavigationSampleStatus::Cancelled
                    && Sample.Status!=EFlowNavigationSampleStatus::Failed)
                {
                    const bool bInitializing=!State.bHasRouteStage;
                    State.bHasRouteStage=true;State.CurrentTile=Sample.Tile;State.RouteStageId=Sample.RouteStageId;State.RouteContextId=Sample.RouteContextId;State.FieldPublication=Sample.FieldPublication;
                    if(bInitializing) State.ImminentTile=Sample.Tile;
                }
                if(Sample.Status==EFlowNavigationSampleStatus::Guidance)
                {
                    const FVector Before=Transform.GetLocation();
                    FVector Position;
                    if(Requests.TryChunkGuidanceStep(Group.Handle,State.RouteStageId,State.RouteContextId,Before,Sample.Direction,double(Group.SpeedCmPerSecond)*Delta,Position))
                    {Position.Z+=Group.GroundOffsetCm;Transform.SetLocation(Position);Intents[I].DesiredVelocity=Sample.Direction*Group.SpeedCmPerSecond;Velocities[I].Value=Delta>0?(Position-Before)/Delta:FVector::ZeroVector;}
                    else State.Status=EFlowNavigationSampleStatus::Blocked;
                }
                else if(Sample.Status==EFlowNavigationSampleStatus::ContinuationAvailable)
                {
                    State.ImminentTile=Sample.Continuation.DestinationTile;
                    State.ImminentStageId=Sample.Continuation.DestinationStageId;
                    FVector Crossed;FString Error;
                    if(Requests.TryCertifiedChunkCrossing(Group.Handle,Sample.Continuation,Transform.GetLocation(),Crossed,Error))
                    {Crossed.Z+=Group.GroundOffsetCm;Transform.SetLocation(Crossed);State.CurrentTile=Sample.Continuation.DestinationTile;State.ImminentTile=State.CurrentTile;State.RouteStageId=Sample.Continuation.DestinationStageId;State.ImminentStageId=0;State.RecoveryCell=INDEX_NONE;}
                    else State.Status=CrossingFailureStatus(Error);
                }
                continue;
            }
            if (!Group.Field) { State.Status=Group.Status; continue; }
            const auto& Domain=Group.Field->GetDomain();
            if (!Domain) { State.Status=EFlowNavigationSampleStatus::Unavailable; continue; }
            const FVector Before=Transform.GetLocation();
            FVector Position=Before;
            double Remaining=Delta;
            // Like native Mass movement, bound hitches. At most sixteen safe,
            // quarter-cell substeps are accepted. Unconsumed time is dropped.
            for (int32 Step=0;Step<16 && Remaining>0;++Step)
            {
                const auto Sample=Group.Field->SampleAt(Position);
                State.Status=Sample.Status;
                if (Sample.Status!=EFlowNavigationSampleStatus::Guidance) { State.RecoveryCell=INDEX_NONE; break; }
                FVector Direction=Sample.Direction;
                double Limit=Domain->CellSizeCm*.25;
                if (State.RecoveryCell!=INDEX_NONE)
                {
                    const FVector Difference=Surface::CellCenter(*Domain,State.RecoveryCell)-Position;
                    const double Distance=Difference.Size2D();
                    if (Distance<=.001) { State.RecoveryCell=INDEX_NONE; continue; }
                    Direction=FVector(Difference.X/Distance,Difference.Y/Distance,0);
                    Limit=FMath::Min(Limit,Distance);
                }
                const double Distance=FMath::Min(Limit,double(Group.SpeedCmPerSecond)*Remaining);
                FVector Candidate=Position+Direction*Distance;
                if (!Surface::StepIsClear(*Domain,Position,Candidate,Group.Field.Get()))
                {
                    if (State.RecoveryCell!=INDEX_NONE) { State.Status=EFlowNavigationSampleStatus::Blocked; break; }
                    const FVector Center=Surface::CellCenter(*Domain,Sample.Cell);
                    State.RecoveryCell=FVector::DistSquaredXY(Center,Position)>.000001
                        ? Sample.Cell : Group.Field->GetCausalParentCell(Sample.Cell);
                    if (Group.Field->IsCellBlocked(State.RecoveryCell))
                    { State.RecoveryCell=INDEX_NONE; State.Status=EFlowNavigationSampleStatus::Blocked; break; }
                    continue;
                }
                const int32 Cell=Surface::CellAt(*Domain,Candidate);
                Candidate.Z=Surface::HeightAt(*Domain,Candidate,Cell)+Group.GroundOffsetCm;
                Position=Candidate;
                Remaining=FMath::Max(0.,Remaining-Distance/Group.SpeedCmPerSecond);
                Intents[I].DesiredVelocity=Direction*Group.SpeedCmPerSecond;
            }
            const FVector Moved=Position-Before;
            Transform.SetLocation(Position);
            if (Moved.SizeSquared2D()>.000001)
            {
                Transform.SetRotation(FRotator(0,FMath::RadiansToDegrees(FMath::Atan2(Moved.Y,Moved.X)),0).Quaternion());
                Velocities[I].Value=Delta>0 ? Moved/Delta : FVector::ZeroVector;
            }
            if (State.Status!=EFlowNavigationSampleStatus::Guidance) Intents[I].DesiredVelocity=FVector::ZeroVector;
            Intents[I].DesiredFacing=Transform.GetRotation();
        }
    });
}
