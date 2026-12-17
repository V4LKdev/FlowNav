#include "FlowNavigationFollowerComponent.h"
#include "FlowFormationActorScene.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFormationTrace.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationSurface.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#if WITH_EDITOR
#include "UObject/UnrealType.h"
#endif

using EState = EFlowNavigationFollowState;
using ESample = EFlowNavigationSampleStatus;
EState UFlowNavigationFollowerComponent::FollowState(ESample Status)
{
    switch (Status)
    {
    case ESample::Guidance:
    case ESample::ContinuationAvailable: return EState::Following;
    case ESample::Arrived: return EState::Arrived;
    case ESample::Blocked:
    case ESample::Unreachable: return EState::Blocked;
    case ESample::Outside:
    case ESample::UnavailableCoverage: return EState::OutsideCoverage;
    case ESample::Pending:
    case ESample::StaleRequest:
    case ESample::WaitingCoarsePolicy:
    case ESample::WaitingLocalField:
    case ESample::WaitingTerrainChunk:
    case ESample::WaitingDownstreamDependency:
    case ESample::WaitingForBudget: return EState::Waiting;
    default: return EState::Unavailable;
    }
}

namespace
{
namespace Surface = UE::FlowNavigation::Surface;
bool DenseStep(const FFlowNavigationFieldSnapshot& Field, const FFlowNavigationSample& Sample,
    FVector Position, double Distance, FVector& Next)
{
    const auto& Domain = *Field.GetDomain();
    Next = Position + Sample.Direction * Distance;
    if (!Surface::StepIsClear(Domain, Position, Next, &Field))
    {
        const int32 Parent = Field.GetCausalParentCell(Sample.Cell);
        if (Parent == INDEX_NONE) return false;
        const FVector Delta = Surface::CellCenter(Domain, Parent) - Position;
        Next = Position + Delta.GetSafeNormal2D() * FMath::Min(Distance, Delta.Size2D());
        if (!Surface::StepIsClear(Domain, Position, Next, &Field)) return false;
    }
    const int32 NextCell = Surface::CellAt(Domain, Next);
    Next.Z += Surface::HeightAt(Domain, Next, NextCell) - Surface::HeightAt(Domain, Position, Sample.Cell);
    return true;
}
}

UFlowNavigationFollowerComponent::UFlowNavigationFollowerComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.bStartWithTickEnabled = false;
}

void UFlowNavigationFollowerComponent::OnRegister()
{
    Super::OnRegister();
    State = IsValid(Goal) ? EState::Waiting : EState::Idle;
    SetComponentTickEnabled(true);
}

void UFlowNavigationFollowerComponent::SetComponentTickEnabled(bool bEnabled)
{
    const UWorld* World = GetWorld();
    Super::SetComponentTickEnabled(bEnabled && bMoveOwner && IsRegistered() && World && World->IsGameWorld()
        && !FormationHandle.IsValid() && IsValid(Goal) && !Goal->IsActorBeingDestroyed());
}

void UFlowNavigationFollowerComponent::SetMoveOwner(bool bNewMoveOwner)
{
    if (bMoveOwner == bNewMoveOwner) return;
#if WITH_EDITOR
    if (IsRegistered() && GetWorld() && GetWorld()->WorldType == EWorldType::Editor) Modify();
#endif
    if (!bNewMoveOwner) LeaveLooseCrowd();
    bMoveOwner = bNewMoveOwner;
    SetComponentTickEnabled(true);
}

#if WITH_EDITOR
void UFlowNavigationFollowerComponent::PostEditChangeProperty(FPropertyChangedEvent& Event)
{
    // Details and Undo can restore the reflected value directly. A reconstructed component uses OnRegister.
    Super::PostEditChangeProperty(Event);
    if (IsRegistered() && (!Event.Property || Event.GetPropertyName() == GET_MEMBER_NAME_CHECKED(UFlowNavigationFollowerComponent, bMoveOwner)
        || Event.GetPropertyName() == GET_MEMBER_NAME_CHECKED(UFlowNavigationFollowerComponent, Goal))) SetComponentTickEnabled(true);
}
#endif

void UFlowNavigationFollowerComponent::ReleaseDemand()
{
    if (auto* Service = BoundService.Get(); Service && Handle.IsValid())
        Service->SetFollowerTiles(Handle, GetUniqueID(), {});
    Handle = {};
    Generation = 0;
    Stage = Context = 0;
    BoundService.Reset();
}

void UFlowNavigationFollowerComponent::LeaveLooseCrowd()
{
    if (!bInLooseCrowd) return;
    if (auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr)
        if (auto* Scene = Registry->GetActorScene()) Scene->Remove(*this);
    bInLooseCrowd = false;
    FormationVelocity = FVector2D::ZeroVector;
}

void UFlowNavigationFollowerComponent::OnUnregister()
{
    LeaveLooseCrowd();
    LeaveFormation();
    ReleaseDemand();
    Super::OnUnregister();
}

bool UFlowNavigationFollowerComponent::FollowFlowGoal(AFlowNavigationGoal* NewGoal)
{
    if (NewGoal && (!IsValid(NewGoal) || NewGoal->IsActorBeingDestroyed() || NewGoal->GetWorld() != GetWorld()))
        return false;
    if (NewGoal && Goal == NewGoal && !FormationHandle.IsValid())
    {
        SetComponentTickEnabled(true);
        return true;
    }
    LeaveLooseCrowd();
    LeaveFormation();
    if (Goal != NewGoal)
    {
#if WITH_EDITOR
        if (GetWorld() && GetWorld()->WorldType == EWorldType::Editor) Modify();
#endif
        Goal = NewGoal;
    }
    ReleaseDemand();
    State = Goal ? EState::Waiting : EState::Idle;
    SetComponentTickEnabled(true);
    return true;
}

bool UFlowNavigationFollowerComponent::JoinFormation(FFlowFormationHandle H, FString& Error)
{
    Error.Reset();
    UWorld* World = GetWorld();
    auto* Registry = World ? World->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    if (!Registry || !IsRegistered() || !GetOwner() || !Registry->Find(H))
    { Error = TEXT("Choose a formation in the follower's world"); return false; }
    if (FormationHandle == H) return true;
    if (const auto* Service = World->GetSubsystem<UFlowNavigationRequestSubsystem>())
        if (const auto Profile = Service->GetRequestProfile(Registry->Find(H)->GetRequest());
            Profile && !FFlowFormationActorScene::FitsProfile(*GetOwner(), *Profile))
        { Error = TEXT("The Actor's root collision exceeds this terrain profile's radius or height"); return false; }
    TInlineComponentArray<UFlowNavigationFollowerComponent*> Peers(GetOwner());
    for (const auto* Peer : Peers)
        if (Peer != this && Peer->FormationHandle.IsValid())
        { Error = TEXT("This Actor already has a follower in a formation"); return false; }
    if (!Registry->Attach(H, this)) { Error = TEXT("Follower could not join the formation"); return false; }
    bInLooseCrowd = false; // Attach retained the same physical body.
    const auto OldHandle = FormationHandle;
    FormationHandle = H;
    FormationRank = INDEX_NONE;
    FormationQuietSeconds = 0.f;
    bFormationParked = false;
    if (OldHandle.IsValid()) Registry->Detach(OldHandle, this);
    ReleaseDemand();
    State = EState::Waiting;
    SetComponentTickEnabled(true);
    return true;
}

void UFlowNavigationFollowerComponent::LeaveFormation()
{
    if (!FormationHandle.IsValid()) return;
    const auto OldHandle = FormationHandle;
    FormationHandle = {};
    FormationVelocity = FVector2D::ZeroVector;
    FormationRank = INDEX_NONE;
    FormationQuietSeconds = 0.f;
    bFormationParked = false;
    ReleaseDemand();
    if (auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr)
        Registry->Detach(OldHandle, this);
    State = IsValid(Goal) ? EState::Waiting : EState::Idle;
    SetComponentTickEnabled(true);
}

bool UFlowNavigationFollowerComponent::GetFormationSlot(FVector& Slot, int32& Rank) const
{
    Slot = FormationSlot;
    Rank = FormationRank;
    return Rank != INDEX_NONE && FormationHandle.IsValid();
}

EFlowNavigationFollowState UFlowNavigationFollowerComponent::GetFlowGuidance(FVector& Direction)
{
    if (FormationHandle.IsValid() && FormationRank != INDEX_NONE)
    {
        const auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
        const auto* Order = Registry ? Registry->Find(FormationHandle) : nullptr;
        Direction = FVector::ZeroVector;
        if (Order && Order->bStopped) { State = EState::Idle; return State; }
        if (Order && bMoveOwner)
        {
            if (State == EState::Following) Direction = FVector(FormationVelocity.GetSafeNormal(), 0.);
            return State;
        }
        // A custom movement owner may follow its slot directly when the same
        // route and swept terrain permit the intervening segment.
        if (Order && GetOwner() && BoundService.IsValid() && Handle == Order->GetRequest() && State == EState::Following)
        {
            const auto Position = GetOwner()->GetActorLocation();
            const auto Read = BoundService->PinChunkReadContext(Handle);
            const auto Field = Read ? nullptr : BoundService->PinField(Handle);
            if (Read ? Read->IsFormationSegmentClear(Position, FormationSlot)
                : Field && Field->IsFormationSegmentClear(Position, FormationSlot))
            {
                Direction = (FormationSlot - Position).GetSafeNormal2D();
                return State;
            }
        }
    }
    State = Update(GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector, 0, Direction);
    return State;
}

EFlowNavigationFollowState UFlowNavigationFollowerComponent::QueryFlowAtLocation(FVector WorldLocation, FVector& Direction)
{
    return Update(WorldLocation, 0, Direction);
}

void UFlowNavigationFollowerComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction)
{
    Super::TickComponent(DeltaTime, TickType, TickFunction);
    if (bMoveOwner && GetOwner())
    {
        auto* Registry = GetWorld()->GetSubsystem<UFlowFormationSubsystem>();
        if (Registry && Registry->RegisterLooseTraffic(*this))
        {
            bInLooseCrowd = true;
            return;
        }
        LeaveLooseCrowd();
        if (LastCrowdStepFrame == GFrameCounter) return;
        FVector Direction;
        const double Distance = FMath::IsFinite(SpeedCmPerSecond) ? SpeedCmPerSecond * DeltaTime : 0.;
        State = Update(GetOwner()->GetActorLocation(), Distance, Direction);
    }
}

EFlowNavigationFollowState UFlowNavigationFollowerComponent::Update(FVector Position, double Distance, FVector& Direction)
{
    Direction = FVector::ZeroVector;
    auto* Registry = FormationHandle.IsValid() && GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    const auto* Order = Registry ? Registry->Find(FormationHandle) : nullptr;
    if (FormationHandle.IsValid() && !Order) { LeaveFormation(); return State; }
    if (Order && Order->bStopped) return EState::Idle;
    if (!Order && (!IsValid(Goal) || Goal->IsActorBeingDestroyed()))
    {
        ReleaseDemand();
        SetComponentTickEnabled(false);
        return EState::Idle;
    }
    AActor* Owner = GetOwner();
    auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>() : nullptr;
    if (!Service || !Owner || (!Order && Goal->GetWorld() != GetWorld())) { ReleaseDemand(); return EState::Unavailable; }
    const auto Requested = Order ? Order->GetRequest() : Goal->GetRequestHandle();
    if (Handle != Requested || BoundService.Get() != Service)
    {
        ReleaseDemand();
        BoundService = Service;
        Handle = Requested;
    }
    if (!Service->IsRequestValid(Handle)) return EState::Unavailable;
    if (Position.ContainsNaN()) { ReleaseDemand(); return EState::OutsideCoverage; }
    const bool bChunked = Service->IsChunkedRequest(Handle);
    const auto Read = bChunked ? Service->PinChunkReadContext(Handle) : nullptr;
    const auto Field = bChunked ? nullptr : Service->PinField(Handle);
    if (!Read && !Field)
    {
        if (bChunked && !Service->IsHierarchicalRequest(Handle)) return EState::Unavailable;
        const auto Result = FollowState(Service->SampleRequest(Handle, Position).Status);
        return Result == EState::Following ? EState::Waiting : Result;
    }
    if (Read && Read->GetBindingGeneration() != Generation)
    {
        Generation = Read->GetBindingGeneration();
        Stage = Context = 0;
    }
    const bool bOwnerQuery = Position == Owner->GetActorLocation();
    auto Sample = Read ? Read->Sample(Position, bOwnerQuery ? Stage : 0, bOwnerQuery ? Context : 0) : Field->SampleAt(Position);
    if (Read && bOwnerQuery && Stage && Sample.Status == ESample::StaleRequest)
    {
        Stage = Context = 0;
        Sample = Read->Sample(Position);
    }
    const auto SubmitTiles = [&]
    {
        if (!Read) return;
        const auto Tiles = UE::FlowNavigation::FormationSurface::ActorDemand(Sample);
        Service->SetFollowerTiles(Handle, GetUniqueID(), Tiles);
    };
    SubmitTiles();
    if (FollowState(Sample.Status) != EState::Following) return FollowState(Sample.Status);
    Direction = Sample.Direction;
    if (Order || Distance <= 0 || !FMath::IsFinite(Distance)) return EState::Following;
    auto* Root = Owner->GetRootComponent();
    const auto* Primitive = Cast<UPrimitiveComponent>(Root);
    if (!Root || Root->Mobility != EComponentMobility::Movable || (Primitive && Primitive->IsSimulatingPhysics()))
        return EState::Blocked;
    if (Primitive && Primitive->IsQueryCollisionEnabled())
    {
        const auto Profile = Service->GetRequestProfile(Handle);
        if (!Profile || !FFlowFormationActorScene::FitsProfile(*Owner, *Profile)) return EState::Blocked;
    }

    const AFlowNavigationGoal* MovingGoal = Goal.Get();
    const FFlowNavigationRequestHandle MovingHandle = Handle;
    const double StepLimit = .25 * (Read ? Read->GetCellSizeCm() : Field->GetDomain()->CellSizeCm);
    // Cap work on a pathological hitch. Every executed segment retains the normal terrain and collision checks.
    for (int32 Step = 0; Step < 256 && Distance > UE_KINDA_SMALL_NUMBER; ++Step)
    {
        const double Budget = FMath::Min(Distance, StepLimit);
        FVector Candidate;
        FFlowNavigationSample After;
        if (Read)
        {
            double Ground;
            if (!Read->GetGroundHeight(Position, Ground)) return EState::Waiting;
            if (!Read->TryAdvance(Position, Budget, Stage, Context, Candidate, After))
            {
                Sample = After;
                SubmitTiles();
                const EState Result = FollowState(After.Status);
                return Result == EState::Following ? EState::Blocked : Result;
            }
            Candidate.Z += Position.Z - Ground;
        }
        else
        {
            if (!DenseStep(*Field, Sample, Position, Budget, Candidate)) return EState::Blocked;
            After = Field->SampleAt(Candidate);
        }
        FHitResult Hit;
        Owner->SetActorLocation(Candidate, true, &Hit);
        // A sweep can run game code that assigns and samples another goal before returning.
        // Keep its state and tile demand, even if the previous goal's read view is still current.
        if (!IsValid(Owner) || Owner->IsActorBeingDestroyed() || !IsRegistered()
            || !IsValid(Goal) || Goal->IsActorBeingDestroyed()) return EState::Idle;
        if (Goal != MovingGoal || Handle != MovingHandle) return State;
        if (Goal->GetRequestHandle() != MovingHandle || !bMoveOwner
            || (Read ? !Read->IsCurrent() : Service->PinField(MovingHandle) != Field)) return EState::Waiting;
        const FVector Actual = Owner->GetActorLocation();
        const double Advanced = FVector::Dist2D(Actual, Position);
        if (Hit.bBlockingHit || !Actual.Equals(Candidate, .001) || Advanced < UE_DOUBLE_SMALL_NUMBER)
        {
            Stage = Context = 0;
            return EState::Blocked;
        }
        Position = Actual;
        Distance -= Advanced;
        Stage = After.RouteStageId;
        Context = After.RouteContextId;
        Sample = After;
        if (FollowState(Sample.Status) != EState::Following) break;
    }
    SubmitTiles();
    return FollowState(Sample.Status);
}
