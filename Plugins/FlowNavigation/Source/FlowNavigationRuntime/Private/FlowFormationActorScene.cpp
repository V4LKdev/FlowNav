#include "FlowFormationActorScene.h"

#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationFollowerComponent.h"
#include "FlowNavigationFormationTrace.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationSurface.h"
#include "CollisionQueryParams.h"
#include "CollisionShape.h"
#include "Components/PrimitiveComponent.h"
#include "Containers/ChunkedArray.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

using namespace UE::FlowNavigation::Crowd;

namespace
{
constexpr uint64 ActorBit = uint64(1) << 63;
struct FActorFrameMember
{
    TWeakObjectPtr<UFlowNavigationFollowerComponent> Follower;
    TSharedPtr<const FFlowFormationOrder> Order;
    TWeakObjectPtr<AFlowNavigationGoal> LooseGoal;
    TSharedPtr<const FFlowNavigationFieldSnapshot> Field;
    TSharedPtr<const FFlowNavigationChunkReadContext> Read;
    FFormationBody Body;
    TArray<FFlowNavigationTileCoord, TInlineAllocator<2>> Demand;
    bool bHasContinuation = false;
    int64 Revision = 0;
};

double PhysicalRadius(const UPrimitiveComponent* Root, double PreparedRadius)
{
    if (!Root || !Root->IsQueryCollisionEnabled()) return PreparedRadius;
    const auto Shape = Root->GetCollisionShape();
    if (Shape.IsSphere()) return Shape.GetSphereRadius();
    if (Shape.IsCapsule()) return Shape.GetCapsuleRadius();
    // Bound a rotated primitive, including mesh roots, in the horizontal plane.
    return Root->Bounds.BoxExtent.Size2D();
}
}

struct FFlowFormationActorScene::FImpl
{
    explicit FImpl(UFlowFormationSubsystem& InOwner) : Owner(InOwner) {}
    UFlowFormationSubsystem& Owner;
    uint64 NextId = ActorBit;
    TMap<TWeakObjectPtr<UFlowNavigationFollowerComponent>, uint64> Members;
    TMap<uint64, int32> Indices;
    TChunkedArray<FActorFrameMember> Frame;
    TMap<FGuid, TSharedPtr<RVO::RVOSimulator>> Solvers;
    TSharedPtr<FFormationSteering> Steering;
    FDelegateHandle Tick;
    bool bServed = false;
};

FFlowFormationActorScene::FFlowFormationActorScene(UFlowFormationSubsystem& Owner) : Impl(MakeUnique<FImpl>(Owner))
{
    Impl->Tick = FWorldDelegates::OnWorldPostActorTick.AddRaw(this, &FFlowFormationActorScene::TickWorld);
}
FFlowFormationActorScene::~FFlowFormationActorScene()
{
    FWorldDelegates::OnWorldPostActorTick.Remove(Impl->Tick);
}
void FFlowFormationActorScene::Add(UFlowNavigationFollowerComponent& Follower, bool bEnrolled)
{
    if (Impl->Members.Contains(&Follower)) return;
    // A single root contributes one disc and one sweep, even if its owner has several followers.
    TInlineComponentArray<UFlowNavigationFollowerComponent*> Peers(Follower.GetOwner());
    for (auto* Peer : Peers)
    {
        if (Peer == &Follower || !Impl->Members.Contains(Peer)) continue;
        if (!bEnrolled) return;
        Impl->Members.Remove(Peer);
        Peer->bInLooseCrowd = false;
    }
    Impl->Members.Add(&Follower, Impl->NextId++);
}
void FFlowFormationActorScene::Remove(UFlowNavigationFollowerComponent& Follower)
{
    Impl->Members.Remove(&Follower);
    if (Impl->Members.IsEmpty())
    {
        Impl->Solvers.Reset();
        Impl->Steering.Reset();
    }
}
bool FFlowFormationActorScene::HasMembers() const { return !Impl->Members.IsEmpty(); }

bool FFlowFormationActorScene::FitsProfile(const AActor& Owner, const FFlowNavigationProfileValues& Profile)
{
    const auto* Root = Cast<UPrimitiveComponent>(Owner.GetRootComponent());
    return !Root || !Root->IsQueryCollisionEnabled() || (PhysicalRadius(Root, Profile.RadiusCm) <= Profile.RadiusCm + .001
        && 2. * Root->Bounds.BoxExtent.Z <= Profile.HeightCm + .001);
}

TSharedPtr<FFormationSteering> FFlowFormationActorScene::ShareSteering(TSharedPtr<FFormationSteering> Existing)
{
    if (!Impl->Steering) Impl->Steering = Existing ? MoveTemp(Existing) : MakeShared<FFormationSteering>();
    return Impl->Steering;
}

void FFlowFormationActorScene::Gather(FBodyBatches& Batches, double Delta)
{
    Impl->bServed = true;
    Impl->Indices.Reset();
    Impl->Frame.Empty();
    if (!HasMembers() || Delta <= 0.) return;
    auto* Service = Impl->Owner.GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Service) return;
    for (auto It = Impl->Members.CreateIterator(); It; ++It)
    {
        auto* Follower = It.Key().Get();
        if (!Follower || !Follower->IsRegistered()) { It.RemoveCurrent(); continue; }
        auto* Owner = Follower->GetOwner();
        auto Order = Impl->Owner.Pin(Follower->FormationHandle);
        if (!Order && !Follower->bInLooseCrowd)
        {
            Follower->FormationHandle = {};
            Follower->FormationRank = INDEX_NONE;
            Follower->ReleaseDemand();
            Follower->State = IsValid(Follower->Goal) ? EFlowNavigationFollowState::Waiting : EFlowNavigationFollowState::Idle;
            Follower->SetComponentTickEnabled(true);
            It.RemoveCurrent(); continue;
        }
        if (!Order && (!Follower->IsComponentTickEnabled() || !IsValid(Follower->Goal) || Follower->Goal->IsActorBeingDestroyed()
            || !Impl->Owner.HasFormationTraffic(Follower->Goal->GetRequestHandle())))
        {
            Follower->bInLooseCrowd = false;
            Follower->FormationVelocity = FVector2D::ZeroVector;
            It.RemoveCurrent();
            continue;
        }
        if (!Owner || Owner->IsActorBeingDestroyed()) continue;
        const auto Position = Owner->GetActorLocation();
        if (Position.ContainsNaN()) { Follower->State = EFlowNavigationFollowState::OutsideCoverage; continue; }
        const auto Handle = Order ? Order->GetRequest() : Follower->Goal->GetRequestHandle();
        if (Follower->Handle != Handle || Follower->BoundService.Get() != Service)
        {
            Follower->ReleaseDemand();
            Follower->BoundService = Service;
            Follower->Handle = Handle;
        }
        const FGuid Domain = Service->GetRequestDomainGuid(Handle);
        const auto Profile = Service->GetRequestProfile(Handle);
        if (!Domain.IsValid() || !Profile)
        {
            Follower->State = Order && Order->bStopped ? EFlowNavigationFollowState::Idle
                : Follower->FollowState(Service->SampleRequest(Handle, Position).Status);
            continue;
        }

        const int32 Index = Impl->Frame.Emplace();
        Impl->Indices.Add(It.Value(), Index);
        auto& M = Impl->Frame[Index];
        M.Follower = Follower;
        M.Order = Order;
        M.LooseGoal = Order ? nullptr : Follower->Goal.Get();
        M.Revision = Order ? Order->Revision : 0;
        M.Body.Order = M.Order.Get();
        M.Body.PreviousId = Order && Follower->FormationRank != INDEX_NONE ? Order->Handle.Id : FGuid{};
        M.Body.Rank = Follower->FormationRank;
        M.Body.RecoveryCohort = Follower->RecoveryRole.IsNone() ? nullptr : Owner->GetClass();
        M.Body.RecoveryRole = Follower->RecoveryRole;
        M.Body.QuietSeconds = Follower->FormationQuietSeconds;
        M.Body.bParked = Follower->bFormationParked;
        auto& A = Batches.FindOrAdd(Domain).AddDefaulted_GetRef();
        A.BodyId = It.Value();
        A.Formation = Order ? &M.Body : nullptr;
        A.TrafficGroup = Order ? Order->TrafficGroup : Follower->TrafficGroup;
        A.GoalHandle = Handle;
        A.Destination = Order ? Order->GetDestination() : Follower->Goal->GetActorLocation();
        A.Start = A.End = Position;
        const auto* Root = Owner->GetRootComponent();
        auto* Primitive = Cast<UPrimitiveComponent>(Root);
        A.Radius = PhysicalRadius(Primitive, Profile->RadiusCm);
        if (!FMath::IsFinite(A.Radius) || A.Radius <= 0.) A.Radius = Profile->RadiusCm;
        const bool bMovable = Follower->bMoveOwner && Root && Root->Mobility == EComponentMobility::Movable
            && (!Primitive || !Primitive->IsSimulatingPhysics()) && FitsProfile(*Owner, *Profile);
        if (Service->IsChunkedRequest(Handle)) M.Read = Service->PinChunkReadContext(Handle);
        else M.Field = Service->PinField(Handle);
        A.Field = M.Field.Get(); A.ChunkRead = M.Read.Get();
        FFlowNavigationSample Sample;
        double Ground = A.Start.Z, Cell = 0.;
        if (M.Read)
        {
            if (M.Read->GetBindingGeneration() != Follower->Generation)
            {
                Follower->Generation = M.Read->GetBindingGeneration();
                Follower->Stage = Follower->Context = 0;
            }
            Sample = M.Read->Sample(A.Start, Follower->Stage, Follower->Context);
            if (Sample.Status == EFlowNavigationSampleStatus::StaleRequest) Sample = M.Read->Sample(A.Start);
            FFlowNavigationSample Slot;
            Cell = M.Read->GetCellSizeCm();
            if (!Sample.Continuation.bAvailable && M.Body.Rank != INDEX_NONE &&
                FVector::DistSquaredXY(A.Start, Follower->FormationSlot) < FMath::Square(24. * Cell))
                Slot = M.Read->Sample(Follower->FormationSlot);
            M.Demand = UE::FlowNavigation::FormationSurface::ActorDemand(Sample, &Slot,
                Sample.Continuation.bAvailable ? TOptional<FFlowNavigationTileCoord>{} : M.Read->GetFootprintNeighbor(A.Start,A.Radius));
            M.bHasContinuation = Sample.Continuation.bAvailable;
            if (!M.Read->GetGroundHeight(A.Start, Ground)) Ground = A.Start.Z;
        }
        else if (M.Field)
        {
            Sample = M.Field->SampleAt(A.Start);
            const auto& D = *M.Field->GetDomain();
            Cell = D.CellSizeCm;
            if (Sample.bHasTravelTime && Sample.Cell != INDEX_NONE)
                Ground = UE::FlowNavigation::Surface::HeightAt(D, A.Start, Sample.Cell);
        }
        else Sample.Status = Service->SampleRequest(Handle, A.Start).Status;
        A.Status = Sample.Status;
        A.SourceCursor = A.EndCursor = FOrcaRouteCursor(Sample);
        A.GroundOffset = A.Start.Z - Ground;
        if (Follower->bMoveOwner && !bMovable) { A.Status = EFlowNavigationSampleStatus::Blocked; continue; }
        if (!Order && Sample.Status == EFlowNavigationSampleStatus::Arrived) continue;
        if (!bMovable || !Sample.bHasTravelTime || !FMath::IsFinite(Follower->SpeedCmPerSecond)) continue;
        A.MaxSpeed = FMath::Clamp(Follower->SpeedCmPerSecond, 0., 4. * Cell / Delta);
        if (M.Read) A.VelocityBounds = M.Read->GetSteeringVelocityBounds(A.Start, Sample, A.MaxSpeed, WallHorizon, true);
        A.Velocity = Follower->FormationVelocity.GetClampedToMaxSize(A.MaxSpeed);
        A.FieldVelocity = A.Preferred = FVector2D(Sample.Direction) * A.MaxSpeed;
        A.bPassArrivedBodies = !Order && A.MaxSpeed>0.;
    }
}

void FFlowFormationActorScene::Preflight(TArray<FOrcaAgent>& Bodies)
{
    TArray<FHitResult> Hits;
    for (auto& A : Bodies)
    {
        if (!(A.BodyId & ActorBit) || A.End == A.Start) continue;
        const int32* Index = Impl->Indices.Find(A.BodyId);
        auto* Follower = Index ? Impl->Frame[*Index].Follower.Get() : nullptr;
        auto* Owner = Follower ? Follower->GetOwner() : nullptr;
        if (A.Field && !A.Formation)
        {
            const auto Sample = A.Field->SampleAt(A.End);
            A.EndStatus = Sample.Status;
            if (Sample.Cell != INDEX_NONE)
                A.End.Z = UE::FlowNavigation::Surface::HeightAt(*A.Field->GetDomain(), A.End, Sample.Cell) + A.GroundOffset;
        }
        auto* Root = Owner ? Cast<UPrimitiveComponent>(Owner->GetRootComponent()) : nullptr;
        if (!Root || !Root->IsQueryCollisionEnabled()) continue;
        FComponentQueryParams Params(SCENE_QUERY_STAT(FlowFormationRootSweep), Owner);
        FCollisionResponseParams Responses;
        Root->InitSweepCollisionParams(Params, Responses);
        Hits.Reset();
        if (Owner->GetWorld()->ComponentSweepMulti(Hits, Root, A.Start, A.End, Root->GetComponentQuat(), Params))
        {
            const FVector Delta = A.End - A.Start;
            const bool bBlocked = Hits.ContainsByPredicate([&](const FHitResult& Hit)
            {
                return Hit.bBlockingHit && (!Hit.bStartPenetrating || (Hit.ImpactNormal | Delta) <= 0.);
            });
            if (bBlocked) { A.End = A.Start; A.bGuardRejected = true; }
        }
    }
}

void FFlowFormationActorScene::Commit(FBodyBatches& Batches, double Delta)
{
    for (auto& Batch : Batches)
    {
        bool bChanged = false;
        for (auto& A : Batch.Value)
        {
            if (!(A.BodyId & ActorBit)) continue;
            const int32* Index = Impl->Indices.Find(A.BodyId);
            if (!Index) continue;
            auto& M = Impl->Frame[*Index];
            auto* Follower = M.Follower.Get();
            auto* Owner = Follower ? Follower->GetOwner() : nullptr;
            if (!Owner || Owner->IsActorBeingDestroyed()) continue;
            const auto IsEnrolled = [&]()
            {
                if (!M.Follower.IsValid() || !Follower->IsRegistered()) return false;
                if (!M.Order)
                    return Follower->bInLooseCrowd && !Follower->FormationHandle.IsValid() && M.LooseGoal.IsValid()
                        && Follower->Goal == M.LooseGoal.Get() && M.LooseGoal->GetRequestHandle() == A.GoalHandle;
                const auto* Order = Impl->Owner.Find(Follower->FormationHandle);
                return Order == M.Order.Get()
                    && Order->Revision == M.Revision && Order->GetRequest() == A.GoalHandle;
            };
            const bool bCurrent = IsEnrolled();
            if (bCurrent) Follower->LastCrowdStepFrame = GFrameCounter;
            const auto FieldIsCurrent = [&]
            {
                if (M.Read) return M.Read->IsCurrent();
                return !M.Field || (Follower->BoundService.IsValid() && Follower->BoundService->PinField(A.GoalHandle) == M.Field);
            };
            const bool bSweep = bCurrent && Follower->bMoveOwner && A.Start != A.End && A.Start.Equals(Owner->GetActorLocation(), .001);
            if (bSweep && FieldIsCurrent())
            {
                FHitResult Hit;
                Owner->SetActorLocation(A.End, true, &Hit);
            }
            if (!IsValid(Owner) || Owner->IsActorBeingDestroyed()) continue;
            const auto Actual = Owner->GetActorLocation();
            const bool bMatch = Actual.Equals(A.End, .001);
            bChanged |= !bMatch;
            A.bExternallyCommitted = true;
            A.End = Actual;
            // A movement sweep can run game code and replace the order or the entire follower.
            if (!M.Follower.IsValid() || !IsEnrolled()) continue;
            if (bSweep && !FieldIsCurrent())
            {
                // A retarget can reuse the same request handle. Keep the new field's
                // tile demand and let its crowd step publish the next movement direction.
                const auto* Service = Follower->BoundService.Get();
                const auto Status = Service ? Service->SampleRequest(A.GoalHandle, Actual).Status : EFlowNavigationSampleStatus::Unavailable;
                const auto State = Follower->FollowState(Status);
                Follower->State = State == EFlowNavigationFollowState::Following || State == EFlowNavigationFollowState::Arrived
                    ? EFlowNavigationFollowState::Waiting : State;
                continue;
            }
            if (M.Read && Follower->BoundService.IsValid())
            {
                // Preserve both occupied and canonical handoff leases. When there
                // is no handoff, the displacement being attempted precedes a slot hint.
                if (A.MissingCrossing && !M.bHasContinuation && !M.Demand.IsEmpty())
                {
                    M.Demand.SetNum(1);
                    M.Demand.AddUnique(A.MissingCrossing->Tile);
                }
                Follower->BoundService->SetFollowerTiles(A.GoalHandle, Follower->GetUniqueID(), M.Demand);
            }
            Follower->FormationVelocity = Delta > 0. ? FVector2D(Actual - A.Start) / Delta : FVector2D::ZeroVector;
            Follower->FormationSlot = FVector(M.Body.Slot, Actual.Z);
            Follower->FormationRank = M.Body.Rank;
            Follower->FormationQuietSeconds = bMatch ? M.Body.QuietSeconds : 0.f;
            Follower->bFormationParked = bMatch && M.Body.bParked;
            const auto& Cursor = A.End == A.Start ? A.SourceCursor : A.EndCursor;
            Follower->Stage = bMatch ? Cursor.Stage : 0;
            Follower->Context = bMatch ? Cursor.Context : 0;
            if (!M.Order)
            {
                const auto Status = bMatch && A.End != A.Start ? A.EndStatus : A.Status;
                Follower->State = !bMatch || A.bGuardRejected ? EFlowNavigationFollowState::Blocked : Follower->FollowState(Status);
            }
            else if (M.Order->bStopped) Follower->State = EFlowNavigationFollowState::Idle;
            else if (!bMatch || A.bGuardRejected) Follower->State = EFlowNavigationFollowState::Blocked;
            else
            {
                const auto State = Follower->FollowState(A.Status);
                if (State == EFlowNavigationFollowState::Following || State == EFlowNavigationFollowState::Arrived)
                    Follower->State = Follower->bFormationParked ? EFlowNavigationFollowState::Arrived : EFlowNavigationFollowState::Following;
                else Follower->State = State;
            }
        }
        if (bChanged) ReconcileExecutedSweeps(Batch.Value);
    }
    Impl->Frame.Empty();
    Impl->Indices.Reset();
}

void FFlowFormationActorScene::TickWorld(UWorld* World, ELevelTick TickType, float Delta)
{
    if (World != Impl->Owner.GetWorld() || !World->IsGameWorld() || TickType != LEVELTICK_All) return;
    const bool bServed = Impl->bServed;
    Impl->bServed = false;
    if (bServed || !HasMembers() || Delta <= 0.f) return;
    const double Dt = FMath::Min(double(Delta), .1);
    FBodyBatches Batches;
    Gather(Batches, Dt);
    Impl->bServed = false;
    const auto Steering = ShareSteering();
    auto* Requests = World->GetSubsystem<UFlowNavigationRequestSubsystem>();
    Steering->BeginFrame();
    for (auto& Batch : Batches)
    {
        Batch.Value.Sort([](const FOrcaAgent& A, const FOrcaAgent& B) { return A.BodyId < B.BodyId; });
        Steering->Apply(Batch.Value, Dt);
        if (Requests) Steering->ApplyPassageTraffic(Batch.Key, Batch.Value, Dt, *Requests);
        SolveOrca(Batch.Value, Dt, Impl->Solvers.FindOrAdd(Batch.Key), [this](auto& Bodies) { Preflight(Bodies); });
    }
    Steering->EndFrame();
    Commit(Batches, Dt);
    if (Requests)
        for (const auto& Batch : Batches) Requests->ObserveMovingBodies(Batch.Key, Batch.Value, Dt);
    for (auto I = Impl->Solvers.CreateIterator(); I; ++I) if (!Batches.Contains(I.Key())) I.RemoveCurrent();
}
