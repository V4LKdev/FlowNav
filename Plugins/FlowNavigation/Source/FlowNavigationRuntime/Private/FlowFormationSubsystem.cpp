#include "FlowFormationSubsystem.h"
#include "FlowFormationActorScene.h"
#include "FlowFormationLayout.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFollowerComponent.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationSurface.h"
#include "Engine/World.h"

namespace
{
bool ValidLayout(EFlowFormationShape Shape, int32 Frontage, float SpacingCm)
{
    return Shape >= EFlowFormationShape::Block && Shape <= EFlowFormationShape::Wedge
        && Frontage >= 0 && Frontage <= 2000 && FMath::IsFinite(SpacingCm) && SpacingCm > 0;
}
}

bool UFlowFormationSubsystem::PreviewFormation(AFlowNavigationGoal* Goal, FVector Center, FVector2D Facing, int32 Count,
    EFlowFormationShape Shape, int32 Frontage, float SpacingCm, TArray<FFlowFormationPreviewSlot>& Slots) const
{
    return BuildFormationPreview(Goal, Center, Facing, Count, Shape, Frontage, SpacingCm, Count, Slots);
}

bool UFlowFormationSubsystem::BuildFormationPreview(AFlowNavigationGoal* Goal, FVector Center, FVector2D Facing, int32 Count,
    EFlowFormationShape Shape, int32 Frontage, float SpacingCm, int32 MaxSamples, TArray<FFlowFormationPreviewSlot>& Slots) const
{
    Slots.Reset();
    if (!IsValid(Goal) || Goal->GetWorld() != GetWorld() || Center.ContainsNaN() || Facing.ContainsNaN()
        || !ValidLayout(Shape, Frontage, SpacingCm) || Count < 1 || Count > 2000 || MaxSamples < 1) return false;
    const auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Requests) return false;
    const auto Request = Goal->GetRequestHandle();
    const auto Read = Requests->PinChunkInspectionContext(Request);
    const auto Dense = Read ? nullptr : Requests->PinField(Request);
    TArray<FVector2D> Layout;
    UE::FlowNavigation::Formation::BuildLayout(Shape, Count, Frontage, SpacingCm, Layout);
    const FVector2D Axis = Facing.GetSafeNormal();
    const FVector2D Forward = Axis.IsNearlyZero() ? FVector2D(1.,0.) : Axis;
    const FVector2D Right(-Forward.Y, Forward.X);
    Slots.Reserve(FMath::Min(Count, MaxSamples));
    UE::FlowNavigation::Formation::VisitPreviewMembers(Shape, Count, Frontage, MaxSamples, [&](int32 I)
    {
        auto& Slot = Slots.AddDefaulted_GetRef();
        Slot.Position = Center + FVector(Forward * Layout[I].X + Right * Layout[I].Y, 0.);
        if (Read)
        {
            double Height;
            if (Read->GetGroundHeight(Slot.Position, Height)) Slot.Position.Z = Height;
            Slot.GroundStatus = Read->Sample(Slot.Position).Status;
        }
        else if (Dense && Dense->GetDomain())
        {
            const auto Sample = Dense->SampleAt(Slot.Position);
            Slot.GroundStatus = Sample.Status;
            const auto& Domain = *Dense->GetDomain();
            if (Domain.Blocked.IsValidIndex(Sample.Cell) && !Domain.Blocked[Sample.Cell])
                Slot.Position.Z = UE::FlowNavigation::Surface::HeightAt(Domain, Slot.Position, Sample.Cell);
        }
    });
    return true;
}

TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> FFlowFormationOrder::ReserveTrafficRoute(uint64 Bytes) const
{
    const auto* World = Registry.IsValid() ? Registry->GetWorld() : nullptr;
    auto* Requests = World ? World->GetSubsystem<UFlowNavigationRequestSubsystem>() : nullptr;
    return Requests ? Requests->ReserveTrafficRoute(Bytes) : nullptr;
}

void FFlowFormationOrder::ObserveFootprint(FVector2D Center, double HalfWidth) const
{
    ObservedCenter = Center;
    ObservedHalfWidth = HalfWidth;
}

void FFlowFormationOrder::ObserveTravel(const FFlowFormationTravelInfo& Info) const
{
    Travel = Info;
    TravelRevision = Revision;
    TravelDestination = GetDestination();
}

bool UFlowFormationSubsystem::GetFormationTravel(FFlowFormationHandle Handle, FFlowFormationTravelInfo& Travel) const
{
    Travel = {};
    const auto* Order = Find(Handle);
    if (!Order) return false;
    if (Order->bStopped) Travel.State = EFlowFormationTravel::Stopped;
    else if (Order->TravelRevision == Order->Revision && Order->TravelDestination == Order->GetDestination())
        Travel = Order->Travel;
    return true;
}

FFlowNavigationRequestHandle FFlowFormationOrder::GetRequest() const
{
    if (OwnedRequest.IsValid()) return OwnedRequest;
    const auto* Goal = SharedGoal.Get();
    return Goal ? Goal->GetRequestHandle() : FFlowNavigationRequestHandle{};
}

FVector FFlowFormationOrder::GetDestination() const
{
    const auto* Goal = SharedGoal.Get();
    return OwnedRequest.IsValid() || !Goal ? Destination : Goal->GetActorLocation();
}

void FFlowFormationOrder::ObserveOccupiedTile(FFlowNavigationTileCoord Tile, FVector Position) const
{
    if (OccupancyFrame != GFrameCounter)
    {
        OccupiedPositions.Reset();
        OccupancyFrame = GFrameCounter;
    }
    OccupiedPositions.FindOrAdd(Tile, Position);
}

AFlowNavigationGoal* FFlowFormationOrder::GetSourceGoal() const { return SharedGoal.Get(); }

void UFlowFormationSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);
    Collection.InitializeDependency<UFlowNavigationRequestSubsystem>();
}

void UFlowFormationSubsystem::Deinitialize()
{
    ActorScene.Reset();
    TArray<FGuid> Ids;
    Entries.GetKeys(Ids);
    for (const FGuid& Id : Ids)
    {
        FFlowFormationHandle H;
        H.Id = Id;
        ReleaseFormation(H);
    }
    Super::Deinitialize();
}

const FFlowFormationOrder* UFlowFormationSubsystem::Find(FFlowFormationHandle Handle) const
{
    const FEntry* Entry = Entries.Find(Handle.Id);
    return Entry ? &Entry->Order.Get() : nullptr;
}

TSharedPtr<const FFlowFormationOrder> UFlowFormationSubsystem::Pin(FFlowFormationHandle Handle) const
{
    const FEntry* Entry = Entries.Find(Handle.Id);
    return Entry ? TSharedPtr<const FFlowFormationOrder>(Entry->Order) : nullptr;
}

FFlowFormationHandle UFlowFormationSubsystem::CreateFormation(AFlowNavigationGoal* SharedGoal,
    EFlowFormationShape Shape, int32 Frontage, float SpacingCm, FString& Error, int32 TrafficGroup)
{
    check(IsInGameThread());
    Error.Reset();
    if (!IsValid(SharedGoal) || SharedGoal->GetWorld() != GetWorld() || SharedGoal->IsActorBeingDestroyed())
    { Error = TEXT("Choose a navigation goal in this world"); return {}; }
    if (!ValidLayout(Shape, Frontage, SpacingCm))
    { Error = TEXT("Choose a formation shape and positive spacing"); return {}; }
    FFlowFormationHandle H;
    H.Id = FGuid::NewGuid();
    auto& Entry = Entries.Add(H.Id);
    Entry.LandingConsumer = NextLandingConsumer++;
    auto& Order = Entry.Order.Get();
    Order.Registry = this;
    Order.Handle = H;
    Order.SharedGoal = SharedGoal;
    Order.TrafficGroup = TrafficGroup;
    Order.Destination = SharedGoal->GetActorLocation();
    Order.Shape = Shape;
    Order.Frontage = Frontage;
    Order.SpacingCm = SpacingCm;
    return H;
}

bool UFlowFormationSubsystem::MoveFormationOrder(FFlowFormationHandle H, FVector Destination, FString& Error)
{
    check(IsInGameThread());
    Error.Reset();
    auto* Entry = Entries.Find(H.Id);
    if (!Entry || Entry->Order->bApplyingOrder) { Error = TEXT("Formation is unavailable"); return false; }
    TSharedRef<FFlowFormationOrder> Order = Entry->Order;
    if (Order->Revision == MAX_int64) { Error = TEXT("Formation order revision exhausted"); return false; }
    auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Requests) { Error = TEXT("Navigation is unavailable"); return false; }
    if (Order->OwnedRequest.IsValid() && !Order->bStopped && Destination == Order->Destination)
    {
        const auto State = Requests->GetRequestInfo(Order->OwnedRequest).State;
        if (State == EFlowNavigationRequestState::Ready || State == EFlowNavigationRequestState::Pending) return true;
    }
    TGuardValue<bool> Applying(Order->bApplyingOrder, true);
    const FVector2D Heading = Order->Facing.IsNearlyZero()
        ? (FVector2D(Destination) - Order->ObservedCenter).GetSafeNormal() : Order->Facing;
    const FVector2D HalfFront = FVector2D(-Heading.Y, Heading.X) * Order->ObservedHalfWidth;
    const bool bMoved = Requests->MoveIndependentRequest(Order->GetRequest(), Order->OwnedRequest, Destination, Error, HalfFront);
    // Request listeners run synchronously. A gameplay listener can release this squad.
    if (!Entries.Contains(H.Id))
    {
        if (Order->OwnedRequest.IsValid()) Requests->ReleaseRequest(Order->OwnedRequest);
        Error = TEXT("Formation was released");
        return false;
    }
    if (!bMoved) return false;
    // Retargeting replaces every route cursor. The occupied world positions
    // are still useful to the new request while its current policy is built.
    if (!Order->OccupiedPositions.IsEmpty() && GFrameCounter - Order->OccupancyFrame <= 1
        && Requests->IsChunkedRequest(Order->OwnedRequest))
    {
        TArray<FVector> Sources;
        Order->OccupiedPositions.GenerateValueArray(Sources);
        Requests->SubmitChunkPositions(Order->OwnedRequest, Sources);
    }
    ClearLanding(H);
    TrafficDomainFrame = MAX_uint64;
    Order->Destination = Destination;
    Order->bStopped = false;
    ++Order->Revision;
    return true;
}

bool UFlowFormationSubsystem::SetFormationLayout(FFlowFormationHandle H, EFlowFormationShape Shape,
    int32 Frontage, float SpacingCm, FVector2D Facing, FString& Error)
{
    check(IsInGameThread());
    Error.Reset();
    auto* Entry = Entries.Find(H.Id);
    if (!Entry || Entry->Order->bApplyingOrder || !ValidLayout(Shape, Frontage, SpacingCm) || Facing.ContainsNaN())
    { Error = TEXT("Invalid formation or layout"); return false; }
    auto& Order = Entry->Order.Get();
    Facing = Facing.GetSafeNormal();
    if (Order.Shape == Shape && Order.Frontage == Frontage && Order.SpacingCm == SpacingCm && Order.Facing.Equals(Facing))
        return true;
    if (Order.Revision == MAX_int64) { Error = TEXT("Formation order revision exhausted"); return false; }
    Order.Shape = Shape;
    Order.Frontage = Frontage;
    Order.SpacingCm = SpacingCm;
    Order.Facing = Facing;
    ClearLanding(H);
    ++Order.Revision;
    return true;
}

bool UFlowFormationSubsystem::StopFormationOrder(FFlowFormationHandle H)
{
    auto* Entry = Entries.Find(H.Id);
    if (!Entry || Entry->Order->bApplyingOrder || Entry->Order->Revision == MAX_int64) return false;
    auto& Order = Entry->Order.Get();
    if (!Order.bStopped)
    {
        Order.bStopped = true;
        ClearLanding(H);
        ++Order.Revision;
    }
    return true;
}

bool UFlowFormationSubsystem::ReleaseFormation(FFlowFormationHandle H)
{
    check(IsInGameThread());
    auto* Entry = Entries.Find(H.Id);
    if (!Entry) return false;
    TSharedRef<FFlowFormationOrder> Order = Entry->Order;
    ClearLanding(H);
    auto Members = MoveTemp(Entry->Members);
    Entries.Remove(H.Id);
    TrafficDomainFrame = MAX_uint64;
    for (const auto& Member : Members)
    {
        if (Member.Value.IsBound()) Member.Value.Execute();
        else if (auto* Follower = Cast<UFlowNavigationFollowerComponent>(Member.Key.Get()); Follower && Follower->GetFormationHandle() == H)
            Follower->LeaveFormation();
    }
    if (!Order->bApplyingOrder && Order->OwnedRequest.IsValid())
        if (auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>())
            Requests->ReleaseRequest(Order->OwnedRequest);
    return true;
}

void UFlowFormationSubsystem::SetReleaseOnLastMember(FFlowFormationHandle H)
{
    if (auto* Entry = Entries.Find(H.Id)) Entry->bReleaseOnLastMember = true;
}

bool UFlowFormationSubsystem::HasFormationTraffic(FFlowNavigationRequestHandle Request)
{
    if (Entries.IsEmpty() || !Request.IsValid()) return false;
    const auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Requests) return false;
    if (TrafficDomainFrame != GFrameCounter)
    {
        TrafficDomains.Reset();
        for (const auto& Entry : Entries)
            if (!Entry.Value.Members.IsEmpty())
            {
                const FGuid Domain = Requests->GetRequestDomainGuid(Entry.Value.Order->GetRequest());
                if (Domain.IsValid()) TrafficDomains.Add(Domain);
            }
        TrafficDomainFrame = GFrameCounter;
    }
    return TrafficDomains.Contains(Requests->GetRequestDomainGuid(Request));
}

bool UFlowFormationSubsystem::RegisterLooseTraffic(UFlowNavigationFollowerComponent& Follower)
{
    if (!IsValid(Follower.Goal) || Follower.Goal->IsActorBeingDestroyed()
        || !HasFormationTraffic(Follower.Goal->GetRequestHandle())) return false;
    if (!ActorScene) ActorScene = MakeShared<FFlowFormationActorScene>(*this);
    ActorScene->Add(Follower, false);
    return true;
}

bool UFlowFormationSubsystem::Attach(FFlowFormationHandle H, UObject* Member, FSimpleDelegate Released)
{
    auto* Entry = Entries.Find(H.Id);
    if (!Entry || !IsValid(Member) || Member->GetWorld() != GetWorld()) return false;
    TrafficDomainFrame = MAX_uint64;
    Entry->Members.Add(Member, MoveTemp(Released));
    Entry->Order->TravelRevision = 0;
    if (auto* Follower = Cast<UFlowNavigationFollowerComponent>(Member))
    {
        if (!ActorScene) ActorScene = MakeShared<FFlowFormationActorScene>(*this);
        ActorScene->Add(*Follower, true);
    }
    return true;
}

void UFlowFormationSubsystem::Detach(FFlowFormationHandle H, UObject* Member)
{
    if (auto* Follower = Cast<UFlowNavigationFollowerComponent>(Member); ActorScene && Follower && !Follower->GetFormationHandle().IsValid())
        ActorScene->Remove(*Follower);
    auto* Entry = Entries.Find(H.Id);
    if (!Entry) return;
    Entry->Members.Remove(Member);
    TrafficDomainFrame = MAX_uint64;
    Entry->Order->TravelRevision = 0;
    for (auto It = Entry->Members.CreateIterator(); It; ++It)
        if (!It.Key().IsValid()) It.RemoveCurrent();
    if (Entry->bReleaseOnLastMember && Entry->Members.IsEmpty()) ReleaseFormation(H);
}
