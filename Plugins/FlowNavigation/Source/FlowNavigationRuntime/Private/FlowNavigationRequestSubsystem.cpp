#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationFormationTrace.h"
#include "FlowNavigationSurface.h"
#include "FlowNavigationGoalFront.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationDomainData.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationInfluence.h"
#include "Components/BoxComponent.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Core/FlowNavigationCoreAdapter.h"
#include "FlowFormationCrowd.h"
#include "FlowNavigationChunkRequestManager.h"
#include "FlowNavigationHierarchicalData.h"
#include "FlowNavigationDenseTraffic.h"
#include "FlowNavigationChunkData.h"
#include "Async/Async.h"
#include "CoreGlobals.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Subsystems/SubsystemCollection.h"
#include <flow_navigation/isotropic_field.hpp>
#include <flow_navigation/influences.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <memory>
#include <optional>

namespace
{
namespace fn = flow_navigation;

// Identities outlive a particular world/registry, including historical pins.
// Never wrap or reuse an identity after exhaustion.
std::atomic<uint64> NextIdentity{1};
uint64 AllocateIdentity()
{
    uint64 Value = NextIdentity.load(std::memory_order_relaxed);
    while (Value < uint64(MAX_int64))
        if (NextIdentity.compare_exchange_weak(Value, Value + 1, std::memory_order_relaxed)) return Value;
    return 0;
}

bool SameTicket(const fn::RequestTicket& A, const fn::RequestTicket& B)
{
    return A.generation == B.generation && A.request.id == B.request.id && A.request.revision == B.request.revision
        && A.domain.id == B.domain.id && A.domain.revision == B.domain.revision
        && A.field.id == B.field.id && A.field.revision == B.field.revision;
}

EFlowNavigationSampleStatus SampleStatus(EFlowNavigationRequestState State)
{
    switch (State)
    {
    case EFlowNavigationRequestState::Pending: return EFlowNavigationSampleStatus::Pending;
    case EFlowNavigationRequestState::InvalidGoal: return EFlowNavigationSampleStatus::InvalidGoal;
    case EFlowNavigationRequestState::StaleDomain: return EFlowNavigationSampleStatus::StaleDomain;
    case EFlowNavigationRequestState::StaleRequest: return EFlowNavigationSampleStatus::StaleRequest;
    case EFlowNavigationRequestState::Failed: return EFlowNavigationSampleStatus::Failed;
    case EFlowNavigationRequestState::Cancelled: return EFlowNavigationSampleStatus::Cancelled;
    default: return EFlowNavigationSampleStatus::Unavailable;
    }
}

FFlowNavigationSample ConvertSample(const fn::IsotropicFieldSample& Input)
{
    FFlowNavigationSample Result;
    switch (Input.status)
    {
    case fn::FieldSampleStatus::guidance: Result.Status = EFlowNavigationSampleStatus::Guidance; break;
    case fn::FieldSampleStatus::arrived: Result.Status = EFlowNavigationSampleStatus::Arrived; break;
    case fn::FieldSampleStatus::blocked: Result.Status = EFlowNavigationSampleStatus::Blocked; break;
    case fn::FieldSampleStatus::unreachable: Result.Status = EFlowNavigationSampleStatus::Unreachable; break;
    case fn::FieldSampleStatus::outside: Result.Status = EFlowNavigationSampleStatus::Outside; break;
    case fn::FieldSampleStatus::stale_domain: Result.Status = EFlowNavigationSampleStatus::StaleDomain; break;
    case fn::FieldSampleStatus::stale_request:
    case fn::FieldSampleStatus::stale_field: Result.Status = EFlowNavigationSampleStatus::StaleRequest; break;
    default: break; // MVP has terminal goals only, no continuation handoffs.
    }
    if (Input.cell != fn::no_cell && Input.cell <= size_t(MAX_int32)) Result.Cell = int32(Input.cell);
    if (Result.Status == EFlowNavigationSampleStatus::Guidance)
        Result.Direction = FVector(Input.unit_direction.x, Input.unit_direction.y, 0);
    if (std::isfinite(Input.value))
    { Result.bHasTravelTime = true; Result.TravelTimeSeconds = Input.value; }
    return Result;
}

struct FGridPin
{
    uint64 Revision = 0;
    FString BuildKey;
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain; // Owner thread only.
    std::shared_ptr<const fn::IsotropicGrid> Grid;
    TSharedPtr<const TArray<FBox2D>> HardExclusions;
};

EFlowNavigationRequestState PrepareDenseGoals(const FGridPin& Pin, const TArray<FVector>& Goals,
    fn::IsotropicFieldDefinition& Out, FString& Error, FVector2D HalfFront) try
{
    const auto Reject = [&Error](const TCHAR* Message) { Error = Message; return EFlowNavigationRequestState::InvalidGoal; };
    if (Goals.IsEmpty()) return Reject(TEXT("Add a goal"));
    for (const FVector& Goal : Goals)
    {
        if (Goal.ContainsNaN()) return Reject(TEXT("Goal outside or blocked"));
        const FVector Local = Goal - Pin.Domain->OriginCm;
        constexpr double CmPerM = UE::FlowNavigation::Core::CentimetresPerMetre;
        const auto Cell = fn::world_to_cell(Pin.Grid->geometry, {Local.X / CmPerM, Local.Y / CmPerM});
        if (!Cell || Pin.Grid->blocked[*Cell]) return Reject(TEXT("Goal outside or blocked"));
        Out.boundaries.push_back({*Cell, 0.0, 1, fn::BoundaryKind::terminal});
    }
    if (Goals.Num() == 1 && !HalfFront.IsNearlyZero())
    {
        namespace Surface = UE::FlowNavigation::Surface;
        const auto& D = *Pin.Domain;
        UE::FlowNavigation::VisitGoalFront(Goals[0], HalfFront, D.CellSizeCm, [&](FVector Last, FVector Next)
        {
            const bool Clear = UE::FlowNavigation::FormationSurface::TestSegment(Last, Next, D.CellSizeCm, [&](FVector A, FVector B)
            {
                if (!Surface::StepIsClear(D, A, B)) return false;
                const int32 I = Surface::CellAt(D, A), J = Surface::CellAt(D, B);
                if (Pin.Grid->blocked[I] || Pin.Grid->blocked[J] || Pin.Grid->blocked[I / D.Width * D.Width + J % D.Width]
                    || Pin.Grid->blocked[J / D.Width * D.Width + I % D.Width]) return false;
                return FMath::Abs(Surface::HeightAt(D, A, I) - Surface::HeightAt(D, B, J))
                    <= FMath::Tan(FMath::DegreesToRadians(D.Profile.MaxSlopeDegrees)) * FVector::DistXY(A, B) + .001;
            });
            if (Clear) Out.boundaries.push_back({size_t(Surface::CellAt(D, Next)), 0.0, 1, fn::BoundaryKind::terminal});
            return Clear;
        });
    }
    std::sort(Out.boundaries.begin(), Out.boundaries.end(),
        [](const auto& A, const auto& B) { return A.cell < B.cell; });
    Out.boundaries.erase(std::unique(Out.boundaries.begin(), Out.boundaries.end(),
        [](const auto& A, const auto& B) { return A.cell == B.cell; }), Out.boundaries.end());
    return EFlowNavigationRequestState::Pending;
}
catch (const std::exception&)
{
    Error = TEXT("Request input allocation failed");
    return EFlowNavigationRequestState::Failed;
}

struct FQueuedSolve
{
    fn::RequestTicket Ticket;
    std::shared_ptr<const fn::IsotropicGrid> Grid;
    fn::IsotropicFieldDefinition Definition;
};

struct FWorkerResult
{
    fn::RequestTicket Ticket;
    fn::IsotropicFieldBuildResult Build;
    bool bException = false;
};
}

// Kept in this translation unit so the public snapshot never exposes a core
// type. The domain pin is never captured by a worker.
struct FFlowNavigationFieldSnapshot::FImpl
{
    UE::FlowNavigation::Chunked::FAccountedLease TrafficMemory;
    TSharedPtr<const TArray<FBox2D>> HardExclusions;
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
    std::shared_ptr<const fn::IsotropicGrid> Grid;
    std::shared_ptr<const flow_navigation::IsotropicField> Field;
    std::shared_ptr<const flow_navigation::IsotropicField> TerrainField;
    int64 Revision = 0;
};

FFlowNavigationFieldSnapshot::FFlowNavigationFieldSnapshot(TUniquePtr<FImpl> InImpl) : Impl(MoveTemp(InImpl)) {}
FFlowNavigationFieldSnapshot::~FFlowNavigationFieldSnapshot() = default;
const TSharedPtr<const FFlowNavigationPreparedDomain>& FFlowNavigationFieldSnapshot::GetDomain() const
{ check(IsInGameThread()); return Impl->Domain; }
int64 FFlowNavigationFieldSnapshot::GetRevision() const { return Impl->Revision; }
int32 FFlowNavigationFieldSnapshot::NumCells() const { return int32(Impl->Field->values().size()); }
FFlowNavigationSample FFlowNavigationFieldSnapshot::GetCell(int32 Cell) const
{
    if (Cell < 0 || Cell >= NumCells()) return {};
    const auto Center = flow_navigation::cell_center(Impl->Field->geometry(), size_t(Cell));
    return Center ? ConvertSample(Impl->Field->sample(*Center, Impl->Field->domain_identity())) : FFlowNavigationSample{};
}

FFlowNavigationSample FFlowNavigationFieldSnapshot::SampleAt(const FVector& WorldPosition) const
{
    if (WorldPosition.ContainsNaN()) return {};
    constexpr double CmPerM = UE::FlowNavigation::Core::CentimetresPerMetre;
    const FVector Local = WorldPosition - Impl->Domain->OriginCm;
    return ConvertSample(Impl->Field->sample({Local.X / CmPerM, Local.Y / CmPerM}, Impl->Field->domain_identity()));
}
FFlowNavigationSample FFlowNavigationFieldSnapshot::SampleTerrainBaseline(const FVector& WorldPosition) const
{
    if (!Impl->TerrainField) return SampleAt(WorldPosition);
    if (WorldPosition.ContainsNaN()) return {};
    const FVector P=(WorldPosition-Impl->Domain->OriginCm)/UE::FlowNavigation::Core::CentimetresPerMetre;
    return ConvertSample(Impl->TerrainField->sample({P.X,P.Y},Impl->TerrainField->domain_identity()));
}

namespace
{
bool DenseFormationStep(const FFlowNavigationPreparedDomain& Domain, const FFlowNavigationFieldSnapshot& Field,
    FVector From, FVector To, double& Height)
{
    namespace S = UE::FlowNavigation::Surface;
    if (!S::StepIsClear(Domain, From, To, &Field)) return false;
    const double FromHeight = S::HeightAt(Domain, From, S::CellAt(Domain, From));
    Height = S::HeightAt(Domain, To, S::CellAt(Domain, To));
    const double Slope = FMath::Tan(FMath::DegreesToRadians(Domain.Profile.MaxSlopeDegrees));
    return FMath::IsFinite(Height) && FMath::Abs(Height - FromHeight) <= Slope * FVector::DistXY(From, To) + .001;
}
}

bool FFlowNavigationFieldSnapshot::TryFormationStep(FVector Position, FVector2D Offset,
    FVector& OutPosition, FFlowNavigationSample& OutSample) const
{
    namespace Formation = UE::FlowNavigation::FormationSurface;
    OutPosition = Position;
    OutSample = SampleAt(Position);
    if (!Formation::IsReachable(OutSample) || Offset.ContainsNaN()
        || Offset.SizeSquared() > FMath::Square(Impl->Domain->CellSizeCm * .25)) return false;
    FVector To = Position + FVector(Offset, 0.);
    if (!DenseFormationStep(*Impl->Domain, *this, Position, To, To.Z)) return false;
    const auto Next = SampleAt(To);
    if (!Formation::IsReachable(Next)) return false;
    OutPosition = To;
    OutSample = Next;
    return true;
}

bool FFlowNavigationFieldSnapshot::IsFormationSegmentClear(FVector From, FVector To) const
{
    namespace Formation = UE::FlowNavigation::FormationSurface;
    if (!Formation::IsReachable(SampleAt(From)) || !Formation::IsReachable(SampleAt(To))) return false;
    return Formation::TestSegment(From, To, Impl->Domain->CellSizeCm, [&](FVector A, FVector B)
    {
        double Height;
        return DenseFormationStep(*Impl->Domain, *this, A, B, Height);
    });
}

TConstArrayView<FBox2D> FFlowNavigationFieldSnapshot::GetFormationExclusionBounds() const
{
    return Impl->HardExclusions ? MakeArrayView(*Impl->HardExclusions) : TConstArrayView<FBox2D>{};
}

bool FFlowNavigationFieldSnapshot::IsCellBlocked(int32 Cell) const
{
    const auto States = Impl->Field->cell_states();
    return Cell < 0 || size_t(Cell) >= States.size() || States[Cell] == fn::CellState::blocked;
}

EFlowFormationCorridor FFlowNavigationFieldSnapshot::TestFormationCorridor(FVector From, FVector To, bool bBaseCostOnly) const
{
    if (From.ContainsNaN() || To.ContainsNaN() || FVector::DistXY(From, To) > 64. * Impl->Domain->CellSizeCm)
        return EFlowFormationCorridor::Unknown;
    if (!IsFormationSegmentClear(From, To)) return EFlowFormationCorridor::Closed;
    if (!bBaseCostOnly) return EFlowFormationCorridor::Clear;
    const auto& D = *Impl->Domain;
    const auto& Costs = Impl->Grid->slowness;
    const bool BaseCost = UE::FlowNavigation::FormationSurface::TestSegment(From, To, D.CellSizeCm, [&](FVector A, FVector B)
    {
        const int32 First = UE::FlowNavigation::Surface::CellAt(D, A), Last = UE::FlowNavigation::Surface::CellAt(D, B);
        return Costs[First] == 1. && Costs[Last] == 1. && Costs[(First / D.Width) * D.Width + Last % D.Width] == 1.
            && Costs[(Last / D.Width) * D.Width + First % D.Width] == 1.;
    });
    return BaseCost ? EFlowFormationCorridor::Clear : EFlowFormationCorridor::Closed;
}


int32 FFlowNavigationFieldSnapshot::GetCausalParentCell(int32 Cell) const
{
    check(IsInGameThread());
    const auto Parents = Impl->Field->causal_parents();
    if (Cell < 0 || size_t(Cell) >= Parents.size() || Parents[Cell] == flow_navigation::no_cell
        || Parents[Cell] > size_t(MAX_int32)) return INDEX_NONE;
    return int32(Parents[Cell]);
}

struct UFlowNavigationRequestSubsystem::FImpl
{
    struct FEntry
    {
        FFlowNavigationRequestHandle Handle;
        TWeakObjectPtr<AFlowNavigationGoal> Marker;
        TWeakObjectPtr<AFlowNavigationBoundsVolume> Bounds;
        FGuid DomainGuid;
        TArray<FVector> Goals;
        FVector2D HalfFront = FVector2D::ZeroVector;
        FFlowNavigationRequestInfo Info;
        fn::FieldRequestSlot<fn::IsotropicField> Slot;
        fn::RequestTicket Ticket;
        TSharedPtr<FGridPin> GridPin;
        TSharedPtr<const FFlowNavigationFieldSnapshot> HistoricalField;
        TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> TrafficOwner;
        TSharedPtr<const FFlowNavigationFieldSnapshot> TrafficField;
        TSharedPtr<const FFlowNavigationFieldSnapshot> CurrentField() const { return TrafficField ? TrafficField : HistoricalField; }
        void ClearTraffic() { TrafficField.Reset(); TrafficOwner.Reset(); }
        std::optional<FQueuedSolve> Queued;
        TFuture<FWorkerResult> Future;
        std::stop_source Stop;
        bool bReleased = false;
        bool bSuspendedForEdit = false;
        bool bChunked = false;
        bool bChunkAdmissionPending = false;
        uint64 ChunkAdmissionCapacityRevision = 0;
        uint64 ChunkAdmissionAvailableBytes = 0;
        uint64 ChunkAdmissionStructureRevision = 0;
        TWeakObjectPtr<AFlowNavigationChunkManifest> ChunkManifest;
        FGuid ChunkSourceGeneration;
        uint64 ChunkRevision = 0;
        FString ChunkTopologyHash;
    };

    explicit FImpl(UFlowNavigationRequestSubsystem& InOwner) : Owner(InOwner), WorldId(FGuid::NewGuid()) {}
    UFlowNavigationRequestSubsystem& Owner;
    FGuid WorldId;
    TWeakObjectPtr<UFlowNavigationWorldSubsystem> Domains;
    FDelegateHandle DomainsChangedHandle;
    TMap<int64, TUniquePtr<FEntry>> Requests;
    TMap<FGuid, TSharedPtr<FGridPin>> Grids;
    TSet<TWeakObjectPtr<AFlowNavigationGoal>> Goals;
    TSet<FGuid> PendingInfluenceDomains;
    TSharedPtr<FFlowNavigationChunkRequestManager> ChunkManager;
    UE::FlowNavigation::HierarchicalRuntime::Traffic::FDenseTraffic DenseTraffic;
    bool bTrafficChanged = false;
    bool bStopping = false;
    bool bRefreshingGoals = false;
    bool bGoalRefreshPending = false;
    int64 LastChunkAdmissionRetry = 0;

    FEntry* Find(FFlowNavigationRequestHandle Handle) const
    {
        if (Handle.WorldId != WorldId || !Handle.IsValid()) return nullptr;
        const auto* Entry = Requests.Find(Handle.Id);
        return Entry && !(*Entry)->bReleased ? Entry->Get() : nullptr;
    }
    void PublishTraffic(const UE::FlowNavigation::HierarchicalRuntime::Traffic::FDenseGoalInput& Goal,
        std::shared_ptr<const fn::IsotropicField> Active)
    {
        FEntry* E=Find(Goal.Request);
        if (!E || !E->HistoricalField || E->HistoricalField->Impl->Field!=Goal.Baseline
            || E->Info.State!=EFlowNavigationRequestState::Ready || !IsDomainCurrent(*E)) return;
        if (Active)
        {
            auto Memory=ChunkManager->ReserveTrafficBytes(Active->diagnostics().owned_array_capacity_bytes+
                sizeof(FFlowNavigationFieldSnapshot::FImpl)+sizeof(fn::IsotropicField)+256,
                UE::FlowNavigation::Chunked::EMemoryCategory::CompletedField);
            if (Memory)
            {
                auto View=MakeUnique<FFlowNavigationFieldSnapshot::FImpl>(*E->HistoricalField->Impl);
                View->TrafficMemory=Memory->Lease();
                View->TerrainField=View->Field;
                View->Field=std::move(Active);
                E->TrafficField=TSharedPtr<const FFlowNavigationFieldSnapshot>(new FFlowNavigationFieldSnapshot(MoveTemp(View)));
                E->TrafficOwner=MoveTemp(Memory);
                bTrafficChanged=true;
                return;
            }
        }
        bTrafficChanged|=E->TrafficField.IsValid();
        E->ClearTraffic();
    }
    int32 ChunkRequestCount(int64 ExceptId=0) const
    {
        int32 Count=0;
        for (const auto& Pair:Requests)
            if (Pair.Key!=ExceptId && !Pair.Value->bReleased && Pair.Value->bChunked) ++Count;
        return Count;
    }
    bool CanRefreshGoals() const
    {
        return !bStopping && Owner.GetWorld() && Owner.GetWorld()->IsInitialized()
            && !UE::GetIsEditorLoadingPackage();
    }
    bool IsDomainCurrent(const FEntry& Entry) const
    {
        const auto* Bounds = Entry.Bounds.Get();
        if (!Domains.IsValid() || !Bounds || Bounds->IsActorBeingDestroyed() || Bounds->GetWorld() != Owner.GetWorld()
            || Bounds->GetDomainGuid() != Entry.DomainGuid || !Entry.GridPin) return false;
        const auto Domain = Domains->GetDomain(Entry.DomainGuid);
        const auto* Data = Bounds->GetDomainData();
        const auto* Current=Grids.Find(Entry.DomainGuid);
        return Current && *Current==Entry.GridPin && Domain && IsValid(Data) && Data->Revision == Entry.GridPin->Revision
            && Domain == Entry.GridPin->Domain && Domain->BuildKey == Entry.GridPin->BuildKey;
    }
    // Recompose a private candidate through the existing backend. Applying an
    // influence never captures terrain or modifies the prepared-domain bake.
    TSharedPtr<FGridPin> BuildGrid(AFlowNavigationBoundsVolume& Bounds, FString& Error,
        const AFlowNavigationInfluence* Override=nullptr, const FFlowNavigationInfluenceDefinition* Draft=nullptr)
    {
        const auto Domain=Domains.IsValid() ? Domains->GetDomain(Bounds.GetDomainGuid()) : nullptr;
        const auto* Data=Bounds.GetDomainData();
        if (!Domain || !IsValid(Data) || !Data->Revision) { Error=TEXT("Build terrain first"); return nullptr; }
        struct FContribution { FGuid Id; const FFlowNavigationInfluenceDefinition* Definition; };
        TArray<FContribution> Contributions;
        for (TActorIterator<AFlowNavigationInfluence> It(Owner.GetWorld());It;++It)
        {
            if (*It==Override || It->IsActorBeingDestroyed()) continue;
            const auto* D=It->GetApplied();
            if (D && D->bEnabled && D->Domain==&Bounds) Contributions.Add({It->GetInfluenceGuid(),D});
        }
        if (Draft && Draft->bEnabled && Draft->Domain==&Bounds) Contributions.Add({Override->GetInfluenceGuid(),Draft});
        Contributions.Sort([](const auto& A,const auto& B){return A.Id<B.Id;});
        const uint64 Id=AllocateIdentity();
        if (!Id) { Error=TEXT("Navigation identity exhausted"); return nullptr; }
        auto Grid=UE::FlowNavigation::Core::MakeIsotropicGrid(*Domain,{Id,1});
        if (!Contributions.IsEmpty())
        {
            fn::InfluenceSnapshot Base;
            Base.geometry=Grid.geometry; Base.identity=Grid.identity;
            Base.blocked=std::move(Grid.blocked); Base.slowness=std::move(Grid.slowness);
            auto Build=fn::InfluenceComposer::create(std::move(Base));
            if (!Build.ok()) { Error=TEXT("Influence base unavailable"); return nullptr; }
            std::vector<fn::InfluenceEdit> Edits;
            for (const auto& C:Contributions)
            {
                fn::ConvexPolygon Polygon;
                for (const FVector& P:C.Definition->Corners)
                    Polygon.vertices.push_back({(P.X-Domain->OriginCm.X)/100.,(P.Y-Domain->OriginCm.Y)/100.});
                fn::Influence Value; Value.shape=std::move(Polygon);
                Value.hard = C.Definition->Mode == EFlowNavigationInfluenceMode::NavigationExclusion;
                Value.delta_slowness = Value.hard ? 0 : C.Definition->Cost;
                Edits.push_back({uint64(Edits.size()+1),std::move(Value)});
            }
            if (!Build.composer->apply(Edits).ok()) { Error=TEXT("Invalid influence shape or cost"); return nullptr; }
            const auto Composed=Build.composer->snapshot();
            Grid.geometry=Composed->geometry; Grid.identity=Composed->identity;
            Grid.blocked=Composed->blocked; Grid.slowness=Composed->slowness;
        }
        if (fn::validate_isotropic_grid(Grid)) { Error=TEXT("Invalid influenced terrain"); return nullptr; }
        auto Pin=MakeShared<FGridPin>();
        TArray<FBox2D> HardExclusions;
        for (const auto& Entry:Contributions)
        {
            if (Entry.Definition->Mode!=EFlowNavigationInfluenceMode::NavigationExclusion) continue;
            FBox2D Box(ForceInit);
            for (const auto& Corner:Entry.Definition->Corners) Box+=FVector2D(Corner);
            if (Box.bIsValid) HardExclusions.Add(Box);
        }
        if (!HardExclusions.IsEmpty()) Pin->HardExclusions=MakeShared<TArray<FBox2D>>(MoveTemp(HardExclusions));
        Pin->Revision=Data->Revision; Pin->BuildKey=Domain->BuildKey; Pin->Domain=Domain;
        Pin->Grid=std::make_shared<fn::IsotropicGrid>(std::move(Grid));
        return Pin;
    }
    TSharedPtr<FGridPin> GetGrid(AFlowNavigationBoundsVolume& Bounds,FString& Error)
    {
        const auto Domain=Domains.IsValid() ? Domains->GetDomain(Bounds.GetDomainGuid()) : nullptr;
        const auto* Data=Bounds.GetDomainData();
        if (!Domain || !IsValid(Data)) { Error=TEXT("Build terrain first"); return nullptr; }
        if (const auto* Cached=Grids.Find(Bounds.GetDomainGuid());Cached && (*Cached)->Domain==Domain && (*Cached)->Revision==Data->Revision && (*Cached)->BuildKey==Domain->BuildKey) return *Cached;
        auto Pin=BuildGrid(Bounds,Error);
        if (Pin) Grids.Add(Bounds.GetDomainGuid(),Pin);
        return Pin;
    }
    void RefreshInfluenceRequests(const FGuid& DomainGuid)
    {
        for (auto& Pair:Requests)
        {
            auto& Entry=*Pair.Value;
            if (Entry.DomainGuid!=DomainGuid || Entry.bReleased || Entry.bSuspendedForEdit || Entry.Info.State==EFlowNavigationRequestState::Cancelled) continue;
            const auto GoalsCopy=Entry.Goals; FString Error;
            Queue(Entry,GoalsCopy,Error);
        }
    }
    void Withdraw(FEntry& Entry, EFlowNavigationRequestState State, const FString& Status)
    {
        Entry.ClearTraffic();
        Entry.Stop.request_stop(); Entry.Queued.reset(); Entry.bChunkAdmissionPending = false;
        (void)Entry.Slot.cancel(Entry.Ticket);
        Entry.Info.State = State; Entry.Info.Status = Status;
        Entry.Info.ReachableCells = Entry.Info.UnreachableCells = 0;
    }
    void Cancel(FEntry& Entry)
    {
        if (Entry.bChunked && ChunkManager) ChunkManager->Cancel(Entry.Handle.Id, false);
        Withdraw(Entry, EFlowNavigationRequestState::Cancelled, TEXT("Cancelled"));
    }
    FFlowNavigationSample SampleChunk(const FEntry& Entry, FVector Position, int64 Stage, int64 Context) const
    {
        FFlowNavigationSample Sample;
        if (Entry.bChunkAdmissionPending) Sample.Status = EFlowNavigationSampleStatus::WaitingForBudget;
        else if (Entry.Info.State != EFlowNavigationRequestState::Pending && Entry.Info.State != EFlowNavigationRequestState::Ready)
            Sample.Status = SampleStatus(Entry.Info.State);
        else if (ChunkManager) return ChunkManager->Sample(Entry.Handle.Id, Position, Stage, Context);
        return Sample;
    }
    bool AdmitChunk(FEntry& Entry, FString& Error)
    {
        Entry.bChunkAdmissionPending = false;
        auto* Bounds = Entry.Bounds.Get();
        const auto* Manifest = Bounds ? Bounds->GetChunkManifest() : nullptr;
        if (!IsValid(Manifest) || !Domains.IsValid() || Domains->GetChunkManifest(Entry.DomainGuid) != Manifest)
        { Entry.Info.State=EFlowNavigationRequestState::StaleDomain; Entry.Info.Status=Error=TEXT("Build terrain"); return false; }
        const auto Result = ChunkManager ? ChunkManager->CreateOrUpdate(
            Entry.Handle.Id,Entry.Info.Revision,*Bounds,Entry.Goals,Error,Entry.HalfFront) : EFlowNavigationChunkAdmission::Invalid;
        // Capture after the attempt: release of its own temporary candidate must
        // not make a failed admission retry continuously without capacity progress.
        const auto Memory=ChunkManager ? ChunkManager->Memory() : UE::FlowNavigation::Chunked::FMemorySnapshot{};
        Entry.ChunkAdmissionCapacityRevision = Memory.CapacityRevision;
        Entry.ChunkAdmissionAvailableBytes = Memory.Budget>Memory.Total ? Memory.Budget-Memory.Total : 0;
        Entry.ChunkAdmissionStructureRevision = ChunkManager ? ChunkManager->AdmissionRevision() : 0;
        if (Result == EFlowNavigationChunkAdmission::Invalid)
        { Entry.Info.State=EFlowNavigationRequestState::InvalidGoal; Entry.Info.Status=Error; return false; }
        Entry.bChunkAdmissionPending = Result == EFlowNavigationChunkAdmission::WaitingForBudget;
        Entry.Info.State=EFlowNavigationRequestState::Pending;
        Entry.Info.Status=Entry.bChunkAdmissionPending ? TEXT("Waiting for budget") : TEXT("Waiting for terrain chunk");
        Error.Reset(); return true;
    }
    bool CanRetryChunkAdmission(const FEntry& Entry, const UE::FlowNavigation::Chunked::FMemorySnapshot& Memory,
        uint64 StructureRevision) const
    {
        return Entry.bChunkAdmissionPending && !Entry.bReleased && !Entry.bSuspendedForEdit
            && Entry.Info.State == EFlowNavigationRequestState::Pending
            && (Entry.ChunkAdmissionStructureRevision != StructureRevision
                || (Entry.ChunkAdmissionCapacityRevision != Memory.CapacityRevision
                    && Memory.Budget>Memory.Total && Memory.Budget-Memory.Total>Entry.ChunkAdmissionAvailableBytes));
    }
    bool RetryChunkAdmissions()
    {
        if (!ChunkManager) return false;
        // At most two retries per owner tick, rotating by request identity. The
        // existing request entry owns the pending goals. There is no job/map copy.
        bool bChanged=false;
        for (int32 Attempt=0; Attempt<2; ++Attempt)
        {
            const auto Memory=ChunkManager->Memory();
            const uint64 StructureRevision=ChunkManager->AdmissionRevision();
            FEntry* After=nullptr; FEntry* First=nullptr;
            for (auto& Pair:Requests)
            {
                FEntry& E=*Pair.Value;
                if (!CanRetryChunkAdmission(E,Memory,StructureRevision)) continue;
                if (!First || E.Handle.Id<First->Handle.Id) First=&E;
                if (E.Handle.Id>LastChunkAdmissionRetry && (!After || E.Handle.Id<After->Handle.Id)) After=&E;
            }
            FEntry* Entry=After?After:First;
            if (!Entry) break;
            LastChunkAdmissionRetry=Entry->Handle.Id; FString Error;
            AdmitChunk(*Entry,Error); bChanged=true;
        }
        return bChanged;
    }
    bool BeginDense(FEntry& Entry, int64 Revision, const TSharedPtr<FGridPin>& Grid,
        fn::IsotropicFieldDefinition Definition, FString& Error)
    {
        const uint64 FieldId = AllocateIdentity();
        if (!FieldId)
        {
            Error = TEXT("Navigation identity exhausted");
            return false;
        }
        const auto Ticket = Entry.Slot.begin({uint64(Entry.Handle.Id), uint64(Revision)},
            Grid->Grid->identity, {FieldId, uint64(Revision)});
        if (!Ticket)
        {
            Error = TEXT("Request generation exhausted");
            return false;
        }

        Entry.Stop.request_stop();
        Entry.ClearTraffic();
        Entry.Ticket = *Ticket;
        Entry.GridPin = Grid;
        Entry.bSuspendedForEdit = false;
        Entry.Info = {};
        Entry.Info.Revision = Revision;
        Entry.Info.State = EFlowNavigationRequestState::Pending;
        Entry.Info.Status = TEXT("Pending");
        Entry.Info.GoalCells = int32(Definition.boundaries.size());
        Definition.identity = Ticket->field;
        Entry.Queued = FQueuedSolve{*Ticket, Grid->Grid, MoveTemp(Definition)};
        return true;
    }

    AFlowNavigationBoundsVolume* FindGoalBounds(const FVector& Position, FString& Error, bool& bOverlapping) const
    {
        Error = TEXT("Build terrain");
        bOverlapping = false;
        if (!Domains.IsValid()) return nullptr;
        AFlowNavigationBoundsVolume* Match = nullptr;
        bool bContainsGoal = false;
        bool bNeedsRebuild = false;
        bool bHasBounds = false;
        for (TActorIterator<AFlowNavigationBoundsVolume> It(Owner.GetWorld()); It; ++It)
        {
            if (It->IsActorBeingDestroyed()) continue;
            bHasBounds = true;
            if (!It->GetCoverageBounds().IsInsideOrOn(Position)) continue;
            bContainsGoal = true;
            const auto* Manifest = It->GetChunkManifest();
            const bool bReadyChunked = It->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental
                && IsValid(Manifest) && Manifest->bCurrent && Manifest->DomainGuid == It->GetDomainGuid();
            if (!bReadyChunked && !Domains->GetDomain(It->GetDomainGuid()))
            {
                bNeedsRebuild |= It->GetBuildState() == EFlowNavigationBuildState::Stale;
                continue;
            }
            if (Match)
            {
                bOverlapping = true;
                Error = TEXT("Overlapping bounds");
                return nullptr;
            }
            Match = *It;
        }
        if (Match) Error.Reset();
        else if (bNeedsRebuild) Error = TEXT("Rebuild Flow Navigation on the bounds containing this goal.");
        else if (bContainsGoal) Error = TEXT("Use Build Flow Navigation on the bounds containing this goal.");
        else if (bHasBounds) Error = TEXT("Goal outside bounds");
        return Match;
    }

    bool Queue(FEntry& Entry, const TArray<FVector>& NewGoals, FString& Error)
    {
        Error.Reset();
        const auto* CandidateBounds = Entry.Bounds.Get();
        const bool bChunkCandidate = CandidateBounds
            ? CandidateBounds->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental : Entry.bChunked;
        // Withdraw old chunk guidance before any replacement validation can
        // fail, including missing bounds or exhausted request generations.
        if (Entry.bChunked && ChunkManager) ChunkManager->Cancel(Entry.Handle.Id, !bChunkCandidate, bChunkCandidate);
        Withdraw(Entry, EFlowNavigationRequestState::Pending, TEXT("Pending"));
        Entry.bSuspendedForEdit = false;
        Entry.Info.GoalCells = 0;
        if (bChunkCandidate && (NewGoals.Num()>UE::FlowNavigation::ChunkInputLimits::MaximumGoalPositions
            || ChunkRequestCount(Entry.Handle.Id)>=UE::FlowNavigation::ChunkInputLimits::MaximumRequestRecords))
        {
            Entry.Goals.Empty(); Entry.Info.State=EFlowNavigationRequestState::InvalidGoal;
            Entry.Info.Status=Error=TEXT("Chunked request exceeds the bounded goal or request-record limit"); return false;
        }
        Entry.Goals = NewGoals;
        if (Entry.Info.Revision == MAX_int64)
        { Entry.Info.State = EFlowNavigationRequestState::Failed; Entry.Info.Status = Error = TEXT("Request revision exhausted"); return false; }
        ++Entry.Info.Revision;
        auto* Bounds = Entry.Bounds.Get();
        if (!Bounds || Bounds->GetWorld() != Owner.GetWorld() || Bounds->IsActorBeingDestroyed())
        { Entry.Info.State = EFlowNavigationRequestState::StaleDomain; Entry.Info.Status = Error = TEXT("Build terrain"); return false; }
        Entry.bChunked = Bounds->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental;
        if (Entry.bChunked)
        {
            Entry.GridPin.Reset(); Entry.Info.GoalCells = NewGoals.Num();
            Entry.ChunkManifest=Bounds->GetChunkManifest();
            if (const auto* Manifest=Entry.ChunkManifest.Get())
            {
                // Bound the retained outer snapshot before manager admission:
                // public manifest properties may have changed since registration.
                if (Manifest->TopologyHash.Len()>128)
                {
                    Entry.ChunkTopologyHash.Empty();
                    Entry.Info.State=EFlowNavigationRequestState::InvalidGoal;
                    Entry.Info.Status=Error=TEXT("Chunked topology identity exceeds the bounded input limit");
                    return false;
                }
                Entry.ChunkSourceGeneration=Manifest->SourceGeneration;
                Entry.ChunkRevision=Manifest->Revision; Entry.ChunkTopologyHash=Manifest->TopologyHash;
            }
            return AdmitChunk(Entry,Error);
        }
        try { Entry.GridPin = GetGrid(*Bounds, Error); }
        catch (const std::exception&)
        { Entry.GridPin.Reset(); Error = TEXT("Terrain input allocation failed"); }
        if (!Entry.GridPin)
        { Entry.Info.State = EFlowNavigationRequestState::StaleDomain; Entry.Info.Status = Error; return false; }
        fn::IsotropicFieldDefinition Definition;
        const auto Validation = PrepareDenseGoals(*Entry.GridPin, NewGoals, Definition, Error, Entry.HalfFront);
        if (Validation != EFlowNavigationRequestState::Pending)
        {
            Entry.Info.State = Validation;
            Entry.Info.Status = Error;
            return false;
        }
        if (BeginDense(Entry, Entry.Info.Revision, Entry.GridPin, MoveTemp(Definition), Error)) return true;
        Entry.Info.State = EFlowNavigationRequestState::Failed;
        Entry.Info.Status = Error;
        return false;
    }
    void RefreshRegisteredGoals()
    {
        if (bRefreshingGoals) return;
        if (!CanRefreshGoals())
        { bGoalRefreshPending = !bStopping && !Goals.IsEmpty(); return; }
        bGoalRefreshPending = false;
        TGuardValue<bool> Guard(bRefreshingGoals, true);
        const auto Copy = Goals.Array();
        for (const auto& Weak : Copy)
            if (auto* Goal = Weak.Get(); Goal && !Goal->IsActorBeingDestroyed())
            { if (!Goal->IsEditingGoal() && !Goal->IsRequestSuppressed()) Owner.RefreshGoal(*Goal); }
            else Goals.Remove(Weak);
    }
    void DomainChanged()
    {
        if (bStopping) return;
        // Retained fields and running work own their own pins. A withdrawn
        // domain must not keep the cache alive or reuse its portable identity
        // after Clear creates new generated data with a reset revision.
        for (auto It = Grids.CreateIterator(); It; ++It)
            if (!Domains.IsValid() || !Domains->GetDomain(It.Key())) It.RemoveCurrent();
        bool bChanged = false;
        for (auto& Pair : Requests)
        {
            FEntry& Entry = *Pair.Value;
            if (Entry.bReleased || Entry.Info.State == EFlowNavigationRequestState::Cancelled) continue;
            const auto* Bounds = Entry.Bounds.Get();
            if (Bounds && Domains.IsValid() && !Entry.bSuspendedForEdit)
            {
                const bool bNewChunked = Bounds->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental;
                if (bNewChunked != Entry.bChunked && (bNewChunked
                    ? Domains->GetChunkManifest(Entry.DomainGuid) != nullptr : Domains->GetDomain(Entry.DomainGuid).IsValid()))
                {
                    // A direct Blueprint request has no marker to recreate it after a storage switch.
                    const auto GoalsCopy = Entry.Goals;
                    FString Error;
                    Queue(Entry, GoalsCopy, Error);
                    bChanged = true;
                    continue;
                }
            }
            if (Entry.bChunked)
            {
                const auto* Manifest=Domains.IsValid() ? Domains->GetChunkManifest(Entry.DomainGuid) : nullptr;
                if (!Bounds || !Manifest || Bounds->GetChunkManifest()!=Manifest)
                {
                    if (ChunkManager) ChunkManager->Cancel(Entry.Handle.Id,false);
                    Entry.bChunkAdmissionPending=false;
                    Entry.Info.State=EFlowNavigationRequestState::StaleDomain;Entry.Info.Status=TEXT("Build terrain");bChanged=true;
                }
                else if ((Entry.ChunkManifest!=Manifest || Entry.ChunkSourceGeneration!=Manifest->SourceGeneration
                    || Entry.ChunkRevision!=Manifest->Revision || Entry.ChunkTopologyHash!=Manifest->TopologyHash
                    || Entry.Info.State==EFlowNavigationRequestState::StaleDomain) && !Entry.bSuspendedForEdit)
                { FString Error; const auto GoalsCopy=Entry.Goals; Queue(Entry,GoalsCopy,Error); bChanged=true; }
                continue;
            }
            const auto Domain = Domains.IsValid() && Bounds ? Domains->GetDomain(Entry.DomainGuid) : nullptr;
            const auto* Data = Bounds ? Bounds->GetDomainData() : nullptr;
            if (!Domain || !IsValid(Data))
            {
                if (Entry.Info.State != EFlowNavigationRequestState::StaleDomain)
                { Withdraw(Entry, EFlowNavigationRequestState::StaleDomain, TEXT("Build terrain")); bChanged = true; }
                continue;
            }
            const bool bSame = Entry.GridPin && Entry.GridPin->Domain == Domain && Entry.GridPin->Revision == Data->Revision && Entry.GridPin->BuildKey == Domain->BuildKey;
            if ((!bSame || Entry.Info.State == EFlowNavigationRequestState::StaleDomain) && !Entry.bSuspendedForEdit)
            { FString Error; const auto RetainedGoals = Entry.Goals; Queue(Entry, RetainedGoals, Error); bChanged = true; }
        }
        RefreshRegisteredGoals();
        if (bChanged) Owner.OnRequestsChanged.Broadcast();
    }
};

UFlowNavigationRequestSubsystem::UFlowNavigationRequestSubsystem() = default;
UFlowNavigationRequestSubsystem::~UFlowNavigationRequestSubsystem() = default;
void UFlowNavigationRequestSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Collection.InitializeDependency<UFlowNavigationWorldSubsystem>();
    Super::Initialize(Collection);
    Impl = MakePimpl<FImpl>(*this);
    Impl->Domains = GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>();
    Impl->ChunkManager = MakeShared<FFlowNavigationChunkRequestManager>(*this);
    Impl->DomainsChangedHandle = Impl->Domains->OnDomainsChanged.AddRaw(Impl.Get(), &FImpl::DomainChanged);
}
void UFlowNavigationRequestSubsystem::Deinitialize()
{
    check(IsInGameThread());
    if (Impl)
    {
        Impl->bStopping = true;
        Impl->DenseTraffic.Stop();
        if (Impl->ChunkManager) Impl->ChunkManager->Stop();
        if (Impl->Domains.IsValid()) Impl->Domains->OnDomainsChanged.Remove(Impl->DomainsChangedHandle);
        for (auto& Pair : Impl->Requests)
        { Pair.Value->Stop.request_stop(); Pair.Value->Queued.reset(); }
        // No completion needs the game thread. Cooperative cancellation plus
        // joining here keeps executable code and snapshots alive until work ends.
        for (auto& Pair : Impl->Requests) if (Pair.Value->Future.IsValid()) Pair.Value->Future.Wait();
        for (const auto& Weak : Impl->Goals)
            if (auto* Goal = Weak.Get()) { Goal->RequestHandle = {}; Goal->LocalStatus = TEXT("Unavailable"); }
        Impl.Reset();
    }
    OnRequestsChanged.Clear();
    Super::Deinitialize();
}
bool UFlowNavigationRequestSubsystem::DoesSupportWorldType(EWorldType::Type WorldType) const
{ return WorldType == EWorldType::Editor || WorldType == EWorldType::PIE || WorldType == EWorldType::Game; }
void UFlowNavigationRequestSubsystem::OnWorldComponentsUpdated(UWorld& World)
{ Super::OnWorldComponentsUpdated(World); if (Impl) Impl->RefreshRegisteredGoals(); }
void UFlowNavigationRequestSubsystem::OnWorldBeginPlay(UWorld& World)
{ Super::OnWorldBeginPlay(World); if (Impl) Impl->RefreshRegisteredGoals(); }
bool UFlowNavigationRequestSubsystem::IsTickable() const
{
    if (!Impl || Impl->bStopping) return false;
    if (Impl->bGoalRefreshPending || !Impl->PendingInfluenceDomains.IsEmpty()) return true;
    if (Impl->DenseTraffic.HasWork() || Impl->bTrafficChanged) return true;
    if (Impl->ChunkManager && Impl->ChunkManager->HasWork()) return true;
    const auto Memory=Impl->ChunkManager ? Impl->ChunkManager->Memory() : UE::FlowNavigation::Chunked::FMemorySnapshot{};
    const uint64 StructureRevision=Impl->ChunkManager ? Impl->ChunkManager->AdmissionRevision() : 0;
    for (const auto& Pair : Impl->Requests)
        if (Pair.Value->Future.IsValid() || Pair.Value->Queued
            || Impl->CanRetryChunkAdmission(*Pair.Value,Memory,StructureRevision)) return true;
    return false;
}
TStatId UFlowNavigationRequestSubsystem::GetStatId() const
{ RETURN_QUICK_DECLARE_CYCLE_STAT(UFlowNavigationRequestSubsystem, STATGROUP_Tickables); }
void UFlowNavigationRequestSubsystem::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime); check(IsInGameThread());
    if (!Impl || Impl->bStopping) return;
    if (Impl->ChunkManager) Impl->ChunkManager->Tick();
    // Native map loading can keep the loading guard set through every world
    // component callback. Retry weakly registered goals once the guard clears.
    if (Impl->bGoalRefreshPending && Impl->CanRefreshGoals()) Impl->RefreshRegisteredGoals();
    Impl->DenseTraffic.Tick([this](const auto& Goal,auto Field){Impl->PublishTraffic(Goal,std::move(Field));});
    bool bChanged = std::exchange(Impl->bTrafficChanged,false);
    if (!Impl->PendingInfluenceDomains.IsEmpty() && Impl->CanRefreshGoals())
    {
        const auto Pending=Impl->PendingInfluenceDomains.Array(); Impl->PendingInfluenceDomains.Reset();
        for (const auto& Guid:Pending) Impl->RefreshInfluenceRequests(Guid);
        bChanged=true;
    }
    bChanged |= Impl->RetryChunkAdmissions();
    // Reap only work that already existed. New work is dispatched in a separate
    // final pass, so an immediately finished job is still published next tick.
    for (auto It = Impl->Requests.CreateIterator(); It; ++It)
    {
        FImpl::FEntry& Entry = *It.Value();
        if (Entry.Future.IsValid() && Entry.Future.IsReady())
        {
            const FWorkerResult& Result = Entry.Future.Get();
            if (!Entry.bReleased && !Entry.bChunked && SameTicket(Result.Ticket, Entry.Ticket)
                && Entry.Info.State == EFlowNavigationRequestState::Pending && !Entry.Queued)
            {
                if (!Impl->IsDomainCurrent(Entry))
                    Impl->Withdraw(Entry, EFlowNavigationRequestState::StaleDomain, TEXT("Build terrain"));
                else if (Result.Build.ok() && Entry.Slot.publish(Result.Ticket, Result.Build.field) == fn::PublicationStatus::published)
                {
                    auto Snapshot = MakeUnique<FFlowNavigationFieldSnapshot::FImpl>();
                    Snapshot->Grid = Entry.GridPin->Grid;
                    Snapshot->HardExclusions = Entry.GridPin->HardExclusions;
                    Snapshot->Domain = Entry.GridPin->Domain; Snapshot->Field = Result.Build.field; Snapshot->Revision = Entry.Info.Revision;
                    Entry.HistoricalField = TSharedPtr<const FFlowNavigationFieldSnapshot>(new FFlowNavigationFieldSnapshot(MoveTemp(Snapshot)));
                    Entry.Info.State = EFlowNavigationRequestState::Ready;
                    Entry.Info.ReachableCells = Entry.Info.UnreachableCells = 0;
                    for (const auto State : Result.Build.field->cell_states())
                    {
                        if (State == fn::CellState::reachable) ++Entry.Info.ReachableCells;
                        if (State == fn::CellState::unreachable) ++Entry.Info.UnreachableCells;
                    }
                    Entry.Info.Status = TEXT("Ready");
                }
                else
                {
                    (void)Entry.Slot.fail(Result.Ticket);
                    Entry.Info.State = Result.Build.status == fn::FieldBuildStatus::cancelled
                        ? EFlowNavigationRequestState::Cancelled : EFlowNavigationRequestState::Failed;
                    Entry.Info.Status = Entry.Info.State == EFlowNavigationRequestState::Cancelled ? TEXT("Cancelled") : TEXT("Field solve failed");
                    if (Result.bException) Entry.Info.Status = TEXT("Field allocation or solve exception");
                }
                bChanged = true;
            }
            Entry.Future = {};
        }
        if (Entry.bReleased && !Entry.Future.IsValid()) It.RemoveCurrent();
    }
    for (auto& Pair : Impl->Requests)
    {
        FImpl::FEntry& Entry = *Pair.Value;
        if (Entry.bReleased || Entry.Future.IsValid() || !Entry.Queued) continue;
        if (!Impl->IsDomainCurrent(Entry))
        { Impl->Withdraw(Entry, EFlowNavigationRequestState::StaleDomain, TEXT("Build terrain")); bChanged = true; continue; }
        FQueuedSolve Work = MoveTemp(*Entry.Queued); Entry.Queued.reset();
        Entry.Stop = std::stop_source{};
        const std::stop_token Stop = Entry.Stop.get_token();
        // Portable owned input only: no UObject, registry pointer, FString,
        // TArray or prepared-domain TSharedPtr crosses into this callable.
        Entry.Future = Async(EAsyncExecution::ThreadPool, [Work = MoveTemp(Work), Stop]() mutable
        {
            FWorkerResult Result; Result.Ticket = Work.Ticket;
            try { Result.Build = fn::build_isotropic_field(*Work.Grid, Work.Definition, Stop); }
            catch (...) { Result.bException = true; }
            return Result;
        });
    }
    if (bChanged) OnRequestsChanged.Broadcast();
}

FFlowNavigationRequestHandle UFlowNavigationRequestSubsystem::CreateRequest(AFlowNavigationBoundsVolume* Bounds,
    const TArray<FVector>& Goals, FString& Error)
{
    return CreateRequestWithFront(Bounds, Goals, Error, FVector2D::ZeroVector);
}

FFlowNavigationRequestHandle UFlowNavigationRequestSubsystem::CreateRequestWithFront(AFlowNavigationBoundsVolume* Bounds,
    const TArray<FVector>& Goals, FString& Error, FVector2D HalfFront, AFlowNavigationGoal* Marker)
{
    check(IsInGameThread()); Error.Reset();
    if (!Impl || Impl->bStopping || !IsValid(Bounds) || Bounds->IsTemplate() || Bounds->IsActorBeingDestroyed() || Bounds->GetWorld() != GetWorld())
    { Error = TEXT("Choose bounds in this world"); return {}; }
    if (Bounds->StorageMode==EFlowNavigationStorageMode::ChunkedExperimental
        && (Goals.Num()>UE::FlowNavigation::ChunkInputLimits::MaximumGoalPositions || Impl->ChunkRequestCount()>=UE::FlowNavigation::ChunkInputLimits::MaximumRequestRecords))
    { Error=TEXT("Chunked request exceeds the bounded goal or request-record limit"); return {}; }
    const uint64 Id = AllocateIdentity();
    if (!Id) { Error = TEXT("Navigation identity exhausted"); return {}; }
    auto Entry = MakeUnique<FImpl::FEntry>();
    Entry->Handle.WorldId = Impl->WorldId; Entry->Handle.Id = int64(Id);
    Entry->Marker = Marker;
    Entry->Bounds = Bounds; Entry->DomainGuid = Bounds->GetDomainGuid();
    Entry->HalfFront = HalfFront;
    const auto Handle = Entry->Handle;
    Impl->Queue(*Entry, Goals, Error);
    Impl->Requests.Add(Handle.Id, MoveTemp(Entry));
    // A listener can retarget or destroy the marker during the notification.
    if (Marker) Marker->RequestHandle = Handle;
    OnRequestsChanged.Broadcast(); return Handle;
}
bool UFlowNavigationRequestSubsystem::UpdateRequestGoals(FFlowNavigationRequestHandle Handle, const TArray<FVector>& Goals, FString& Error)
{
    check(IsInGameThread()); Error.Reset();
    auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) { Error = TEXT("Request unavailable"); return false; }
    Entry->HalfFront = FVector2D::ZeroVector;
    const bool bQueued = Impl->Queue(*Entry, Goals, Error);
    OnRequestsChanged.Broadcast(); return bQueued;
}
bool UFlowNavigationRequestSubsystem::CancelRequest(FFlowNavigationRequestHandle Handle)
{
    check(IsInGameThread()); auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) return false;
    Impl->Cancel(*Entry);
    OnRequestsChanged.Broadcast(); return true;
}
bool UFlowNavigationRequestSubsystem::ReleaseRequest(FFlowNavigationRequestHandle Handle)
{
    check(IsInGameThread()); auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) return false;
    if (Entry->bChunked && Impl->ChunkManager) Impl->ChunkManager->Cancel(Handle.Id,true);
    Impl->Withdraw(*Entry, EFlowNavigationRequestState::Cancelled, TEXT("Released"));
    Entry->bReleased = true;
    if (auto* Marker = Entry->Marker.Get(); Marker && Marker->RequestHandle == Handle)
    {
        Marker->RequestHandle = {};
        Marker->LocalStatus = Entry->Info.Status;
    }
    if (!Entry->Future.IsValid()) Impl->Requests.Remove(Handle.Id);
    OnRequestsChanged.Broadcast(); return true;
}
bool UFlowNavigationRequestSubsystem::IsRequestValid(FFlowNavigationRequestHandle Handle) const
{ check(IsInGameThread()); return Impl && Impl->Find(Handle); }
FFlowNavigationRequestInfo UFlowNavigationRequestSubsystem::GetRequestInfo(FFlowNavigationRequestHandle Handle) const
{
    check(IsInGameThread()); const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) return {};
    auto Info = Entry->Info;
    if (Entry->bChunked && Impl->ChunkManager)
    {
        if (Entry->bChunkAdmissionPending || (Info.State!=EFlowNavigationRequestState::Ready && Info.State!=EFlowNavigationRequestState::Pending)) return Info;
        Info.State=Impl->ChunkManager->RequestState(Handle.Id,Info.Status,&Info.GoalCells);
        return Info;
    }
    if ((Info.State == EFlowNavigationRequestState::Ready || Info.State == EFlowNavigationRequestState::Pending)
        && !Impl->IsDomainCurrent(*Entry))
    { Info.State = EFlowNavigationRequestState::StaleDomain; Info.Status = TEXT("Build terrain"); }
    return Info;
}
FFlowNavigationSample UFlowNavigationRequestSubsystem::SampleRequest(FFlowNavigationRequestHandle Handle, FVector WorldPosition) const
{
    check(IsInGameThread()); const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) return {};
    if (Entry->bChunked) return Impl->SampleChunk(*Entry, WorldPosition, 0, 0);
    const auto Info = GetRequestInfo(Handle);
    if (Info.State != EFlowNavigationRequestState::Ready)
    {
        FFlowNavigationSample Result;
        Result.Status = Info.State == EFlowNavigationRequestState::Pending && Info.Revision > 1
            ? EFlowNavigationSampleStatus::StaleRequest : SampleStatus(Info.State);
        return Result;
    }
    if (!FMath::IsFinite(WorldPosition.X) || !FMath::IsFinite(WorldPosition.Y) || !FMath::IsFinite(WorldPosition.Z)) return {};
    if (Entry->TrafficField) return Entry->TrafficField->SampleAt(WorldPosition);
    const auto Binding = Entry->Slot.pin();
    if (!Binding) return {};
    const FVector Local = WorldPosition - Entry->GridPin->Domain->OriginCm;
    return ConvertSample(Binding->sample(
        {Local.X / UE::FlowNavigation::Core::CentimetresPerMetre, Local.Y / UE::FlowNavigation::Core::CentimetresPerMetre}, Entry->Ticket));
}

FGuid UFlowNavigationRequestSubsystem::GetRequestDomainGuid(FFlowNavigationRequestHandle Handle) const
{
    check(IsInGameThread());
    const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    return Entry ? Entry->DomainGuid : FGuid{};
}

TOptional<FFlowNavigationProfileValues> UFlowNavigationRequestSubsystem::GetRequestProfile(FFlowNavigationRequestHandle Handle) const
{
    check(IsInGameThread());
    const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    if (!Entry) return {};
    if (Entry->bChunked)
    {
        const auto* Manifest = Entry->ChunkManifest.Get();
        return Manifest ? TOptional<FFlowNavigationProfileValues>(Manifest->ProfileSnapshot) : TOptional<FFlowNavigationProfileValues>{};
    }
    const auto Domain = Impl->Domains.IsValid() ? Impl->Domains->GetDomain(Entry->DomainGuid) : nullptr;
    return Domain ? TOptional<FFlowNavigationProfileValues>(Domain->Profile) : TOptional<FFlowNavigationProfileValues>{};
}

bool UFlowNavigationRequestSubsystem::IsChunkedRequest(FFlowNavigationRequestHandle Handle) const
{ check(IsInGameThread());const auto* E=Impl?Impl->Find(Handle):nullptr;return E&&E->bChunked&&Impl->ChunkManager&&(E->bChunkAdmissionPending||Impl->ChunkManager->IsChunked(Handle.Id)); }
bool UFlowNavigationRequestSubsystem::IsHierarchicalRequest(FFlowNavigationRequestHandle Handle) const
{
    check(IsInGameThread());
    const auto* Entry=Impl ? Impl->Find(Handle) : nullptr;
    const auto* Bounds=Entry ? Entry->Bounds.Get() : nullptr;
    const auto* Manifest=Bounds ? Bounds->GetChunkManifest() : nullptr;
    return Entry && Entry->bChunked && IsValid(Manifest)
        && Manifest->HierarchyVersion==FlowNavigationHierarchySchemaVersion;
}
TSharedPtr<const FFlowNavigationChunkReadContext> UFlowNavigationRequestSubsystem::PinChunkReadContext(FFlowNavigationRequestHandle Handle) const
{ check(IsInGameThread()); const auto* E=Impl?Impl->Find(Handle):nullptr;
  return E&&!E->bChunkAdmissionPending&&IsChunkedRequest(Handle) ? Impl->ChunkManager->PinReadContext(Handle.Id) : nullptr; }
TSharedPtr<const FFlowNavigationChunkReadContext> UFlowNavigationRequestSubsystem::PinChunkInspectionContext(FFlowNavigationRequestHandle Handle) const
{ check(IsInGameThread()); const auto* E=Impl?Impl->Find(Handle):nullptr;
  return E&&!E->bChunkAdmissionPending&&IsChunkedRequest(Handle) ? Impl->ChunkManager->PinReadContext(Handle.Id,false) : nullptr; }
void UFlowNavigationRequestSubsystem::SubmitChunkRegion(FFlowNavigationRequestHandle Handle, const FBox& Bounds, uint64 ConsumerId, bool bRequireGuidance) const
{ check(IsInGameThread()); if (IsChunkedRequest(Handle)) Impl->ChunkManager->SubmitRegion(Handle.Id, Bounds, ConsumerId, bRequireGuidance); }
void UFlowNavigationRequestSubsystem::ReleaseChunkRegion(FFlowNavigationRequestHandle Handle, uint64 ConsumerId) const
{ check(IsInGameThread()); if (IsChunkedRequest(Handle)) Impl->ChunkManager->ReleaseRegion(Handle.Id,ConsumerId); }
void UFlowNavigationRequestSubsystem::SetFollowerTiles(FFlowNavigationRequestHandle Handle, uint32 Consumer,
    TConstArrayView<FFlowNavigationTileCoord> Tiles) const
{
    check(IsInGameThread());
    if (IsChunkedRequest(Handle)) Impl->ChunkManager->SetFollowerTiles(Handle.Id, Consumer, Tiles);
}
void UFlowNavigationRequestSubsystem::SubmitChunkDemand(FFlowNavigationRequestHandle Handle,TConstArrayView<FFlowNavigationChunkDemand> Demands) const
{ check(IsInGameThread());if(IsChunkedRequest(Handle))Impl->ChunkManager->SubmitDemand(Handle.Id,Demands); }
void UFlowNavigationRequestSubsystem::ObserveMovingBodies(FGuid Domain, TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta)
{
    if (Impl && Impl->ChunkManager) Impl->ChunkManager->ObserveMovingBodies(Domain, Bodies, Delta);
    if (!Impl || !Impl->ChunkManager || Delta<=0.) return;
    const auto* Found=Impl->Grids.Find(Domain);
    if (!Found || !*Found) return;
#if WITH_DEV_AUTOMATION_TESTS
    static const bool bControl=FParse::Param(FCommandLine::Get(),TEXT("FlowTrafficControl"));
    if (bControl) return;
#endif
    namespace R = UE::FlowNavigation::HierarchicalRuntime;
    const auto& Pin=**Found;
    R::FGeometry Geometry;
    Geometry.Origin=Pin.Domain->OriginCm;
    Geometry.CellSize=Pin.Domain->CellSizeCm;
    Geometry.CountX=Pin.Domain->Width;
    Geometry.CountY=Pin.Domain->Height;
    TArray<R::Traffic::FDenseGoalInput> Goals;
    TSet<FFlowNavigationRequestHandle> Seen;
    for (const auto& A : Bodies)
        if (A.Field && !A.bUsingPassage && !A.bTrafficControlled && R::Traffic::OccupiesTrafficSpace(A)
            && !Seen.Contains(A.GoalHandle))
        {
            Seen.Add(A.GoalHandle);
            const auto* E=Impl->Find(A.GoalHandle);
            if (E && E->GridPin==*Found && E->HistoricalField && E->Info.State==EFlowNavigationRequestState::Ready)
                Goals.Add({A.GoalHandle,E->HistoricalField->Impl->Field});
        }
    Impl->DenseTraffic.Observe(Domain,Geometry,Pin.Domain->Profile.RadiusCm,Bodies,Delta,Pin.Grid,MoveTemp(Goals),
        *Impl->ChunkManager,[this](const auto& Goal,auto Field){Impl->PublishTraffic(Goal,std::move(Field));});
}

void UFlowNavigationRequestSubsystem::SubmitChunkPositions(FFlowNavigationRequestHandle Handle,TConstArrayView<FVector> Positions) const
{ check(IsInGameThread());if(IsChunkedRequest(Handle))Impl->ChunkManager->SubmitPositions(Handle.Id,Positions); }
FFlowNavigationSample UFlowNavigationRequestSubsystem::SampleChunkRequest(FFlowNavigationRequestHandle Handle, FVector Position,
    int64 Stage, int64 Context) const
{
    check(IsInGameThread());
    const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    return Entry && Entry->bChunked ? Impl->SampleChunk(*Entry, Position, Stage, Context) : SampleRequest(Handle, Position);
}
bool UFlowNavigationRequestSubsystem::TryChunkGuidanceStep(FFlowNavigationRequestHandle Handle,int64 Stage,int64 Context,FVector Current,FVector Direction,double Maximum,FVector& Out) const
{ check(IsInGameThread());return IsChunkedRequest(Handle)&&Impl->ChunkManager->TryGuidanceStep(Handle.Id,Stage,Context,Current,Direction,Maximum,Out); }
bool UFlowNavigationRequestSubsystem::TryCertifiedChunkCrossing(FFlowNavigationRequestHandle Handle,const FFlowNavigationContinuationAction& Action,FVector Current,FVector& Out,FString& Error) const
{ check(IsInGameThread());if(!IsChunkedRequest(Handle)){Error=TEXT("Request is not chunked");return false;}return Impl->ChunkManager->TryCrossing(Handle.Id,Action,Current,Out,Error); }
TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> UFlowNavigationRequestSubsystem::ReserveTrafficRoute(uint64 Bytes) const
{
    check(IsInGameThread());
    return Impl && Impl->ChunkManager ? Impl->ChunkManager->ReserveTrafficRoute(Bytes) : nullptr;
}
UE::FlowNavigation::Chunked::FMemorySnapshot UFlowNavigationRequestSubsystem::GetChunkMemorySnapshot() const
{ check(IsInGameThread());return Impl&&Impl->ChunkManager?Impl->ChunkManager->Memory():UE::FlowNavigation::Chunked::FMemorySnapshot{}; }
FFlowNavigationChunkDiagnostics UFlowNavigationRequestSubsystem::GetChunkDiagnostics() const
{ check(IsInGameThread()); return Impl && Impl->ChunkManager ? Impl->ChunkManager->Diagnostics() : FFlowNavigationChunkDiagnostics{}; }
TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe>
UFlowNavigationRequestSubsystem::TryReserveChunkInspection(uint64 CpuBytes, uint64 GpuBytes) const
{ check(IsInGameThread()); return Impl && Impl->ChunkManager ? Impl->ChunkManager->ReserveInspection(CpuBytes,GpuBytes) : nullptr; }
TSharedPtr<const FFlowNavigationPreparedDomain> UFlowNavigationRequestSubsystem::PinChunkSpawnTerrain(FFlowNavigationRequestHandle Handle,FVector Position) const
{check(IsInGameThread());return IsChunkedRequest(Handle)?Impl->ChunkManager->PinSpawnTerrain(Handle.Id,Position):nullptr;}
TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> UFlowNavigationRequestSubsystem::PinChunkSpawnTerrains(FFlowNavigationRequestHandle Handle,const FBox& Bounds,uint64 ConsumerId) const
{check(IsInGameThread());return IsChunkedRequest(Handle)?Impl->ChunkManager->PinSpawnTerrains(Handle.Id,Bounds,ConsumerId):TArray<TSharedPtr<const FFlowNavigationPreparedDomain>>{};}
TSharedPtr<const FFlowNavigationFieldSnapshot> UFlowNavigationRequestSubsystem::PinField(FFlowNavigationRequestHandle Handle, bool bAllowStale) const
{
    check(IsInGameThread()); const auto* Entry = Impl ? Impl->Find(Handle) : nullptr;
    return Entry && (bAllowStale || (!Entry->bChunked && GetRequestInfo(Handle).State == EFlowNavigationRequestState::Ready))
        ? Entry->CurrentField() : nullptr;
}
TArray<FFlowNavigationRequestView> UFlowNavigationRequestSubsystem::GetRequestViews() const
{
    check(IsInGameThread()); TArray<FFlowNavigationRequestView> Result;
    if (Impl) for (const auto& Pair : Impl->Requests)
        if (!Pair.Value->bReleased)
            Result.Add({Pair.Value->Handle, Pair.Value->DomainGuid, GetRequestInfo(Pair.Value->Handle),
                Pair.Value->bChunked ? nullptr : Pair.Value->CurrentField()});
    Result.Sort([](const auto& A, const auto& B) { return A.Handle.Id < B.Handle.Id; });
    return Result;
}

void UFlowNavigationRequestSubsystem::RegisterGoal(AFlowNavigationGoal& Goal)
{
    check(IsInGameThread());
    if (!Impl || Goal.GetWorld() != GetWorld() || Goal.IsActorBeingDestroyed()) return;
    Impl->Goals.Add(&Goal);
    if (!Impl->CanRefreshGoals()) { Impl->bGoalRefreshPending = true; return; }
    if (!Goal.IsEditingGoal() && !Goal.IsRequestSuppressed()) RefreshGoal(Goal);
}
void UFlowNavigationRequestSubsystem::UnregisterGoal(AFlowNavigationGoal& Goal)
{
    check(IsInGameThread()); if (!Impl || Goal.GetWorld() != GetWorld()) return;
    const auto Released = Goal.RequestHandle;
    Impl->Goals.Remove(&Goal);
    if (Impl->Goals.IsEmpty()) Impl->bGoalRefreshPending = false;
    Goal.RequestHandle = {}; Goal.LocalStatus = TEXT("Unavailable");
    ReleaseRequest(Released);
}
void UFlowNavigationRequestSubsystem::InvalidateGoal(AFlowNavigationGoal& Goal)
{
    check(IsInGameThread()); if (!Impl || Goal.GetWorld() != GetWorld()) return;
    Goal.LocalStatus = TEXT("Goal changed");
    if (auto* Entry = Impl->Find(Goal.RequestHandle))
    {
        Entry->bSuspendedForEdit = true;
        if (Entry->bChunked && Impl->ChunkManager) Impl->ChunkManager->Cancel(Entry->Handle.Id,false);
        Impl->Withdraw(*Entry, EFlowNavigationRequestState::StaleRequest, TEXT("Goal changed"));
        OnRequestsChanged.Broadcast();
    }
}
bool UFlowNavigationRequestSubsystem::TryMoveGoal(AFlowNavigationGoal& Goal, const FVector& Destination,
    FString& Error, bool bDenseOnly)
{
    return TrySetDestination(Goal.RequestHandle, Destination, Error, &Goal, bDenseOnly, nullptr);
}

bool UFlowNavigationRequestSubsystem::MoveIndependentRequest(FFlowNavigationRequestHandle Source,
    FFlowNavigationRequestHandle& Owned, const FVector& Destination, FString& Error, FVector2D HalfFront)
{
    if (Owned.IsValid()) return TrySetDestination(Owned, Destination, Error, nullptr, false, nullptr, HalfFront);
    return TrySetDestination(Source, Destination, Error, nullptr, false, &Owned, HalfFront);
}

bool UFlowNavigationRequestSubsystem::TrySetDestination(FFlowNavigationRequestHandle Reference,
    const FVector& Destination, FString& Error, AFlowNavigationGoal* Marker, bool bDenseOnly,
    FFlowNavigationRequestHandle* Fork, FVector2D HalfFront)
{
    check(IsInGameThread());
    Error.Reset();
    const auto Reject = [&Error](const TCHAR* Message) { Error = Message; return false; };
    if (!Impl || !Impl->CanRefreshGoals() || (Marker && (Marker->GetWorld() != GetWorld() || Marker->IsEditingGoal())))
        return Reject(TEXT("Goal is unavailable"));
    if (Destination.ContainsNaN()) return Reject(TEXT("Goal outside or blocked"));
    auto* Entry = Impl->Find(Reference);
    if (!Entry || !Entry->Bounds.IsValid()) return Reject(TEXT("Place the goal inside built navigation bounds"));
    if (bDenseOnly && Entry->bChunked) return Reject(TEXT("Bind the goal to a ready dense bake first"));
    bool bOverlapping = false;
    auto* Bounds = Impl->FindGoalBounds(Destination, Error, bOverlapping);
    if (!Bounds) return false;
    if (Bounds != Entry->Bounds.Get()) return Reject(TEXT("Choose a destination on this goal's terrain"));
    Error.Reset();

    TArray<FVector> Goals{Destination};
    TSharedPtr<FGridPin> Grid;
    fn::IsotropicFieldDefinition Definition;
    bool bSameGoals = false;
    // A wide front can reach different terminal cells after a sub-cell move.
    // Centre-cell equality alone is sufficient only for a point destination.
    const bool bPointGoal = HalfFront.IsNearlyZero();
    if (Entry->bChunked)
    {
        const auto* M = Bounds->GetChunkManifest();
        if (!IsValid(M) || !M->bCurrent || M->HierarchyVersion != FlowNavigationHierarchySchemaVersion)
            return Reject(TEXT("Build partitioned navigation terrain first"));
        const UE::FlowNavigation::HierarchicalRuntime::FGeometry Geometry{M->GridOriginCm, M->CellSizeCm,
            M->MinGlobalCellX, M->MinGlobalCellY, M->CellCountX, M->CellCountY};
        UE::FlowNavigation::Hierarchy::FTileKey Tile, OldTile;
        uint16 Cell, OldCell;
        if (!Geometry.Address(Destination, Tile, Cell)) return Reject(TEXT("Choose a destination inside the built terrain"));
        bSameGoals = Entry->ChunkManifest == M && Entry->ChunkSourceGeneration == M->SourceGeneration
            && (Entry->Goals == Goals || (bPointGoal && Entry->Goals.Num() == 1
                && Geometry.Address(Entry->Goals[0], OldTile, OldCell) && OldTile == Tile && OldCell == Cell));
    }
    else
    {
        try { Grid = Impl->GetGrid(*Bounds, Error); }
        catch (const std::exception&) { return Reject(TEXT("Terrain input allocation failed")); }
        if (!Grid || PrepareDenseGoals(*Grid, Goals, Definition, Error, HalfFront) != EFlowNavigationRequestState::Pending)
            return false;
        bSameGoals = Entry->GridPin == Grid && Entry->Goals == Goals;
        if (!bSameGoals && bPointGoal && Entry->GridPin == Grid && Entry->Goals.Num() == 1)
        {
            const FVector Local = (Entry->Goals[0] - Grid->Domain->OriginCm) / UE::FlowNavigation::Core::CentimetresPerMetre;
            const auto OldCell = fn::world_to_cell(Grid->Grid->geometry, {Local.X, Local.Y});
            bSameGoals = OldCell && *OldCell == Definition.boundaries.front().cell;
        }
    }

    if (Fork)
    {
        const auto NewRequest = CreateRequestWithFront(Bounds, Goals, Error, HalfFront);
        if (!Error.IsEmpty() || !IsRequestValid(NewRequest))
        {
            if (IsRequestValid(NewRequest)) ReleaseRequest(NewRequest);
            return false;
        }
        *Fork = NewRequest;
        return true;
    }
    const auto State = GetRequestInfo(Reference).State;
    const bool bKeepField = bSameGoals && Entry->HalfFront == HalfFront && (!Marker || !Marker->IsRequestSuppressed()) && !Entry->bSuspendedForEdit
        && (State == EFlowNavigationRequestState::Ready || State == EFlowNavigationRequestState::Pending);
    if (!bKeepField && Entry->Info.Revision == MAX_int64) return Reject(TEXT("Request revision exhausted"));
    const FVector Previous = Marker ? Marker->GetActorLocation() : FVector::ZeroVector;
    if (Marker && Previous != Destination)
    {
        const int64 PreviousRevision = Entry->Info.Revision;
        const auto PreviousState = Entry->Info.State;
#if WITH_EDITOR
        if (GetWorld()->WorldType == EWorldType::Editor) Marker->Modify();
#endif
        if (!Marker->SetActorLocation(Destination)) return Reject(TEXT("Goal cannot move"));
        // Moving the marker can synchronously run gameplay that releases, cancels
        // or replaces this order. A released record can already have been freed.
        Entry = Impl ? Impl->Find(Reference) : nullptr;
        if (!Entry || !IsValid(Marker) || Marker->IsActorBeingDestroyed() || Marker->RequestHandle != Reference
            || !Marker->GetActorLocation().Equals(Destination) || Entry->Info.Revision != PreviousRevision
            || Entry->Info.State != PreviousState)
            return Reject(TEXT("The goal changed while its marker was moving"));
    }
    if (bKeepField) { Entry->Goals[0] = Destination; return true; }
    const bool bWasCancelled = Entry->Info.State == EFlowNavigationRequestState::Cancelled;
    if (Entry->bChunked)
    {
        const TArray<FVector> PreviousGoals = Entry->Goals;
        const FVector2D PreviousFront = Entry->HalfFront;
        Entry->HalfFront = HalfFront;
        if (!Impl->Queue(*Entry, Goals, Error))
        {
            FString RestoreError;
            Entry->HalfFront = PreviousFront;
            Impl->Queue(*Entry, PreviousGoals, RestoreError);
            if (bWasCancelled) Impl->Cancel(*Entry);
            if (Marker) Marker->SetActorLocation(Previous);
            OnRequestsChanged.Broadcast();
            return false;
        }
    }
    else
    {
        if (!Impl->BeginDense(*Entry, Entry->Info.Revision + 1, Grid, MoveTemp(Definition), Error))
        {
            if (Marker) Marker->SetActorLocation(Previous);
            return false;
        }
        Entry->HalfFront = HalfFront;
        Entry->Goals = MoveTemp(Goals);
    }
    if (Marker)
    {
        Marker->bRequestSuppressed = false;
        Marker->LocalStatus = Entry->Info.Status;
    }
    OnRequestsChanged.Broadcast();
    return true;
}

bool UFlowNavigationRequestSubsystem::RefreshGoal(AFlowNavigationGoal& Goal, bool bForce)
{
    check(IsInGameThread());
    if (!Impl || Goal.GetWorld() != GetWorld() || Goal.IsActorBeingDestroyed()) return false;
    Impl->Goals.Add(&Goal);
    if (!Impl->CanRefreshGoals()) { Impl->bGoalRefreshPending = true; return false; }
    if (Goal.IsEditingGoal() || (Goal.IsRequestSuppressed() && !bForce)) return false;
    auto* Entry = Impl->Find(Goal.RequestHandle);
    if (Entry && Entry->Info.State == EFlowNavigationRequestState::Cancelled && !bForce && !Entry->bSuspendedForEdit)
    { Goal.LocalStatus = TEXT("Cancelled"); return false; }
    FString Missing;
    bool bOverlapping = false;
    AFlowNavigationBoundsVolume* Bounds = Impl->FindGoalBounds(Goal.GetActorLocation(), Missing, bOverlapping);
    // Preserve the previous automatic binding for an out-of-bounds goal so
    // validation withdraws its previous field and reports InvalidGoal.
    if (!Bounds && !bOverlapping && Entry && Entry->Bounds.IsValid()
        && Entry->Bounds->GetWorld() == GetWorld() && !Entry->Bounds->IsActorBeingDestroyed()
        && Entry->Bounds->GetBuildState() == EFlowNavigationBuildState::Ready
        && Goal.GetActorLocation().Z >= Entry->Bounds->GetCoverageBounds().Min.Z
        && Goal.GetActorLocation().Z <= Entry->Bounds->GetCoverageBounds().Max.Z)
        Bounds = Entry->Bounds.Get();
    if (!Bounds)
    {
        Goal.LocalStatus = Missing;
        if (Entry)
        {
            if (Entry->bChunked && Impl->ChunkManager) Impl->ChunkManager->Cancel(Entry->Handle.Id,false);
            Impl->Withdraw(*Entry, EFlowNavigationRequestState::StaleRequest, Missing);
            Entry->bSuspendedForEdit = true; OnRequestsChanged.Broadcast();
        }
        return false;
    }
    if (Entry && Entry->Bounds != Bounds)
    {
        const auto Previous = Goal.RequestHandle;
        Goal.RequestHandle = {};
        ReleaseRequest(Previous);
        // The release notification can change the live marker and its terrain.
        return IsValid(&Goal) && !Goal.IsActorBeingDestroyed() && Impl && Impl->Goals.Contains(&Goal) && RefreshGoal(Goal);
    }
    const TArray<FVector> NewGoals{Goal.GetActorLocation()};
    if (Entry && !bForce && !Entry->bSuspendedForEdit && Entry->Goals == NewGoals
        && Entry->Info.State != EFlowNavigationRequestState::Cancelled && Entry->Info.State != EFlowNavigationRequestState::StaleRequest)
    { Goal.LocalStatus = GetRequestInfo(Goal.RequestHandle).Status; return Entry->Info.State == EFlowNavigationRequestState::Ready || Entry->Info.State == EFlowNavigationRequestState::Pending; }
    FString Error;
    if (!Entry)
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_RequestReconstruction);
        Goal.RequestHandle = {};
        const auto Created = CreateRequestWithFront(Bounds, NewGoals, Error, FVector2D::ZeroVector, &Goal);
        if (!Created.IsValid()) { Goal.LocalStatus = Error; return false; }
    }
    else UpdateRequestGoals(Goal.RequestHandle, NewGoals, Error);
    if (!IsValid(&Goal) || Goal.IsActorBeingDestroyed() || !Impl || !Impl->Goals.Contains(&Goal)
        || !IsRequestValid(Goal.RequestHandle)) return false;
    const auto Info = GetRequestInfo(Goal.RequestHandle);
    Goal.LocalStatus = Info.Status;
    return Info.State == EFlowNavigationRequestState::Pending || Info.State == EFlowNavigationRequestState::Ready;
}


bool UFlowNavigationRequestSubsystem::ApplyInfluence(AFlowNavigationInfluence& Influence,FString& Error) try
{
    check(IsInGameThread()); Error.Reset();
    if (!Impl || Impl->bStopping || Influence.IsTemplate() || Influence.GetWorld()!=GetWorld() || Influence.IsActorBeingDestroyed())
    { Error=TEXT("Influence unavailable"); return false; }
    if (Influence.Mode == EFlowNavigationInfluenceMode::SoftCost && (!FMath::IsFinite(Influence.Cost) || Influence.Cost<0)) { Error=TEXT("Cost must be finite and nonnegative"); return false; }
    FFlowNavigationInfluenceDefinition Draft;
    Draft.Domain=Influence.Domain; Draft.Cost=Influence.Cost; Draft.bEnabled=Influence.bEnabled; Draft.Mode=Influence.Mode;
    if (Draft.Mode != EFlowNavigationInfluenceMode::SoftCost && Draft.Mode != EFlowNavigationInfluenceMode::NavigationExclusion)
    { Error=TEXT("Invalid navigation influence mode"); return false; }
    if ((Draft.Domain && Draft.Domain->GetWorld()!=GetWorld()) || (Draft.bEnabled && !IsValid(Draft.Domain)))
    { Error=TEXT("Assign a domain in this world"); return false; }
    Influence.GetDraftCorners(Draft.Corners);
    for (const FVector& P:Draft.Corners)
        if (!FMath::IsFinite(P.X) || !FMath::IsFinite(P.Y) || !FMath::IsFinite(P.Z))
        { Error=TEXT("Invalid influence footprint"); return false; }
    const bool bUnchanged = Influence.GetApplied() && Influence.MatchesApplied(Draft.Corners);
    TArray<AFlowNavigationBoundsVolume*> Affected;
    if (Influence.bHasApplied && IsValid(Influence.Applied.Domain)) Affected.AddUnique(Influence.Applied.Domain);
    if (IsValid(Draft.Domain)) Affected.AddUnique(Draft.Domain);
    TMap<FGuid,TSharedPtr<FGridPin>> Candidates;
    for (auto* Bounds:Affected)
    {
        if (Bounds->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental)
        {
            const auto* Manifest = Bounds->GetChunkManifest();
            if (!IsValid(Manifest) || !Manifest->bCurrent
                || Manifest->HierarchyVersion != FlowNavigationHierarchySchemaVersion)
            { if (Draft.bEnabled && Draft.Domain == Bounds) { Error=TEXT("Build hierarchical terrain first"); return false; } continue; }
            if (bUnchanged) continue;
            // Validate authoring without loading terrain or capturing geometry.
            // Tile composition and coherent policy replacement remain bounded
            // asynchronous work owned by the hierarchical manager.
            double MaximumSlowness = 1.;
            int32 EnabledInfluences=Draft.bEnabled&&Draft.Domain==Bounds?1:0;
            for (const ULevel* Level:GetWorld()->GetLevels())
                if (Level&&UE::FlowNavigation::ChunkInputLimits::IsActiveInfluenceLevel(*Level))
                    for (const auto& Actor:Level->Actors)
                    {
                        const auto* Peer=Cast<AFlowNavigationInfluence>(Actor.Get());
                        if (!IsValid(Peer)||Peer==&Influence||Peer->IsActorBeingDestroyed()) continue;
                        const auto* Applied=Peer->GetApplied();
                        if (!Applied||!Applied->bEnabled||Applied->Domain!=Bounds) continue;
                        ++EnabledInfluences;
                        if (Applied->Mode==EFlowNavigationInfluenceMode::SoftCost) MaximumSlowness+=Applied->Cost;
                    }
            if (EnabledInfluences>UE::FlowNavigation::ChunkInputLimits::MaximumAppliedInfluences)
            { Error=TEXT("A chunk domain supports at most 128 enabled applied influences"); return false; }
            if (Draft.bEnabled && Draft.Domain == Bounds && Draft.Mode == EFlowNavigationInfluenceMode::SoftCost)
                MaximumSlowness += Draft.Cost;
            const double MaximumRouteCost = MaximumSlowness * (Manifest->CellSizeCm / 100.)
                * double(Manifest->CellCountX) * double(Manifest->CellCountY) * 3.;
            if (!FMath::IsFinite(MaximumSlowness) || !FMath::IsFinite(MaximumRouteCost))
            { Error=TEXT("Combined influence costs exceed the numerical range"); return false; }
            if (Draft.bEnabled && Draft.Domain == Bounds)
            {
                fn::ConvexPolygon Polygon;
                for (const FVector& P : Draft.Corners)
                    Polygon.vertices.push_back({(P.X-Manifest->GridOriginCm.X)/100.,(P.Y-Manifest->GridOriginCm.Y)/100.});
                const auto Raster = fn::rasterize_region({1,1,Manifest->CellSizeCm/100.,{0,0}}, Polygon);
                if (!Raster.ok()) { Error=TEXT("Invalid influence footprint"); return false; }
            }
            continue;
        }
        const bool bCurrent=Impl->Domains.IsValid() && Impl->Domains->GetDomain(Bounds->GetDomainGuid());
        if (!bCurrent)
        { if (Draft.bEnabled && Draft.Domain==Bounds) { Error=TEXT("Build terrain first"); return false; } continue; }
        if (bUnchanged) continue;
        auto Pin=Impl->BuildGrid(*Bounds,Error,&Influence,&Draft);
        if (!Pin) return false;
        Candidates.Add(Bounds->GetDomainGuid(),Pin);
    }
    if (bUnchanged)
    {
        Influence.LastApplyError.Reset();
        return true;
    }
    // No actor, cached grid or request is changed until all candidate compositions
    // succeed. Jobs only own immutable grids. Old tickets cannot publish afterward.
    Influence.Modify();
    Influence.Applied=MoveTemp(Draft); Influence.bHasApplied=true;
    Influence.LastDomain=Influence.Applied.Domain; Influence.LastApplyError.Reset();
    for (auto& Pair:Candidates) Impl->Grids.Add(Pair.Key,Pair.Value);
    for (auto* Bounds:Affected) Impl->RefreshInfluenceRequests(Bounds->GetDomainGuid());
    OnRequestsChanged.Broadcast();
    return true;
}
catch (const std::exception&) { Error=TEXT("Influence composition failed"); return false; }

void UFlowNavigationRequestSubsystem::InfluenceChanged(AFlowNavigationBoundsVolume* Domain)
{
    check(IsInGameThread());
    if (!Impl || Impl->bStopping || !IsValid(Domain) || Domain->GetWorld()!=GetWorld() || GetWorld()->bIsTearingDown) return;
    const auto Guid=Domain->GetDomainGuid(); Impl->Grids.Remove(Guid);
    if (Impl->CanRefreshGoals()) Impl->RefreshInfluenceRequests(Guid);
    else Impl->PendingInfluenceDomains.Add(Guid);
    OnRequestsChanged.Broadcast();
}
TArray<FFlowNavigationInfluenceView> UFlowNavigationRequestSubsystem::GetInfluenceViews() const
{
    check(IsInGameThread()); TArray<FFlowNavigationInfluenceView> Views;
    for (TActorIterator<AFlowNavigationInfluence> It(GetWorld());It;++It)
        if (!It->IsActorBeingDestroyed()) if (const auto* D=It->GetApplied(); D && IsValid(D->Domain))
            Views.Add({D->Domain->GetDomainGuid(), D->Corners, D->bEnabled,
                D->Mode == EFlowNavigationInfluenceMode::NavigationExclusion});
    return Views;
}
