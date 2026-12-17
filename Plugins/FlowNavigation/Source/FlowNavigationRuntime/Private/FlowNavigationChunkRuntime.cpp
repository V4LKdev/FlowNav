#include "FlowNavigationChunkRuntime.h"
#include <algorithm>
#include <cmath>
#include <tuple>
#include <mutex>

namespace UE::FlowNavigation::Chunked
{
int64 FloorDivide(int64 Value, int64 Divisor)
{
    check(Divisor > 0);
    const int64 Quotient = Value / Divisor;
    const int64 Remainder = Value % Divisor;
    return Quotient - (Remainder < 0 ? 1 : 0);
}

FCellAddress AddressCell(int64 X, int64 Y)
{
    const int64 TileX = FloorDivide(X, TileSide), TileY = FloorDivide(Y, TileSide);
    return {{TileX, TileY}, int32(X - TileX * TileSide), int32(Y - TileY * TileSide)};
}

EOfferValidation CanonicalizeOffers(std::span<const FContinuationAction> Actions,
    std::vector<FContinuationOffer>& Out)
{
    Out.clear(); Out.reserve(Actions.size());
    for (const auto& Action : Actions)
    {
        const double Value = Action.CrossingCostSeconds + Action.DownstreamValueSeconds;
        if (Action.SourceCell < 0 || Action.DestinationCell < 0 || Action.ActionId == 0 ||
            !(Action.CrossingCostSeconds > 0) || !std::isfinite(Action.CrossingCostSeconds) ||
            !std::isfinite(Action.DownstreamValueSeconds) || Action.DownstreamValueSeconds < 0 || !std::isfinite(Value))
            return EOfferValidation::InvalidValue;
        Out.push_back({Action.SourceCell, Value, Action.ActionId});
    }
    std::sort(Out.begin(), Out.end(), [](const auto& A, const auto& B)
    { return std::tie(A.SourceCell, A.ValueSeconds, A.ActionId) < std::tie(B.SourceCell, B.ValueSeconds, B.ActionId); });
    Out.erase(std::unique(Out.begin(), Out.end()), Out.end());
    for (size_t I = 1; I < Out.size(); ++I)
        if (Out[I - 1].SourceCell == Out[I].SourceCell) return EOfferValidation::ConflictingSourceCell;
    return EOfferValidation::Valid;
}

struct FMemoryLedger::FState
{
    explicit FState(uint64 InBudget) : Budget(InBudget) {}
    std::mutex Mutex;
    uint64 Budget;
    uint64 PeakReservedBytes = 0;
    uint64 CapacityRevision = 0;
    std::array<uint64, static_cast<size_t>(EMemoryCategory::Count)> Values{};
};
FMemoryLedger::FMemoryLedger(uint64 InBudget) : State(std::make_shared<FState>(InBudget)) {}
bool FMemoryLedger::TryReserve(EMemoryCategory Category, uint64 Bytes)
{
    const size_t Index = static_cast<size_t>(Category);
    if (Index >= State->Values.size()) return false;
    const std::lock_guard Lock(State->Mutex);
    uint64 Current = 0;
    for (const uint64 Value : State->Values) Current += Value;
    if (Bytes > State->Budget || Current > State->Budget - Bytes) return false;
    State->Values[Index] += Bytes;
    State->PeakReservedBytes = std::max(State->PeakReservedBytes, Current + Bytes);
    return true;
}
void FMemoryLedger::Release(EMemoryCategory Category, uint64 Bytes)
{
    const size_t Index = static_cast<size_t>(Category);
    check(Index < State->Values.size());
    const std::lock_guard Lock(State->Mutex);
    auto& Value = State->Values[Index]; check(Value >= Bytes); Value -= Bytes;
    if (Bytes) ++State->CapacityRevision;
}
void FMemoryLedger::Reclassify(EMemoryCategory From, EMemoryCategory To, uint64 Bytes)
{
    const size_t Source = static_cast<size_t>(From), Destination = static_cast<size_t>(To);
    check(Source < State->Values.size() && Destination < State->Values.size());
    const std::lock_guard Lock(State->Mutex);
    check(State->Values[Source] >= Bytes);
    State->Values[Source] -= Bytes; State->Values[Destination] += Bytes;
}
FMemorySnapshot FMemoryLedger::Snapshot() const
{
    const std::lock_guard Lock(State->Mutex);
    FMemorySnapshot Result; Result.Bytes = State->Values; Result.Budget = State->Budget;
    Result.PeakReservedBytes = State->PeakReservedBytes;
    Result.CapacityRevision = State->CapacityRevision;
    for (uint64 Value : State->Values) Result.Total += Value;
    return Result;
}

struct FAccountedLease::FRecord
{
    FRecord(FMemoryLedger& InLedger, EMemoryCategory InCategory, uint64 InBytes)
        : Ledger(InLedger), Category(InCategory), Bytes(InBytes) {}
    FMemoryLedger Ledger;
    EMemoryCategory Category = EMemoryCategory::Terrain;
    uint64 Bytes = 0;
    bool bReserved = false;
    ~FRecord() { if (bReserved) Ledger.Release(Category,Bytes); }
};
FAccountedOwner::FAccountedOwner(FMemoryLedger& Ledger, EMemoryCategory Category, uint64 Bytes)
{
    // Allocate the record before reserving, so an allocation exception cannot
    // strand a charge. An unreserved record releases nothing.
    auto Candidate = std::make_shared<FAccountedLease::FRecord>(Ledger,Category,Bytes);
    if (Ledger.TryReserve(Category,Bytes))
    { Candidate->bReserved = true; Record = std::move(Candidate); }
}
FAccountedOwner::~FAccountedOwner() { Evict(); }
void FAccountedOwner::Evict()
{
    if (!Record) return;
    if (Record.use_count()>1 && Record->Category!=EMemoryCategory::RetiredPinned)
    { Record->Ledger.Reclassify(Record->Category,EMemoryCategory::RetiredPinned,Record->Bytes); Record->Category=EMemoryCategory::RetiredPinned; }
    Record.reset();
}

bool operator<(const FFieldJobKey& A, const FFieldJobKey& B)
{
    return std::tie(A.NavigationModel,A.Tile.Y,A.Tile.X,A.Terrain.Id,A.Terrain.Revision,A.Objective.Id,A.Objective.Revision,
        A.Route.Id,A.Route.Revision,A.StageId,A.BoundaryHash) <
        std::tie(B.NavigationModel,B.Tile.Y,B.Tile.X,B.Terrain.Id,B.Terrain.Revision,B.Objective.Id,B.Objective.Revision,
        B.Route.Id,B.Route.Revision,B.StageId,B.BoundaryHash);
}

bool FFieldAdmissionQueue::Submit(FFieldDemand Demand)
{
    const auto Same = [&](const FFieldDemand& Existing){ return Existing.Key == Demand.Key; };
    if (std::any_of(Pending.begin(), Pending.end(), Same) || std::any_of(Active.begin(), Active.end(), Same)) return false;
    Pending.push_back(std::move(Demand)); return true;
}

std::optional<FFieldDemand> FFieldAdmissionQueue::Admit()
{
    if (Active.size() >= HierarchyLimit || Pending.empty()) return {};
    auto Better = [&](const FFieldDemand& A, const FFieldDemand& B)
    {
        if (A.Priority != B.Priority) return A.Priority < B.Priority;
        // Rotate through all objective identities, not merely "different from
        // last" (which can alternate two low IDs and starve a third).
        const bool AAfter = A.ObjectiveId > LastObjective, BAfter = B.ObjectiveId > LastObjective;
        if (AAfter != BAfter) return AAfter;
        if (A.ObjectiveId != B.ObjectiveId) return A.ObjectiveId < B.ObjectiveId;
        return A.Key < B.Key;
    };
    const FMemorySnapshot Memory=Ledger.Snapshot();
    const uint64 Available=Memory.Total<=Memory.Budget ? Memory.Budget-Memory.Total : 0;
    auto It=Pending.end();
    for (auto Candidate=Pending.begin(); Candidate!=Pending.end(); ++Candidate)
        if (Candidate->ReservationBytes<=Available && (It==Pending.end() || Better(*Candidate,*It))) It=Candidate;
    // Already-reserved work can run even when a higher-priority new reservation
    // cannot fit. Leaving it behind that job would prevent budget recovery.
    if (It==Pending.end()) return {};
    // Leave the next slot for a winning legacy job once the shared queue drains.
    if (It->Key.NavigationModel != 2 && Active.size() >= 2) return {};
    // The only potentially allocating operation must precede the reservation
    // and mutation of Pending, so allocation failure cannot strand a charge.
    if (Active.capacity() < HierarchyLimit) Active.reserve(HierarchyLimit);
    FFieldDemand Demand = *It;
    if (!Ledger.TryReserve(EMemoryCategory::InFlight, Demand.ReservationBytes)) return {};
    Pending.erase(It); Active.push_back(Demand); LastObjective = Demand.ObjectiveId; return Demand;
}
bool FFieldAdmissionQueue::RemovePending(const FFieldJobKey& Key)
{
    const auto It=std::find_if(Pending.begin(),Pending.end(),[&](const auto& D){return D.Key==Key;});
    if(It==Pending.end()) return false;
    Pending.erase(It); return true;
}
void FFieldAdmissionQueue::Complete(const FFieldJobKey& Key)
{
    const auto It = std::find_if(Active.begin(), Active.end(), [&](const auto& D){return D.Key==Key;});
    if (It == Active.end()) return;
    Ledger.Release(EMemoryCategory::InFlight, It->ReservationBytes); Active.erase(It);
}
void FFieldAdmissionQueue::CancelAll()
{
    for (const auto& Demand : Active) Ledger.Release(EMemoryCategory::InFlight, Demand.ReservationBytes);
    Active.clear(); Pending.clear();
}
}
