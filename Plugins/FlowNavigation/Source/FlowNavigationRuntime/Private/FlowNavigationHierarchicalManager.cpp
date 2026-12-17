#include "FlowNavigationHierarchicalManager.h"
#include "FlowNavigationMovingTraffic.h"
#include "UObject/Package.h"
#include "FlowNavigationChunkRequestManager.h"
#include "FlowNavigationHierarchicalData.h"
#include "FlowNavigationGoalFront.h"
#include "FlowNavigationHierarchicalValidation.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationHierarchy.h"
#include "FlowNavigationInfluence.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Core/FlowNavigationHierarchyAlgorithms.h"
#include "Async/Async.h"
#include "Tasks/Task.h"
#include "Misc/ScopeExit.h"
#include "Engine/AssetManager.h"
#include "Engine/Engine.h"
#include "Engine/Level.h"
#include "Engine/World.h"
#include "Engine/StreamableManager.h"
#include "EngineUtils.h"
#include "Misc/SecureHash.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "HAL/PlatformTime.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "UObject/UObjectGlobals.h"
#include <flow_navigation/influences.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
#include <iterator>
#include <bit>
#include <exception>
#include <type_traits>
#include <map>
#include <mutex>
#include <set>
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "UObject/StrongObjectPtr.h"
#endif

DEFINE_LOG_CATEGORY_STATIC(LogFlowNavigationMeasurements, Log, All);

namespace H = UE::FlowNavigation::Hierarchy;
namespace C = UE::FlowNavigation::Chunked;
namespace R = UE::FlowNavigation::HierarchicalRuntime;
namespace fn = flow_navigation;
namespace HV = UE::FlowNavigation::HierarchicalValidation;
namespace InputLimits = UE::FlowNavigation::ChunkInputLimits;

namespace
{
std::atomic<uint64> NextHierarchicalIdentity{1};
uint64 NewIdentity() { return NextHierarchicalIdentity.fetch_add(1, std::memory_order_relaxed); }
using FOwner = TUniquePtr<C::FAccountedOwner>;
constexpr uint64 TileScratchBytes = 2ull * 1024ull * 1024ull;
// Package reads spend most of their lifetime in the engine's asynchronous
// loader. Their reservations are independent of the four CPU decode slots.
constexpr int32 MaximumAssetReads = 8;
constexpr uint64 MetadataAllowance = 64ull * 1024ull;
enum class EWorkerPhase : uint8 { Queued, Running, Finished };
using FWorkerMarker = std::shared_ptr<std::atomic<EWorkerPhase>>;
struct FWorkerExecution
{
    FWorkerMarker Marker;
    explicit FWorkerExecution(FWorkerMarker InMarker) : Marker(std::move(InMarker))
    { Marker->store(EWorkerPhase::Running, std::memory_order_release); }
    ~FWorkerExecution() { Marker->store(EWorkerPhase::Finished, std::memory_order_release); }
};
// A worker completion may be delivered by the task graph after actor/Mass
// simulation. The owning world's pre-actor phase can consume the same signal
// first so that the next simulation step reads completed fields.
struct FHierarchyCompletionSignal : public TSharedFromThis<FHierarchyCompletionSignal, ESPMode::ThreadSafe>
{
    explicit FHierarchyCompletionSignal(TUniqueFunction<void()> InHandler) : Handler(MoveTemp(InHandler)) {}

    void Attach(UWorld* InWorld)
    {
        if (!InWorld || PreActorHandle.IsValid()) return;
        OwnerWorld = InWorld;
        PreActorHandle = FWorldDelegates::OnWorldPreActorTick.AddSP(AsShared(), &FHierarchyCompletionSignal::PreActorTick);
    }
    void Detach()
    {
        FWorldDelegates::OnWorldPreActorTick.Remove(PreActorHandle);
        PreActorHandle.Reset();
        OwnerWorld.Reset();
        Handler.Reset();
    }

    void Notify()
    {
        if (Pending.exchange(true) || TaskQueued.exchange(true)) return;
        AsyncTask(ENamedThreads::GameThread, [Self = AsShared()]
        {
            Self->TaskQueued.store(false);
            Self->Flush();
        });
    }
    void PreActorTick(UWorld* World, ELevelTick, float)
    {
        if (!Pending.load(std::memory_order_relaxed) || World != OwnerWorld.Get() || !World) return;
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_PreActorCompletions);
        Flush();
    }

private:
    void Flush()
    {
        check(IsInGameThread());
        if (Pending.exchange(false) && Handler) Handler();
    }
    // A pre-actor flush consumes work without allocating a second callback
    // when another worker finishes before the original graph task runs.
    std::atomic<bool> Pending{false}, TaskQueued{false};
    TWeakObjectPtr<UWorld> OwnerWorld;
    FDelegateHandle PreActorHandle;
    TUniqueFunction<void()> Handler; // Accessed only on the game thread.
};

template<typename Callable>
auto AsyncNavigation(const TSharedRef<FHierarchyCompletionSignal, ESPMode::ThreadSafe>& Signal,
    FWorkerMarker Marker, Callable&& Work)
{
    using TResult = std::invoke_result_t<std::decay_t<Callable>&>;
    return Async(EAsyncExecution::ThreadPool,
        [Marker = std::move(Marker), Work = std::forward<Callable>(Work)]() mutable -> TResult
    {
        // A queued task or completed-but-unpublished future is never reported
        // as running. Ownership is covered by the existing job reservation.
        FWorkerExecution Execution(std::move(Marker));
        try { return Work(); }
        catch (const std::exception& Exception)
        { TResult Result; Result.Error = FString::Printf(TEXT("Navigation worker failed: %s"), UTF8_TO_TCHAR(Exception.what())); return Result; }
        catch (...)
        { TResult Result; Result.Error = TEXT("Navigation worker failed with an unknown allocation/processing exception"); return Result; }
    }, [Signal] { Signal->Notify(); });
}
bool SameBits(double A, double B) { return std::bit_cast<uint64>(A) == std::bit_cast<uint64>(B); }
bool SamePublication(const R::FPublication& A, const R::FPublication& B)
{
    if (A.Identity != B.Identity || A.PolicyIdentity != B.PolicyIdentity || A.Context != B.Context
        || A.CompleteTerrainKey != B.CompleteTerrainKey || A.Seeds.size() != B.Seeds.size()
        || A.Actions.size() != B.Actions.size() || A.Dependencies.size() != B.Dependencies.size()
        || A.Incoming.size() != B.Incoming.size()) return false;
    for (size_t I = 0; I < A.Seeds.size(); ++I)
    {
        const auto& X = A.Seeds[I]; const auto& Y = B.Seeds[I];
        if (X.cell != Y.cell || !SameBits(X.value, Y.value) || X.id != Y.id || X.kind != Y.kind) return false;
    }
    for (size_t I = 0; I < A.Actions.size(); ++I)
    {
        const auto& X = A.Actions[I]; const auto& Y = B.Actions[I];
        if (X.Window != Y.Window || X.DestinationContext != Y.DestinationContext || X.SourceCell != Y.SourceCell
            || X.DestinationCell != Y.DestinationCell || X.DestinationPublication != Y.DestinationPublication) return false;
    }
    for (size_t I = 0; I < A.Dependencies.size(); ++I)
        if (!A.Dependencies[I] || !B.Dependencies[I] || A.Dependencies[I] != B.Dependencies[I]
            || A.Dependencies[I]->Identity != B.Dependencies[I]->Identity) return false;
    for (size_t I = 0; I < A.Incoming.size(); ++I)
    {
        const auto& X = A.Incoming[I]; const auto& Y = B.Incoming[I];
        if (X.Cell != Y.Cell || X.State != Y.State || !SameBits(X.Value, Y.Value)) return false;
    }
    return true;
}
FFlowNavigationTileCoord UnrealTile(H::FTileKey T) { return {T.X, T.Y}; }
H::FTileKey PlainTile(FFlowNavigationTileCoord T) { return {T.X, T.Y}; }
FString RealKey(double V)
{ uint64 Bits; FMemory::Memcpy(&Bits, &V, sizeof(Bits)); return FString::Printf(TEXT("%016llx"), Bits); }
FString HashBytes(TConstArrayView<uint8> Bytes)
{
    FSHAHash Hash; FSHA1::HashBuffer(Bytes.GetData(), Bytes.Num(), Hash.Hash); return Hash.ToString();
}
std::array<uint8, 20> FieldHash(const fn::IsotropicField& F)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_FieldResultHash);
    FSHA1 Hash;
    const auto Feed = [&](const auto& Value) { Hash.Update(reinterpret_cast<const uint8*>(&Value), sizeof(Value)); };
    const auto FeedArray = [&](auto Values) { Hash.Update(reinterpret_cast<const uint8*>(Values.data()), Values.size_bytes()); };
    // These are plain scalar arrays. Vec2 comprises exactly the two doubles.
    static_assert(std::is_standard_layout_v<fn::Vec2> && sizeof(fn::Vec2) == 2 * sizeof(double)
        && offsetof(fn::Vec2, y) == sizeof(double));
    FeedArray(F.values());
    FeedArray(F.cell_states());
    FeedArray(F.causal_parents());
    FeedArray(F.cell_directions());
    // An ordinary cell's status follows from its state. Only offered cells can
    // have a winning boundary. A dominated offer is ordinary guidance there.
    const auto& G = F.geometry();
    for (const auto& B : F.boundaries())
    {
        Feed(B.cell); Feed(B.value); Feed(B.id); Feed(uint32(B.kind));
        const auto Sample = F.sample({(B.cell % G.width + .5) * G.spacing + G.origin.x,
            (B.cell / G.width + .5) * G.spacing + G.origin.y}, F.domain_identity());
        Feed(uint32(Sample.status));
        Feed(Sample.boundary ? Sample.boundary->id : uint64(0));
    }
    Hash.Final(); std::array<uint8, 20> Out{}; Hash.GetHash(Out.data()); return Out;
}
uint64 PublicationBytes(const R::FPublication& P)
{
    return sizeof(P) + P.CompleteTerrainKey.GetAllocatedSize()
        + P.Seeds.capacity() * sizeof(fn::BoundarySeed) + P.Actions.capacity() * sizeof(R::FAction)
        + P.Dependencies.capacity() * sizeof(std::shared_ptr<const R::FPublication>)
        + P.Incoming.capacity() * sizeof(R::FBorderValue);
}
struct FTerrainStorageBytes
{
    uint64 Terrain = 0, PortableInput = 0;
    uint64 Total() const { return Terrain + PortableInput; }
};
FTerrainStorageBytes TerrainStorageBytes(const R::FTerrain& T)
{
    // The embedded portable grid header belongs to PortableInput as well as
    // its owned vectors. Subtract it from Terrain rather than counting it twice.
    // Each category includes a conservative 128-byte owner/control allowance.
    return {sizeof(T) - sizeof(T.Grid) + 128 + T.Domain->StoredBytes()
                + H::OwnedBytes(T.Topology) + T.CompleteKey.GetAllocatedSize(),
        sizeof(T.Grid) + T.Grid.blocked.capacity() * sizeof(uint8)
                + T.Grid.slowness.capacity() * sizeof(double) + 128};
}
void AttachTerrainAccounting(C::FMemoryLedger& Ledger, R::FTerrain& Terrain,
    const FTerrainStorageBytes& Bytes, TSharedPtr<C::FAccountedOwner>& TerrainOwner, TSharedPtr<C::FAccountedOwner>& PortableInputOwner)
{
    TerrainOwner = MakeShared<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Terrain, Bytes.Terrain);
    PortableInputOwner = MakeShared<C::FAccountedOwner>(Ledger, C::EMemoryCategory::PortableInput, Bytes.PortableInput);
    check(TerrainOwner->IsValid() && PortableInputOwner->IsValid());
    const auto Lease = TerrainOwner->Lease(); Terrain.Lease = Lease;
    Terrain.PortableInputLease = PortableInputOwner->Lease();
    // A prepared-domain-only alias does not retain the portable grid. Actual
    // public spawn pins capture the complete FTerrain and retain both leases.
    const auto Original = Terrain.Domain;
    Terrain.Domain = MakeShareable(Original.Get(), [Original, Lease](const FFlowNavigationPreparedDomain*) {});
}
struct FInfluence
{
    FGuid Guid;
    std::vector<FVector> Corners;
    FBox Bounds = FBox(ForceInit);
    double Cost = 0;
    bool Hard = false;
};
struct FGoalCell
{
    H::FTileKey Tile;
    uint16 Cell = H::NoCell;
    friend bool operator==(const FGoalCell&, const FGoalCell&) = default;
    friend bool operator<(const FGoalCell& A, const FGoalCell& B)
    { return std::tie(A.Tile, A.Cell) < std::tie(B.Tile, B.Cell); }
};
constexpr uint64 MaximumCanonicalKeyCharacters = 2ull * InputLimits::MaximumIdentityStringCharacters
    + 256 + uint64(InputLimits::MaximumAppliedInfluences) * 192;
constexpr uint64 MaximumObjectiveKeyCharacters = MaximumCanonicalKeyCharacters
    + uint64(InputLimits::MaximumGoalPositions) * 48 + 128;
// Two simultaneous capacities for each concatenated key cover reallocation,
// retained map/domain/objective copies have their own admitted ownership below.
static_assert(uint64(InputLimits::MaximumGoalPositions) * sizeof(FGoalCell)
    + uint64(InputLimits::MaximumAppliedInfluences) * (sizeof(FInfluence) + 4 * sizeof(FVector))
    + (2 * MaximumCanonicalKeyCharacters + 2 * MaximumObjectiveKeyCharacters + 4096) * sizeof(TCHAR)
    <= InputLimits::InputScratchAllowanceBytes, "Revisit bounded owner-thread input scratch admission");
struct FReference
{
    H::FTileKey Tile;
    uint16 MinX = 0, MinY = 0, Width = 0, Height = 0;
    uint64 Revision = 0;
    int64 TerrainBytes = 0, TopologyBytes = 0;
    FString TerrainHash, TopologyHash;
    FSoftObjectPath Path;
    uint64 Identity = NewIdentity();
    int64 PackedOffset = INDEX_NONE;
    int32 PackedIndex = INDEX_NONE;
};

// The admission ticket exists before async loading begins. Cancellation can
// suppress its completion delegate, so only a completed native GC may release
// an unresolved ticket after the loader has quiesced. No world is captured.
uint64 AssetBytes(UObject* Object)
{
    if (const auto* A = Cast<UFlowNavigationCoarseTopologyData>(Object))
        return sizeof(*A) + A->TopologyBytes.GetAllocatedSize() + A->ContentHash.GetAllocatedSize()
            + A->ProfilePath.GetAllocatedSize();
    if (const auto* A = Cast<UFlowNavigationTerrainChunk>(Object))
        return sizeof(*A) + A->TerrainBytes.GetAllocatedSize() + A->TopologyBytes.GetAllocatedSize()
            + A->ValidCellRows.GetAllocatedSize() + A->BuildKey.GetAllocatedSize() + A->ProfilePath.GetAllocatedSize()
            + A->ContentHash.GetAllocatedSize() + A->TopologyHash.GetAllocatedSize() + A->BorderWest.GetAllocatedSize()
            + A->BorderEast.GetAllocatedSize() + A->BorderSouth.GetAllocatedSize() + A->BorderNorth.GetAllocatedSize();
    return Object ? sizeof(UObject) : 0;
}
struct FAssetCharges : std::enable_shared_from_this<FAssetCharges>
{
    struct FTicket
    {
        FSoftObjectPath Path;
        TWeakObjectPtr<UObject> Object;
        FOwner Owner, MetadataOwner;
        uint64 Bytes = 0, Excess = 0;
        bool Complete = false, Resolved = false, Released = false, Duplicate = false;
    };
    C::FMemoryLedger Ledger;
    FOwner TrackerOwner;
    TArray<std::shared_ptr<FTicket>> Entries;
    FDelegateHandle Handle;
    uint64 ReclaimableEpoch = 0;
    explicit FAssetCharges(C::FMemoryLedger& InLedger) : Ledger(InLedger),
        TrackerOwner(MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata, 512))
    { check(TrackerOwner->IsValid()); }
    std::shared_ptr<FTicket> Begin(FSoftObjectPath Path, FOwner Reservation, uint64 Bytes)
    {
        // The whole load was admitted before this function. Split off ticket,
        // control-block/path and conservative array-slot/growth ownership before
        // allocating the ticket. It stays charged even when payload is shared.
        const uint64 MetadataBytes = sizeof(FTicket) + 256 + Path.GetSubPathUtf8String().GetAllocatedSize();
        check(Bytes > MetadataBytes);
        Reservation.Reset();
        auto Metadata = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata, MetadataBytes);
        auto Payload = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, Bytes - MetadataBytes);
        check(Metadata->IsValid() && Payload->IsValid());
        auto Ticket = std::make_shared<FTicket>(); Ticket->Path = MoveTemp(Path);
        Ticket->MetadataOwner = MoveTemp(Metadata); Ticket->Owner = MoveTemp(Payload);
        Ticket->Bytes = Bytes - MetadataBytes; Entries.Add(Ticket);
        if (!Handle.IsValid())
        {
            auto Self = shared_from_this();
            Handle = FCoreUObjectDelegates::GarbageCollectComplete.AddLambda([Self]
            {
                for (auto& E : Self->Entries)
                    if (E->Complete && !E->Resolved)
                        if (auto* Object = E->Path.ResolveObject()) { uint64 Unused; Self->Finish(E, Object, Unused); }
                // Finish above may mark duplicates. Prune after the range loop.
                Self->Entries.RemoveAllSwap([](const auto& E)
                {
                    return E->Duplicate || (E->Complete && (E->Resolved ? !E->Object.IsValid(true, true) : !IsAsyncLoading()));
                }, EAllowShrinking::Yes);
                if (Self->Entries.IsEmpty())
                {
                    Self->Entries.Empty();
                    // Removing this delegate can destroy its captured shared pointer,
                    // which may be the tracker's last owner after world teardown.
                    const FDelegateHandle Completed = Self->Handle;
                    Self->Handle.Reset();
                    FCoreUObjectDelegates::GarbageCollectComplete.Remove(Completed);
                }
            });
        }
        return Ticket;
    }
    // Return only the part of this already-admitted allocation available for
    // owned decoding/scratch. Rejected assets retain their measured GC charge.
    bool Finish(const std::shared_ptr<FTicket>& Ticket, UObject* Object, uint64& Remaining)
    {
        Remaining = 0; Ticket->Complete = true;
        if (!Object) return true; // unresolved cancellation/load failure: GC owns the allowance
        Ticket->Object = Object; Ticket->Resolved = true;
        const uint64 Original = Ticket->Bytes;
        const bool Duplicate = Entries.ContainsByPredicate([&](const auto& E)
        { return E != Ticket && E->Resolved && E->Owner && E->Object.Get() == Object; });
        if (Duplicate) { Ticket->Duplicate = true; Ticket->Owner.Reset(); Ticket->Bytes = 0; Remaining = Original; return true; }
        const uint64 Actual = AssetBytes(Object);
        FOwner Extra;
        if (Actual > Original)
        {
            Extra = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::TerrainAsset, Actual - Original);
            if (!Extra->IsValid())
            {
                // The retained part now owns a native asset, not worker scratch.
                Ticket->Owner.Reset();
                Ticket->Owner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::TerrainAsset, Original);
                check(Ticket->Owner->IsValid()); Ticket->Excess = Actual - Original; return false;
            }
        }
        Ticket->Owner.Reset(); Extra.Reset();
        Ticket->Owner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::TerrainAsset, Actual);
        check(Ticket->Owner->IsValid()); Ticket->Bytes = Actual; Ticket->Excess = 0;
        Remaining = Original > Actual ? Original - Actual : 0;
        return Actual <= Original;
    }
    void Released(const std::shared_ptr<FTicket>& Ticket)
    {
        if (Ticket && !Ticket->Released)
        {
            Ticket->Released = true; Ticket->Complete = true; ++ReclaimableEpoch;
            // This runs outside the GC range loop. The completion callback still
            // owns Ticket and its metadata until it returns. No duplicate record
            // accumulates while the original native asset remains alive.
            if (Ticket->Duplicate) Entries.RemoveAllSwap(
                [&](const auto& Entry) { return Entry == Ticket; }, EAllowShrinking::Yes);
        }
    }
    uint64 ExcessBytes() const
    { uint64 Sum = 0; for (const auto& E : Entries) Sum += E->Excess; return Sum; }
};

struct FLoaded
{
    bool Graph = false;
    H::FTileKey Tile;
    TArray<uint8> Terrain, Topology;
    FOwner Reservation;
    uint64 ReservedBytes = 0;
};
// One already-admitted package read feeds any number of numerical consumers.
// Only the decoded grid, component labels and complete key are accessed on numerical workers.
struct FDecodeInput
{
    explicit FDecodeInput(FOwner InMetadata) : Metadata(std::move(InMetadata)) {}
    enum class ECommit { Pending, Accepted, Rejected };
    FOwner Metadata;
    C::FAccountedLease ProvisionalCharge;
    UE::Tasks::FTaskEvent Decoded{UE_SOURCE_LOCATION};
    std::atomic<bool> Closed{false};
    std::shared_ptr<const R::FTerrain> Terrain;
    ECommit Commit = ECommit::Pending; // game thread only
    void Complete(std::shared_ptr<const R::FTerrain> Validated)
    {
        if (Closed.exchange(true)) return;
        Terrain = std::move(Validated);
        Decoded.Trigger();
    }
    void Reject()
    {
        Commit = ECommit::Rejected;
        Complete(nullptr);
    }
};
struct FTileEntry
{
    std::shared_ptr<FDecodeInput> PendingDecode;
    void RejectDeferredFields()
    {
        if (PendingDecode) PendingDecode->Reject();
        PendingDecode.reset();
    }
    FReference Reference;
    bool Loading = false, Decoding = false, BuildingAnchors = false, Failed = false, WaitingBudget = false;
    FString Error;
    TSharedPtr<FStreamableHandle> Handle;
    TSharedPtr<C::FAccountedOwner> TerrainOwner, PortableInputOwner;
    std::shared_ptr<FAssetCharges::FTicket> LoadTicket;
    uint64 ReservedBytes = 0, LastUse = 0;
    uint64 PressureEvictionEpoch = 0;
    double LoadRequestedAt = 0;
    bool AssetWasResident = false;
    std::shared_ptr<R::FTerrain> Terrain;
    std::unique_ptr<FLoaded> Loaded;
};
struct FRetiredTrafficJob
{
    FOwner Scratch;
    TFuture<R::Traffic::FFields> Work;
};
struct FTrafficUpdate
{
    TFuture<R::Traffic::FFields> Work;
    FOwner Scratch, PublishedMemory;
    R::Traffic::FFields Published;
    bool FirstDemandReady = false, DiscardPending = false;
    uint64 LastObservation = 0;
    bool NeedsObservation(uint64 Revision) const
    {
        return !Work.IsValid() && (FirstDemandReady || LastObservation != Revision);
    }
    bool HasWorkerSlot(size_t Active, size_t RefreshLimit) const
    {
        return Active < RefreshLimit + (FirstDemandReady ? 1u : 0u);
    }
    bool Clear()
    {
        DiscardPending = Work.IsValid();
        if (Published.empty()) return false;
        Published.clear(); PublishedMemory.Reset();
        return true;
    }
    void Retire(std::vector<FRetiredTrafficJob>& Running)
    {
        if (Work.IsValid() && !Work.IsReady())
            Running.push_back({MoveTemp(Scratch), MoveTemp(Work)});
    }
    ~FTrafficUpdate() { if (Work.IsValid()) Work.Wait(); }
};
struct FTrafficObservation
{
    uint64 Revision = 0;
    FOwner RasterMemory, ClearanceScratch;
    R::Traffic::FRaster Motion;
    R::Traffic::FTrafficTerrain Terrain;
    std::once_flag Prepared;
    void Prepare(std::stop_token Stop)
    {
        std::call_once(Prepared,[&]
        {
            R::Traffic::ClassifyClearance(Motion,Terrain,Stop);
            Terrain.clear();
            ClearanceScratch.Reset();
        });
    }
};
struct FDomain
{
    std::shared_ptr<FTrafficObservation> Observation;
    uint64 TrafficObservedEpoch = 0;
    double UntilTrafficObservation = 0.;
    bool NewTrafficDemand = false;
    FString Key;
    TWeakObjectPtr<AFlowNavigationBoundsVolume> Bounds;
    TWeakObjectPtr<AFlowNavigationChunkManifest> Manifest;
    FGuid DomainGuid, GridGeneration, SourceGeneration;
    uint64 Identity = 0, GridIdentity = 0, InfluenceIdentity = 0;
    R::FGeometry Geometry;
    FFlowNavigationProfileValues Profile;
    FString ProfilePath, BuildKey, GraphHash;
    FSoftObjectPath GraphPath;
    int64 GraphPayloadBytes = 0;
    int64 PackedExpectedBytes = 0;
    std::vector<FInfluence> Influences;
    std::set<H::FTileKey> InfluenceTiles, PendingSummaries;
    std::map<H::FTileKey, H::FTileSummary> ReplacementSummaries;
    std::map<H::FTileKey, FOwner> SummaryOwners;
    std::map<H::FTileKey, std::vector<H::FAnchorKey>> PendingAnchors;
    FOwner AnchorPlanOwner;
    bool AnchorsPlanned = false;
    std::map<H::FTileKey, FTileEntry> Tiles;
    std::shared_ptr<const H::FPublishedGraph> PreparedGraph, Graph;
    FOwner MetadataOwner, GraphOwner;
    TSharedPtr<C::FAccountedOwner> PreparedGraphOwner;
    std::shared_ptr<FAssetCharges::FTicket> GraphTicket;
    uint64 GraphReservedBytes = 0;
    double GraphRequestedAt = 0;
    bool GraphAssetWasResident = false;
    std::shared_ptr<R::FGate> Gate = std::make_shared<R::FGate>();
    std::stop_source Stop;
    TSharedPtr<FStreamableHandle> GraphHandle;
    std::unique_ptr<FLoaded> LoadedGraph;
    bool GraphLoading = false, GraphBuilding = false, Failed = false, WaitingBudget = false;
    FString Error;
};
// Own the provisional border payload until the owner has committed its source
// or every dependent numerical reader has released the rejected publication.
struct FDeferredBoundary
{
    explicit FDeferredBoundary(FOwner InCharge) : Charge(MoveTemp(InCharge)) {}
    FOwner Charge;
    UE::Tasks::FTaskEvent Ready{UE_SOURCE_LOCATION};
    std::shared_ptr<const R::FPublication> Publication;
    FDecodeInput::ECommit Commit = FDecodeInput::ECommit::Pending;
};
struct FNodeEntry
{
    std::weak_ptr<FDeferredBoundary> OfferedBoundary;
    std::shared_ptr<const R::FPublication> Publication;
    std::shared_ptr<const R::FInterior> Interior;
    FOwner PublicationOwner, MetadataOwner;
    TSharedPtr<C::FAccountedOwner> FieldOwner;
    bool Scheduled = false;
    std::optional<std::array<uint8, 20>> MaterializedHash;
    uint64 LastUse = 0;
    EFlowNavigationSampleStatus Waiting = EFlowNavigationSampleStatus::WaitingLocalField;
};
struct FContextDemand
{
    std::optional<C::EDemandPriority> Priority;
    C::EDemandPriority WorkPriority = C::EDemandPriority::Prefetch;
    bool Required = false, Lookahead = false;
    uint32 ConsumerRoot = H::NoIndex;
    uint32 NextExit = 0;
};
struct FObjective
{
    FTrafficUpdate Traffic;
    FString Key;
    uint64 Identity = 0, Revision = 1;
    std::shared_ptr<FDomain> Domain;
    std::vector<FGoalCell> Goals;
    FVector Center = FVector::ZeroVector;
    FVector2D HalfFront = FVector2D::ZeroVector;
    std::shared_ptr<R::FPolicyData> Policy;
    FOwner PolicyOwner, MetadataOwner, DemandOwner;
    std::shared_ptr<R::FGate> Gate = std::make_shared<R::FGate>();
    std::stop_source Stop;
    std::map<uint32, FNodeEntry> Nodes;
    std::vector<FContextDemand> ContextDemand;
    std::vector<uint32> Desired, RequiredBuildOrder;
    void SetDemand(uint32 Index, C::EDemandPriority Priority)
    {
        auto& Existing = ContextDemand[Index].Priority;
        if (!Existing) Desired.push_back(Index);
        if (!Existing || Priority < *Existing) Existing = Priority;
    }
    bool NeedsInterior(uint32 Index) const { return ContextDemand[Index].Priority.has_value() || ContextDemand[Index].Lookahead; }
    void BuildRequiredOrder(bool AllowLookahead)
    {
        std::sort(Desired.begin(), Desired.end());
        std::vector<uint32> Stack;
        Stack.reserve(ContextDemand.size());
        const auto Visit = [&](uint32 Root, C::EDemandPriority Priority)
        {
            if (ContextDemand[Root].Required) return;
            const auto Enter = [&](uint32 Index)
            {
                auto& D = ContextDemand[Index];
                D.Required = true;
                D.WorkPriority = Priority;
                D.ConsumerRoot = Root;
                // Published border values already pin their exact suffix.
                const auto Node = Nodes.find(Index);
                if (Node != Nodes.end() && Node->second.Publication)
                    D.NextExit = uint32(Policy->Policy.Contexts[Index].Exits.size());
                Stack.push_back(Index);
            };
            Enter(Root);
            while (!Stack.empty())
            {
                const uint32 Index = Stack.back();
                auto& D = ContextDemand[Index];
                const auto& Exits = Policy->Policy.Contexts[Index].Exits;
                if (D.NextExit == Exits.size())
                {
                    RequiredBuildOrder.push_back(Index);
                    Stack.pop_back();
                    continue;
                }
                const uint32 Next = Exits[D.NextExit++].DestinationContext;
                if (!ContextDemand[Next].Required) Enter(Next);
            }
        };
        // Process urgent consumers first. Each dependency inherits the strongest
        // urgency that reaches it and is emitted once, before its consumer.
        for (const auto Priority : {C::EDemandPriority::Occupied, C::EDemandPriority::ImminentCrossing, C::EDemandPriority::NextStage})
            for (const uint32 Index : Desired)
                if (ContextDemand[Index].Priority == Priority) Visit(Index, Priority);
        if (!AllowLookahead) return;
        for (const uint32 Index : Desired)
        {
            if (*ContextDemand[Index].Priority > C::EDemandPriority::ImminentCrossing) continue;
            for (const auto& Exit : Policy->Policy.Contexts[Index].Exits)
            {
                ContextDemand[Exit.DestinationContext].Lookahead = true;
                Visit(Exit.DestinationContext, C::EDemandPriority::NextStage);
            }
        }
    }
    // A live goal marker may outlast every traveler that once used this route.
    // Published dependencies pin their exact downstream proof, including when
    // a worker or external frame is the final upstream owner.
    bool ReclaimUnusedProofs(TFunctionRef<bool()> HasCapacity)
    {
        bool Removed = false;
        for (auto Node = Nodes.begin(); Node != Nodes.end();)
        {
            const auto& Entry = Node->second;
            if (!Entry.Interior && !Entry.Scheduled && Entry.Publication.use_count() <= 1
                && !NeedsInterior(Node->first) && !ContextDemand[Node->first].Required)
            {
                Node = Nodes.erase(Node);
                Removed = true;
                if (HasCapacity()) break;
            }
            else ++Node;
        }
        return Removed;
    }
    std::set<H::FTileKey> TerrainDemand;
    bool Building = false, Failed = false, WaitingBudget = false, FirstDemandedReady = false, Replaced = false;
    bool MeasuredOccupiedCoverage = false;
    double RequestedAt = 0;
    FString Error;
};
struct FSpawnRegion
{
    FOwner Owner;
    FBox2D Bounds;
    std::vector<H::FTileKey> Tiles;
    bool bRequireGuidance = false;
};
// A follower occupies one tile and can request the tile beyond its next certified face.
struct FFollowerTiles
{
    TArray<H::FTileKey, TInlineAllocator<2>> Tiles;
    FOwner Owner;
};
struct FBinding
{
    int64 Id = 0, Revision = 0;
    uint64 Generation = 0;
    R::FGeometry Geometry;
    std::shared_ptr<R::FGate> Gate = std::make_shared<R::FGate>();
    std::shared_ptr<FObjective> Objective;
    std::vector<FFlowNavigationChunkDemand> Demands;
    std::map<uint64, FSpawnRegion> Regions;
    std::map<uint32, FFollowerTiles> Followers;
    std::map<H::FTileKey, uint32> FollowerTileCounts;
    void ClearFollowers() { FollowerTileCounts.clear(); Followers.clear(); }
    FOwner DemandOwner;
    bool WaitingBudget = false;
    mutable TSharedPtr<const FFlowNavigationChunkReadContext> Read;
    mutable FOwner ReadOwner;
    EFlowNavigationRequestState State = EFlowNavigationRequestState::Pending;
    FString Status = TEXT("Waiting for coarse policy");
    FOwner MetadataOwner;
};
enum class ECoarseKind { Graph, Tile, SelectAnchors, AnchorTile, RebuildGraph, Policy };
struct FCoarseResult
{
    ECoarseKind Kind = ECoarseKind::Graph;
    bool Ok = false, Cancelled = false;
    FString Error;
    std::shared_ptr<const H::FPublishedGraph> Graph;
    std::shared_ptr<R::FTerrain> Terrain;
    std::shared_ptr<R::FPolicyData> Policy;
    std::unique_ptr<FCoarseResult> SecondTile;
    std::vector<H::FTileAnchorSet> AnchorSets;
    std::optional<H::FTileSummary> AnchorSummary;
};
struct FCoarseJob
{
    std::unique_ptr<FCoarseJob> SecondTile;
    std::shared_ptr<FDecodeInput> Decode;
    ECoarseKind Kind = ECoarseKind::Graph;
    std::shared_ptr<FDomain> Domain;
    std::shared_ptr<FObjective> Objective;
    H::FTileKey Tile;
    FOwner Reservation;
    uint64 ReservedBytes = 0;
    TFuture<FCoarseResult> Future;
    FWorkerMarker Worker = std::make_shared<std::atomic<EWorkerPhase>>(EWorkerPhase::Queued);
};
// Own only the immutable numeric solution. Every binding, action, suffix
// dependency and border publication is recreated for the current route.
struct FRetiredField
{
    std::shared_ptr<const fn::IsotropicField> Field;
    std::optional<std::array<uint8, 20>> Hash;
    std::vector<fn::BoundarySeed> Seeds;
    std::vector<R::FBorderValue> Incoming;
    TSharedPtr<C::FAccountedOwner> FieldOwner;
    FOwner MetadataOwner;
};
using FRetiredFieldKey = std::pair<uint64, uint16>; // Composed terrain identity and component.
struct FLocalResult
{
    double WorkerSeconds = 0;
    bool Ok = false, Cancelled = false;
    FString Error;
    std::shared_ptr<R::FPublication> Publication;
    std::shared_ptr<const fn::IsotropicField> Field;
    std::optional<std::array<uint8, 20>> Hash;
    std::shared_ptr<const FRetiredField> Reused;
    // Worker-only values for other route stages of this tile in the same batch.
    std::vector<R::FBorderValue> PeerBorders;
    int32 PeerStep = INDEX_NONE;
};
// Only immutable plain data crosses to the worker. The game thread holds
// metadata/output allowances for every step and one shared scratch reservation.
struct FLocalStep
{
    uint32 Index = 0;
    uint64 Identity = 0, ReservedBytes = 0;
    size_t CandidateLimit = 0;
    bool NeedsInterior = false, HasBatchDependency = false;
    std::shared_ptr<FDecodeInput> Decode;
    std::shared_ptr<FDeferredBoundary> Offered;
    std::vector<std::pair<uint32, std::shared_ptr<FDeferredBoundary>>> FutureDependencies;
    uint64 BorderBytes = 0;
    std::shared_ptr<const R::FTerrain> Terrain;
    std::shared_ptr<const R::FPublication> Existing;
    std::vector<std::pair<uint32, std::shared_ptr<const R::FPublication>>> PublishedDependencies;
    std::vector<std::shared_ptr<const FRetiredField>> Candidates;
    FOwner MetadataOwner, OutputOwner;
};
struct FBatchResult
{
    FString Error;
    std::vector<FLocalResult> Steps;
};
struct FLocalJob
{
    C::FFieldDemand Demand;
    bool Joined = false, JoinsTerrain = false;
    ~FLocalJob()
    {
        for (auto& Step : Steps)
            if (Step.Offered && Step.Offered->Commit == FDecodeInput::ECommit::Pending)
                Step.Offered->Commit = FDecodeInput::ECommit::Rejected;
    }
    std::shared_ptr<FObjective> Objective;
    std::vector<FLocalStep> Steps;
    double DispatchedAt = 0;
    TFuture<FBatchResult> Future;
    FWorkerMarker Worker = std::make_shared<std::atomic<EWorkerPhase>>(EWorkerPhase::Queued);
};
// Called only after the joined future is ready. Decoding can complete ahead
// of the domain commit and produces no readable field in that interval.
FDecodeInput::ECommit JoinedCommit(const FLocalJob& Job, bool Current)
{
    if (!Current) return FDecodeInput::ECommit::Rejected;
    bool Waiting = false;
    for (const auto& Step : Job.Steps)
    {
        for (const auto& [Index, Dependency] : Step.FutureDependencies)
        {
            if (Dependency->Commit == FDecodeInput::ECommit::Pending) { Waiting = true; continue; }
            auto N = Job.Objective->Nodes.find(Index);
            if (Dependency->Commit != FDecodeInput::ECommit::Accepted || !Dependency->Publication
                || N == Job.Objective->Nodes.end() || N->second.Publication != Dependency->Publication)
                return FDecodeInput::ECommit::Rejected;
        }
        if (!Step.Decode) continue;
        if (Step.Decode->Commit == FDecodeInput::ECommit::Pending) { Waiting = true; continue; }
        if (Step.Decode->Commit != FDecodeInput::ECommit::Accepted || !Step.Terrain
            || Job.Objective->Domain->Tiles.at(Step.Terrain->Tile).Terrain != Step.Terrain)
            return FDecodeInput::ECommit::Rejected;
    }
    return Waiting ? FDecodeInput::ECommit::Pending : FDecodeInput::ECommit::Accepted;
}
struct FMeasurements
{
    uint64 TerrainLoadRequests = 0;
    uint64 TerrainAssetCompletions = 0;
    uint64 TerrainPublications = 0;
    uint64 GraphLoadRequests = 0;
    uint64 GraphPublications = 0;
    uint64 LocalFieldSolveCompletions = 0, LocalFieldReuses = 0, BoundarySolves = 0, BoundaryReuses = 0, BoundaryMaterializations = 0, BatchedDependentFieldSteps = 0;
    uint64 FieldEvictions = 0;
    uint64 TerrainEvictions = 0;
    uint64 ReadViewCacheHits = 0;
    uint64 ReadViewCacheMisses = 0;
    uint64 FieldDemandCacheHits = 0;
    uint64 FieldDemandCacheMisses = 0;
    uint64 BudgetWaitTransitions = 0;
    uint64 ObjectiveRequests = 0;
    uint64 FirstDemandedFieldPublications = 0;
};

}

struct FFlowNavigationHierarchicalManager::FImpl
{
    UFlowNavigationRequestSubsystem& Owner;
    C::FMemoryLedger& Ledger;
    C::FFieldAdmissionQueue& Admission;
    TSharedRef<FHierarchyCompletionSignal, ESPMode::ThreadSafe> CompletionSignal;
    std::map<int64, FBinding> Bindings;
    std::map<FString, std::shared_ptr<FDomain>> Domains;
    std::map<FString, std::shared_ptr<FObjective>> Objectives;
    std::map<C::FFieldJobKey, std::unique_ptr<FLocalJob>> Jobs;
    std::multimap<FRetiredFieldKey, std::shared_ptr<const FRetiredField>> RetiredFields;
    std::vector<FRetiredTrafficJob> RetiredTraffic;
    // Graph phases with dependencies stay exclusive per domain. Independent tiles
    // and objectives can borrow up to three otherwise idle field slots.
    std::array<std::unique_ptr<FCoarseJob>, 4> CoarseJobs;
    std::shared_ptr<FAssetCharges> Assets;
    FOwner GlobalMetadataOwner;
    uint64 Revision = 1, Clock = 0, WorldTickEpoch = 1;
    uint64 LastEnqueuedObjective = 0, LastGCRequestEpoch = 0;
    int32 ActiveLoads = 0;
    struct FPackedRead
    {
        std::weak_ptr<FDomain> Domain;
        H::FTileKey Tile;
        TUniquePtr<IBulkDataIORequest> Request;
        TArray<uint8> Bytes;
        FOwner Reservation;
        uint64 ReservedBytes=0;
        bool Cancelled=false;
    };
    TArray<TUniquePtr<FPackedRead>,TInlineAllocator<MaximumAssetReads>> PackedReads;
    void ReapPackedReads();
    bool AllowSpeculativeInteriors = true;
    bool Stopping = false, Changed = false, InputsDirty = true, CoarseWorkPending = false;
    bool MeasurementsEnabled = FParse::Param(FCommandLine::Get(), TEXT("FlowNavigationMeasurements"));
    bool NumericDiagnostics = FParse::Param(FCommandLine::Get(), TEXT("FlowNavigationNumericDiagnostics"));
    uint64 MeasurementEvents = 0;
    FMeasurements Measurements;
    FImpl(UFlowNavigationRequestSubsystem& InOwner, C::FMemoryLedger& InLedger, C::FFieldAdmissionQueue& InAdmission,
        TUniqueFunction<void()> OnCompletion)
        : Owner(InOwner), Ledger(InLedger), Admission(InAdmission),
          CompletionSignal(MakeShared<FHierarchyCompletionSignal, ESPMode::ThreadSafe>(MoveTemp(OnCompletion))), Assets(std::make_shared<FAssetCharges>(InLedger))
    {
        // Includes the outer subsystem's bounded chunk request records, even
        // while admission is pending, and owner-thread canonicalization scratch.
        GlobalMetadataOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata,
            InputLimits::GlobalMetadataAllowanceBytes);
        check(GlobalMetadataOwner->IsValid());
    }
    void Measure(const TCHAR* Event, uint64 Domain, uint64 Objective = 0,
        H::FTileKey Tile = {}, double ElapsedMs = 0, double WorkerMs = 0, uint64 Bytes = 0)
    {
        if (!MeasurementsEnabled) return;
        constexpr uint64 MaximumEvents = 16384;
        if (MeasurementEvents >= MaximumEvents)
        {
            if (MeasurementEvents == MaximumEvents)
            {
                ++MeasurementEvents;
                UE_LOG(LogFlowNavigationMeasurements, Display,
                    TEXT("[U2CMeasurement] event=log_cap_reached limit=%llu cumulative_counters_continue=1"), MaximumEvents);
            }
            return;
        }
        ++MeasurementEvents;
        UE_LOG(LogFlowNavigationMeasurements, Display,
            TEXT("[U2CMeasurement] event=%s domain=%llu objective=%llu tile_x=%lld tile_y=%lld elapsed_ms=%.3f worker_ms=%.3f bytes=%llu"),
            Event, Domain, Objective, Tile.X, Tile.Y, ElapsedMs, WorkerMs, Bytes);
    }
    void BudgetWait(bool& WaitingBudget, bool Next)
    {
        if (WaitingBudget == Next) return;
        WaitingBudget = Next; if (Next) ++Measurements.BudgetWaitTransitions;
        Change();
    }
    void FirstDemandedReady(const std::shared_ptr<FObjective>& Objective, uint32 Index)
    {
        if (Objective->FirstDemandedReady) return;
        const auto Priority = Objective->ContextDemand[Index].Priority;
        if (!Priority || *Priority > C::EDemandPriority::ImminentCrossing) return;
        Objective->FirstDemandedReady = true; ++Measurements.FirstDemandedFieldPublications;
        // The new goal can now integrate the domain's last physical observation.
        Objective->Traffic.FirstDemandReady = true;
        Objective->Domain->NewTrafficDemand = true;
        Measure(TEXT("objective_first_demanded_field"), Objective->Domain->Identity, Objective->Identity,
            Objective->Policy->Policy.Contexts[Index].Component.Tile,
            1000 * (FPlatformTime::Seconds() - Objective->RequestedAt));
    }
    void InputsChanged() { InputsDirty = true; Change(); }
    void Change()
    {
        ++Revision; Changed = true;
        for (auto& Pair : Bindings) { Pair.second.Read.Reset(); Pair.second.ReadOwner.Reset(); }
    }
    void TrafficChanged(const FObjective& Objective)
    {
        ++Revision; Changed = true;
        // Other goals retain the same static inputs and measured publication.
        for (auto& [Id,Binding] : Bindings)
            if (Binding.Objective.get() == &Objective) { Binding.Read.Reset(); Binding.ReadOwner.Reset(); }
    }
    bool Current(const FDomain& D) const
    {
        const auto* M = D.Manifest.Get(); const auto* B = D.Bounds.Get();
        const auto* Registry = Owner.GetWorld() ? Owner.GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr;
        return D.Gate->Current.load() && M && B && Registry && Registry->GetChunkManifest(D.DomainGuid) == M
            && B->GetChunkManifest() == M && M->bCurrent
            && M->DomainGuid == D.DomainGuid && M->GridGeneration == D.GridGeneration
            && M->SourceGeneration == D.SourceGeneration && M->HierarchyVersion == H::ModelVersion
            && M->TopologyHash == D.GraphHash
            && (!D.PackedExpectedBytes || (M->HasPackedTiles() && M->PackedTileBytes.GetBulkDataSize()==D.PackedExpectedBytes));
    }
    bool Live(const std::shared_ptr<FObjective>& O) const
    {
        return O && O->Gate->Current.load() && std::any_of(Bindings.begin(), Bindings.end(),
            [&](const auto& B) { return B.second.Objective == O && B.second.Gate->Current.load(); });
    }
    void Evict(uint64 Required);
    void RequestReclaimableGC()
    {
        UWorld* World = Owner.GetWorld();
        if (!Assets || !GEngine || !World || !World->IsGameWorld() || !World->HasBegunPlay()
            || Assets->ReclaimableEpoch == LastGCRequestEpoch) return;
        // Native deferred GC, once per newly released allocation epoch. Merely
        // remaining over budget cannot cause repeated requests on later ticks.
        LastGCRequestEpoch = Assets->ReclaimableEpoch;
        GEngine->ForceGarbageCollection(false);
    }
    FOwner Reserve(C::EMemoryCategory Category, uint64 Bytes)
    {
        Evict(Bytes);
        auto O = MakeUnique<C::FAccountedOwner>(Ledger, Category, Bytes);
        if (!O->IsValid()) RequestReclaimableGC();
        return O->IsValid() ? MoveTemp(O) : nullptr;
    }
    void LoadGraph(const std::shared_ptr<FDomain>& D, const TWeakPtr<FFlowNavigationHierarchicalManager>& Weak);
    void LoadTile(const std::shared_ptr<FDomain>& D, H::FTileKey Tile,
        const TWeakPtr<FFlowNavigationHierarchicalManager>& Weak, bool bDependencyOnly = false);
    void PublishCoarse(FCoarseJob& Job, FCoarseResult Result);
    std::unique_ptr<FCoarseJob> StartCoarse();
    std::unique_ptr<FCoarseJob> StartReadyPolicy(const std::shared_ptr<FObjective>& O);
    void ReapFields();
    void RetainFields(FObjective& Old);
    void PrepareAdmission();
    void Waiting(FNodeEntry& Node, EFlowNavigationSampleStatus State)
    {
        if (Node.Waiting != State)
        {
            if (State == EFlowNavigationSampleStatus::WaitingForBudget) ++Measurements.BudgetWaitTransitions;
            Node.Waiting = State; Change();
        }
    }
    void CollectDemand();
    void QueueFields();
    void RetireUnused();
};

void FFlowNavigationHierarchicalManager::FImpl::Evict(uint64 Required)
{
    if (Required > Ledger.Snapshot().Budget) return;
    if (Ledger.Snapshot().Total <= Ledger.Snapshot().Budget - Required) return;
    // Retired numerical solutions are opportunistic. Reclaim them before
    // evicting any part of the current route or asking the engine to collect.
    while (!RetiredFields.empty() && Ledger.Snapshot().Total > Ledger.Snapshot().Budget - Required)
        RetiredFields.erase(RetiredFields.begin());
    if (Ledger.Snapshot().Total <= Ledger.Snapshot().Budget - Required) return;
    // Cached views must not themselves pin stale residency after a pressure
    // change. External frame views retain their charges through payload leases.
    for (auto& B : Bindings) { B.second.Read.Reset(); B.second.ReadOwner.Reset(); }
    while (Ledger.Snapshot().Total > Ledger.Snapshot().Budget - Required)
    {
        FNodeEntry* Field = nullptr; uint64 Oldest = MAX_uint64;
        for (auto& O : Objectives) for (auto& N : O.second->Nodes)
            if (N.second.Interior && N.second.Interior.use_count() == 1
                && !O.second->NeedsInterior(N.first) && N.second.LastUse < Oldest)
            { Field = &N.second; Oldest = N.second.LastUse; }
        if (Field)
        {
            ++Measurements.FieldEvictions;
            Field->Interior.reset(); Field->FieldOwner.Reset();
            Field->Waiting = EFlowNavigationSampleStatus::WaitingLocalField; InputsChanged(); continue;
        }
        bool RemovedProof = false;
        for (auto& Pair : Objectives)
        {
            RemovedProof |= Pair.second->ReclaimUnusedProofs([&] { return Ledger.Snapshot().Total <= Ledger.Snapshot().Budget - Required; });
            if (Ledger.Snapshot().Total <= Ledger.Snapshot().Budget - Required) break;
        }
        if (RemovedProof) { InputsChanged(); continue; }
        FTileEntry* Terrain = nullptr; Oldest = MAX_uint64;
        for (auto& D : Domains) for (auto& T : D.second->Tiles)
            if (T.second.Terrain && T.second.Terrain.use_count() == 1 && T.second.LastUse < Oldest)
            {
                bool Needed = D.second->PendingSummaries.contains(T.first) || D.second->PendingAnchors.contains(T.first);
                for (const auto& O : Objectives) if (O.second->Domain == D.second && Live(O.second))
                    Needed |= O.second->TerrainDemand.contains(T.first);
                if (!Needed) { Terrain = &T.second; Oldest = T.second.LastUse; }
            }
        if (!Terrain)
        {
            // Every cold object was considered. Exact occupancy and explicit
            // imminent crossings take precedence over prebuilding all exits of
            // every possible route stage while a traveler is still unbound.
            if (!AllowSpeculativeInteriors) break;
            AllowSpeculativeInteriors = false;
            for (auto& Pair : Objectives)
                for (auto& State : Pair.second->ContextDemand) State.Lookahead = false;
            InputsChanged();
            continue;
        }
        ++Measurements.TerrainEvictions;
        Terrain->PressureEvictionEpoch = WorldTickEpoch;
        Terrain->Terrain.reset(); Terrain->TerrainOwner.Reset(); Terrain->PortableInputOwner.Reset(); InputsChanged();
    }
}

FFlowNavigationHierarchicalManager::FFlowNavigationHierarchicalManager(
    UFlowNavigationRequestSubsystem& Owner, C::FMemoryLedger& Ledger, C::FFieldAdmissionQueue& Admission,
    TUniqueFunction<void()> OnCompletion)
    : Impl(MakeUnique<FImpl>(Owner, Ledger, Admission, MoveTemp(OnCompletion))) {}
FFlowNavigationHierarchicalManager::~FFlowNavigationHierarchicalManager() { Stop(); }
namespace
{
std::shared_ptr<FTrafficObservation> MeasureTraffic(const FDomain& Domain, C::FMemoryLedger& Ledger,
    TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta)
{
    // Larger travellers certify their own clearance in the local motion solver.
    double ObserverRadius = Domain.Profile.RadiusCm;
    for (const auto& Body : Bodies)
        if (Body.Radius > 0.) ObserverRadius = FMath::Min(ObserverRadius,Body.Radius);
    uint64 RasterBytes = 0;
    for (const auto& Body : Bodies)
        if (R::Traffic::OccupiesTrafficSpace(Body))
        {
            const double Width = FMath::Max(1., 2.*(Body.Radius+ObserverRadius) / Domain.Geometry.CellSize);
            constexpr uint64 BytesPerBin = sizeof(R::Traffic::FCellMotion) + 160;
            if (Width <= 128.) RasterBytes += BytesPerBin * FMath::Square(uint64(FMath::CeilToInt(Width) + 1));
        }
    if (!RasterBytes) return {};
    auto Seen = std::make_shared<FTrafficObservation>();
    Seen->RasterMemory = MakeUnique<C::FAccountedOwner>(Ledger,C::EMemoryCategory::InFlight,RasterBytes);
    if (!Seen->RasterMemory->IsValid()) return {};
    Seen->Motion = R::Traffic::Measure(Domain.Geometry,ObserverRadius,Bodies,Delta);
    if (Seen->Motion.empty()) return {};
    const uint64 Scratch = R::Traffic::PassageScratchBytes(Seen->Motion) + 5 * Seen->Motion.size() * 128ull;
    Seen->ClearanceScratch = MakeUnique<C::FAccountedOwner>(Ledger,C::EMemoryCategory::InFlight,Scratch);
    if (!Seen->ClearanceScratch->IsValid()) return {};
    const auto Add = [&](H::FTileKey Key)
    {
        const auto It = Domain.Tiles.find(Key);
        if (It != Domain.Tiles.end() && It->second.Terrain) Seen->Terrain.emplace(Key,It->second.Terrain);
    };
    for (const auto& [Key,Bins] : Seen->Motion)
    {
        Add(Key); Add({Key.X-1,Key.Y}); Add({Key.X+1,Key.Y}); Add({Key.X,Key.Y-1}); Add({Key.X,Key.Y+1});
    }
    Seen->Revision = NewIdentity();
    return Seen;
}

R::Traffic::FInputs CollectTrafficInputs(const FObjective& Objective, const R::Traffic::FRaster& Motion)
{
    R::Traffic::FInputs Inputs;
    const auto Add = [&](auto&& Self, const std::shared_ptr<const R::FPublication>& P) -> void
    {
        if (!P || Inputs.contains(P->Identity)) return;
        const auto Component = Objective.Policy->Policy.Contexts[P->Context].Component;
        const auto Tile = Component.Tile;
        if (!Motion.contains(Tile) && !Motion.contains({Tile.X-1,Tile.Y}) && !Motion.contains({Tile.X+1,Tile.Y})
            && !Motion.contains({Tile.X,Tile.Y-1}) && !Motion.contains({Tile.X,Tile.Y+1})) return;
        const auto Terrain = Objective.Domain->Tiles.find(Tile);
        if (Terrain == Objective.Domain->Tiles.end() || !Terrain->second.Terrain) return;
        const auto Node = Objective.Nodes.find(P->Context);
        // Alias the resident interior's owner so eviction cannot release its ledger lease.
        auto Base = Node != Objective.Nodes.end() && Node->second.Publication == P && Node->second.Interior
            ? std::shared_ptr<const fn::IsotropicField>(Node->second.Interior,Node->second.Interior->Field.get())
            : nullptr;
        Inputs.emplace(P->Identity,R::Traffic::FInput{Terrain->second.Terrain,P,std::move(Base),Component.Anchor,Objective.Policy});
        for (const auto& Dependency : P->Dependencies) Self(Self,Dependency);
    };
    for (const auto& [Index,Node] : Objective.Nodes)
        if (Node.Interior && Objective.NeedsInterior(Index)) Add(Add,Node.Publication);
    return Inputs;
}
}

void FFlowNavigationHierarchicalManager::ObserveMovingBodies(FGuid Guid,
    TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta)
{
    check(IsInGameThread());
    if (Impl->Stopping || Impl->Domains.empty() || !(Delta > 0.)) return;
#if WITH_DEV_AUTOMATION_TESTS
    static const bool bControl = FParse::Param(FCommandLine::Get(),TEXT("FlowTrafficControl"));
    if (bControl) return;
#endif
    const bool HasTransit = std::any_of(Bodies.begin(),Bodies.end(),R::Traffic::OccupiesTrafficSpace);
    for (const auto& [Key,Domain] : Impl->Domains)
    {
        if (Domain->DomainGuid != Guid || !Domain->Gate->Current.load()) continue;
        Domain->TrafficObservedEpoch = Impl->WorldTickEpoch;
        Domain->UntilTrafficObservation -= Delta;
        if (!HasTransit)
        {
            if (!Domain->Observation) continue;
            Domain->Observation.reset();
            Domain->UntilTrafficObservation = 0.;
        }
        else if (Domain->UntilTrafficObservation <= 0.)
        {
            Domain->UntilTrafficObservation = .4;
            Domain->Observation = MeasureTraffic(*Domain,Impl->Ledger,Bodies,Delta);
        }
        else if (!Domain->NewTrafficDemand) continue;
        Domain->NewTrafficDemand = false;
        const auto Seen = Domain->Observation;
        // An ordinary refresh leaves a slot for a newly issued player's order. A hundred
        // independent goals share this observation and the existing per-world worker limit.
        const size_t RefreshLimit = FMath::Max(1u,Impl->Admission.GetHierarchyLimit());
        size_t Active = Impl->RetiredTraffic.size();
        std::vector<FObjective*> Ready;
        for (const auto& Entry : Impl->Objectives)
        {
            auto& O = *Entry.second;
            if (O.Traffic.Work.IsValid()) ++Active;
            if (O.Domain != Domain || !O.Policy || !Impl->Live(Entry.second)) continue;
            if (!Seen) { if (O.Traffic.Clear()) Impl->TrafficChanged(O); continue; }
            if (O.Traffic.NeedsObservation(Seen->Revision)) Ready.push_back(&O);
        }
        if (!Seen || Ready.empty()) continue;
        std::sort(Ready.begin(),Ready.end(),[](const auto* A,const auto* B)
        {
            if (A->Traffic.FirstDemandReady != B->Traffic.FirstDemandReady) return A->Traffic.FirstDemandReady;
            if (A->Traffic.LastObservation != B->Traffic.LastObservation) return A->Traffic.LastObservation < B->Traffic.LastObservation;
            return A->Identity < B->Identity;
        });
        for (auto* O : Ready)
        {
            auto& Traffic = O->Traffic;
            if (!Traffic.HasWorkerSlot(Active,RefreshLimit))
            { Domain->NewTrafficDemand = true; break; }
            auto Inputs = CollectTrafficInputs(*O,Seen->Motion);
            Traffic.LastObservation = Seen->Revision;
            if (Inputs.empty()) { if (Traffic.Clear()) Impl->TrafficChanged(*O); continue; }
            auto Scratch = MakeUnique<C::FAccountedOwner>(Impl->Ledger,C::EMemoryCategory::InFlight,
                TileScratchBytes + Inputs.size() * 4096ull * 96ull);
            if (!Scratch->IsValid()) { if (Traffic.Clear()) Impl->TrafficChanged(*O); continue; }
            Traffic.Scratch = MoveTemp(Scratch);
            Traffic.FirstDemandReady = false;
            bool bPriceTraffic = true;
#if WITH_DEV_AUTOMATION_TESTS
            static const bool bUnpriced = FParse::Param(FCommandLine::Get(),TEXT("FlowTrafficUnpriced"));
            bPriceTraffic = !bUnpriced;
#endif
            ++Active;
            Traffic.Work = Async(EAsyncExecution::ThreadPool,[Seen,Inputs = std::move(Inputs),bPriceTraffic,
                DomainStop = Domain->Stop.get_token(), Stop = O->Stop.get_token()]() mutable
            {
                Seen->Prepare(DomainStop);
                return R::Traffic::Integrate(Seen->Motion,Inputs,Seen->Revision,Stop,bPriceTraffic);
            },[Signal = Impl->CompletionSignal] { Signal->Notify(); });
        }
    }
}

bool FFlowNavigationHierarchicalManager::Contains(int64 Id) const { return Impl->Bindings.contains(Id); }

EFlowNavigationChunkAdmission FFlowNavigationHierarchicalManager::CreateOrUpdate(int64 Id, int64 Revision,
    AFlowNavigationBoundsVolume& Bounds, const TArray<FVector>& Goals, FString& Error, FVector2D HalfFront)
{
    check(IsInGameThread()); Error.Reset();
    const auto WaitForBudget = [&]
    {
        // Failed admission must not leave unused partially inserted metadata
        // that a later tick releases and mistakes for external capacity progress.
        Impl->RetireUnused(); ++Impl->Measurements.BudgetWaitTransitions;
        return EFlowNavigationChunkAdmission::WaitingForBudget;
    };
    // Retargeting is a semantic invalidation even when the candidate later
    // fails validation or admission. Other bindings sharing the old objective
    // remain valid. This binding can never fall back to its old guidance.
    if (const auto Old = Impl->Bindings.find(Id); Old != Impl->Bindings.end())
    {
        Old->second.Gate->Current.store(false); Old->second.Read.Reset();
        Old->second.Objective.reset(); Old->second.ClearFollowers(); Old->second.Demands.clear(); Old->second.Regions.clear(); Old->second.DemandOwner.Reset();
        Old->second.State = EFlowNavigationRequestState::InvalidGoal;
        Old->second.Status = TEXT("Request replacement unavailable"); Impl->InputsChanged();
    }
    auto* M = Bounds.GetChunkManifest();
    if (Goals.Num() > InputLimits::MaximumGoalPositions
        || (!Impl->Bindings.contains(Id) && Impl->Bindings.size() >= InputLimits::MaximumRequestRecords))
    { Error = TEXT("Chunk navigation supports at most 64 goal positions per request and 256 request records per world"); return EFlowNavigationChunkAdmission::Invalid; }
    if (IsValid(M) && (M->BuildKey.Len() > InputLimits::MaximumIdentityStringCharacters
        || M->ProfilePath.Len() > InputLimits::MaximumIdentityStringCharacters))
    { Error = TEXT("Chunk build identity and profile path must each contain at most 1024 characters"); return EFlowNavigationChunkAdmission::Invalid; }
    if (IsValid(M) && M->TopologyHash.Len() != 40)
    { Error = TEXT("Hierarchical topology identity must be a 40-character SHA-1 digest"); return EFlowNavigationChunkAdmission::Invalid; }
    if (Impl->Stopping || !IsValid(M) || !M->bCurrent || M->HierarchyVersion != H::ModelVersion
        || Goals.IsEmpty() || !ValidateFlowNavigationManifest(*M, Error, false))
    { if (Error.IsEmpty()) Error = TEXT("A current hierarchical manifest and goal cells are required"); return EFlowNavigationChunkAdmission::Invalid; }
    const R::FGeometry Geometry{M->GridOriginCm, M->CellSizeCm, M->MinGlobalCellX,
        M->MinGlobalCellY, M->CellCountX, M->CellCountY};
    // TActorIterator builds an inventory internally. Read the existing level
    // arrays instead, validating a fixed stack inventory before any input copy.
    std::array<const AFlowNavigationInfluence*, InputLimits::MaximumAppliedInfluences> AppliedActors{};
    size_t AppliedCount = 0;
    if (const UWorld* World = Impl->Owner.GetWorld()) for (const ULevel* Level : World->GetLevels())
        if (Level && UE::FlowNavigation::ChunkInputLimits::IsActiveInfluenceLevel(*Level)) for (const auto& Actor : Level->Actors)
        {
            const auto* Influence = Cast<AFlowNavigationInfluence>(Actor.Get());
            if (!IsValid(Influence) || Influence->IsActorBeingDestroyed()) continue;
            const auto* Applied = Influence->GetApplied();
            if (!Applied || !Applied->bEnabled || Applied->Domain != &Bounds) continue;
            if (AppliedCount == AppliedActors.size())
            { Error = TEXT("A chunk domain supports at most 128 enabled applied influences"); return EFlowNavigationChunkAdmission::Invalid; }
            if (Applied->Corners.Num() != 4)
            { Error = TEXT("An applied chunk influence must have exactly four footprint corners"); return EFlowNavigationChunkAdmission::Invalid; }
            AppliedActors[AppliedCount++] = Influence;
        }
    std::vector<FGoalCell> CanonicalGoals;
    CanonicalGoals.reserve(Goals.Num());
    for (const FVector& Goal : Goals)
    {
        H::FTileKey Tile; uint16 Cell;
        if (!Geometry.Address(Goal, Tile, Cell)) { Error = TEXT("Goal outside hierarchical coverage"); return EFlowNavigationChunkAdmission::Invalid; }
        CanonicalGoals.push_back({Tile, Cell});
    }
    if (!HalfFront.IsNearlyZero() && Goals.Num() == 1)
    {
        UE::FlowNavigation::VisitGoalFront(Goals[0], HalfFront, Geometry.CellSize, [&](FVector, FVector Next)
        {
            H::FTileKey Tile;
            uint16 Cell;
            if (!Geometry.Address(Next, Tile, Cell)) return false;
            CanonicalGoals.push_back({Tile, Cell});
            return true;
        });
    }
    std::sort(CanonicalGoals.begin(), CanonicalGoals.end());
    CanonicalGoals.erase(std::unique(CanonicalGoals.begin(), CanonicalGoals.end()), CanonicalGoals.end());
    std::vector<FInfluence> Influences;
    Influences.reserve(AppliedCount);
    for (size_t Index = 0; Index < AppliedCount; ++Index)
    {
        const auto* Influence = AppliedActors[Index]; const auto* Applied = Influence->GetApplied();
        FInfluence I; I.Guid = Influence->GetInfluenceGuid(); I.Cost = Applied->Cost;
        I.Hard = Applied->Mode == EFlowNavigationInfluenceMode::NavigationExclusion;
        I.Corners.reserve(4);
        for (const FVector P : Applied->Corners) { I.Corners.push_back(P); I.Bounds += P; }
        Influences.push_back(std::move(I));
    }
    std::sort(Influences.begin(), Influences.end(), [](const auto& A, const auto& B) { return A.Guid < B.Guid; });
    FString Key = M->DomainGuid.ToString() + TEXT(":") + M->GridGeneration.ToString() + TEXT(":")
        + M->SourceGeneration.ToString() + TEXT(":") + M->TopologyHash + TEXT(":") + M->BuildKey
        + TEXT(":") + M->ProfilePath + TEXT(":") + RealKey(M->ProfileSnapshot.RadiusCm)
        + RealKey(M->ProfileSnapshot.HeightCm) + RealKey(M->ProfileSnapshot.MaxSlopeDegrees) + RealKey(M->CellSizeCm);
    Key.Reserve(Key.Len() + int32(AppliedCount) * 192);
    for (const auto& I : Influences)
    {
        Key += TEXT(":") + I.Guid.ToString() + RealKey(I.Cost) + (I.Hard ? TEXT("H") : TEXT("S"));
        for (const auto& P : I.Corners) Key += RealKey(P.X) + RealKey(P.Y);
    }
    std::shared_ptr<FDomain> Domain;
    if (const auto Existing = Impl->Domains.find(Key); Existing != Impl->Domains.end() && Impl->Current(*Existing->second))
        Domain = Existing->second;
    else
    {
        uint64 InfluenceBytes = Influences.capacity() * sizeof(FInfluence);
        for (const auto& Influence : Influences) InfluenceBytes += Influence.Corners.capacity() * sizeof(FVector);
        uint64 ReferenceDynamicBytes = M->CoarseTopology.ToSoftObjectPath().GetSubPathUtf8String().GetAllocatedSize()
            + M->TopologyHash.GetAllocatedSize();
        for (const auto& Ref : M->Chunks)
            ReferenceDynamicBytes += Ref.ContentHash.GetAllocatedSize() + Ref.TopologyHash.GetAllocatedSize()
                + Ref.Chunk.ToSoftObjectPath().GetSubPathUtf8String().GetAllocatedSize();
        const uint64 MetadataBytes = MetadataAllowance + uint64(M->Chunks.Num()) * 2048ull
            + 2ull * Key.GetAllocatedSize() + InfluenceBytes
            + M->ProfilePath.GetAllocatedSize() + M->BuildKey.GetAllocatedSize() + ReferenceDynamicBytes;
        auto Metadata = Impl->Reserve(C::EMemoryCategory::Metadata, MetadataBytes);
        if (!Metadata) { Error = TEXT("Insufficient budget for hierarchical manifest metadata"); return WaitForBudget(); }
        Domain = std::make_shared<FDomain>(); Domain->Key = Key; Domain->Bounds = &Bounds; Domain->Manifest = M;
        Domain->DomainGuid = M->DomainGuid; Domain->GridGeneration = M->GridGeneration; Domain->SourceGeneration = M->SourceGeneration;
        Domain->Identity = NewIdentity(); Domain->GridIdentity = NewIdentity(); Domain->InfluenceIdentity = NewIdentity();
        Domain->Geometry = Geometry; Domain->Profile = M->ProfileSnapshot; Domain->ProfilePath = M->ProfilePath;
        Domain->BuildKey = M->BuildKey; Domain->GraphHash = M->TopologyHash; Domain->GraphPath = M->CoarseTopology.ToSoftObjectPath();
        Domain->GraphPayloadBytes = M->TopologyPayloadBytes; Domain->Influences = std::move(Influences); Domain->MetadataOwner = MoveTemp(Metadata);
        int64 PackedOffset=0;
        // An unsaved editor bake and a PIE duplicate have ordinary retained chunk assets.
        // Persisted non-inline editor bytes use the engine package-resource I/O backend.
        const auto& Pack = M->PackedTileBytes;
        const bool UsePacked = M->HasPersistentPackedTiles() || (M->HasPackedTiles() && FPlatformProperties::RequiresCookedData());
        if (UsePacked && (!Pack.CanLoadFromDisk() || Pack.IsBulkDataLoaded() || Pack.IsInlined() || Pack.IsStoredCompressedOnDisk()))
        {
            Error = TEXT("Persisted terrain range is missing or cannot be streamed");
            return EFlowNavigationChunkAdmission::Invalid;
        }
        for (const auto& Ref : M->Chunks)
        {
            FReference P{PlainTile(Ref.Tile), uint16(Ref.LocalMinX), uint16(Ref.LocalMinY), uint16(Ref.ValidWidth), uint16(Ref.ValidHeight),
                Ref.TerrainRevision, Ref.TerrainPayloadBytes, Ref.TopologyPayloadBytes, Ref.ContentHash, Ref.TopologyHash, Ref.Chunk.ToSoftObjectPath()};
            if (UsePacked)
            {
                P.PackedOffset=PackedOffset; P.PackedIndex=int32(&Ref-M->Chunks.GetData());
                PackedOffset+=AFlowNavigationChunkManifest::PackedHeaderBytes+Ref.TerrainPayloadBytes+Ref.TopologyPayloadBytes;
            }
            FTileEntry E; E.Reference = P; Domain->Tiles.emplace(P.Tile, std::move(E));
            const FVector Min = Geometry.TileOrigin(P.Tile);
            for (const auto& I : Domain->Influences)
                if (I.Bounds.Min.X <= Min.X + 64 * Geometry.CellSize && I.Bounds.Max.X >= Min.X
                    && I.Bounds.Min.Y <= Min.Y + 64 * Geometry.CellSize && I.Bounds.Max.Y >= Min.Y)
                { Domain->InfluenceTiles.insert(P.Tile); Domain->PendingSummaries.insert(P.Tile); break; }
        }
        if (UsePacked && (PackedOffset!=M->PackedTileBytes.GetBulkDataSize() || PackedOffset>512ll*1024*1024))
        { Error=TEXT("Invalid or unexpectedly inline packed terrain"); return EFlowNavigationChunkAdmission::Invalid; }
        Domain->PackedExpectedBytes=PackedOffset;
        // A stamp creates a new route generation. Carry over byte-identical base data
        // only where neither generation applied a stamp. Workers keep independent route state.
        for (const auto& Entry : Impl->Domains)
        {
            const auto& Old = *Entry.second;
            if (Old.Manifest != M || !Old.PreparedGraph || Old.Failed || Old.DomainGuid != Domain->DomainGuid
                || Old.GridGeneration != Domain->GridGeneration || Old.SourceGeneration != Domain->SourceGeneration
                || Old.GraphPath != Domain->GraphPath || Old.GraphHash != Domain->GraphHash || Old.BuildKey != Domain->BuildKey
                || Old.ProfilePath != Domain->ProfilePath || Old.Geometry.CellSize != Geometry.CellSize
                || Old.Geometry.Origin != Geometry.Origin || Old.Geometry.MinX != Geometry.MinX || Old.Geometry.MinY != Geometry.MinY
                || Old.Geometry.CountX != Geometry.CountX || Old.Geometry.CountY != Geometry.CountY
                || Old.Profile.MaxSlopeDegrees != Domain->Profile.MaxSlopeDegrees || Old.Profile.RadiusCm != Domain->Profile.RadiusCm
                || Old.Profile.HeightCm != Domain->Profile.HeightCm) continue;
            Domain->PreparedGraph = Old.PreparedGraph;
            Domain->PreparedGraphOwner = Old.PreparedGraphOwner;
            if (Domain->Influences.empty()) Domain->Graph = Domain->PreparedGraph;
            for (auto& [Tile, NewEntry] : Domain->Tiles)
            {
                if (Old.InfluenceTiles.contains(Tile) || Domain->InfluenceTiles.contains(Tile)) continue;
                const auto Cached = Old.Tiles.find(Tile);
                if (Cached == Old.Tiles.end() || !Cached->second.Terrain) continue;
                const auto& Prev = Cached->second;
                const auto& A = Prev.Reference;
                auto& B = NewEntry.Reference;
                if (A.Path != B.Path || A.Revision != B.Revision || A.TerrainHash != B.TerrainHash || A.TopologyHash != B.TopologyHash
                    || A.MinX != B.MinX || A.MinY != B.MinY || A.Width != B.Width || A.Height != B.Height) continue;
                B.Identity = A.Identity;
                NewEntry.Terrain = Prev.Terrain;
                NewEntry.TerrainOwner = Prev.TerrainOwner;
                NewEntry.PortableInputOwner = Prev.PortableInputOwner;
                NewEntry.LastUse = Prev.LastUse;
            }
            break;
        }
        Impl->Domains[Key] = Domain;
    }
    FString ObjectiveKey = Key + TEXT(":goals:");
    ObjectiveKey.Reserve(ObjectiveKey.Len() + int32(CanonicalGoals.size()) * 48);
    for (const auto& G : CanonicalGoals) ObjectiveKey += FString::Printf(TEXT("%lld,%lld,%u;"), G.Tile.X, G.Tile.Y, uint32(G.Cell));
    if (!HalfFront.IsNearlyZero())
        ObjectiveKey += TEXT(":front:") + RealKey(Goals[0].X) + RealKey(Goals[0].Y) + RealKey(HalfFront.X) + RealKey(HalfFront.Y);
    std::shared_ptr<FObjective> Objective;
    if (const auto Existing = Impl->Objectives.find(ObjectiveKey);
        Existing != Impl->Objectives.end() && Existing->second->Gate->Current.load()) Objective = Existing->second;
    else
    {
        if (Impl->Objectives.size() >= 1024) { Error = TEXT("Hierarchical objective count exceeds the bounded runtime limit"); return EFlowNavigationChunkAdmission::Invalid; }
        auto Metadata = Impl->Reserve(C::EMemoryCategory::Metadata, MetadataAllowance + 2ull * ObjectiveKey.GetAllocatedSize()
            + CanonicalGoals.capacity() * sizeof(FGoalCell));
        if (!Metadata) { Error = TEXT("Insufficient budget for objective metadata"); return WaitForBudget(); }
        Objective = std::make_shared<FObjective>(); Objective->Identity = NewIdentity(); Objective->Key = ObjectiveKey;
        Objective->RequestedAt = FPlatformTime::Seconds();
        Objective->Center = Goals[0];
        Objective->HalfFront = HalfFront;
        Objective->Domain = Domain; Objective->Goals = std::move(CanonicalGoals); Objective->MetadataOwner = MoveTemp(Metadata);
        Objective->DemandOwner = Impl->Reserve(C::EMemoryCategory::Metadata, Domain->Tiles.size() * 64 + 1024);
        if (!Objective->DemandOwner) { Error = TEXT("Insufficient budget for objective residency metadata"); return WaitForBudget(); }
        Impl->Objectives[ObjectiveKey] = Objective;
    }
    auto BindingOwner = Impl->Reserve(C::EMemoryCategory::Metadata, MetadataAllowance);
    if (!BindingOwner) { Error = TEXT("Insufficient budget for request binding"); return WaitForBudget(); }
    if (const auto Old = Impl->Bindings.find(Id); Old != Impl->Bindings.end()) Old->second.Gate->Current.store(false);
    FBinding Binding; Binding.Id = Id; Binding.Revision = Revision; Binding.Generation = NewIdentity();
    Binding.Geometry = Geometry; Binding.Objective = Objective; Binding.MetadataOwner = MoveTemp(BindingOwner);
    Impl->Bindings.insert_or_assign(Id, std::move(Binding)); ++Impl->Measurements.ObjectiveRequests;
    Impl->Measure(TEXT("objective_binding_requested"), Domain->Identity, Objective->Identity);
    // Input can arrive just after the world tick. Start the immutable goal job in an
    // idle existing slot as soon as its graph and goal terrain are already available.
    // Unready orders still use the ordinary deferred loading and publication path.
    if (!Objective->Policy && !Objective->Building && Domain->Graph && HasWorkerCapacity())
    {
        const auto Slot = std::find_if(Impl->CoarseJobs.begin(), Impl->CoarseJobs.end(),
            [](const auto& Job) { return !Job; });
        if (Slot != Impl->CoarseJobs.end()) *Slot = Impl->StartReadyPolicy(Objective);
    }
    Impl->InputsChanged();
    // A gameplay order can arrive after this world's tick. Start its pending
    // policy work at the next owner-thread task opportunity.
    Impl->CompletionSignal->Attach(Impl->Owner.GetWorld());
    Impl->CompletionSignal->Notify();
    return EFlowNavigationChunkAdmission::Accepted;
}

void FFlowNavigationHierarchicalManager::FImpl::LoadGraph(
    const std::shared_ptr<FDomain>& D, const TWeakPtr<FFlowNavigationHierarchicalManager>& Weak)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_LoadGraph);
    if (ActiveLoads >= MaximumAssetReads || D->GraphLoading || D->PreparedGraph || D->LoadedGraph || D->Failed
        || D->GraphBuilding || !Current(*D)) return;
    if (D->GraphPayloadBytes <= 0 || D->GraphPayloadBytes > int64(H::FLimits{}.MaximumSerializedBytes))
    { D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = TEXT("Invalid declared coarse payload size"); Change(); return; }
    const uint64 Bytes = uint64(D->GraphPayloadBytes) * 8 + TileScratchBytes * 4;
    auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
    BudgetWait(D->WaitingBudget, !Reservation);
    if (!Reservation) return;
    D->GraphReservedBytes = Bytes;
    D->GraphTicket = Assets->Begin(D->GraphPath, MoveTemp(Reservation), Bytes);
    D->GraphLoading = true; ++ActiveLoads; D->GraphRequestedAt = FPlatformTime::Seconds();
    ++Measurements.GraphLoadRequests; D->GraphAssetWasResident = D->GraphPath.ResolveObject() != nullptr;
    const auto Tracker = Assets; const auto Ticket = D->GraphTicket;
    D->GraphHandle = UAssetManager::GetStreamableManager().RequestAsyncLoad(D->GraphPath,
        FStreamableDelegate::CreateLambda([Weak, D, Tracker, Ticket]
    {
        auto* Object = D->GraphPath.ResolveObject(); uint64 Remaining = 0;
        const bool InAllowance = Tracker->Finish(Ticket, Object, Remaining);
        Tracker->Released(Ticket);
        const auto Self = Weak.Pin(); if (!Self || Self->Impl->Stopping) return;
        auto& S = *Self->Impl; if (!D->GraphLoading) return; --S.ActiveLoads; D->GraphLoading = false;
        D->GraphTicket.reset();
        S.Measure(D->GraphAssetWasResident ? TEXT("graph_asset_resident_completed") : TEXT("graph_asset_load_completed"), D->Identity, 0, {},
            1000 * (FPlatformTime::Seconds() - D->GraphRequestedAt), 0, AssetBytes(Object));
        if (!S.Current(*D)) { D->GraphHandle.Reset(); return; }
        auto* Asset = Cast<UFlowNavigationCoarseTopologyData>(Object);
        FString HeaderError; const auto* Manifest = D->Manifest.Get();
        if (!InAllowance || !Asset || !Manifest || !ValidateFlowNavigationCoarseTopologyReference(*Manifest, *Asset, HeaderError, false))
        {
            D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop();
            D->Error = !InAllowance ? TEXT("Coarse asset exceeds its entire declared admission allowance. Actual excess is reported until GC")
                : HeaderError.IsEmpty() ? TEXT("Coarse asset header disagrees with current manifest") : HeaderError;
            D->GraphHandle.Reset(); S.Change(); return;
        }
        auto Loaded = std::make_unique<FLoaded>(); Loaded->Graph = true; Loaded->ReservedBytes = Remaining;
        Loaded->Reservation = MakeUnique<C::FAccountedOwner>(S.Ledger, C::EMemoryCategory::InFlight, Remaining);
        check(Loaded->Reservation->IsValid()); Loaded->Topology = Asset->TopologyBytes;
        D->LoadedGraph = std::move(Loaded); D->GraphHandle.Reset(); S.InputsChanged(); S.CompletionSignal->Notify();
    }));
    if (!D->GraphHandle)
    {
        --ActiveLoads; D->GraphLoading = false; Tracker->Released(Ticket); D->GraphTicket.reset();
        D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = TEXT("Could not schedule coarse asset load"); Change();
    }
}

void FFlowNavigationHierarchicalManager::FImpl::LoadTile(const std::shared_ptr<FDomain>& D,
    H::FTileKey Tile, const TWeakPtr<FFlowNavigationHierarchicalManager>& Weak, const bool bDependencyOnly)
{
    const auto It = D->Tiles.find(Tile);
    if (It == D->Tiles.end() || ActiveLoads >= MaximumAssetReads) return;
    auto& T = It->second; const auto& Ref = T.Reference;
    // A pressure eviction exhausts this tile's speculative residency attempt until
    // consumers can advance. Explicit occupancy or an actual goal can promote it immediately.
    if (bDependencyOnly && T.PressureEvictionEpoch == WorldTickEpoch) return;
    if (T.Loading || T.Decoding || T.Terrain || T.Loaded || T.Failed) return;
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_LoadTile);
    if (!Current(*D)) return;
    if (Ref.TerrainBytes <= 0 || Ref.TopologyBytes <= 0 || Ref.TerrainBytes > 1024 * 1024
        || Ref.TopologyBytes > 1024 * 1024)
    { T.Failed = true; T.Error = TEXT("Invalid declared tile payload size"); Change(); return; }
    const uint64 Bytes = uint64(Ref.TerrainBytes + Ref.TopologyBytes) * 3 + TileScratchBytes;
    auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
    BudgetWait(T.WaitingBudget, !Reservation);
    if (!Reservation) return;
    if (D->Graph)
    {
        auto Metadata = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata, sizeof(FDecodeInput) + 384);
        if (Metadata->IsValid()) T.PendingDecode = std::make_shared<FDecodeInput>(MoveTemp(Metadata));
    }
    if (Ref.PackedOffset!=INDEX_NONE)
    {
        const auto* Manifest=D->Manifest.Get();
        if (!Manifest || !Manifest->Chunks.IsValidIndex(Ref.PackedIndex) || !(Manifest->Chunks[Ref.PackedIndex].Tile==UnrealTile(Tile)))
        { T.Failed=true; T.Error=TEXT("Packed tile absent in current manifest"); D->Failed=true; D->Error=T.Error; D->Gate->Current.store(false); D->Stop.request_stop(); Change(); return; }
        auto Read=MakeUnique<FPackedRead>();
        Read->Domain=D; Read->Tile=Tile; Read->ReservedBytes=Bytes; Read->Reservation=MoveTemp(Reservation);
        Read->Bytes.SetNumUninitialized(AFlowNavigationChunkManifest::PackedHeaderBytes+Ref.TerrainBytes+Ref.TopologyBytes);
        FBulkDataIORequestCallBack Complete=[Signal=CompletionSignal](bool,IBulkDataIORequest*) { Signal->Notify(); };
        Read->Request.Reset(Manifest->PackedTileBytes.CreateStreamingRequest(Ref.PackedOffset,Read->Bytes.Num(),AIOP_Normal,&Complete,Read->Bytes.GetData()));
        if (!Read->Request)
        {
            D->Failed=true; D->Gate->Current.store(false); D->Stop.request_stop();
            D->Error=TEXT("Unable to issue a requested packed terrain range"); T.Failed=true; Change(); return;
        }
        T.Loading=true; T.ReservedBytes=Bytes; T.LoadRequestedAt=FPlatformTime::Seconds(); ++ActiveLoads;
        ++Measurements.TerrainLoadRequests; PackedReads.Add(MoveTemp(Read)); return;
    }
    T.ReservedBytes = Bytes; T.LoadTicket = Assets->Begin(Ref.Path, MoveTemp(Reservation), Bytes);
    T.Loading = true; ++ActiveLoads; T.LoadRequestedAt = FPlatformTime::Seconds();
    ++Measurements.TerrainLoadRequests; T.AssetWasResident = Ref.Path.ResolveObject() != nullptr;
    const auto Tracker = Assets; const auto Ticket = T.LoadTicket;
    T.Handle = UAssetManager::GetStreamableManager().RequestAsyncLoad(Ref.Path,
        FStreamableDelegate::CreateLambda([Weak, D, Tile, Tracker, Ticket]
    {
        auto* Object = Ticket->Path.ResolveObject(); uint64 Remaining = 0;
        const bool InAllowance = Tracker->Finish(Ticket, Object, Remaining);
        Tracker->Released(Ticket);
        const auto Self = Weak.Pin(); if (!Self || Self->Impl->Stopping) return;
        auto& S = *Self->Impl;
        auto It = D->Tiles.find(Tile); if (It == D->Tiles.end()) return;
        auto& T = It->second; if (!T.Loading) return; --S.ActiveLoads; T.Loading = false; T.LoadTicket.reset();
        ++S.Measurements.TerrainAssetCompletions;
        S.Measure(T.AssetWasResident ? TEXT("terrain_asset_resident_completed") : TEXT("terrain_asset_load_completed"), D->Identity, 0, Tile,
            1000 * (FPlatformTime::Seconds() - T.LoadRequestedAt), 0, AssetBytes(Object));
        if (!S.Current(*D)) { T.RejectDeferredFields(); T.Handle.Reset(); return; }
        const auto* M = D->Manifest.Get();
        const auto* ManifestRef = M ? M->Chunks.FindByPredicate([&](const auto& X) { return X.Tile == UnrealTile(Tile); }) : nullptr;
        auto* Asset = Cast<UFlowNavigationTerrainChunk>(Object); FString HeaderError;
        if (!InAllowance || !M || !ManifestRef || !Asset || !ValidateFlowNavigationChunkReference(*M, *ManifestRef, *Asset, HeaderError, false))
        {
            T.Failed = true;
            T.Error = !InAllowance ? TEXT("Tile asset exceeds its entire declared admission allowance. Actual excess is reported until GC")
                : HeaderError.IsEmpty() ? TEXT("Tile asset header disagrees with current manifest") : HeaderError;
            D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = T.Error;
            T.RejectDeferredFields(); T.Handle.Reset(); S.Change(); return;
        }
        auto Loaded = std::make_unique<FLoaded>(); Loaded->Tile = Tile; Loaded->ReservedBytes = Remaining;
        Loaded->Reservation = MakeUnique<C::FAccountedOwner>(S.Ledger, C::EMemoryCategory::InFlight, Remaining);
        check(Loaded->Reservation->IsValid()); Loaded->Terrain = Asset->TerrainBytes; Loaded->Topology = Asset->TopologyBytes;
        T.Loaded = std::move(Loaded); T.Handle.Reset(); S.InputsChanged(); S.CompletionSignal->Notify();
    }));
    if (!T.Handle)
    {
        --ActiveLoads; T.Loading = false; Tracker->Released(Ticket); T.LoadTicket.reset();
        T.RejectDeferredFields(); T.Failed = true; T.Error = TEXT("Could not schedule tile asset load"); Change();
    }
}

void FFlowNavigationHierarchicalManager::FImpl::ReapPackedReads()
{
    for (int32 I=PackedReads.Num()-1;I>=0;--I)
    {
        auto& Read=*PackedReads[I];
        const auto D=Read.Domain.lock();
        const bool Live=D && !D->Failed && Current(*D);
        if (!Read.Request->PollCompletion())
        {
            if (!Live && !Read.Cancelled) { Read.Request->Cancel(); Read.Cancelled=true; }
            continue;
        }
        --ActiveLoads;
        if (Live)
        {
            auto& T=D->Tiles.at(Read.Tile); T.Loading=false;
            const auto& R=T.Reference;
            ++Measurements.TerrainAssetCompletions;
            Measure(TEXT("terrain_packed_range_completed"), D->Identity, 0, Read.Tile,
                1000*(FPlatformTime::Seconds()-T.LoadRequestedAt),0,Read.Bytes.Num());
            const int32 Header=AFlowNavigationChunkManifest::PackedHeaderBytes;
            uint8 Expected[AFlowNavigationChunkManifest::PackedHeaderBytes];
            const auto* CurrentManifest=D->Manifest.Get();
            const auto* Info=CurrentManifest && CurrentManifest->Chunks.IsValidIndex(R.PackedIndex)?&CurrentManifest->Chunks[R.PackedIndex]:nullptr;
            if (Info) CurrentManifest->PackedTileIdentity(*Info,Expected);
            if (!Info || !(Info->Tile==UnrealTile(Read.Tile)) || Read.Request->GetReadResults()!=Read.Bytes.GetData()
                || Read.Request->GetSize()!=Read.Bytes.Num() || FMemory::Memcmp(Expected,Read.Bytes.GetData(),Header)!=0)
            {
                D->Failed=true; D->Gate->Current.store(false); D->Stop.request_stop(); T.Failed=true;
                D->Error=TEXT("Unreadable or mismatched packed terrain range"); T.Error=D->Error;
            }
            else
            {
                auto Loaded=std::make_unique<FLoaded>(); Loaded->Tile=Read.Tile; Loaded->ReservedBytes=Read.ReservedBytes;
                Loaded->Reservation=MoveTemp(Read.Reservation);
                Loaded->Terrain.Append(Read.Bytes.GetData()+Header,int32(R.TerrainBytes));
                Loaded->Topology.Append(Read.Bytes.GetData()+Header+R.TerrainBytes,int32(R.TopologyBytes));
                T.Loaded=std::move(Loaded);
            }
            InputsChanged();
        }
        PackedReads.RemoveAtSwap(I,EAllowShrinking::No);
    }
}

namespace
{
// Construct only owned plain values from a pinned composed terrain. Dynamic
// graph anchor rows deliberately do not mutate this terrain's topology.
H::FTileInput TerrainInput(const R::FTerrain& Terrain)
{
    const auto& S = Terrain.Topology.Summary;
    H::FTileInput Input; Input.Tile = S.Tile; Input.MinX = S.MinX; Input.MinY = S.MinY;
    Input.Width = S.Width; Input.Height = S.Height; Input.CellSizeMetres = S.CellSizeMetres;
    Input.MaximumSlopeDegrees = S.MaximumSlopeDegrees;
    Input.Blocked = Terrain.Grid.blocked; Input.Slowness = Terrain.Grid.slowness;
    Input.Heights.assign(4096, 0.);
    for (uint16 Y = 0; Y < S.Height; ++Y) for (uint16 X = 0; X < S.Width; ++X)
        Input.Heights[(Y + S.MinY) * 64 + X + S.MinX]
            = (Terrain.Domain->OriginCm.Z + Terrain.Domain->GroundHeightCm[Y * S.Width + X]) / 100.;
    return Input;
}
bool HasAnchors(const H::FTileSummary& Summary, const std::vector<H::FAnchorKey>& Anchors)
{
    if (!Summary.bAnchorsPrepared) return false;
    size_t Index = 0;
    for (const auto& Component : Summary.PortalDistances) for (uint16 Cell : Component.Cells)
    {
        if (Index == Anchors.size() || Anchors[Index] != H::FAnchorKey{{Summary.Tile, Component.Component}, Cell}) return false;
        ++Index;
    }
    return Index == Anchors.size();
}
uint64 GraphWorkBytes(const FDomain& Domain)
{
    uint64 Bytes = H::OwnedBytes(*Domain.PreparedGraph);
    uint64 BorderCount = 0;
    for (const auto& S : Domain.PreparedGraph->Tiles) BorderCount += S.Borders.size();
    for (const auto& S : Domain.ReplacementSummaries)
    { Bytes += H::OwnedBytes(S.second) + 128; BorderCount += S.second.Borders.size(); }
    // Captured replacement map, merged tile vector, rebuilt graph, validation
    // regeneration, and canonical anchor planning scratch may coexist.
    return Bytes * 6 + BorderCount * 128 + TileScratchBytes * 2;
}
uint64 PolicyWorkBytes(const FDomain& Domain, const FObjective& Objective)
{
    const auto& Graph = *Domain.Graph;
    uint64 Exits = 0;
    for (const auto& W : Graph.Windows)
    {
        const auto Begin = std::lower_bound(Graph.Nodes.begin(), Graph.Nodes.end(), H::FAnchorKey{W.Key.Source, 0});
        uint64 Sources = 0;
        for (auto I = Begin; I != Graph.Nodes.end() && I->Component == W.Key.Source; ++I) ++Sources;
        for (const auto& G : Objective.Goals)
            if (G.Tile == W.Key.Source.Tile)
            {
                const auto T = Domain.Tiles.find(G.Tile);
                if (T != Domain.Tiles.end() && T->second.Terrain
                    && T->second.Terrain->Topology.ComponentByCell[G.Cell] == W.Key.Source.Anchor) ++Sources;
            }
        Exits += Sources * FMath::Min<uint64>(3, W.Crossings.size());
    }
    const uint64 RawNodes = Graph.Nodes.size() + Objective.Goals.size();
    // The pinned, validated graph has its own live owner. Per-order scratch
    // covers canonicalization and raw exit offers, the incoming border unions
    // (at most 252 cells per context), the published policy and its demand.
    const uint64 ConstructionBytes = RawNodes * 4096 + Exits * 256;
    return ConstructionBytes
        + uint64(Objective.Goals.size()) * (256 + Objective.Goals.size()) * sizeof(H::FGoalDistance) * 4
        + TileScratchBytes * 2;
}
FCoarseResult DecodeTerrain(FLoaded Loaded, FReference Ref, R::FGeometry Geometry,
    FFlowNavigationProfileValues Profile, FString BuildKey, FString CompleteKey, std::vector<FInfluence> Influences,
    std::shared_ptr<const H::FGraph> PreparedGraph, std::stop_token Stop)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_DecodeTile);
    FCoarseResult Out; Out.Kind = ECoarseKind::Tile;
    if (Stop.stop_requested()) { Out.Cancelled = true; return Out; }
    if (HashBytes(Loaded.Terrain) != Ref.TerrainHash || HashBytes(Loaded.Topology) != Ref.TopologyHash)
    { Out.Error = TEXT("Tile payload hash mismatch"); return Out; }
    auto Domain = DeserializeFlowNavigationDomain(Loaded.Terrain, Out.Error);
    if (!Domain) return Out;
    if (Domain->BuildKey != BuildKey) { Out.Error = TEXT("Prepared payload build identity mismatch"); return Out; }
    auto T = std::make_shared<R::FTerrain>();
    T->Tile = Ref.Tile; T->Geometry = Geometry; T->Domain = Domain; T->Origin = Geometry.TileOrigin(Ref.Tile);
    T->Identity = Ref.Identity; T->Revision = Ref.Revision; T->CompleteKey = MoveTemp(CompleteKey);
    if (!H::DeserializeTileTopology(Loaded.Topology, T->Topology, Out.Error)) return Out;
    if (!HV::ValidatePreparedTopology(*Domain, T->Topology, Loaded.Topology, Out.Error, Stop))
    { Out.Cancelled = Stop.stop_requested(); return Out; }
    if (!PreparedGraph) { Out.Error = TEXT("Prepared graph unavailable during tile validation"); return Out; }
    const auto Prepared = std::lower_bound(PreparedGraph->Tiles.begin(), PreparedGraph->Tiles.end(), Ref.Tile,
        [](const auto& Summary, const auto& Tile) { return Summary.Tile < Tile; });
    if (Prepared == PreparedGraph->Tiles.end() || Prepared->Tile != Ref.Tile || !HV::SameSummary(*Prepared, T->Topology.Summary))
    { Out.Error = TEXT("Prepared tile summary disagrees with its coarse graph"); return Out; }
    const auto& Summary = T->Topology.Summary;
    if (Domain->Width != Ref.Width || Domain->Height != Ref.Height || Domain->CellSizeCm != Geometry.CellSize
        || !Domain->OriginCm.Equals(T->Origin + FVector(Ref.MinX * Geometry.CellSize, Ref.MinY * Geometry.CellSize, 0), .000001)
        || Domain->Profile.RadiusCm != Profile.RadiusCm || Domain->Profile.HeightCm != Profile.HeightCm
        || Domain->Profile.MaxSlopeDegrees != Profile.MaxSlopeDegrees || Summary.Tile != Ref.Tile
        || Summary.MinX != Ref.MinX || Summary.MinY != Ref.MinY || Summary.Width != Ref.Width || Summary.Height != Ref.Height
        || Summary.CellSizeMetres != Geometry.CellSize / 100. || Summary.MaximumSlopeDegrees != Profile.MaxSlopeDegrees)
    { Out.Error = TEXT("Decoded tile dimensions/profile disagree with generation"); return Out; }
    T->Grid.geometry = {64, 64, Geometry.CellSize / 100., {0, 0}};
    T->Grid.identity = {Ref.Identity, Ref.Revision};
    T->Grid.blocked.assign(4096, 1); T->Grid.slowness.assign(4096, 1.);
    H::FTileInput Input; Input.Tile = Ref.Tile; Input.MinX = Ref.MinX; Input.MinY = Ref.MinY;
    Input.Width = Ref.Width; Input.Height = Ref.Height; Input.CellSizeMetres = Geometry.CellSize / 100.;
    Input.MaximumSlopeDegrees = Profile.MaxSlopeDegrees; Input.Heights.assign(4096, 0.);
    for (uint16 Y = 0; Y < Ref.Height; ++Y) for (uint16 X = 0; X < Ref.Width; ++X)
    {
        const uint16 Full = uint16((Y + Ref.MinY) * 64 + X + Ref.MinX); const int32 Local = Y * Ref.Width + X;
        T->Grid.blocked[Full] = Domain->Blocked[Local];
        Input.Heights[Full] = (Domain->OriginCm.Z + Domain->GroundHeightCm[Local]) / 100.;
        if ((T->Topology.ComponentByCell[Full] == H::NoCell) != bool(Domain->Blocked[Local]))
        { Out.Error = TEXT("Persisted tile topology disagrees with prepared occupancy"); return Out; }
    }
    if (!Influences.empty())
    {
        fn::InfluenceSnapshot Base; Base.geometry = T->Grid.geometry; Base.identity = T->Grid.identity;
        Base.blocked = T->Grid.blocked; Base.slowness = T->Grid.slowness;
        auto Composer = fn::InfluenceComposer::create(std::move(Base));
        if (!Composer.ok()) { Out.Error = TEXT("Influence input unavailable"); return Out; }
        std::vector<fn::InfluenceEdit> Edits;
        for (const auto& I : Influences)
        {
            fn::ConvexPolygon P;
            for (const auto V : I.Corners) P.vertices.push_back({(V.X - T->Origin.X) / 100., (V.Y - T->Origin.Y) / 100.});
            fn::Influence Value; Value.shape = std::move(P); Value.hard = I.Hard; Value.delta_slowness = I.Hard ? 0 : I.Cost;
            Edits.push_back({uint64(Edits.size()) + 1, std::move(Value)});
        }
        const auto Applied = Composer.composer->apply(Edits);
        if (!Applied.ok()) { Out.Error = UTF8_TO_TCHAR(Applied.error.message.c_str()); return Out; }
        const auto Snapshot = Composer.composer->snapshot(); T->Grid.blocked = Snapshot->blocked; T->Grid.slowness = Snapshot->slowness;
        Input.Blocked = T->Grid.blocked; Input.Slowness = T->Grid.slowness;
        const auto Built = H::BuildTile(Input, T->Topology, Stop);
        if (!Built) { Out.Cancelled = Built.bCancelled; Out.Error = UTF8_TO_TCHAR(Built.Error.c_str()); return Out; }
        // Public spawn pins must expose the composed hard exclusions too. This
        // private runtime copy never replaces or serializes the prepared asset.
        auto ComposedDomain = MakeShared<FFlowNavigationPreparedDomain>(*Domain);
        for (uint16 Y = 0; Y < Ref.Height; ++Y) for (uint16 X = 0; X < Ref.Width; ++X)
        {
            const int32 Local = Y * Ref.Width + X; const uint16 Full = uint16((Y + Ref.MinY) * 64 + X + Ref.MinX);
            if (T->Grid.blocked[Full] && !ComposedDomain->Blocked[Local])
            { ComposedDomain->Blocked[Local] = 1; ComposedDomain->Reasons[Local] = uint8(EFlowNavigationCellReason::NavigationExclusion); }
        }
        T->Domain = MoveTemp(ComposedDomain);
    }
    if (Stop.stop_requested()) { Out.Cancelled = true; return Out; }
    Out.Terrain = std::move(T); Out.Ok = true; return Out;
}
}

std::unique_ptr<FCoarseJob> FFlowNavigationHierarchicalManager::FImpl::StartCoarse()
{
    std::unique_ptr<FCoarseJob> Coarse;
    for (auto& Pair : Domains)
    {
        const auto D = Pair.second;
        if (!Current(*D) || D->Failed) continue;
        if (D->LoadedGraph)
        {
            auto Loaded = std::move(D->LoadedGraph); Coarse = std::make_unique<FCoarseJob>();
            Coarse->Kind = ECoarseKind::Graph; Coarse->Domain = D; Coarse->Reservation = MoveTemp(Loaded->Reservation); Coarse->ReservedBytes = Loaded->ReservedBytes;
            D->GraphBuilding = true;
            std::vector<HV::FTileReferenceShape> Shapes;
            Shapes.reserve(D->Tiles.size());
            for (const auto& Tile : D->Tiles) { const auto& ShapeRef = Tile.second.Reference;
                Shapes.push_back({Tile.first, ShapeRef.MinX, ShapeRef.MinY, ShapeRef.Width, ShapeRef.Height}); }
            Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker, [Bytes = MoveTemp(Loaded->Topology), Hash = D->GraphHash,
                Shapes = std::move(Shapes), Spacing = D->Geometry.CellSize / 100., Slope = D->Profile.MaxSlopeDegrees,
                Stop = D->Stop.get_token()]() mutable
            {
                FCoarseResult Out; Out.Kind = ECoarseKind::Graph;
                TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_DecodeGraph);
                if (Stop.stop_requested()) { Out.Cancelled = true; return Out; }
                if (HashBytes(Bytes) != Hash) { Out.Error = TEXT("Coarse topology hash mismatch"); return Out; }
                std::shared_ptr<const H::FPublishedGraph> Graph;
                const auto Decoded = H::FPublishedGraph::Decode({Bytes.GetData(), size_t(Bytes.Num())}, Graph);
                if (!Decoded) { Out.Error = UTF8_TO_TCHAR(Decoded.Error.c_str()); return Out; }
                if (!HV::ValidateGraphReferences(*Graph, Shapes, Spacing, Slope, Out.Error)) return Out;
                if (Stop.stop_requested()) { Out.Cancelled = true; return Out; }
                Out.Graph = std::move(Graph); Out.Ok = true; return Out;
            }); return Coarse;
        }
        if (D->PreparedGraph)
        {
            const auto Ready = [](const auto& Pair) { return bool(Pair.second.Loaded); };
            auto First = std::find_if(D->Tiles.begin(), D->Tiles.end(), Ready);
            if (First != D->Tiles.end())
            {
                const auto TakeDecode = [&](H::FTileKey Tile, FTileEntry& T, FCoarseJob& Job) -> TUniqueFunction<FCoarseResult()>
                {
                    auto Loaded = std::move(T.Loaded);
                    Job.Kind = ECoarseKind::Tile; Job.Domain = D; Job.Tile = Tile;
                    Job.Reservation = MoveTemp(Loaded->Reservation); Job.ReservedBytes = Loaded->ReservedBytes; T.Decoding = true;
                    const auto Input = T.PendingDecode; Job.Decode = Input;
                    if (Input) Input->ProvisionalCharge = Job.Reservation->Lease();
                    FString Complete = D->Key + FString::Printf(TEXT(":tile:%lld,%lld:%llu:"), T.Reference.Tile.X, T.Reference.Tile.Y, T.Reference.Revision)
                        + T.Reference.TerrainHash + TEXT(":") + T.Reference.TopologyHash;
                    return [Input, Loaded = std::move(Loaded), Ref = T.Reference, Geometry = D->Geometry, Profile = D->Profile,
                         BuildKey = FString::Printf(TEXT("%s|tile:%lld,%lld|generation:%s"), *D->BuildKey,
                             T.Reference.Tile.X, T.Reference.Tile.Y, *D->SourceGeneration.ToString(EGuidFormats::Digits)),
                         Complete = MoveTemp(Complete), Influences = D->InfluenceTiles.contains(Tile) ? D->Influences : std::vector<FInfluence>{}, PreparedGraph = D->PreparedGraph, Stop = D->Stop.get_token()]() mutable
                    {
                        FCoarseResult Result;
                        ON_SCOPE_EXIT { if (Input) Input->Complete(Result.Ok ? Result.Terrain : nullptr); };
                        try { Result = DecodeTerrain(std::move(*Loaded), Ref, Geometry, Profile, MoveTemp(BuildKey), MoveTemp(Complete), std::move(Influences), PreparedGraph, Stop); }
                        catch (...) { Result.Error = TEXT("Terrain decode failed"); }
                        // Signal before returning/moving Result. Scope exit covers exceptional exits.
                        if (Input) Input->Complete(Result.Ok ? Result.Terrain : nullptr);
                        return Result;
                    };
                };
                Coarse = std::make_unique<FCoarseJob>();
                auto Decode = TakeDecode(First->first, First->second, *Coarse);
                TUniqueFunction<FCoarseResult()> NextDecode;
                // The second tile already owns its own read, decode scratch, admission,
                // closure and commit. It executes serially on this same decoder lane.
                // All other idle lanes receive work before pairing is necessary.
                const size_t Available = std::count_if(CoarseJobs.begin(), CoarseJobs.end(),
                    [](const auto& J) { return !J; });
                const auto Rest = std::next(First);
                if (std::count_if(Rest, D->Tiles.end(), Ready) >= Available)
                {
                    auto Second = std::find_if(Rest, D->Tiles.end(), Ready);
                    Coarse->SecondTile = std::make_unique<FCoarseJob>();
                    NextDecode = TakeDecode(Second->first, Second->second, *Coarse->SecondTile);
                }
                Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker,
                    [Decode = MoveTemp(Decode), NextDecode = MoveTemp(NextDecode)]() mutable
                {
                    auto FirstResult = Decode();
                    if (NextDecode) FirstResult.SecondTile = std::make_unique<FCoarseResult>(NextDecode());
                    return FirstResult;
                });
                return Coarse;
            }
        }
        if (D->PreparedGraph && !D->Graph && D->PendingSummaries.empty() && !D->GraphBuilding)
        {
            if (!D->AnchorsPlanned)
            {
                const uint64 Bytes = GraphWorkBytes(*D);
                auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
                BudgetWait(D->WaitingBudget, !Reservation); if (!Reservation) continue;
                Coarse = std::make_unique<FCoarseJob>(); Coarse->Kind = ECoarseKind::SelectAnchors; Coarse->Domain = D;
                Coarse->Reservation = MoveTemp(Reservation); Coarse->ReservedBytes = Bytes; D->GraphBuilding = true;
                Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker,
                    [Prepared = D->PreparedGraph, Replacements = D->ReplacementSummaries, Stop = D->Stop.get_token()]() mutable
                {
                    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_SelectAnchors);
                    FCoarseResult Out; Out.Kind = ECoarseKind::SelectAnchors;
                    auto Tiles = Prepared->Tiles;
                    for (auto& Tile : Tiles) if (const auto It = Replacements.find(Tile.Tile); It != Replacements.end()) Tile = It->second;
                    std::vector<H::FTileAnchorSet> Selected;
                    const auto Built = H::SelectPortalAnchors(Tiles, Selected, {}, Stop);
                    if (!Built) { Out.Error = UTF8_TO_TCHAR(Built.Error.c_str()); Out.Cancelled = Built.bCancelled; return Out; }
                    for (auto& Set : Selected)
                    {
                        const auto Tile = std::lower_bound(Tiles.begin(), Tiles.end(), Set.Tile,
                            [](const auto& Summary, H::FTileKey Key) { return Summary.Tile < Key; });
                        if (Tile == Tiles.end() || Tile->Tile != Set.Tile)
                        { Out.Error = TEXT("Anchor plan names an unknown tile"); return Out; }
                        // A dirty phase-one summary always refreshes costs.
                        // Unchanged neighbors load only if their key set changed.
                        if (!HasAnchors(*Tile, Set.Anchors)) Out.AnchorSets.push_back(std::move(Set));
                    }
                    Out.Ok = true; return Out;
                }); return Coarse;
            }
            bool Pending = false;
            for (const auto& Entry : D->PendingAnchors)
            {
                Pending = true; const auto Found = D->Tiles.find(Entry.first);
                if (Found == D->Tiles.end() || Found->second.Failed)
                { D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = TEXT("Required anchor terrain unavailable"); Change(); break; }
                if (!Found->second.Terrain || Found->second.BuildingAnchors) continue;
                const uint64 Bytes = TileScratchBytes * 3 + H::FLimits{}.MaximumTileDistanceValues * sizeof(double) * 4
                    + Entry.second.capacity() * sizeof(H::FAnchorKey) * 2;
                auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
                BudgetWait(D->WaitingBudget, !Reservation); if (!Reservation) break;
                Coarse = std::make_unique<FCoarseJob>(); Coarse->Kind = ECoarseKind::AnchorTile;
                Coarse->Domain = D; Coarse->Tile = Entry.first; Coarse->Reservation = MoveTemp(Reservation);
                Coarse->ReservedBytes = Bytes; Found->second.BuildingAnchors = true;
                Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker,
                    [Terrain = Found->second.Terrain, Anchors = Entry.second, Stop = D->Stop.get_token()]() mutable
                {
                    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_BuildAnchorTile);
                    FCoarseResult Out; Out.Kind = ECoarseKind::AnchorTile;
                    H::FTileTopology Topology;
                    const auto Built = H::BuildAnchoredTile(TerrainInput(*Terrain), Anchors, Topology, {}, Stop);
                    if (!Built) { Out.Error = UTF8_TO_TCHAR(Built.Error.c_str()); Out.Cancelled = Built.bCancelled; return Out; }
                    Out.AnchorSummary = std::move(Topology.Summary); Out.Ok = true; return Out;
                }); return Coarse;
            }
            if (Pending || D->Failed) continue;
            const uint64 Bytes = GraphWorkBytes(*D);
            auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
            BudgetWait(D->WaitingBudget, !Reservation); if (!Reservation) continue;
            Coarse = std::make_unique<FCoarseJob>(); Coarse->Kind = ECoarseKind::RebuildGraph; Coarse->Domain = D;
            Coarse->Reservation = MoveTemp(Reservation); Coarse->ReservedBytes = Bytes; D->GraphBuilding = true;
            Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker,
                [Prepared = D->PreparedGraph, Replacements = D->ReplacementSummaries, Stop = D->Stop.get_token()]() mutable
            {
                FCoarseResult Out; Out.Kind = ECoarseKind::RebuildGraph;
                TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_RebuildGraph);
                auto Tiles = Prepared->Tiles;
                for (auto& Tile : Tiles) if (const auto It = Replacements.find(Tile.Tile); It != Replacements.end()) Tile = It->second;
                std::shared_ptr<const H::FPublishedGraph> Graph;
                const auto Built = H::FPublishedGraph::Build(Tiles, Graph, Stop);
                if (!Built) { Out.Error = UTF8_TO_TCHAR(Built.Error.c_str()); Out.Cancelled = Built.bCancelled; return Out; }
                Out.Graph = std::move(Graph); Out.Ok = true; return Out;
            }); return Coarse;
        }
    }
    for (const auto& Pair : Objectives)
        if (auto Job = StartReadyPolicy(Pair.second)) return Job;
    return nullptr;
}

namespace
{
// Every directed portal joins a contiguous interval on two opposite tile faces.
// Store the destination perimeter in four words and give the corners to its rows,
// so identical covered cells have one key even when reached from different sides.
struct FIncomingFaces
{
    static_assert(H::TileSide == 64);
    uint64 South = 0, North = 0, West = 0, East = 0;
    auto operator<=>(const FIncomingFaces&) const = default;

    void Add(const H::FWindowKey& Source)
    {
        const uint64 Bits = (MAX_uint64 << Source.FirstOffset) & (MAX_uint64 >> (63 - Source.LastOffset));
        if (Source.Side == H::ESide::North) { South |= Bits; return; }
        if (Source.Side == H::ESide::South) { North |= Bits; return; }
        const bool bWest = Source.Side == H::ESide::East;
        const uint64 Corner = bWest ? uint64(1) : uint64(1) << 63;
        if (Bits & 1) South |= Corner;
        if (Bits >> 63) North |= Corner;
        (bWest ? West : East) |= Bits & ~(uint64(1) | (uint64(1) << 63));
    }

    std::vector<uint16> Cells() const
    {
        std::vector<uint16> Result;
        Result.reserve(std::popcount(South) + std::popcount(North) + std::popcount(West) + std::popcount(East));
        const auto Row = [&](uint64 Bits, uint16 First)
        {
            while (Bits)
            {
                Result.push_back(First + std::countr_zero(Bits));
                Bits &= Bits - 1;
            }
        };
        Row(South, 0);
        for (uint16 Y = 1; Y < 63; ++Y)
        {
            if ((West >> Y) & 1) Result.push_back(Y * H::TileSide);
            if ((East >> Y) & 1) Result.push_back(Y * H::TileSide + 63);
        }
        Row(North, 63 * H::TileSide);
        return Result;
    }
};
}

std::unique_ptr<FCoarseJob> FFlowNavigationHierarchicalManager::FImpl::StartReadyPolicy(const std::shared_ptr<FObjective>& O)
{
    const auto D = O->Domain;
    if (!Live(O) || O->Failed || O->Policy || O->Building || !D->Graph || !Current(*D)) return nullptr;
    // Reserving policy scratch may evict terrain under budget pressure. A fresh
    // order can arrive before CollectDemand publishes its goal-tile leases.
    // Pin each already-accounted terrain before that reservation. The bounded
    // inline storage needs no temporary heap allocation on a refused admission.
    TArray<std::shared_ptr<const R::FTerrain>, TInlineAllocator<64>> GoalTerrain;
    H::FTileKey CenterTile;
    uint16 CenterCell;
    D->Geometry.Address(O->Center, CenterTile, CenterCell);
    for (const auto& G : O->Goals)
    {
        const bool bRequired = O->HalfFront.IsNearlyZero() || (G.Tile == CenterTile && G.Cell == CenterCell);
        const auto T = D->Tiles.find(G.Tile);
        if (T == D->Tiles.end() || T->second.Failed)
        {
            if (!bRequired) continue;
            O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop();
            O->Error = TEXT("Goal terrain unavailable"); Change(); return nullptr;
        }
        const auto& Terrain = T->second.Terrain;
        if (!Terrain) return nullptr;
        if (bRequired && Terrain->Topology.ComponentByCell[G.Cell] == H::NoCell)
        {
            O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop();
            O->Error = TEXT("Goal is blocked by prepared terrain or an influence"); Change(); return nullptr;
        }
        if (GoalTerrain.IsEmpty() || GoalTerrain.Last()->Tile != G.Tile) GoalTerrain.Add(Terrain);
    }
    const uint64 Bytes = PolicyWorkBytes(*D, *O);
    auto Reservation = Reserve(C::EMemoryCategory::InFlight, Bytes);
    BudgetWait(O->WaitingBudget, !Reservation);
    if (!Reservation) return nullptr;
    auto Coarse = std::make_unique<FCoarseJob>(); Coarse->Kind = ECoarseKind::Policy; Coarse->Domain = D; Coarse->Objective = O;
    Coarse->Reservation = MoveTemp(Reservation); Coarse->ReservedBytes = Bytes; O->Building = true;
    const auto GraphLease = D->GraphOwner ? D->GraphOwner->Lease() : D->PreparedGraphOwner->Lease();
    Coarse->Future = AsyncNavigation(CompletionSignal, Coarse->Worker,
        [Graph = D->Graph, GraphLease, GoalCells = O->Goals, GoalTerrain = std::move(GoalTerrain), Geometry = D->Geometry,
         Center = O->Center, HalfFront = O->HalfFront,
         Identity = O->Identity, Stop = O->Stop.get_token()]() mutable
    {
        FCoarseResult Out; Out.Kind = ECoarseKind::Policy;
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ReversePolicy);
        std::vector<H::FGoal> Goals;
        const double CellSize = Geometry.CellSize;
        if (!HalfFront.IsNearlyZero())
        {
            R::FReadView View;
            View.Geometry = Geometry;
            auto TerrainPolicy = std::make_shared<R::FPolicyData>();
            TerrainPolicy->Graph = Graph;
            View.Policy = TerrainPolicy;
            for (const auto& Terrain : GoalTerrain) View.Terrain.emplace(Terrain->Tile, Terrain);
            GoalCells.clear();
            const auto Add = [&](FVector Point)
            {
                FGoalCell G;
                if (Geometry.Address(Point, G.Tile, G.Cell)) GoalCells.push_back(G);
            };
            Add(Center);
            UE::FlowNavigation::VisitGoalFront(Center, HalfFront, CellSize, [&](FVector Last, FVector Next)
            {
                if (!R::IsGoalFrontSegmentClear(View, Last, Next)) return false;
                Add(Next);
                return true;
            });
            std::sort(GoalCells.begin(), GoalCells.end());
            GoalCells.erase(std::unique(GoalCells.begin(), GoalCells.end()), GoalCells.end());
        }
        for (const auto& Terrain : GoalTerrain)
        {
            std::vector<uint16> Cells;
            for (const auto& Goal : GoalCells) if (Goal.Tile == Terrain->Tile) Cells.push_back(Goal.Cell);
            if (Cells.empty()) continue;
            std::vector<H::FGoal> TileGoals;
            const auto Attached = Graph->AttachGoalsForTerrain(Terrain->Topology, Terrain->Grid.blocked,
                Terrain->Grid.slowness, Cells, TileGoals, Stop);
            if (!Attached) { Out.Error = UTF8_TO_TCHAR(Attached.Error.c_str()); Out.Cancelled = Attached.bCancelled; return Out; }
            Goals.insert(Goals.end(), std::make_move_iterator(TileGoals.begin()), std::make_move_iterator(TileGoals.end()));
        }
        auto P = std::make_shared<R::FPolicyData>(); P->Graph = Graph; P->GraphLease = GraphLease; P->Identity = Identity;
        const auto Built = Graph->Solve(Goals, P->Policy, Stop);
        if (!Built) { Out.Error = UTF8_TO_TCHAR(Built.Error.c_str()); Out.Cancelled = Built.bCancelled; return Out; }
        P->GoalCellCount = static_cast<int32>(GoalCells.size());
        // This normalization belongs to the published objective. Reusing it
        // keeps every tile on the same scale as the inspected area changes.
        double LocalAllowance = CellSize * C::TileSide / 100.;
        for (const auto& Tile : Graph->Tiles)
            for (const auto& Border : Tile.Borders)
                LocalAllowance = FMath::Max(LocalAllowance, FMath::Max(Border.FromHub, Border.ToHub));
        for (double Potential : P->Policy.RawPotentials)
            if (std::isfinite(Potential)) P->IntegrationMaxSeconds = FMath::Max(P->IntegrationMaxSeconds, Potential);
        if (LocalAllowance <= std::numeric_limits<double>::max() - P->IntegrationMaxSeconds)
            P->IntegrationMaxSeconds += LocalAllowance;
        // The runtime reads canonical stages and the number of merged
        // anchors for inspection. Raw reverse-solve arrays have no readers
        // after those values and the common heatmap scale are finalized.
        P->MergedAnchorsByContext.resize(P->Policy.Contexts.size());
        for (const uint32 Context : P->Policy.RawToContext)
            if (Context < P->MergedAnchorsByContext.size()) ++P->MergedAnchorsByContext[Context];
        std::vector<H::FAnchorKey>().swap(P->Policy.RawNodes);
        std::vector<double>().swap(P->Policy.RawPotentials);
        std::vector<uint32>().swap(P->Policy.RawToContext);
        std::vector<FIncomingFaces> IncomingByContext(P->Policy.Contexts.size());
        P->ContextsByTile.reserve(P->Policy.Contexts.size());
        for (uint32 I = 0; I < P->Policy.Contexts.size(); ++I)
        {
            const auto& Context = P->Policy.Contexts[I];
            P->ContextsByTile.push_back(I);
            if (!Context.TerminalCells.empty()) P->TerminalContexts.push_back(I);
            if (std::isfinite(Context.Potential)) P->ContextsByComponent[Context.Component].push_back(I);
            for (const auto& Exit : Context.Exits)
                IncomingByContext[Exit.DestinationContext].Add(Graph->Windows[Exit.Window].Key);
        }
        std::sort(P->ContextsByTile.begin(), P->ContextsByTile.end(), [&](uint32 A, uint32 B)
        { return std::tie(P->Policy.Contexts[A].Component.Tile, A) < std::tie(P->Policy.Contexts[B].Component.Tile, B); });
        for (auto& Pair : P->ContextsByComponent)
            std::sort(Pair.second.begin(), Pair.second.end(), [&](uint32 A, uint32 B)
            { return std::tie(P->Policy.Contexts[A].RepresentativeCell, A) < std::tie(P->Policy.Contexts[B].RepresentativeCell, B); });
        // The same ordered physical border cells recur across route stages.
        // Store each distinct set once per policy. Membership stays exact.
        std::map<FIncomingFaces, uint32> CellSets;
        P->IncomingSetByContext.reserve(IncomingByContext.size());
        for (const auto& Faces : IncomingByContext)
        {
            const auto [Set, Inserted] = CellSets.try_emplace(Faces, uint32(CellSets.size()));
            if (Inserted) P->IncomingCellSets.push_back(Faces.Cells());
            P->IncomingSetByContext.push_back(Set->second);
        }
        Out.Policy = std::move(P); Out.Ok = true; return Out;
    }); return Coarse;
}

void FFlowNavigationHierarchicalManager::FImpl::PublishCoarse(FCoarseJob& Job, FCoarseResult Result)
{
    const auto D = Job.Domain;
    const auto Finish = [&]
    {
        if (Job.Kind == ECoarseKind::Tile)
        {
            auto& Tile = D->Tiles.at(Job.Tile);
            Tile.Decoding = false;
            if (Tile.PendingDecode)
            {
                if (Tile.Terrain && Tile.Terrain == Tile.PendingDecode->Terrain)
                    Tile.PendingDecode->Commit = FDecodeInput::ECommit::Accepted;
                else Tile.PendingDecode->Reject();
                Tile.PendingDecode.reset();
            }
        }
        else if (Job.Kind == ECoarseKind::AnchorTile) D->Tiles[Job.Tile].BuildingAnchors = false;
        else if (Job.Kind == ECoarseKind::Policy) Job.Objective->Building = false;
        else D->GraphBuilding = false;
        Change();
    };
    if (!Current(*D) || (Job.Objective && !Live(Job.Objective)) || Result.Cancelled) { Finish(); return; }
    if (!Result.Ok)
    {
        if (Job.Kind == ECoarseKind::Tile)
        {
            auto& T = D->Tiles[Job.Tile]; T.Failed = true; T.Error = Result.Error;
            if (D->PendingSummaries.contains(Job.Tile) || D->PendingAnchors.contains(Job.Tile)) { D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = Result.Error; }
        }
        else if (Job.Objective) { Job.Objective->Failed = true; Job.Objective->Gate->Current.store(false); Job.Objective->Stop.request_stop(); Job.Objective->Error = Result.Error; }
        else { D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = Result.Error; }
        Finish(); return;
    }
    uint64 Bytes = 0, SummaryBytes = 0, DemandBytes = 0;
    FTerrainStorageBytes TerrainBytes;
    if (Result.Graph) Bytes = H::OwnedBytes(*Result.Graph) + sizeof(H::FGraph);
    if (Result.Terrain)
    {
        const auto& T = *Result.Terrain;
        TerrainBytes = TerrainStorageBytes(T);
        Bytes = TerrainBytes.Total();
        if (D->PendingSummaries.contains(Job.Tile))
            SummaryBytes = H::OwnedBytes(T.Topology.Summary) + 128;
    }
    if (Result.Policy)
    {
        const auto& P = *Result.Policy;
        Bytes = sizeof(P) + H::OwnedBytes(P.Policy)
            + P.ContextsByComponent.size() * (sizeof(H::FComponentKey) + sizeof(std::vector<uint32>) + 64)
            + P.IncomingCellSets.capacity() * sizeof(std::vector<uint16>)
            + (P.MergedAnchorsByContext.capacity() + P.IncomingSetByContext.capacity()
                + P.ContextsByTile.capacity() + P.TerminalContexts.capacity()) * sizeof(uint32);
        for (const auto& Pair : P.ContextsByComponent) Bytes += Pair.second.capacity() * sizeof(uint32);
        for (const auto& Cells : P.IncomingCellSets) Bytes += Cells.capacity() * sizeof(uint16);
        // Context IDs are contiguous. Reserve their flags and three bounded index
        // arrays (desired, build order and the temporary graph traversal stack).
        DemandBytes = P.Policy.Contexts.size() * (sizeof(FContextDemand) + 3 * sizeof(uint32)) + D->Tiles.size() * 64 + 1024;
    }
    if (Job.Kind == ECoarseKind::SelectAnchors)
    {
        Bytes = Result.AnchorSets.capacity() * sizeof(H::FTileAnchorSet) + 128;
        for (const auto& Set : Result.AnchorSets) Bytes += Set.Anchors.capacity() * sizeof(H::FAnchorKey) + 128;
    }
    if (Result.AnchorSummary) Bytes = H::OwnedBytes(*Result.AnchorSummary) + 128;
    if (Bytes + SummaryBytes + DemandBytes > Job.ReservedBytes)
    {
        // A wrong conservative bound must not silently bypass admission.
        D->Failed = true; D->Gate->Current.store(false); D->Stop.request_stop(); D->Error = TEXT("Decoded hierarchy exceeded its reserved working set"); Finish(); return;
    }
    // A discarded decode retains its in-flight lease until the last numeric
    // consumer exits. On acceptance transfer it to the two resident owners in
    // this same owner-thread transaction, before any read view can observe it.
    if (Result.Terrain && Job.Decode) Job.Decode->ProvisionalCharge = {};
    Job.Reservation.Reset();
    FOwner PayloadOwner;
    if (!Result.Terrain)
    {
        PayloadOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::CoarseTopologyPolicy, Bytes);
        check(PayloadOwner->IsValid());
    }
    if (Result.Terrain)
    {
        auto& E = D->Tiles[Job.Tile]; auto T = std::move(Result.Terrain);
        AttachTerrainAccounting(Ledger, *T, TerrainBytes, E.TerrainOwner, E.PortableInputOwner);
        E.Terrain = std::move(T); E.LastUse = ++Clock;
        ++Measurements.TerrainPublications;
        Measure(TEXT("terrain_decoded_published"), D->Identity, 0, Job.Tile,
            1000 * (FPlatformTime::Seconds() - E.LoadRequestedAt), 0, Bytes);
        if (SummaryBytes)
        {
            auto SummaryOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::CoarseTopologyPolicy, SummaryBytes);
            check(SummaryOwner->IsValid()); D->SummaryOwners[Job.Tile] = MoveTemp(SummaryOwner);
            D->ReplacementSummaries[Job.Tile] = E.Terrain->Topology.Summary; D->PendingSummaries.erase(Job.Tile);
        }
    }
    else if (Job.Kind == ECoarseKind::SelectAnchors)
    {
        D->AnchorPlanOwner = MoveTemp(PayloadOwner);
        for (auto& Set : Result.AnchorSets) D->PendingAnchors.emplace(Set.Tile, std::move(Set.Anchors));
        D->AnchorsPlanned = true;
    }
    else if (Result.AnchorSummary)
    {
        D->ReplacementSummaries[Job.Tile] = std::move(*Result.AnchorSummary);
        D->SummaryOwners[Job.Tile] = MoveTemp(PayloadOwner);
        D->PendingAnchors.erase(Job.Tile);
    }
    else if (Result.Policy)
    {
        auto O = Job.Objective; Result.Policy->Lease = PayloadOwner->Lease();
        O->DemandOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata, DemandBytes);
        check(O->DemandOwner->IsValid());
        O->ContextDemand = std::vector<FContextDemand>(Result.Policy->Policy.Contexts.size());
        std::vector<uint32>().swap(O->Desired);
        std::vector<uint32>().swap(O->RequiredBuildOrder);
        O->Desired.reserve(O->ContextDemand.size());
        O->RequiredBuildOrder.reserve(O->ContextDemand.size());
        O->Policy = std::move(Result.Policy); O->PolicyOwner = MoveTemp(PayloadOwner);
        Measure(TEXT("objective_coarse_published"), D->Identity, O->Identity, {},
            1000 * (FPlatformTime::Seconds() - O->RequestedAt));
    }
    else if (Job.Kind == ECoarseKind::Graph)
    {
        D->PreparedGraph = std::move(Result.Graph); D->PreparedGraphOwner = MakeShareable(PayloadOwner.Release());
        ++Measurements.GraphPublications;
        Measure(TEXT("graph_decoded_published"), D->Identity, 0, {},
            1000 * (FPlatformTime::Seconds() - D->GraphRequestedAt), 0, Bytes);
        if (D->Influences.empty()) D->Graph = D->PreparedGraph;
    }
    else
    {
        D->Graph = std::move(Result.Graph); D->GraphOwner = MoveTemp(PayloadOwner);
        D->ReplacementSummaries.clear(); D->SummaryOwners.clear(); D->PendingAnchors.clear(); D->AnchorPlanOwner.Reset();
    }
    Finish();
}

void FFlowNavigationHierarchicalManager::Cancel(int64 Id, bool Release, bool Replacing)
{
    check(IsInGameThread()); const auto It = Impl->Bindings.find(Id); if (It == Impl->Bindings.end()) return;
    auto& B = It->second; B.Gate->Current.store(false); B.State = EFlowNavigationRequestState::Cancelled;
    B.Status = TEXT("Cancelled"); B.Read.Reset(); B.ReadOwner.Reset(); B.ClearFollowers(); B.Demands.clear(); B.Regions.clear(); B.DemandOwner.Reset();
    auto OldObjective = std::move(B.Objective);
    if (OldObjective && !Impl->Live(OldObjective)) OldObjective->Replaced = Replacing;
    if (Release) Impl->Bindings.erase(It);
    // Queue withdraws the binding before validating a replacement. Preserve the
    // immutable domain through that transaction so a sole consumer can inherit
    // unaffected terrain. The scheduler retires any unused or rejected work.
    if (!Replacing) Impl->RetireUnused();
    Impl->InputsChanged();
}
void FFlowNavigationHierarchicalManager::SubmitDemand(int64 Id, TConstArrayView<FFlowNavigationChunkDemand> Demands)
{
    check(IsInGameThread()); const auto It = Impl->Bindings.find(Id);
    if (It == Impl->Bindings.end() || !It->second.Gate->Current.load() || !It->second.Objective) return;
    auto& B = It->second; const auto O = B.Objective;
    if (Demands.IsEmpty())
    {
        if (!B.Demands.empty())
        {
            std::vector<FFlowNavigationChunkDemand>().swap(B.Demands);
            B.DemandOwner.Reset();
            B.Read.Reset();
            B.ReadOwner.Reset();
            Impl->InputsChanged();
        }
        return;
    }
    const auto Less = [](const auto& A, const auto& B)
    { return std::tie(A.Tile.Y, A.Tile.X, A.StageId, A.bImminentCrossing) < std::tie(B.Tile.Y, B.Tile.X, B.StageId, B.bImminentCrossing); };
    const auto Normalize = [&](FFlowNavigationChunkDemand D)
    {
        if (D.StageId <= 0 || !O->Policy || uint64(D.StageId - 1) >= O->Policy->Policy.Contexts.size()
            || O->Policy->Policy.Contexts[size_t(D.StageId - 1)].Component.Tile != PlainTile(D.Tile)) D.StageId = 0;
        return D;
    };
    bool Same = true;
    for (const auto& Existing : B.Demands)
        Same &= std::any_of(Demands.begin(), Demands.end(), [&](const auto& D) { return Normalize(D) == Existing; });
    for (const auto& D : Demands) if (O->Domain->Tiles.contains(PlainTile(D.Tile)))
        Same &= std::binary_search(B.Demands.begin(), B.Demands.end(), Normalize(D), Less);
    if (Same) { Impl->BudgetWait(B.WaitingBudget, false); return; }
    const uint64 CanonicalLimit = 2 * (O->Domain->Tiles.size() + (O->Policy ? O->Policy->Policy.Contexts.size() : 0));
    const uint64 Capacity = FMath::Min<uint64>(uint64(Demands.Num()), CanonicalLimit);
    auto DemandOwner = Impl->Reserve(C::EMemoryCategory::Metadata, Capacity * sizeof(FFlowNavigationChunkDemand) + 128);
    if (!DemandOwner)
    { Impl->BudgetWait(B.WaitingBudget, true); return; }
    std::vector<FFlowNavigationChunkDemand> Next; Next.reserve(size_t(Capacity));
    for (const auto& Raw : Demands)
    {
        if (!O->Domain->Tiles.contains(PlainTile(Raw.Tile))) continue;
        const auto D = Normalize(Raw); const auto At = std::lower_bound(Next.begin(), Next.end(), D, Less);
        if (At == Next.end() || !(*At == D)) Next.insert(At, D);
    }
    // A hit/miss belongs to a newly requested canonical context, not repeated
    // residency polling. Tile-only demand counts each candidate local context.
    for (const auto& Demand : Next)
    {
        if (std::binary_search(B.Demands.begin(), B.Demands.end(), Demand, Less)) continue;
        if (!O->Policy) { ++Impl->Measurements.FieldDemandCacheMisses; continue; }
        const auto CountContext = [&](uint32 Index)
        {
            const auto Node = O->Nodes.find(Index);
            if (Node != O->Nodes.end() && Node->second.Interior) ++Impl->Measurements.FieldDemandCacheHits;
            else ++Impl->Measurements.FieldDemandCacheMisses;
        };
        if (Demand.StageId > 0) CountContext(uint32(Demand.StageId - 1));
        else for (uint32 Index : O->Policy->TileContexts(PlainTile(Demand.Tile))) CountContext(Index);
    }
    B.Demands = std::move(Next); B.DemandOwner = MoveTemp(DemandOwner); B.WaitingBudget = false; Impl->InputsChanged();
    Impl->CompletionSignal->Notify();
}
void FFlowNavigationHierarchicalManager::SetFollowerTiles(int64 Id, uint32 Consumer,
    TConstArrayView<FFlowNavigationTileCoord> Tiles)
{
    check(IsInGameThread());
    auto Binding = Impl->Bindings.find(Id);
    if (Binding == Impl->Bindings.end() || Tiles.Num() > 2) return;
    auto& B = Binding->second;
    if (!B.Objective || !B.Gate->Current.load()) return;
    TArray<H::FTileKey, TInlineAllocator<2>> Next;
    for (const auto& Tile : Tiles)
        if (B.Objective->Domain->Tiles.contains(PlainTile(Tile))) Next.AddUnique(PlainTile(Tile));
    auto Existing = B.Followers.find(Consumer);
    if (Existing == B.Followers.end())
    {
        if (Next.IsEmpty()) return;
        // Reserve the consumer and at most two tree nodes before modifying the inventory.
        auto Owner = Impl->Reserve(C::EMemoryCategory::Metadata, sizeof(FFollowerTiles) + 3 * 96);
        if (!Owner) { Impl->BudgetWait(B.WaitingBudget, true); return; }
        Existing = B.Followers.try_emplace(Consumer).first;
        Existing->second.Owner = MoveTemp(Owner);
        Impl->BudgetWait(B.WaitingBudget, false);
    }
    auto& Previous = Existing->second.Tiles;
    if (Previous == Next) return;
    bool Changed = false;
    for (const auto& Tile : Next) if (!Previous.Contains(Tile))
        Changed |= ++B.FollowerTileCounts[Tile] == 1;
    for (const auto& Tile : Previous) if (!Next.Contains(Tile))
    {
        auto Count = B.FollowerTileCounts.find(Tile);
        if (--Count->second == 0) { B.FollowerTileCounts.erase(Count); Changed = true; }
    }
    if (Next.IsEmpty()) B.Followers.erase(Existing);
    else Previous = MoveTemp(Next);
    if (Changed) { Impl->InputsChanged(); Impl->CompletionSignal->Notify(); }
}

void FFlowNavigationHierarchicalManager::SubmitPositions(int64 Id, TConstArrayView<FVector> Positions)
{
    check(IsInGameThread());
    const auto It = Impl->Bindings.find(Id); if (It == Impl->Bindings.end()) return;
    if (!It->second.Objective || !It->second.Gate->Current.load()) return;
    auto Scratch = Impl->Reserve(C::EMemoryCategory::Metadata,
        FMath::Min<uint64>(Positions.Num(), It->second.Objective->Domain->Tiles.size()) * sizeof(FFlowNavigationChunkDemand) * 2 + 128);
    if (!Scratch) { Impl->BudgetWait(It->second.WaitingBudget, true); return; }
    TArray<FFlowNavigationChunkDemand> Demands;
    for (const auto P : Positions)
    {
        H::FTileKey Tile; uint16 Cell;
        if (It->second.Geometry.Address(P, Tile, Cell)) Demands.AddUnique({UnrealTile(Tile), 0, false});
    }
    SubmitDemand(Id, Demands);
}
namespace
{
// The manifest is ordered by row, then column. The extra tile at each edge
// protects the coarse address conversion. The original world-space half-open
// intersection below decides membership (including cropped negative tiles).
template<class Visitor>
bool VisitSpawnTiles(const FBinding& Binding, const FBox2D& Box, Visitor Visit)
{
    const auto& Grid = Binding.Geometry;
    const auto First = C::AddressCell(Grid.MinX, Grid.MinY).Tile;
    const auto Last = C::AddressCell(Grid.MinX + Grid.CountX - 1, Grid.MinY + Grid.CountY - 1).Tile;
    const auto Approx = [&](double World, double Origin, int64 Low, int64 High)
    {
        return FMath::FloorToInt64(FMath::Clamp((World - Origin) / Grid.CellSize / C::TileSide, double(Low), double(High)));
    };
    const int64 MinX = FMath::Max(First.X, Approx(Box.Min.X, Grid.Origin.X, First.X, Last.X) - 1);
    const int64 MaxX = FMath::Min(Last.X, Approx(Box.Max.X, Grid.Origin.X, First.X, Last.X) + 1);
    const int64 MinY = FMath::Max(First.Y, Approx(Box.Min.Y, Grid.Origin.Y, First.Y, Last.Y) - 1);
    const int64 MaxY = FMath::Min(Last.Y, Approx(Box.Max.Y, Grid.Origin.Y, First.Y, Last.Y) + 1);
    const auto& Tiles = Binding.Objective->Domain->Tiles;
    for (int64 Y = MinY; Y <= MaxY; ++Y)
    {
        for (auto It = Tiles.lower_bound({MinX, Y}); It != Tiles.end() && It->first.Y == Y && It->first.X <= MaxX; ++It)
        {
            const auto& Ref = It->second.Reference;
            const FVector Min = Grid.TileOrigin(It->first) + FVector(Ref.MinX * Grid.CellSize, Ref.MinY * Grid.CellSize, 0);
            const FVector Max = Min + FVector(Ref.Width * Grid.CellSize, Ref.Height * Grid.CellSize, 0);
            if (Box.Min.X < Max.X && Box.Max.X > Min.X && Box.Min.Y < Max.Y && Box.Max.Y > Min.Y)
                if (!Visit(It->first, It->second)) return false;
        }
    }
    return true;
}
}

void FFlowNavigationHierarchicalManager::SubmitRegion(int64 Id, const FBox& Bounds, uint64 Consumer, bool bRequireGuidance)
{
    check(IsInGameThread());
    const auto It = Impl->Bindings.find(Id);
    if (It == Impl->Bindings.end() || !It->second.Objective || !It->second.Gate->Current.load()
        || !Bounds.IsValid || Bounds.Min.ContainsNaN() || Bounds.Max.ContainsNaN()) return;
    auto& B = It->second;
    const FBox2D Box(FVector2D(Bounds.Min), FVector2D(Bounds.Max));
    const auto Existing = B.Regions.find(Consumer);
    if (Existing != B.Regions.end() && Existing->second.Bounds == Box && Existing->second.bRequireGuidance == bRequireGuidance) return;

    size_t Count = 0;
    VisitSpawnTiles(B, Box, [&](auto, const auto&) { ++Count; return true; });
    auto Owner = Impl->Reserve(C::EMemoryCategory::Metadata, Count * sizeof(H::FTileKey) + 192);
    if (!Owner) { Impl->BudgetWait(B.WaitingBudget, true); return; }
    FSpawnRegion Next{MoveTemp(Owner), Box, {}, bRequireGuidance};
    Next.Tiles.reserve(Count);
    VisitSpawnTiles(B, Box, [&](auto Key, const auto&) { Next.Tiles.push_back(Key); return true; });
    if (Existing != B.Regions.end() && Existing->second.Tiles == Next.Tiles && Existing->second.bRequireGuidance == bRequireGuidance)
    {
        Existing->second.Bounds = Box;
        return;
    }
    B.Regions.insert_or_assign(Consumer, std::move(Next));
    B.WaitingBudget = false;
    Impl->InputsChanged();
}
void FFlowNavigationHierarchicalManager::ReleaseRegion(int64 Id, uint64 Consumer)
{
    check(IsInGameThread()); const auto It = Impl->Bindings.find(Id); if (It == Impl->Bindings.end()) return;
    if (It->second.Regions.erase(Consumer)) Impl->InputsChanged();
}

void FFlowNavigationHierarchicalManager::FImpl::CollectDemand()
{
    for (auto& Pair : Objectives)
    {
        auto& O = *Pair.second;
        std::fill(O.ContextDemand.begin(), O.ContextDemand.end(), FContextDemand{});
        O.Desired.clear(); O.RequiredBuildOrder.clear(); O.TerrainDemand.clear();
        if (!Live(Pair.second)) continue;
        for (const auto& G : O.Goals) O.TerrainDemand.insert(G.Tile);
        for (const auto& B : Bindings) if (B.second.Objective == Pair.second && B.second.Gate->Current.load())
        {
            for (const auto& Region : B.second.Regions) O.TerrainDemand.insert(Region.second.Tiles.begin(), Region.second.Tiles.end());
            const auto AddDemand = [&](const FFlowNavigationChunkDemand& D)
            {
                const auto Tile = PlainTile(D.Tile); O.TerrainDemand.insert(Tile);
                if (!O.Policy) return;
                const auto Priority = D.bImminentCrossing ? C::EDemandPriority::ImminentCrossing : C::EDemandPriority::Occupied;
                const auto Add = [&](uint32 Index)
                {
                    if (!std::isfinite(O.Policy->Policy.Contexts[Index].Potential)) return;
                    O.SetDemand(Index, Priority);
                };
                if (D.StageId > 0 && uint64(D.StageId - 1) < O.Policy->Policy.Contexts.size()
                    && O.Policy->Policy.Contexts[size_t(D.StageId - 1)].Component.Tile == Tile) Add(uint32(D.StageId - 1));
                else
                {
                    const auto& Components = O.Policy->ContextsByComponent;
                    for (auto It = Components.lower_bound({Tile, 0}); It != Components.end() && It->first.Tile == Tile; ++It)
                        for (uint32 Index : It->second) Add(Index);
                }
            };
            for (const auto& D : B.second.Demands) AddDemand(D);
            for (const auto& [Consumer, Region] : B.second.Regions)
                if (Region.bRequireGuidance)
                    for (const auto& Tile : Region.Tiles) AddDemand({UnrealTile(Tile), 0, false});
            for (const auto& [Tile, Count] : B.second.FollowerTileCounts) AddDemand({UnrealTile(Tile), 0, false});
        }
        if (!O.Policy) continue;
        // Terminal contexts are the small objective baseline, independent of
        // debug visibility or consumers. This supports goal-only inspection
        // and ordinary sampling near a goal without demanding the whole graph.
        for (uint32 I : O.Policy->TerminalContexts) O.SetDemand(I, C::EDemandPriority::NextStage);
        O.BuildRequiredOrder(AllowSpeculativeInteriors);
    }
}

namespace
{
struct FOfferedAction
{
    R::FAction Action;
    double Cost;
};
bool BetterAction(const FOfferedAction& Candidate, const FOfferedAction& Incumbent)
{
    if (Candidate.Cost != Incumbent.Cost) return Candidate.Cost < Incumbent.Cost;
    const auto& A = Candidate.Action;
    const auto& B = Incumbent.Action;
    return std::tie(A.Window, A.DestinationCell, A.DestinationContext, A.DestinationPublication)
        < std::tie(B.Window, B.DestinationCell, B.DestinationContext, B.DestinationPublication);
}

#include "FlowNavigationHierarchicalLocalSolve.inl"

// Enough steps to carry one occupied suffix through a branching route. Every
// step reserves its measured output. Tighter world budgets end a batch sooner.
constexpr size_t MaximumBatchSteps = 80;
constexpr uint64 LocalAdmissionBytes = TileScratchBytes + 4096ull * 64ull;
constexpr uint64 AdditionalInteriorBytes = 4096ull * 128ull;

bool SameSeeds(std::span<const fn::BoundarySeed> A, std::span<const fn::BoundarySeed> B)
{
    return std::equal(A.begin(), A.end(), B.begin(), B.end(), [](const auto& X, const auto& Y)
    { return X.cell == Y.cell && SameBits(X.value, Y.value) && X.kind == Y.kind && X.id == Y.id; });
}
bool CanReuse(const FRetiredField& Candidate, const R::FPublication& Publication,
    bool NeedsInterior, const std::vector<uint16>& Incoming)
{
    if (!Candidate.Field && NeedsInterior) return false;
    const auto Seeds = Candidate.Field ? Candidate.Field->boundaries() : std::span<const fn::BoundarySeed>(Candidate.Seeds);
    if (!SameSeeds(Seeds, Publication.Seeds)) return false;
    if (Candidate.Field) return true;
    auto Border = Candidate.Incoming.begin();
    for (const auto Cell : Incoming)
    {
        while (Border != Candidate.Incoming.end() && Border->Cell < Cell) ++Border;
        if (Border == Candidate.Incoming.end() || Border->Cell != Cell) return false;
    }
    return true;
}
}

void FFlowNavigationHierarchicalManager::FImpl::QueueFields()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ContinuationDependencies);
    std::vector<std::shared_ptr<FObjective>> Order;
    for (const auto& Pair : Objectives) if (Live(Pair.second))
    {
        const auto& O = Pair.second;
        if (MeasurementsEnabled && O->Policy && !O->MeasuredOccupiedCoverage && O->FirstDemandedReady)
        {
            uint32 Occupied = 0, Resident = 0;
            for (const uint32 I : O->Desired)
                if (O->ContextDemand[I].Priority == C::EDemandPriority::Occupied)
                {
                    ++Occupied;
                    const auto Node = O->Nodes.find(I);
                    if (Node != O->Nodes.end() && Node->second.Interior) ++Resident;
                }
            if (Occupied && Resident == Occupied)
            {
                O->MeasuredOccupiedCoverage = true;
                Measure(TEXT("objective_occupied_coverage"), O->Domain->Identity, O->Identity,
                    {}, 1000 * (FPlatformTime::Seconds() - O->RequestedAt));
            }
        }
        std::erase_if(O->RequiredBuildOrder, [&](uint32 Index)
        {
            const auto Node = O->Nodes.find(Index);
            if (Node == O->Nodes.end()) return false;
            if (Node->second.Interior) { FirstDemandedReady(O, Index); return true; }
            return Node->second.Publication && !O->NeedsInterior(Index);
        });
        if (!O->RequiredBuildOrder.empty()) Order.push_back(O);
    }
    std::sort(Order.begin(), Order.end(), [&](const auto& A, const auto& B)
    {
        const bool ANext = A->Identity > LastEnqueuedObjective, BNext = B->Identity > LastEnqueuedObjective;
        return ANext != BNext ? ANext : A->Identity < B->Identity;
    });
    const uint32 Limit = Admission.GetHierarchyLimit();
    uint32 Enqueued = 0;
    uint32 Joined = std::count_if(Jobs.begin(), Jobs.end(), [](const auto& Pair) { return Pair.second->JoinsTerrain; });
    const auto TryQueueOne = [&](const auto& O)
    {
        const auto D = O->Domain;
        if (!Live(O) || !O->Policy || O->Failed || !Current(*D)) return;
        const bool TerminalBaseline = std::all_of(O->Policy->TerminalContexts.begin(), O->Policy->TerminalContexts.end(), [&](uint32 I)
        {
            const auto Node = O->Nodes.find(I);
            return Node != O->Nodes.end() && Node->second.Interior;
        });
        auto Job = std::make_unique<FLocalJob>();
        Job->Objective = O;
        for (const uint32 Index : O->RequiredBuildOrder)
        {
            if (!O->Nodes.contains(Index))
            {
                auto NodeOwner = Reserve(C::EMemoryCategory::Metadata, sizeof(FNodeEntry) + 64);
                if (!NodeOwner) { BudgetWait(O->WaitingBudget, true); break; }
                BudgetWait(O->WaitingBudget, false);
                FNodeEntry Entry; Entry.MetadataOwner = MoveTemp(NodeOwner); O->Nodes.emplace(Index, std::move(Entry));
            }
            auto& N = O->Nodes.at(Index); const auto& Context = O->Policy->Policy.Contexts[Index];
            if (N.Interior) { FirstDemandedReady(O, Index); continue; }
            if (N.Scheduled || (N.Publication && !O->NeedsInterior(Index))) continue;
            auto TerrainIt = D->Tiles.find(Context.Component.Tile);
            if (TerrainIt == D->Tiles.end() || TerrainIt->second.Failed)
            { O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop(); O->Error = TEXT("Required tile coverage unavailable"); Change(); return; }
            const auto& Tile = TerrainIt->second;
            // Each future tile already has its independent package reservation.
            // Leave execution capacity for additional decoders, ready local work and other objectives.
            const auto Input = TerminalBaseline && !Tile.Terrain && Joined < FMath::Max(1u, Limit / 2)
                && O->ContextDemand[Index].WorkPriority == C::EDemandPriority::Occupied ? Tile.PendingDecode : nullptr;
            if (!Tile.Terrain && !Input)
            { Waiting(N, TerrainIt->second.WaitingBudget ? EFlowNavigationSampleStatus::WaitingForBudget : EFlowNavigationSampleStatus::WaitingTerrainChunk); continue; }

            bool Ready = true, HasBatchDependency = false;
            if (!N.Publication) for (const auto& Exit : Context.Exits)
            {
                const auto Existing = O->Nodes.find(Exit.DestinationContext);
                if (Existing != O->Nodes.end() && (Existing->second.Publication || !Existing->second.OfferedBoundary.expired())) continue;
                if (std::none_of(Job->Steps.begin(), Job->Steps.end(), [&](const auto& Step)
                    { return Step.Index == Exit.DestinationContext; })) { Ready = false; break; }
                HasBatchDependency = true;
            }
            if (!Ready) { Waiting(N, EFlowNavigationSampleStatus::WaitingDownstreamDependency); continue; }
            const auto Terrain = TerrainIt->second.Terrain;
            // Stages of the same physical component can offer identical local
            // numbers through different route actions. Give those stages one
            // worker to compare exact inputs. Other independent roots stay parallel.
            const auto PriorPeers = std::count_if(Job->Steps.begin(), Job->Steps.end(), [&](const FLocalStep& Previous)
            { return O->Policy->Policy.Contexts[Previous.Index].Component == Context.Component; });
            if (!Job->Steps.empty() && !HasBatchDependency && !PriorPeers && Order.size() < Limit &&
                O->ContextDemand[Job->Steps.front().Index].ConsumerRoot != O->ContextDemand[Index].ConsumerRoot) continue;
            const bool NeedsInterior = O->NeedsInterior(Index);
            const FRetiredFieldKey ReuseKey{Tile.Reference.Identity, Context.Component.Anchor};
            // Identical key in the decoder. Bound the concatenation before the decoded string exists.
            const uint64 KeyBytes = Terrain ? Terrain->CompleteKey.GetAllocatedSize() :
                (uint64(D->Key.Len()) + Tile.Reference.TerrainHash.Len() + Tile.Reference.TopologyHash.Len() + 160) * sizeof(TCHAR) * 2;
            uint64 Crossings = 0;
            for (const auto& Exit : Context.Exits)
                Crossings += O->Policy->Graph->Windows[Exit.Window].Crossings.size();
            const uint64 SourceCells = FMath::Min<uint64>(Crossings, 4096);
            const size_t Candidates = N.Publication ? 0 : RetiredFields.count(ReuseKey);
            const uint64 PublicationAllowance = sizeof(R::FPublication) + sizeof(R::FInterior) + 256
                + KeyBytes
                + SourceCells * 2 * sizeof(R::FAction)
                + (SourceCells + Context.TerminalCells.size()) * 2 * sizeof(fn::BoundarySeed)
                + Context.Exits.size() * 2 * sizeof(std::shared_ptr<const R::FPublication>)
                + O->Policy->IncomingCells(Index).size() * 2 * sizeof(R::FBorderValue);
            // A tile has at most four sides of incoming cells. The first pair
            // reserves both members' scratch, further peers reserve their own.
            const uint64 PeerScratch = 4 * C::TileSide * (sizeof(R::FBorderValue) + 2 * sizeof(uint16));
            const uint64 SetupBytes = sizeof(FLocalJob) + sizeof(R::FPublication) + 4096
                + (PriorPeers == 1 ? 2 * PeerScratch : PriorPeers ? PeerScratch : 0)
                + KeyBytes
                + SourceCells * (sizeof(FOfferedAction) + 2 * sizeof(R::FAction) + 2 * sizeof(fn::BoundarySeed) + 96)
                + Context.Exits.size() * (3 * sizeof(std::shared_ptr<const R::FPublication>) + 64)
                + Context.TerminalCells.size() * 2 * sizeof(fn::BoundarySeed)
                + O->Policy->IncomingCells(Index).size() * 2 * sizeof(R::FBorderValue)
                + Candidates * 2 * sizeof(std::shared_ptr<const FRetiredField>);
            const bool First = Job->Steps.empty();
            const uint64 OutputBytes = PublicationAllowance + (First ? LocalAdmissionBytes : NeedsInterior ? AdditionalInteriorBytes : 0);
            if (!First)
            {
                // A batch is optional. Leave room for admission of this root and
                // another objective. Single-step progress retains the old budget.
                const auto M = Ledger.Snapshot();
                if (M.Total > M.Budget || M.Budget - M.Total < SetupBytes + OutputBytes
                    + Job->Demand.ReservationBytes + LocalAdmissionBytes) break;
            }
            auto Metadata = Reserve(C::EMemoryCategory::Metadata, SetupBytes);
            if (!Metadata) { Waiting(N, EFlowNavigationSampleStatus::WaitingForBudget); if (!First) break; continue; }
            FLocalStep Step;
            if (!First)
            {
                Step.OutputOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, OutputBytes);
                if (!Step.OutputOwner->IsValid()) break;
            }
            Step.MetadataOwner = MoveTemp(Metadata);
            Step.ReservedBytes = OutputBytes; Step.CandidateLimit = Candidates; Step.BorderBytes = PublicationAllowance;
            Step.Index = Index; Step.Identity = NewIdentity(); Step.NeedsInterior = NeedsInterior;
            Step.HasBatchDependency = HasBatchDependency;
            Step.Terrain = Terrain; Step.Decode = Input; Step.Existing = N.Publication;
            Job->Joined |= bool(Input); Job->JoinsTerrain |= bool(Input);
            if (!Step.Existing)
            {
                for (const auto& Exit : Context.Exits)
                {
                    const auto Existing = O->Nodes.find(Exit.DestinationContext);
                    if (Existing != O->Nodes.end() && Existing->second.Publication &&
                        std::none_of(Step.PublishedDependencies.begin(), Step.PublishedDependencies.end(),
                            [&](const auto& Dep) { return Dep.first == Exit.DestinationContext; }))
                        Step.PublishedDependencies.emplace_back(Exit.DestinationContext, Existing->second.Publication);
                    if (Existing != O->Nodes.end() && !Existing->second.Publication)
                        if (auto Offered = Existing->second.OfferedBoundary.lock())
                        {
                            const bool Duplicate = std::any_of(Step.FutureDependencies.begin(), Step.FutureDependencies.end(),
                                [&](const auto& D) { return D.first == Exit.DestinationContext; });
                            if (!Duplicate) Step.FutureDependencies.emplace_back(Exit.DestinationContext, std::move(Offered));
                            Job->Joined = true;
                        }
                }
            }
            if (First)
            {
                auto& Key = Job->Demand.Key;
                Key.NavigationModel = 2; Key.Tile = {Context.Component.Tile.X, Context.Component.Tile.Y};
                Key.Objective = {O->Identity, O->Revision}; Key.Route = Key.Objective;
                Key.StageId = uint64(Index) + 1; Key.Terrain = {D->Identity, D->InfluenceIdentity};
                Job->Demand.ObjectiveId = O->Identity;
                Job->Demand.Priority = O->ContextDemand[Index].WorkPriority;
                Job->Demand.ReservationBytes = OutputBytes;
            }
            Job->Demand.Priority=std::min(Job->Demand.Priority,O->ContextDemand[Index].WorkPriority);
            Job->Steps.push_back(std::move(Step));
            if (Job->Steps.size() == MaximumBatchSteps) break;
        }
        if (Job->Steps.empty() || !Admission.Submit(Job->Demand)) return;
        for (const auto& Step : Job->Steps)
        {
            auto& N = O->Nodes.at(Step.Index); N.Scheduled = true;
            Waiting(N, EFlowNavigationSampleStatus::WaitingLocalField);
            D->Tiles.at(O->Policy->Policy.Contexts[Step.Index].Component.Tile).LastUse = ++Clock;
        }
        const auto Key = Job->Demand.Key;
        Joined += Job->JoinsTerrain;
        Jobs.emplace(Key, std::move(Job)); LastEnqueuedObjective = O->Identity; ++Enqueued;
    };
    // Rotate across goals before filling remaining worker slots from the same goal.
    while (Enqueued < Limit && Jobs.size() < 16)
    {
        const uint32 Before = Enqueued;
        for (const auto& Candidate : Order)
        {
            TryQueueOne(Candidate);
            if (Enqueued == Limit || Jobs.size() == 16) break;
        }
        if (Enqueued == Before) break;
    }
}

void FFlowNavigationHierarchicalManager::FImpl::RetainFields(FObjective& Old)
{
    if (!Old.Policy || Old.Failed) return;
    for (auto& [Index, Node] : Old.Nodes)
    {
        if (RetiredFields.size() >= 512) break;
        if (!Node.Publication) continue;
        const auto& Context = Old.Policy->Policy.Contexts[Index];
        const auto& Ref = Old.Domain->Tiles.at(Context.Component.Tile).Reference;
        const uint64 BorderBytes = Node.Interior ? 0
            : Node.Publication->Seeds.size() * sizeof(fn::BoundarySeed) + Node.Publication->Incoming.size() * sizeof(R::FBorderValue);
        auto Metadata = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata,
            sizeof(decltype(RetiredFields)::value_type) + sizeof(FRetiredField) + BorderBytes + 128);
        if (!Metadata->IsValid()) break;
        FRetiredField Entry;
        Entry.Hash = Node.MaterializedHash;
        if (Node.Interior)
        {
            Entry.Field = Node.Interior->Field;
            Entry.FieldOwner = MoveTemp(Node.FieldOwner);
        }
        else
        {
            Entry.Seeds = Node.Publication->Seeds;
            Entry.Incoming = Node.Publication->Incoming;
        }
        Entry.MetadataOwner = MoveTemp(Metadata);
        RetiredFields.emplace(FRetiredFieldKey{Ref.Identity, Context.Component.Anchor}, std::make_shared<const FRetiredField>(std::move(Entry)));
    }
}

void FFlowNavigationHierarchicalManager::Dispatch(const C::FFieldDemand& Demand)
{
    check(IsInGameThread()); const auto It = Impl->Jobs.find(Demand.Key);
    if (It == Impl->Jobs.end() || !Impl->Live(It->second->Objective))
    { Impl->Admission.Complete(Demand.Key); return; }
    auto& J = *It->second;
    if (J.Future.IsValid()) { Impl->Admission.Complete(Demand.Key); return; }
    J.DispatchedAt = FPlatformTime::Seconds();
    // Pending jobs must allow their own admission to evict the cache. Pin only
    // candidates still available once admitted, within each plan's allowance.
    for (auto& Step : J.Steps)
    {
        Impl->Waiting(J.Objective->Nodes.at(Step.Index), EFlowNavigationSampleStatus::WaitingLocalField);
        if (!Step.Existing)
        {
            // Reserve a standalone conservative border charge before this job
            // advertises its precise future to later admissions. The fallback is
            // waiting for its usual publication. A dependent can never overtake an
            // unadmitted prerequisite because this offer is created in Dispatch.
            auto Escrow = MakeUnique<C::FAccountedOwner>(Impl->Ledger, C::EMemoryCategory::InFlight,
                sizeof(FDeferredBoundary) + 384 + Step.BorderBytes);
            if (Escrow->IsValid())
            {
                Step.Offered = std::make_shared<FDeferredBoundary>(MoveTemp(Escrow));
                J.Objective->Nodes.at(Step.Index).OfferedBoundary = Step.Offered;
            }
        }
        if (!Step.CandidateLimit) continue;
        const auto Component = J.Objective->Policy->Policy.Contexts[Step.Index].Component.Anchor;
        const auto Tile = J.Objective->Policy->Policy.Contexts[Step.Index].Component.Tile;
        const auto [Begin, End] = Impl->RetiredFields.equal_range({J.Objective->Domain->Tiles.at(Tile).Reference.Identity, Component});
        Step.Candidates.reserve(Step.CandidateLimit);
        for (auto Candidate = Begin; Candidate != End && Step.Candidates.size() < Step.CandidateLimit; ++Candidate)
            Step.Candidates.push_back(Candidate->second);
    }
    // Jobs own their steps until the future completes (including shutdown).
    // Only the immutable plan is accessed by the worker, never the objective,
    // a UObject, the manager, or the game-thread admission/ownership records.
    if (std::any_of(J.Steps.begin(), J.Steps.end(), [](const auto& S) { return bool(S.Offered); }))
        Impl->CompletionSignal->Notify();
    auto Solve = [Steps = &J.Steps, Policy = std::shared_ptr<const R::FPolicyData>(J.Objective->Policy),
         Objective = Demand.ObjectiveId, Stop = J.Objective->Stop.get_token()]
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_LocalFieldBatch);
        FBatchResult Batch;
        ON_SCOPE_EXIT { for (const auto& S : *Steps) if (S.Offered) S.Offered->Ready.Trigger(); };
        for (const auto& Step : *Steps)
            for (const auto& D : Step.FutureDependencies) if (!D.second->Publication) return Batch;
        for (auto& Step : *Steps)
            if (Step.Decode)
            {
                Step.Terrain = Step.Decode->Terrain;
                if (!Step.Terrain) return Batch;
            }
        Batch.Steps.reserve(Steps->size());
        for (const auto& Step : *Steps)
        {
            if (Stop.stop_requested()) break;
            const auto& Context = Policy->Policy.Contexts[Step.Index];
            const auto& Incoming = Policy->IncomingCells(Step.Index);
            auto Publication = Step.Existing ? std::make_shared<R::FPublication>(*Step.Existing)
                : MakeLocalPublication(*Policy, Step.Index, Step.Identity, Objective, Step.Terrain->CompleteKey,
                    [&](uint32 Index) -> std::shared_ptr<const R::FPublication>
            {
                for (const auto& [Key, Published] : Step.PublishedDependencies)
                    if (Key == Index) return Published;
                for (const auto& [Key, Pending] : Step.FutureDependencies)
                    if (Key == Index) return Pending->Publication;
                for (const auto& Previous : Batch.Steps)
                    if (Previous.Publication && Previous.Publication->Context == Index) return Previous.Publication;
                return {};
            });
            if (Publication->Seeds.empty())
            { Batch.Error = TEXT("Reachable coarse context has no reachable local continuation"); break; }
            const auto It = std::find_if(Step.Candidates.begin(), Step.Candidates.end(), [&](const auto& Candidate)
                { return CanReuse(*Candidate, *Publication, Step.NeedsInterior, Incoming); });
            const auto Reused = It != Step.Candidates.end() ? *It : nullptr;
            int32 Peer = INDEX_NONE;
            for (size_t I = 0; !Reused && I < Batch.Steps.size(); ++I)
            {
                const auto& Source = Batch.Steps[I];
                if ((*Steps)[I].Terrain != Step.Terrain || Policy->Policy.Contexts[(*Steps)[I].Index].Component != Context.Component
                    || (Step.NeedsInterior && (!Source.Field || Step.Existing))
                    || (!Source.Field && Source.PeerBorders.empty()) || !SameSeeds(Source.Publication->Seeds, Publication->Seeds)) continue;
                Peer = int32(I); break;
            }
            const FLocalResult* Numeric = Peer == INDEX_NONE ? nullptr : &Batch.Steps[Peer];
            std::vector<uint16> SharedIncoming;
            if (!Numeric && !Reused && !Step.NeedsInterior)
            {
                for (const auto& Other : *Steps)
                {
                    if (&Other == &Step || Other.Terrain != Step.Terrain || Other.NeedsInterior
                        || Policy->Policy.Contexts[Other.Index].Component != Context.Component) continue;
                    if (SharedIncoming.empty())
                    {
                        SharedIncoming.reserve(4 * C::TileSide);
                        SharedIncoming.assign(Incoming.begin(), Incoming.end());
                    }
                    for (const uint16 Cell : Policy->IncomingCells(Other.Index))
                    {
                        const auto At = std::lower_bound(SharedIncoming.begin(), SharedIncoming.end(), Cell);
                        if (At == SharedIncoming.end() || *At != Cell) SharedIncoming.insert(At, Cell);
                    }
                }
            }
            auto Result = SolveLocal(*Step.Terrain, Publication, Context.Component.Anchor,
                SharedIncoming.empty() ? Incoming : SharedIncoming, Step.NeedsInterior,
                Reused ? Reused->Field : Numeric ? Numeric->Field : nullptr,
                Reused && !Reused->Field ? &Reused->Incoming : Numeric && !Numeric->Field ? &Numeric->PeerBorders : nullptr,
                Reused ? Reused->Hash : Numeric ? Numeric->Hash : std::nullopt, Stop);
            if (!SharedIncoming.empty() && Result.Ok)
            {
                Result.PeerBorders = std::move(Result.Publication->Incoming);
                Result.Publication->Incoming.reserve(Incoming.size());
                if (!CopyBorderSubset(Result.PeerBorders, Incoming, Result.Publication->Incoming))
                { Result.Ok = false; Result.Error = TEXT("Numeric peer solve is missing a requested border cell"); }
            }
            if (Numeric && !Step.NeedsInterior) { Result.Field.reset(); Result.Hash.reset(); }
            Result.PeerStep = Peer;
            Result.Reused = Reused;
            if (Step.Offered && Result.Ok)
            {
                if (PublicationBytes(*Result.Publication) > Step.BorderBytes)
                {
                    Result.Ok = false;
                    Result.Error = TEXT("Deferred boundary exceeded its admitted storage");
                }
                else
                {
                    Result.Publication->Lease = Step.Offered->Charge->Lease();
                    Step.Offered->Publication = Result.Publication;
                    Step.Offered->Ready.Trigger();
                }
            }
            Batch.Steps.push_back(std::move(Result));
            if (!Batch.Steps.back().Ok) break;
        }
        return Batch;
    };
    if (!J.Joined)
    {
        J.Future = AsyncNavigation(Impl->CompletionSignal, J.Worker, std::move(Solve));
        return;
    }
    TArray<UE::Tasks::FTaskEvent, TInlineAllocator<MaximumAssetReads>> Dependencies;
    for (const auto& Step : J.Steps)
    {
        if (Step.Decode) Dependencies.AddUnique(Step.Decode->Decoded);
        for (const auto& Dependency : Step.FutureDependencies) Dependencies.AddUnique(Dependency.second->Ready);
    }
    TPromise<FBatchResult> Promise;
    J.Future = Promise.GetFuture();
    UE::Tasks::Launch(UE_SOURCE_LOCATION, [Promise = MoveTemp(Promise), Solve = std::move(Solve),
        Marker = J.Worker, Signal = Impl->CompletionSignal]() mutable
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_DecodedFieldContinuation);
        FBatchResult Result;
        {
            FWorkerExecution Execution(std::move(Marker));
            try { Result = Solve(); }
            catch (const std::exception& Ex) { Result.Error = UTF8_TO_TCHAR(Ex.what()); }
            catch (...) { Result.Error = TEXT("Decoded field continuation failed"); }
        }
        Promise.SetValue(std::move(Result));
        Signal->Notify();
    }, Dependencies);
}

void FFlowNavigationHierarchicalManager::FImpl::ReapFields()
{
    std::set<std::shared_ptr<FObjective>> Restart;
    bool WaitingForCommit;
    size_t Before;
    do
    {
    WaitingForCommit = false; Before = Jobs.size();
    for (auto It = Jobs.begin(); It != Jobs.end();)
    {
        auto& J = *It->second;
        if (!J.Future.IsValid() || !J.Future.IsReady()) { ++It; continue; }
        const bool CurrentJob = Live(J.Objective) && Current(*J.Objective->Domain) && !J.Objective->Failed && !J.Objective->Domain->Failed;
        const auto Commit = J.Joined ? JoinedCommit(J, CurrentJob) : FDecodeInput::ECommit::Accepted;
        if (Commit == FDecodeInput::ECommit::Pending) { WaitingForCommit = true; ++It; continue; }
        auto Batch = J.Future.Consume();
        Admission.Complete(J.Demand.Key);
        const auto O = J.Objective;
        if (!Live(O) || !Current(*O->Domain) || J.Demand.Key.Objective.Id != O->Identity
            || J.Demand.Key.Objective.Revision != O->Revision)
        { It = Jobs.erase(It); continue; }
        for (const auto& Step : J.Steps) O->Nodes.at(Step.Index).Scheduled = false;
        // The entire joined batch is invisible unless every originating tile was
        // independently committed to this domain with exactly the worker's input.
        if (Commit == FDecodeInput::ECommit::Rejected) { It = Jobs.erase(It); continue; }
        if (!Batch.Error.IsEmpty())
        {
            O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop(); O->Error = Batch.Error;
            Change(); It = Jobs.erase(It); continue;
        }
        for (size_t I = 0; I < Batch.Steps.size(); ++I)
        {
            FLocalStep& Step = J.Steps[I]; FLocalResult& Result = Batch.Steps[I];
            const uint32 Index = Step.Index;
            const bool ReusedField = (Result.Reused && Result.Reused->Field) || (Result.PeerStep != INDEX_NONE && bool(Result.Field));
            if (Result.Cancelled) break;
            if (MeasurementsEnabled && NumericDiagnostics && Result.Ok && Result.Publication && MeasurementEvents < 16384)
            {
                FSHA1 Hash;
                const auto Feed = [&](const auto& Value)
                { Hash.Update(reinterpret_cast<const uint8*>(&Value), sizeof(Value)); };
                for (const auto& Seed : Result.Publication->Seeds)
                { Feed(Seed.cell); Feed(Seed.value); Feed(Seed.id); Feed(Seed.kind); }
                FSHAHash Key;
                Hash.Final(); Hash.GetHash(Key.Hash);
                UE_LOG(LogFlowNavigationMeasurements, Display,
                    TEXT("FlowNumericInputs terrain=%llu component=%u key=%s interior=%u borders=%u"),
                    Step.Terrain->Identity, uint32(O->Policy->Policy.Contexts[Index].Component.Anchor),
                    *Key.ToString(), Step.NeedsInterior ? 1u : 0u, uint32(O->Policy->IncomingSetByContext[Index]));
            }
            if (Result.Ok && !Result.Reused && Result.PeerStep == INDEX_NONE && Step.HasBatchDependency)
                ++Measurements.BatchedDependentFieldSteps;
            if (ReusedField) ++Measurements.LocalFieldReuses;
            else if (Result.Reused || Result.PeerStep != INDEX_NONE) ++Measurements.BoundaryReuses;
            else if (Step.NeedsInterior) ++Measurements.LocalFieldSolveCompletions;
            else ++Measurements.BoundarySolves;
            Measure(!Result.Ok ? TEXT("local_solve_rejected") : ReusedField ? TEXT("local_field_reused")
                : Result.Reused || Result.PeerStep != INDEX_NONE ? TEXT("local_boundary_reused") : Step.NeedsInterior ? TEXT("local_solve_completed") : TEXT("local_boundary_completed"),
                O->Domain->Identity, O->Identity, Step.Terrain->Tile,
                1000 * (FPlatformTime::Seconds() - J.DispatchedAt), Result.WorkerSeconds * 1000);
            if (!Result.Ok || (Step.NeedsInterior && !Result.Field) || !Result.Publication)
            {
                O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop(); O->Error = Result.Error.IsEmpty() ? TEXT("Local field did not publish") : Result.Error;
                O->Gate->Current.store(false); Change(); break;
            }
            auto& N = O->Nodes.at(Index);
            if (Step.Existing && (!N.Publication || !SamePublication(*N.Publication, *Result.Publication)
                || (N.MaterializedHash && N.MaterializedHash != Result.Hash)
                || N.Publication->CompleteTerrainKey != Step.Terrain->CompleteKey))
            {
                // A changed reconstruction is a semantic replacement. No upstream
                // field may retain its old proof while this output changes.
                O->Gate->Current.store(false); Restart.insert(O); break;
            }
            const uint64 FieldBytes = Result.Field ? Result.Field->diagnostics().owned_array_capacity_bytes + sizeof(R::FInterior) : 0;
            // A pinned reader may retain an older interior wrapper around the same
            // field arrays. The replacement publication owns its additional wrapper.
            const uint64 BorderBytes = Step.Existing ? 0 : PublicationBytes(*Result.Publication)
                + (ReusedField ? sizeof(R::FInterior) : 0);
            const uint64 NewFieldBytes = ReusedField ? 0 : FieldBytes;
            if (NewFieldBytes + BorderBytes > Step.ReservedBytes)
            {
                O->Failed = true; O->Gate->Current.store(false); O->Stop.request_stop(); O->Error = TEXT("Local field exceeded its reserved working set");
                O->Gate->Current.store(false); Change(); break;
            }
            // Transfer the step's reservation to measured output owners on the game thread.
            Step.OutputOwner.Reset();
            if (Result.Reused)
            {
                const auto Component = O->Policy->Policy.Contexts[Index].Component.Anchor;
                const auto [Begin, End] = RetiredFields.equal_range({Step.Terrain->Identity, Component});
                const auto Used = std::find_if(Begin, End, [&](const auto& Entry) { return Entry.second == Result.Reused; });
                if (Used != End) RetiredFields.erase(Used);
            }
            if (!Step.Existing)
            {
                auto BoundaryOwner = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::BoundaryPublication, BorderBytes);
                check(BoundaryOwner->IsValid()); Result.Publication->Lease = BoundaryOwner->Lease();
                N.Publication = Result.Publication; N.PublicationOwner = MoveTemp(BoundaryOwner);
                if (Step.Offered)
                {
                    Step.Offered->Commit = FDecodeInput::ECommit::Accepted;
                    Step.Offered->Charge.Reset();
                    Step.Offered->Charge = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::Metadata,
                        sizeof(FDeferredBoundary) + 384);
                    check(Step.Offered->Charge->IsValid());
                }
            }
            if (Step.Existing && !N.MaterializedHash && Result.Field) ++Measurements.BoundaryMaterializations;
            N.MaterializedHash = Result.Hash;
            if (Result.Field)
            {
                auto FieldOwner = Result.PeerStep != INDEX_NONE ? O->Nodes.at(J.Steps[Result.PeerStep].Index).FieldOwner
                    : ReusedField ? Result.Reused->FieldOwner
                    : MakeShared<C::FAccountedOwner>(Ledger, C::EMemoryCategory::CompletedField, FieldBytes);
                check(FieldOwner->IsValid());
                auto Interior = std::make_shared<R::FInterior>(); Interior->Terrain = Step.Terrain;
                Interior->Publication = N.Publication; Interior->Field = std::move(Result.Field); Interior->Lease = FieldOwner->Lease();
                N.Interior = std::move(Interior); N.FieldOwner = MoveTemp(FieldOwner);
                N.Waiting = EFlowNavigationSampleStatus::Guidance; FirstDemandedReady(O, Index);
            }
            N.LastUse = ++Clock;
            Change();
        }
        It = Jobs.erase(It);
    }
    } while (WaitingForCommit && Jobs.size() < Before);
    for (const auto& O : Restart)
    {
        O->Stop.request_stop();
        for (auto It = Jobs.begin(); It != Jobs.end();)
        {
            if (It->second->Objective == O && !It->second->Future.IsValid())
            { Admission.RemovePending(It->first); It = Jobs.erase(It); }
            else ++It;
        }
        O->Identity = NewIdentity(); ++O->Revision; O->RequestedAt = FPlatformTime::Seconds(); O->FirstDemandedReady = false;
        O->MeasuredOccupiedCoverage = false;
        O->Policy.reset(); O->PolicyOwner.Reset(); O->Nodes.clear();
        O->Gate = std::make_shared<R::FGate>(); O->Stop = std::stop_source{}; O->Building = false;
        for (auto& B : Bindings) if (B.second.Objective == O)
        {
            B.second.Gate->Current.store(false); B.second.Gate = std::make_shared<R::FGate>();
            B.second.Generation = NewIdentity(); B.second.ClearFollowers(); B.second.Demands.clear(); B.second.Read.Reset();
        }
        InputsChanged();
    }
}

void FFlowNavigationHierarchicalManager::FImpl::PrepareAdmission()
{
    // An already queued job must still be able to free cold cache entries,
    // otherwise a failed Admit could strand it forever behind those entries.
    for (auto& Pair : Jobs)
    {
        auto& J = *Pair.second;
        if (J.Future.IsValid() || !Live(J.Objective)) continue;
        Evict(J.Demand.ReservationBytes);
        const auto M = Ledger.Snapshot();
        const bool Fits = J.Demand.ReservationBytes <= M.Budget && M.Total <= M.Budget - J.Demand.ReservationBytes;
        if (!Fits) RequestReclaimableGC();
        for (const auto& Step : J.Steps)
            Waiting(J.Objective->Nodes.at(Step.Index), Fits
                ? EFlowNavigationSampleStatus::WaitingLocalField : EFlowNavigationSampleStatus::WaitingForBudget);
    }
}

void FFlowNavigationHierarchicalManager::FImpl::RetireUnused()
{
    bool FirstRetirement = true;
    for (auto It = Objectives.begin(); It != Objectives.end();)
    {
        const auto O = It->second;
        if (Live(O)) { ++It; continue; }
        // Keep only one transition. Cancellation or release of the final
        // consumer drops all cached solutions, including their ledger owners.
        if (FirstRetirement) { RetiredFields.clear(); FirstRetirement = false; }
        const bool Replacement = O->Replaced && std::any_of(Objectives.begin(), Objectives.end(), [&](const auto& Pair)
        { return Pair.second->Domain->Manifest == O->Domain->Manifest && Live(Pair.second); });
        if (Replacement) RetainFields(*O);
        O->Gate->Current.store(false); O->Stop.request_stop();
        // A normal cancellation must never wait for an old goal's traffic worker.
        O->Traffic.Retire(RetiredTraffic);
        for (auto J = Jobs.begin(); J != Jobs.end();)
        {
            if (J->second->Objective == O && !J->second->Future.IsValid())
            { Admission.RemovePending(J->first); J = Jobs.erase(J); }
            else ++J;
        }
        It = Objectives.erase(It);
    }
    for (auto It = Domains.begin(); It != Domains.end();)
    {
        const auto D = It->second;
        const bool Used = std::any_of(Objectives.begin(), Objectives.end(), [&](const auto& O) { return O.second->Domain == D; });
        if (Used) { ++It; continue; }
        D->Gate->Current.store(false); D->Stop.request_stop();
        if (D->GraphHandle) { D->GraphHandle->CancelHandle(); if (D->GraphLoading) --ActiveLoads; }
        Assets->Released(D->GraphTicket);
        D->GraphTicket.reset(); D->GraphHandle.Reset(); D->LoadedGraph.reset(); D->GraphLoading = false;
        for (auto& T : D->Tiles)
        {
            T.second.RejectDeferredFields();
            if (T.second.Handle) { T.second.Handle->CancelHandle(); if (T.second.Loading) --ActiveLoads; }
            Assets->Released(T.second.LoadTicket);
            T.second.LoadTicket.reset(); T.second.Handle.Reset(); T.second.Loaded.reset(); T.second.Loading = false;
        }
        It = Domains.erase(It);
    }
}

bool FFlowNavigationHierarchicalManager::Tick(bool CompletionOnly)
{
    check(IsInGameThread()); if (Impl->Stopping) return false;
    auto& S = *Impl;
    std::erase_if(S.RetiredTraffic, [](const FRetiredTrafficJob& Job) { return Job.Work.IsReady(); });
    if (!CompletionOnly) ++S.WorldTickEpoch;
    for (auto& Pair : S.Objectives)
    {
        auto& Traffic = Pair.second->Traffic;
        const auto& Domain = Pair.second->Domain;
        const bool DomainFresh = S.WorldTickEpoch - Domain->TrafficObservedEpoch <= 2 && Domain->Gate->Current.load();
        const bool Fresh = DomainFresh && Pair.second->Gate->Current.load();
        if (!DomainFresh)
        {
            Domain->Observation.reset();
            Domain->UntilTrafficObservation = 0.;
        }
        if (!Fresh && Traffic.Work.IsValid()) Traffic.DiscardPending = true;
        if (Traffic.Work.IsValid() && Traffic.Work.IsReady())
        {
            auto Result = Traffic.Work.Get();
            Traffic.Work = {};
            Traffic.Scratch.Reset();
            if (Traffic.DiscardPending) Result.clear();
            Traffic.DiscardPending = false;
            if (!Result.empty() || !Traffic.Published.empty())
            {
                uint64 Bytes = 0;
                for (const auto& Entry : Result) Bytes += Entry.second->Field->diagnostics().owned_array_capacity_bytes
                    + Entry.second->Actions.capacity()*sizeof(R::FAction) + 512;
                FOwner Charge;
                if (Bytes) Charge = MakeUnique<C::FAccountedOwner>(S.Ledger, C::EMemoryCategory::CompletedField, Bytes);
                if (Charge && !Charge->IsValid()) { Result.clear(); Charge.Reset(); }
                Traffic.Published = std::move(Result); Traffic.PublishedMemory = MoveTemp(Charge); S.TrafficChanged(*Pair.second);
            }
        }
        if (!Fresh && !Traffic.Published.empty())
        { Traffic.Published.clear(); Traffic.PublishedMemory.Reset(); S.TrafficChanged(*Pair.second); }
    }
    S.ReapPackedReads();
    for (auto& Pair : S.Domains) if (!Pair.second->Failed && !S.Current(*Pair.second))
    {
        Pair.second->Gate->Current.store(false); Pair.second->Stop.request_stop();
        for (auto& B : S.Bindings) if (B.second.Objective && B.second.Objective->Domain == Pair.second
            && B.second.State != EFlowNavigationRequestState::StaleDomain)
        { B.second.State = EFlowNavigationRequestState::StaleDomain; B.second.Status = TEXT("Stale hierarchical generation"); S.Change(); }
    }
    for (const auto& Pair : S.Domains)
        if (Pair.second->Failed || !Pair.second->Gate->Current.load())
            for (auto& Tile : Pair.second->Tiles) Tile.second.RejectDeferredFields();
    for (auto& Job : S.CoarseJobs)
        if (Job && Job->Future.IsReady())
        {
            S.InputsDirty = true;
            auto First = Job->Future.Consume();
            auto Second = std::move(First.SecondTile);
            S.PublishCoarse(*Job, std::move(First));
            if (Job->SecondTile) S.PublishCoarse(*Job->SecondTile, Second ? std::move(*Second) : FCoarseResult{});
            Job.reset();
        }
    S.ReapFields();
    if (!CompletionOnly || S.InputsDirty)
    {
        // Between world ticks a local result only unblocks the next field on
        // the previously computed dependency list. Consumer/asset/policy
        // changes rebuild that list and check outstanding terrain residency.
        S.InputsDirty = false;
        S.CoarseWorkPending = true;
        S.RetireUnused();
        // Hysteresis leaves room for bursty worker and asset reservations. Avoid
        // rematerializing speculative exits on the first release after pressure.
        if (!S.AllowSpeculativeInteriors)
        {
            const auto Memory = S.Ledger.Snapshot();
            if (Memory.Total <= Memory.Budget - Memory.Budget / 4) S.AllowSpeculativeInteriors = true;
        }
        S.CollectDemand();
        const TWeakPtr<FFlowNavigationHierarchicalManager> Weak = AsShared();
        for (auto& Pair : S.Domains)
        {
            auto D = Pair.second; if (!S.Current(*D) || D->Failed) continue;
            S.LoadGraph(D, Weak);
            for (const auto Tile : D->PendingSummaries) { if (S.ActiveLoads >= MaximumAssetReads) break; S.LoadTile(D, Tile, Weak); }
            for (const auto& Pending : D->PendingAnchors) { if (S.ActiveLoads >= MaximumAssetReads) break; S.LoadTile(D, Pending.first, Weak); }
        }
        for (auto& Pair : S.Objectives)
        {
            const auto O = Pair.second; const auto D = O->Domain;
            if (!S.Live(O) || O->Failed || !S.Current(*D)) continue;
            // Goal/occupied/spawn residency is independent of camera streaming.
            for (const auto Tile : O->TerrainDemand) { if (S.ActiveLoads >= MaximumAssetReads) break; S.LoadTile(D, Tile, Weak); }
            if (O->Policy) for (const uint32 I : O->RequiredBuildOrder)
            {
                if (S.ActiveLoads >= MaximumAssetReads) break;
                const auto N = O->Nodes.find(I);
                if (N != O->Nodes.end() && N->second.Publication && !O->NeedsInterior(I)) continue;
                S.LoadTile(D, O->Policy->Policy.Contexts[I].Component.Tile, Weak, true);
            }
        }
    }
    if (S.CoarseWorkPending) for (auto& Slot : S.CoarseJobs)
    {
        if (Slot) continue;
        if (!HasWorkerCapacity()) break;
        Slot = S.StartCoarse();
        if (!Slot) { S.CoarseWorkPending = false; break; }
    }
    S.QueueFields(); S.PrepareAdmission();
    const bool Changed = S.Changed; S.Changed = false; return Changed;
}

EFlowNavigationRequestState FFlowNavigationHierarchicalManager::RequestState(int64 Id, FString& Status, int32* GoalCells) const
{
    const auto It = Impl->Bindings.find(Id);
    if (It == Impl->Bindings.end()) { Status = TEXT("Unavailable"); return EFlowNavigationRequestState::Invalid; }
    const auto& B = It->second;
    if (!B.Objective || B.State == EFlowNavigationRequestState::StaleDomain || !B.Gate->Current.load())
    { Status = B.Status; return B.State; }
    const auto& O = *B.Objective; const auto& D = *O.Domain;
    if (GoalCells && O.Policy) *GoalCells = O.Policy->GoalCellCount;
    if (D.Failed || O.Failed)
    { Status = D.Failed ? D.Error : O.Error; return EFlowNavigationRequestState::Failed; }
    if (!Impl->Current(D)) { Status = TEXT("Stale hierarchical generation"); return EFlowNavigationRequestState::StaleDomain; }
    if (B.WaitingBudget) { Status = TEXT("Waiting for navigation demand budget"); return EFlowNavigationRequestState::Pending; }
    if (!O.Policy) { Status = O.WaitingBudget || D.WaitingBudget ? TEXT("Waiting for navigation budget") : TEXT("Waiting for coarse policy"); return EFlowNavigationRequestState::Pending; }
    for (const uint32 Index : O.Desired)
    {
        if (!std::isfinite(O.Policy->Policy.Contexts[Index].Potential)) continue;
        const auto N = O.Nodes.find(Index);
        if (N == O.Nodes.end() || !N->second.Interior)
        {
            Status = N != O.Nodes.end() && N->second.Waiting == EFlowNavigationSampleStatus::WaitingForBudget
                ? TEXT("Waiting for navigation budget") : TEXT("Waiting for local field or downstream dependency");
            return EFlowNavigationRequestState::Pending;
        }
    }
    Status = TEXT("Ready"); return EFlowNavigationRequestState::Ready;
}

TSharedPtr<const FFlowNavigationChunkReadContext> FFlowNavigationHierarchicalManager::PinReadContext(int64 Id, bool bCache) const
{
    check(IsInGameThread()); TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ReadViewPublication);
    const auto It = Impl->Bindings.find(Id); if (It == Impl->Bindings.end()) return nullptr;
    auto& B = It->second;
    if (bCache && B.Read)
    { ++Impl->Measurements.ReadViewCacheHits; return B.Read; }
    if (bCache) ++Impl->Measurements.ReadViewCacheMisses;
    std::array<H::FTileKey, R::FReadView::MaxInspectionSources> InspectionTiles{};
    size_t InspectionCount = 0;
    const bool InspectWholeDomain = !bCache && B.Objective && B.Objective->Domain->Tiles.size() <= InspectionTiles.size();
    const auto AddInspectionTile = [&](H::FTileKey Tile)
    {
        if (InspectionCount == (InspectWholeDomain ? InspectionTiles.size() : 4u)) return;
        if (std::find(InspectionTiles.begin(), InspectionTiles.begin() + InspectionCount, Tile)
            == InspectionTiles.begin() + InspectionCount) InspectionTiles[InspectionCount++] = Tile;
    };
    if (!bCache)
    {
        for (const bool bImminent : {false, true})
            for (const auto& Demand : B.Demands)
                if (Demand.bImminentCrossing == bImminent) AddInspectionTile(PlainTile(Demand.Tile));
        for (const auto& [Tile, Count] : B.FollowerTileCounts) AddInspectionTile(Tile);
        if (B.Objective) for (const auto& Goal : B.Objective->Goals) AddInspectionTile(Goal.Tile);
        for (const auto& Region : B.Regions) for (const auto Tile : Region.second.Tiles) AddInspectionTile(Tile);
        if (InspectWholeDomain)
            for (const auto& Pair : B.Objective->Domain->Tiles)
                if (Pair.second.Terrain) AddInspectionTile(Pair.first);
    }
    const auto IncludeTile = [&](H::FTileKey Tile)
    { return bCache || std::find(InspectionTiles.begin(), InspectionTiles.begin() + InspectionCount, Tile) != InspectionTiles.begin() + InspectionCount; };
    // Admission and publication must visit exactly the same unique sources.
    // The demand vector is already ordered by tile, stage ID and crossing urgency.
    const auto VisitSources = [&](auto Visit)
    {
        const auto& Objective = B.Objective;
        if (!Objective || !Objective->Policy) return;
        const auto& Policy = *Objective->Policy;
        const auto& Contexts = Policy.Policy.Contexts;
        const auto InEarlierGuidanceRegion = [&](const H::FTileKey& Tile, auto End)
        {
            for (auto Region = B.Regions.begin(); Region != End; ++Region)
                if (Region->second.bRequireGuidance && std::binary_search(Region->second.Tiles.begin(), Region->second.Tiles.end(), Tile))
                    return true;
            return false;
        };
        for (uint32 I : Policy.TerminalContexts)
            if (IncludeTile(Contexts[I].Component.Tile)) Visit(I);
        if (InspectWholeDomain)
            for (const auto& [Index, Node] : Objective->Nodes)
                if (Contexts[Index].TerminalCells.empty() && IncludeTile(Contexts[Index].Component.Tile)) Visit(Index);

        for (const auto& [Tile, Count] : B.FollowerTileCounts) if (IncludeTile(Tile))
            for (uint32 Index : Policy.TileContexts(Tile))
                if (Contexts[Index].TerminalCells.empty() && !(InspectWholeDomain && Objective->Nodes.contains(Index)))
                    Visit(Index);
        // A formation may need a neighbouring terminal tile before any body occupies
        // it. Expose all resident contexts requested by that footprint to its binding.
        for (auto Region = B.Regions.begin(); Region != B.Regions.end(); ++Region)
        {
            if (!Region->second.bRequireGuidance) continue;
            for (const auto& Tile : Region->second.Tiles)
                if (IncludeTile(Tile) && !B.FollowerTileCounts.contains(Tile) && !InEarlierGuidanceRegion(Tile, Region))
                    for (uint32 Index : Policy.TileContexts(Tile))
                        if (Contexts[Index].TerminalCells.empty() && !(InspectWholeDomain && Objective->Nodes.contains(Index)))
                            Visit(Index);
        }
        for (auto First = B.Demands.begin(); First != B.Demands.end();)
        {
            const auto Tile = PlainTile(First->Tile);
            const auto End = std::find_if(First + 1, B.Demands.end(),
                [&](const auto& Demand) { return Demand.Tile != First->Tile; });
            if (IncludeTile(Tile) && !B.FollowerTileCounts.contains(Tile) && !InEarlierGuidanceRegion(Tile, B.Regions.end()))
            {
                const auto Add = [&](uint32 Index)
                {
                    if (Contexts[Index].TerminalCells.empty() && !(InspectWholeDomain && Objective->Nodes.contains(Index)))
                        Visit(Index);
                };
                const bool AllStages = std::any_of(First, End, [&](const auto& Demand)
                {
                    return Demand.StageId <= 0 || uint64(Demand.StageId - 1) >= Contexts.size()
                        || Contexts[size_t(Demand.StageId - 1)].Component.Tile != Tile;
                });
                if (AllStages) for (uint32 Index : Policy.TileContexts(Tile)) Add(Index);
                else for (auto ItDemand = First; ItDemand != End; ++ItDemand)
                    if (ItDemand == First || ItDemand->StageId != (ItDemand - 1)->StageId)
                        Add(uint32(ItDemand->StageId - 1));
            }
            First = End;
        }
    };
    // Admit temporary sets as well as the final immutable view before either
    // grows. Inspection takes a direct reservation and never evicts simulation.
    // Both views can be sampled through this pin. Charge and retain the same
    // one-hop destinations when a measured route adds a physical seam crossing.
    const auto VisitActionLists = [](const FObjective& Objective, const R::FPublication& P, auto Visit)
    {
        Visit(P.Actions);
        const auto& Traffic = Objective.Traffic;
        const auto Measured = Traffic.Published.find(P.Identity);
        if (Measured != Traffic.Published.end() && !Measured->second->Actions.empty())
            Visit(Measured->second->Actions);
    };
    uint64 SourceBound = 0, DestinationBound = 0;
    uint64 TileBound = B.Demands.size() + B.FollowerTileCounts.size();
    for (const auto& Region : B.Regions) TileBound += Region.second.Tiles.size();
    if (B.Objective)
    {
        const auto O = B.Objective; TileBound += O->Goals.size();
        VisitSources([&](uint32 I)
        {
            ++SourceBound;
            if (const auto N = O->Nodes.find(I); N != O->Nodes.end() && N->second.Publication)
                VisitActionLists(*O,*N->second.Publication,[&](const auto& Actions){ DestinationBound += Actions.size(); });
        });
        DestinationBound = FMath::Min<uint64>(DestinationBound, O->Policy ? O->Policy->Policy.Contexts.size() : 0);
        TileBound = FMath::Min<uint64>((bCache ? TileBound : InspectionCount) + DestinationBound, O->Domain->Tiles.size());
    }
    const uint64 NodeBound = SourceBound + DestinationBound;
    const uint64 ViewBytes = sizeof(R::FReadView) + (B.Objective ? B.Objective->Domain->Influences.size() * sizeof(FBox2D) : 0) + SourceBound * 64 + (NodeBound + TileBound) * 288 + 4096;
    if (!bCache)
    {
        const auto Budget = Impl->Ledger.Snapshot();
        const uint64 DebugBytes = Budget.Bytes[size_t(C::EMemoryCategory::Debug)] + Budget.Bytes[size_t(C::EMemoryCategory::DebugGpu)];
        constexpr uint64 DebugLimit = 32ull * 1024ull * 1024ull;
        if (ViewBytes > DebugLimit || DebugBytes > DebugLimit - ViewBytes) return nullptr;
    }
    auto ViewOwner = bCache ? Impl->Reserve(C::EMemoryCategory::Metadata, ViewBytes)
        : MakeUnique<C::FAccountedOwner>(Impl->Ledger, C::EMemoryCategory::Debug, ViewBytes);
    if (!ViewOwner || !ViewOwner->IsValid()) return nullptr;
    std::set<H::FTileKey> ReadTiles;
    for (const auto& Region : B.Regions) for (const auto Tile : Region.second.Tiles) if (IncludeTile(Tile)) ReadTiles.insert(Tile);
    std::set<uint32> ReadNodes;
    if (InspectWholeDomain)
        ReadTiles.insert(InspectionTiles.begin(), InspectionTiles.begin() + InspectionCount);
    if (B.Objective)
    {
        const auto O = B.Objective;
        for (const auto& Goal : O->Goals) if (IncludeTile(Goal.Tile)) ReadTiles.insert(Goal.Tile);
        for (const auto& Demand : B.Demands)
            if (IncludeTile(PlainTile(Demand.Tile))) ReadTiles.insert(PlainTile(Demand.Tile));
        for (const auto& [Tile, Count] : B.FollowerTileCounts)
            if (IncludeTile(Tile)) ReadTiles.insert(Tile);
        VisitSources([&](uint32 I) { ReadNodes.insert(I); });
        // Pin only one physical handoff beyond this binding's occupied contexts.
        // Compact publications retain deeper numerical proofs without interiors.
        const auto SourceNodes = ReadNodes;
        for (uint32 Index : SourceNodes)
        {
            const auto N = O->Nodes.find(Index);
            if (N == O->Nodes.end() || !N->second.Publication) continue;
            VisitActionLists(*O,*N->second.Publication,[&](const auto& Actions)
            {
                for (const auto& A : Actions)
                {
                    ReadNodes.insert(A.DestinationContext);
                    ReadTiles.insert(O->Policy->Policy.Contexts[A.DestinationContext].Component.Tile);
                }
            });
        }
    }
    auto V = std::make_shared<R::FReadView>(); V->Geometry = B.Geometry; V->Binding = B.Generation;
    V->InspectionRevision = Impl->Revision;
    V->InspectionSources = InspectionTiles;
    V->InspectionSourceCount = InspectionCount;
    V->BindingGate = B.Gate; V->Lease = ViewOwner->Lease();
    if (!bCache) V->PassiveOwner = std::shared_ptr<C::FAccountedOwner>(ViewOwner.Release());
    if (!B.Objective)
    {
        V->DomainGate = B.Gate; V->Waiting = B.State == EFlowNavigationRequestState::Cancelled
            ? EFlowNavigationSampleStatus::Cancelled : EFlowNavigationSampleStatus::InvalidGoal;
    }
    else
    {
        const auto O = B.Objective; const auto D = O->Domain;
        V->DomainGuid = D->DomainGuid; V->GridGeneration = D->GridGeneration; V->SourceGeneration = D->SourceGeneration;
        V->HardStampBounds.reserve(D->Influences.size());
        for (const auto& Stamp : D->Influences)
            if (Stamp.Hard) V->HardStampBounds.emplace_back(FVector2D(Stamp.Bounds.Min), FVector2D(Stamp.Bounds.Max));
        V->DomainGate = D->Gate; V->PolicyGate = O->Gate; V->Policy = O->Policy;
        V->DomainIdentity = D->Identity; V->GridIdentity = D->GridIdentity; V->InfluenceIdentity = D->InfluenceIdentity;
        V->Waiting = D->Failed || O->Failed ? EFlowNavigationSampleStatus::Failed
            : B.WaitingBudget || O->WaitingBudget || D->WaitingBudget ? EFlowNavigationSampleStatus::WaitingForBudget : EFlowNavigationSampleStatus::WaitingCoarsePolicy;
        for (const auto Tile : ReadTiles)
            if (const auto T = D->Tiles.find(Tile); T != D->Tiles.end())
            {
                if (T->second.Terrain) V->Terrain.emplace(Tile, T->second.Terrain);
                else V->WaitingTiles.emplace(Tile, T->second.WaitingBudget ? EFlowNavigationSampleStatus::WaitingForBudget : EFlowNavigationSampleStatus::WaitingTerrainChunk);
            }
        for (const uint32 Index : ReadNodes)
            if (const auto N = O->Nodes.find(Index); N != O->Nodes.end())
            {
                auto& Node = V->Nodes.emplace_back(R::FReadNode{Index, N->second.Publication, N->second.Interior, N->second.Waiting});
                if (Node.Interior && Node.Publication && O->Traffic.PublishedMemory)
                    if (const auto Field = O->Traffic.Published.find(Node.Publication->Identity); Field != O->Traffic.Published.end())
                    {
                        Node.TrafficField = Field->second;
                        Node.TrafficLease = O->Traffic.PublishedMemory->Lease();
                    }
            }
    }
    auto P = std::make_shared<FFlowNavigationChunkReadContext::FImpl>(); P->View = std::move(V);
    TSharedPtr<const FFlowNavigationChunkReadContext> View = MakeShareable(new FFlowNavigationChunkReadContext(std::move(P)));
    if (bCache) { B.Read = View; B.ReadOwner = MoveTemp(ViewOwner); }
    return View;
}

TSharedPtr<const FFlowNavigationPreparedDomain> FFlowNavigationHierarchicalManager::PinSpawnTerrain(int64 Id, FVector Position) const
{
    const auto B = Impl->Bindings.find(Id); if (B == Impl->Bindings.end() || !B->second.Objective || !B->second.Gate->Current.load()) return nullptr;
    H::FTileKey Tile; uint16 Cell; if (!B->second.Geometry.Address(Position, Tile, Cell)) return nullptr;
    const auto T = B->second.Objective->Domain->Tiles.find(Tile);
    if (T == B->second.Objective->Domain->Tiles.end() || !T->second.Terrain) return nullptr;
    const auto Terrain = T->second.Terrain;
    return MakeShareable(Terrain->Domain.Get(), [Terrain](const FFlowNavigationPreparedDomain*) {});
}
TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> FFlowNavigationHierarchicalManager::PinSpawnTerrains(int64 Id, const FBox& Bounds, uint64 Consumer) const
{
    check(IsInGameThread()); TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> Out;
    const auto It = Impl->Bindings.find(Id); if (It == Impl->Bindings.end() || !It->second.Objective || !It->second.Gate->Current.load()) return Out;
    auto& B = It->second; const auto D = B.Objective->Domain;
    if (!Bounds.IsValid || Bounds.Min.ContainsNaN() || Bounds.Max.ContainsNaN()) return Out;
    const FBox2D Box(FVector2D(Bounds.Min), FVector2D(Bounds.Max));
    const auto Pin = [&](const FTileEntry& Entry)
    {
        const auto Terrain = Entry.Terrain;
        if (!Terrain) return false;
        Out.Add(MakeShareable(Terrain->Domain.Get(), [Terrain](const FFlowNavigationPreparedDomain*) {}));
        return true;
    };
    const auto Region = B.Regions.find(Consumer);
    if (Region != B.Regions.end() && Region->second.Bounds == Box)
    {
        for (const auto Key : Region->second.Tiles)
            if (!Pin(D->Tiles.at(Key))) return {};
    }
    else if (!VisitSpawnTiles(B, Box, [&](auto, const auto& Entry) { return Pin(Entry); })) return {};
    if (!Out.IsEmpty() && B.Regions.erase(Consumer)) Impl->InputsChanged();
    return Out;
}

bool FFlowNavigationHierarchicalManager::HasWorkerCapacity() const
{
    const auto Active = std::count_if(Impl->CoarseJobs.begin(), Impl->CoarseJobs.end(),
        [](const auto& Job) { return bool(Job); });
    return Active + Impl->Admission.ActiveCount() < 1u + Impl->Admission.GetHierarchyLimit();
}

bool FFlowNavigationHierarchicalManager::HasWork() const
{
    if (Impl->Stopping) return false;
    if (!Impl->Jobs.empty() || !Impl->RetiredTraffic.empty() || Impl->ActiveLoads || Impl->Changed) return true;
    for (const auto& Job : Impl->CoarseJobs) if (Job) return true;
    // Demand and stale UObject changes are coalesced on the owner-thread tick.
    // No sampling call schedules work. A live binding keeps this tick active.
    return std::any_of(Impl->Bindings.begin(), Impl->Bindings.end(), [](const auto& B) { return bool(B.second.Objective); });
}
void FFlowNavigationHierarchicalManager::Stop()
{
    if (!Impl || Impl->Stopping) return;
    Impl->Stopping = true;
    Impl->CompletionSignal->Detach();
    for (auto& Read : Impl->PackedReads) Read->Request->Cancel();
    for (auto& Read : Impl->PackedReads) Read->Request->WaitCompletion();
    Impl->PackedReads.Reset();
    for (auto& B : Impl->Bindings) B.second.Gate->Current.store(false);
    for (auto& O : Impl->Objectives) { O.second->Gate->Current.store(false); O.second->Stop.request_stop(); }
    for (auto& D : Impl->Domains)
    {
        D.second->Gate->Current.store(false); D.second->Stop.request_stop();
        if (D.second->GraphHandle) D.second->GraphHandle->CancelHandle();
        Impl->Assets->Released(D.second->GraphTicket);
        for (auto& T : D.second->Tiles)
        {
            T.second.RejectDeferredFields();
            if (T.second.Handle) T.second.Handle->CancelHandle();
            Impl->Assets->Released(T.second.LoadTicket);
        }
    }
    for (auto& Job : Impl->RetiredTraffic) Job.Work.Wait();
    Impl->RetiredTraffic.clear();
    for (auto& Job : Impl->CoarseJobs)
    {
        if (Job) Job->Future.Wait();
        Job.reset();
    }
    for (auto& J : Impl->Jobs)
    {
        if (J.second->Future.IsValid()) { J.second->Future.Wait(); Impl->Admission.Complete(J.first); }
        else Impl->Admission.RemovePending(J.first);
    }
    Impl->Jobs.clear(); Impl->RetiredFields.clear(); Impl->Bindings.clear(); Impl->Objectives.clear(); Impl->Domains.clear();
    // GC tracker deliberately survives through its delegate until every loaded
    // UObject actually disappears. Its ledger records have shared lifetime.
    Impl->Assets.reset();
}

FFlowNavigationChunkDiagnostics FFlowNavigationHierarchicalManager::Diagnostics() const
{
    check(IsInGameThread()); FFlowNavigationChunkDiagnostics Out; Out.Revision = Impl->Revision;
    Out.InFlightChunkLoads = Impl->ActiveLoads;
    for (const auto& Job : Impl->CoarseJobs)
    {
        if (!Job || Job->Worker->load(std::memory_order_acquire) != EWorkerPhase::Running) continue;
        switch (Job->Kind)
        {
        case ECoarseKind::Graph: ++Out.RunningGraphDecodes; break;
        case ECoarseKind::Policy: ++Out.RunningCoarsePolicies; break;
        case ECoarseKind::Tile: ++Out.RunningTerrainDecodes; break;
        default: ++Out.RunningGraphRebuilds; break;
        }
    }
    for (const auto& Pair : Impl->Jobs)
        if (Pair.second->Worker->load(std::memory_order_acquire) == EWorkerPhase::Running) ++Out.RunningLocalFields;
    double Maximum = 1.;
    for (const auto& Pair : Impl->Objectives)
    {
        const auto O = Pair.second; if (!Impl->Live(O) || !O->Policy) continue;
        for (const auto& Entry : O->Nodes)
        {
            if (!O->ContextDemand[Entry.first].Priority && !Entry.second.Interior) continue;
            if (Out.Tiles.Num() >= 8) { ++Out.OmittedTiles; continue; }
            const auto& Context = O->Policy->Policy.Contexts[Entry.first];
            const auto T = O->Domain->Tiles.find(Context.Component.Tile); if (T == O->Domain->Tiles.end()) continue;
            FFlowNavigationChunkDiagnostic D; D.DomainGuid = O->Domain->DomainGuid;
            D.TileX = Context.Component.Tile.X; D.TileY = Context.Component.Tile.Y; D.StageId = uint64(Entry.first) + 1;
            D.TerrainRevision = T->second.Reference.Revision; D.bTerrainResident = bool(T->second.Terrain);
            D.bFieldResident = bool(Entry.second.Interior); D.FieldPublication = Entry.second.Publication ? Entry.second.Publication->Identity : 0;
            D.State = D.bFieldResident ? EFlowNavigationRequestState::Ready : EFlowNavigationRequestState::Pending;
            D.ObjectiveId = O->Identity; D.PolicyId = O->Policy->Identity; D.InfluenceId = O->Domain->InfluenceIdentity;
            D.bInfluenceDirty = O->Domain->PendingSummaries.contains(Context.Component.Tile)
                || O->Domain->PendingAnchors.contains(Context.Component.Tile);
            D.bWaitingForBudget = Entry.second.Waiting == EFlowNavigationSampleStatus::WaitingForBudget;
            FVector Min = O->Domain->Geometry.TileOrigin(Context.Component.Tile);
            double MinimumZ = MAX_dbl, MaximumZ = -MAX_dbl;
            if (T->second.Terrain) for (double Z : T->second.Terrain->Domain->GroundHeightCm)
                if (FMath::IsFinite(Z))
                {
                    Z += T->second.Terrain->Domain->OriginCm.Z;
                    MinimumZ = FMath::Min(MinimumZ, Z); MaximumZ = FMath::Max(MaximumZ, Z);
                }
            if (MinimumZ != MAX_dbl) Min.Z = MinimumZ;
            D.WorldBounds = FBox(Min, FVector(Min.X + 64 * O->Domain->Geometry.CellSize,
                Min.Y + 64 * O->Domain->Geometry.CellSize, MaximumZ == -MAX_dbl ? Min.Z : MaximumZ));
            const auto SupportedPoint = [&](H::FTileKey Tile, uint16 Cell)
            {
                FVector P = O->Domain->Geometry.TileOrigin(Tile) + FVector((Cell % 64 + .5) * O->Domain->Geometry.CellSize,
                    (Cell / 64 + .5) * O->Domain->Geometry.CellSize, 0);
                const auto Terrain = O->Domain->Tiles.find(Tile); double Z;
                if (Terrain != O->Domain->Tiles.end() && Terrain->second.Terrain && Terrain->second.Terrain->Height(P, Z)) P.Z = Z;
                else P.Z = Min.Z;
                return P;
            };
            if (Entry.second.Publication) for (const auto& V : Entry.second.Publication->Incoming)
                if (std::isfinite(V.Value)) Maximum = FMath::Max(Maximum, V.Value);
            if (std::isfinite(Context.Potential))
            {
                D.bHasPolicyNode = true;
                D.PolicyNode = SupportedPoint(Context.Component.Tile, Context.RepresentativeCell);
                D.PolicyPotentialSeconds = Context.Potential;
                D.MergedAnchorCount = O->Policy->MergedAnchorsByContext[Entry.first];
            }
            for (const auto& Exit : Context.Exits)
            {
                if (D.CrossingWindows.Num() >= 128 || D.PolicyEdges.Num() >= 128) break;
                const auto& W = O->Policy->Graph->Windows[Exit.Window]; if (W.Crossings.empty()) continue;
                const auto SourcePoint = [&](uint16 Cell) { return SupportedPoint(Context.Component.Tile, Cell); };
                const auto DestinationPoint = [&](uint16 Cell) { return SupportedPoint(W.Key.Destination.Tile, Cell); };
                const auto& A = W.Crossings.front(); const auto& B = W.Crossings.back();
                D.CrossingWindows.Add((SourcePoint(A.SourceCell) + DestinationPoint(A.DestinationCell)) * .5);
                D.CrossingWindows.Add((SourcePoint(B.SourceCell) + DestinationPoint(B.DestinationCell)) * .5);
                D.PolicyEdges.Add(SourcePoint(A.SourceCell)); D.PolicyEdges.Add(DestinationPoint(A.DestinationCell));
            }
            if (Entry.second.Publication) for (const auto& A : Entry.second.Publication->Actions)
            {
                if (D.CertifiedExitWorldPositions.Num() >= 64) break;
                D.CertifiedExitWorldPositions.Add(SupportedPoint(Context.Component.Tile, A.SourceCell));
            }
            Out.Tiles.Add(MoveTemp(D));
        }
    }
    Out.IntegrationMaxSeconds = Maximum;
    Out.TerrainLoadRequests = Impl->Measurements.TerrainLoadRequests;
    Out.TerrainAssetCompletions = Impl->Measurements.TerrainAssetCompletions;
    Out.TerrainPublications = Impl->Measurements.TerrainPublications;
    Out.GraphLoadRequests = Impl->Measurements.GraphLoadRequests;
    Out.GraphPublications = Impl->Measurements.GraphPublications;
    Out.LocalFieldSolveCompletions = Impl->Measurements.LocalFieldSolveCompletions;
    Out.LocalFieldReuses = Impl->Measurements.LocalFieldReuses;
    Out.BoundarySolves = Impl->Measurements.BoundarySolves; Out.BoundaryReuses = Impl->Measurements.BoundaryReuses;
    Out.BoundaryMaterializations = Impl->Measurements.BoundaryMaterializations;
    Out.BatchedDependentFieldSteps = Impl->Measurements.BatchedDependentFieldSteps;
    Out.FieldEvictions = Impl->Measurements.FieldEvictions;
    Out.TerrainEvictions = Impl->Measurements.TerrainEvictions;
    Out.ReadViewCacheHits = Impl->Measurements.ReadViewCacheHits;
    Out.ReadViewCacheMisses = Impl->Measurements.ReadViewCacheMisses;
    Out.FieldDemandCacheHits = Impl->Measurements.FieldDemandCacheHits;
    Out.FieldDemandCacheMisses = Impl->Measurements.FieldDemandCacheMisses;
    Out.BudgetWaitTransitions = Impl->Measurements.BudgetWaitTransitions;
    Out.ObjectiveRequests = Impl->Measurements.ObjectiveRequests;
    Out.FirstDemandedFieldPublications = Impl->Measurements.FirstDemandedFieldPublications;
    const auto Memory = Impl->Ledger.Snapshot(); Out.AccountedBytes = Memory.Total + (Impl->Assets ? Impl->Assets->ExcessBytes() : 0); Out.BudgetBytes = Memory.Budget;
    return Out;
}

uint64 FFlowNavigationHierarchicalManager::MemoryExcess() const
{ return Impl && Impl->Assets ? Impl->Assets->ExcessBytes() : 0; }

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNavigationJoinedDecodeCommit,
    "FlowNavigation.U2C.Hierarchy.Runtime.JoinedDecodeCommit", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowNavigationJoinedDecodeCommit::RunTest(const FString&)
{
    auto A = std::make_shared<FDecodeInput>(nullptr), B = std::make_shared<FDecodeInput>(nullptr);
    auto First = std::make_shared<R::FTerrain>(), Second = std::make_shared<R::FTerrain>();
    First->Tile = {0, 0}; Second->Tile = {1, 0};
    FLocalJob Job;
    Job.Objective = std::make_shared<FObjective>(); Job.Objective->Domain = std::make_shared<FDomain>();
    for (auto Input : {A, B}) { FLocalStep Step; Step.Decode = Input; Job.Steps.push_back(std::move(Step)); }
    auto Numbers = UE::Tasks::Launch(UE_SOURCE_LOCATION, [A, B]{ return A->Terrain && B->Terrain; },
        UE::Tasks::Prerequisites(A->Decoded, B->Decoded));
    A->Complete(First);
    TestFalse(TEXT("One decoder leaves multi-input work unstarted"), Numbers.IsCompleted());
    B->Complete(Second);
    TestTrue(TEXT("A worker can use both independently decoded numerical inputs before publication"), Numbers.GetResult());
    Job.Steps[0].Terrain = A->Terrain; Job.Steps[1].Terrain = B->Terrain;
    auto& Tiles = Job.Objective->Domain->Tiles;
    using E = FDecodeInput::ECommit;
    A->Commit = E::Accepted; Tiles[First->Tile].Terrain = First;
    TestTrue(TEXT("One uncommitted domain tile withholds the entire batch"), JoinedCommit(Job,true)==E::Pending);
    B->Commit = E::Accepted; Tiles[Second->Tile].Terrain = Second;
    TestTrue(TEXT("Only both committed input instances release the batch"), JoinedCommit(Job,true)==E::Accepted);
    TestTrue(TEXT("Objective cancellation or stale generation withdraws the whole batch"), JoinedCommit(Job,false)==E::Rejected);
    Tiles[Second->Tile].Terrain = std::make_shared<R::FTerrain>();
    TestTrue(TEXT("Same tile key with a different committed instance rejects the batch"), JoinedCommit(Job,true)==E::Rejected);
    A->Commit=E::Pending; B->Reject();
    TestTrue(TEXT("A corrupt or over-budget peer invalidates even still-pending work"), JoinedCommit(Job,true)==E::Rejected);
    FLocalJob Sibling;
    Sibling.Objective=Job.Objective;
    FLocalStep Consumer;
    auto Border=std::make_shared<FDeferredBoundary>(nullptr);
    Consumer.FutureDependencies.emplace_back(3u,Border);
    Sibling.Steps.push_back(std::move(Consumer));
    TestTrue(TEXT("Computed field work waits for its source boundary's owner commit"), JoinedCommit(Sibling,true)==E::Pending);
    Border->Publication=std::make_shared<R::FPublication>(); Border->Ready.Trigger(); Border->Commit=E::Accepted;
    Sibling.Objective->Nodes[3].Publication=Border->Publication;
    TestTrue(TEXT("The identical published boundary admits its physically dependent sibling"), JoinedCommit(Sibling,true)==E::Accepted);
    Sibling.Objective->Nodes[3].Publication=std::make_shared<R::FPublication>();
    TestTrue(TEXT("A numerically similar replacement cannot release an older sibling"), JoinedCommit(Sibling,true)==E::Rejected);
    Border->Commit=E::Rejected;
    TestTrue(TEXT("A cancelled sibling producer rejects dependent work"), JoinedCommit(Sibling,true)==E::Rejected);
    auto Cancelled = std::make_shared<FDecodeInput>(nullptr);
    auto Waiting = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Cancelled]{ return bool(Cancelled->Terrain); },
        UE::Tasks::Prerequisites(Cancelled->Decoded));
    Cancelled->Reject(); Cancelled->Complete(First);
    TestFalse(TEXT("Cancelled decode wakes workers and refuses a late successful result"), Waiting.GetResult());
    C::FMemoryLedger Ledger(16384);
    auto Reservation = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, 12000);
    B->ProvisionalCharge=Reservation->Lease();
    Reservation.Reset();
    TestEqual(TEXT("Discarded provisional input remains charged while a numerical reader retains it"), Ledger.Snapshot().Total,uint64(12000));
    TestFalse(TEXT("A retained charge cannot be admitted a second time"), Ledger.TryReserve(C::EMemoryCategory::InFlight,8000));
    B->ProvisionalCharge={};
    TestEqual(TEXT("Last provisional reader releases the original bytes"), Ledger.Snapshot().Total,uint64(0));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowHierarchyIncomingFacesTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.IncomingBorderUnion",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowHierarchyIncomingFacesTest::RunTest(const FString&)
{
    const auto Cell = [](H::ESide SourceSide, uint16 Offset) -> uint16
    {
        switch (SourceSide)
        {
        case H::ESide::East: return Offset * 64;
        case H::ESide::West: return Offset * 64 + 63;
        case H::ESide::North: return Offset;
        default: return 63 * 64 + Offset;
        }
    };
    FIncomingFaces AllFaces;
    std::set<uint16> Perimeter;
    for (auto Side : {H::ESide::North, H::ESide::South, H::ESide::East, H::ESide::West})
        for (uint16 First = 0; First < 64; ++First)
            for (uint16 Last = First; Last < 64; ++Last)
            {
                H::FWindowKey Window;
                Window.Side = Side; Window.FirstOffset = First; Window.LastOffset = Last;
                FIncomingFaces Faces;
                Faces.Add(Window); AllFaces.Add(Window);
                std::vector<uint16> Expected;
                for (uint16 Offset = First; Offset <= Last; ++Offset) Expected.push_back(Cell(Side, Offset));
                if (Faces.Cells() != Expected) { AddError(TEXT("A portal interval lost or reordered a physical cell")); return false; }
                Perimeter.insert(Expected.begin(), Expected.end());
            }
    TestTrue(TEXT("Repeated and overlapping portals share one copy of each corner"), AllFaces.Cells() == std::vector<uint16>(Perimeter.begin(), Perimeter.end()));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowHierarchyOccupiedDependenciesTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.OccupiedDependencies",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowHierarchyOccupiedDependenciesTest::RunTest(const FString&)
{
    FObjective O;
    O.Policy = std::make_shared<R::FPolicyData>();
    auto& Nodes = O.Policy->Policy.Contexts;
    Nodes.resize(8);
    Nodes[3].Exits = {{0, 0}};
    Nodes[4].Exits = {{1, 1}};
    Nodes[5].Exits = {{2, 2}};
    Nodes[6].Exits = {{3, 3}, {4, 4}};
    Nodes[7].Exits = {{5, 4}, {6, 5}};
    O.Nodes[4].Publication = std::make_shared<R::FPublication>();
    O.ContextDemand.resize(Nodes.size());
    O.SetDemand(7, C::EDemandPriority::ImminentCrossing);
    O.SetDemand(6, C::EDemandPriority::Occupied);
    O.BuildRequiredOrder(true);
    TestTrue(TEXT("The occupied branch is ready before the crossing and shared dependency is emitted once"),
        O.RequiredBuildOrder == std::vector<uint32>{0, 3, 4, 6, 2, 5, 7});
    TestTrue(TEXT("Only the physical source and its imminent exits require complete interiors"),
        O.NeedsInterior(6) && O.NeedsInterior(3) && O.NeedsInterior(4) && !O.NeedsInterior(0));
    TestTrue(TEXT("A dependency shared with a crossing inherits occupied urgency"),
        O.ContextDemand[4].WorkPriority == C::EDemandPriority::Occupied && O.ContextDemand[4].ConsumerRoot == 6);
    TestFalse(TEXT("A compact publication already owns its downstream proof"), O.ContextDemand[1].Required);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowHierarchyNumericPeersTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.NumericPeers",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowHierarchyNumericPeersTest::RunTest(const FString&)
{
    R::FTerrain Terrain;
    Terrain.Grid.geometry = {4, 4, .5, {0, 0}};
    Terrain.Grid.identity = {31, 1};
    Terrain.Grid.blocked.assign(16, 0);
    Terrain.Grid.slowness.assign(16, 1.);
    Terrain.Topology.ComponentByCell.assign(16, 0);
    auto A = std::make_shared<R::FPublication>();
    A->Identity = 42; A->Context = 3;
    A->Seeds = {{0, 3., 1, fn::BoundaryKind::continuation}};
    A->Actions = {{5, 7, 0, 63, 101}};
    auto B = std::make_shared<R::FPublication>(*A);
    B->Identity = 43; B->Context = 4;
    B->Actions[0] = {6, 8, 0, 4032, 102};
    const std::vector<uint16> Union{3, 12, 15}, Requested{12, 15};
    const auto Compact = SolveLocal(Terrain, A, 0, Union, false, {}, nullptr, {}, {});
    const auto Cold = SolveLocal(Terrain, B, 0, Requested, true, {}, nullptr, {}, {});
    if (!TestTrue(TEXT("Independent compact and full solves completed"), Compact.Ok && Cold.Ok)) return false;
    const auto Reused = SolveLocal(Terrain, B, 0, Requested, false, {}, &Compact.Publication->Incoming, {}, {});
    if (!TestTrue(TEXT("Complete numeric input matches across different actions"), SameSeeds(A->Seeds, B->Seeds) && Reused.Ok)) return false;
    TestEqual(TEXT("Only requested border cells enter the new proof"), Reused.Publication->Incoming.size(), Requested.size());
    for (const uint16 Cell : Requested)
    {
        const auto* Value = Reused.Publication->Border(Cell);
        TestTrue(TEXT("Border subset equals the independent full solve bit for bit"),
            Value && SameBits(Value->Value, Cold.Field->values()[Cell]) && Value->State == Cold.Field->cell_states()[Cell]);
    }
    const auto* Exit = Reused.Publication->FindAction(1);
    TestTrue(TEXT("Reused values retain the new stage, action and downstream publication"),
        Reused.Publication->Context == 4 && Reused.Publication->Identity == 43 && Exit
        && Exit->Window == 6 && Exit->DestinationContext == 8 && Exit->DestinationPublication == 102);
    B->Seeds[0].value = std::nextafter(3., 4.);
    TestFalse(TEXT("One ULP of offered cost prevents sharing"), SameSeeds(A->Seeds, B->Seeds));
    B->Seeds = A->Seeds; B->Seeds[0].id = 2;
    TestFalse(TEXT("Different local action IDs prevent sharing"), SameSeeds(A->Seeds, B->Seeds));
    B->Seeds = A->Seeds; B->Seeds[0].kind = fn::BoundaryKind::terminal;
    TestFalse(TEXT("Terminal and continuation offers remain distinct"), SameSeeds(A->Seeds, B->Seeds));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowHierarchyTrafficRetirementTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.TrafficJobRetirement",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowHierarchyTrafficRetirementTest::RunTest(const FString&)
{
    C::FMemoryLedger Ledger(32768);
    std::vector<FRetiredTrafficJob> Retired;
    TPromise<R::Traffic::FFields> Promise;
    FTrafficUpdate Traffic;
    Traffic.Scratch = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, 4096);
    Traffic.Work = Promise.GetFuture();
    Traffic.Retire(Retired);
    // Completing the promise after retirement models a saturated pool without depending on wall time.
    TestFalse(TEXT("The cancelled domain no longer owns the worker"), Traffic.Work.IsValid());
    TestTrue(TEXT("The unfinished worker remains available for teardown"), Retired.size() == 1 && !Retired.front().Work.IsReady());
    TestEqual(TEXT("Its scratch remains charged"), Ledger.Snapshot().Total, uint64(4096));
    Promise.SetValue(R::Traffic::FFields{});
    std::erase_if(Retired, [](const FRetiredTrafficJob& Job) { return Job.Work.IsReady(); });
    TestTrue(TEXT("Completed cancelled work can be reaped by the next tick"), Retired.empty());
    TestEqual(TEXT("Reaping releases the remaining reservation"), Ledger.Snapshot().Total, uint64(0));
    std::array<FTrafficUpdate,100> Goals;
    constexpr size_t RefreshLimit=4;
    size_t Active=0;
    for (auto& Goal : Goals)
    {
        Goal.LastObservation=1;
        if (Goal.NeedsObservation(2) && Goal.HasWorkerSlot(Active,RefreshLimit)) ++Active;
    }
    TestEqual(TEXT("One hundred refreshing goals respect the native worker budget"),Active,RefreshLimit);
    auto& Late=Goals.back();
    Late.FirstDemandReady=true;
    TestTrue(TEXT("A newly usable destination can price immediately alongside four unfinished refreshes"),
        Late.NeedsObservation(2) && Late.HasWorkerSlot(Active,RefreshLimit));
    TPromise<R::Traffic::FFields> Computing;
    Late.Work=Computing.GetFuture();
    Late.FirstDemandReady=false;
    Late.LastObservation=2;
    TestFalse(TEXT("An unfinished destination cannot queue duplicate work against fresher observations"),Late.NeedsObservation(3));
    auto& Next=Goals[Goals.size()-2];
    Next.FirstDemandReady=true;
    TestFalse(TEXT("Many new destinations cannot exceed the extra command slot"),Next.HasWorkerSlot(Active+1,RefreshLimit));
    Computing.SetValue(R::Traffic::FFields{});
    Late.Work.Get(); Late.Work={};
    TestFalse(TEXT("A completed request reuses the already integrated measurement"),Late.NeedsObservation(2));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowHierarchyObsoleteProofTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.ObsoleteProofOwnership",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowHierarchyObsoleteProofTest::RunTest(const FString&)
{
    FObjective O;
    for (uint32 I = 0; I < 8; ++I) O.Nodes[I].Publication = std::make_shared<R::FPublication>();
    auto OldParent = std::make_shared<R::FPublication>();
    OldParent->Dependencies.push_back(O.Nodes[0].Publication);
    O.Nodes[1].Publication = std::move(OldParent);
    O.ContextDemand.resize(8);
    O.SetDemand(2, C::EDemandPriority::Occupied);
    O.ContextDemand[3].Lookahead = true;
    O.ContextDemand[4].Required = true;
    O.Nodes[5].Scheduled = true;
    auto FramePin = O.Nodes[6].Publication;
    O.Nodes[7].Interior = std::make_shared<R::FInterior>();
    TestTrue(TEXT("A stale upstream root can be evicted"), O.ReclaimUnusedProofs([] { return true; }));
    TestTrue(TEXT("Eviction stops when its reservation fits"), O.Nodes.contains(0) && !O.Nodes.contains(1));
    TestTrue(TEXT("Its now-unreferenced downstream proof can be reclaimed"), O.ReclaimUnusedProofs([] { return false; }));
    TestTrue(TEXT("Demanded, imminent, dependency, scheduled, external and interior nodes survive"), O.Nodes.size() == 6);
    TestFalse(TEXT("Remaining clients retain their exact proof"), O.ReclaimUnusedProofs([] { return false; }));
    FramePin.reset();
    TestTrue(TEXT("Releasing the external view permits eviction"), O.ReclaimUnusedProofs([] { return false; }) && !O.Nodes.contains(6));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNavigationHierarchyTerrainInputOwnershipTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.TerrainInputOwnership",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowNavigationHierarchyTerrainInputOwnershipTest::RunTest(const FString&)
{
    C::FMemoryLedger Ledger(4ull * 1024ull * 1024ull);
    auto Terrain = std::make_shared<R::FTerrain>();
    TSharedPtr<FFlowNavigationPreparedDomain> Prepared = MakeShared<FFlowNavigationPreparedDomain>();
    Prepared->Width = Prepared->Height = 64; Prepared->CellSizeCm = 100;
    Prepared->Blocked.Init(0, 4096); Prepared->Reasons.Init(uint8(EFlowNavigationCellReason::Free), 4096);
    Prepared->GroundHeightCm.Init(0, 4096); Prepared->CornerHeightsCm.Init(0, 16384);
    Terrain->Domain = Prepared; Prepared.Reset();
    Terrain->Grid.blocked.assign(4096, 0); Terrain->Grid.slowness.assign(4096, 1.);
    if (!TestEqual(TEXT("Literal portable blocked vector capacity"), uint64(Terrain->Grid.blocked.capacity()), uint64(4096))
        || !TestEqual(TEXT("Literal portable slowness vector capacity"), uint64(Terrain->Grid.slowness.capacity()), uint64(4096))) return false;
    const auto Bytes = TerrainStorageBytes(*Terrain);
    // Independent literal 64x64 storage oracle: one byte of occupancy and one
    // eight-byte slowness value per cell, plus the embedded grid and its owner.
    const uint64 ExpectedInput = 4096ull * 9 + sizeof(fn::IsotropicGrid) + 128;
    TestEqual(TEXT("Portable input owns its actual vectors and header"), Bytes.PortableInput, ExpectedInput);
    constexpr uint64 AdmissionBytes = 1024ull * 1024ull;
    if (!TestTrue(TEXT("Combined terrain/input publication fits its prior admission"), Bytes.Total() <= AdmissionBytes)) return false;
    auto Reservation = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, AdmissionBytes);
    if (!TestTrue(TEXT("Decode reservation admitted"), Reservation->IsValid())) return false;
    Reservation.Reset();
    TSharedPtr<C::FAccountedOwner> TerrainOwner, InputOwner;
    AttachTerrainAccounting(Ledger, *Terrain, Bytes, TerrainOwner, InputOwner);
    auto Snapshot = Ledger.Snapshot();
    TestEqual(TEXT("Resident portable category is exact and nonzero"), Snapshot.Bytes[size_t(C::EMemoryCategory::PortableInput)], ExpectedInput);
    TestEqual(TEXT("Prepared terrain remains separately owned"), Snapshot.Bytes[size_t(C::EMemoryCategory::Terrain)], Bytes.Terrain);
    TestEqual(TEXT("Publication does not double-count admission or grid storage"), Snapshot.Total, Bytes.Total());

    auto Reader = Terrain;
    TSharedPtr<const FFlowNavigationPreparedDomain> Spawn =
        MakeShareable(Terrain->Domain.Get(), [Terrain](const FFlowNavigationPreparedDomain*) {});
    auto DomainOnly = Terrain->Domain;
    Terrain.reset(); TerrainOwner.Reset(); InputOwner.Reset();
    Snapshot = Ledger.Snapshot();
    TestEqual(TEXT("Cache removal retires both allocations while whole-terrain pins survive"),
        Snapshot.Bytes[size_t(C::EMemoryCategory::RetiredPinned)], Bytes.Total());
    TestEqual(TEXT("Retirement does not claim portable input is still cache-owned"),
        Snapshot.Bytes[size_t(C::EMemoryCategory::PortableInput)], uint64(0));
    Reader.reset();
    TestEqual(TEXT("Spawn-style pin keeps the complete portable input alive"), Ledger.Snapshot().Total, Bytes.Total());
    Spawn.Reset();
    TestEqual(TEXT("Final whole-terrain pin frees portable arrays despite a remaining domain-only pin"), Ledger.Snapshot().Total, Bytes.Terrain);
    TestEqual(TEXT("Domain-only pin keeps just the retired terrain charge"),
        Ledger.Snapshot().Bytes[size_t(C::EMemoryCategory::RetiredPinned)], Bytes.Terrain);
    DomainOnly.Reset();
    TestEqual(TEXT("Final prepared-domain release frees the remaining charge"), Ledger.Snapshot().Total, uint64(0));
    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNavigationPreActorCompletionTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.PreActorCompletion",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowNavigationPreActorCompletionTest::RunTest(const FString&)
{
    int32 Calls = 0;
    auto Signal = MakeShared<FHierarchyCompletionSignal, ESPMode::ThreadSafe>([&Calls] { ++Calls; });
    TStrongObjectPtr<UWorld> Owner(NewObject<UWorld>());
    TStrongObjectPtr<UWorld> Other(NewObject<UWorld>());
    Signal->Attach(Owner.Get());
    Signal->Notify(); Signal->Notify();
    Signal->PreActorTick(Other.Get(), LEVELTICK_All, 0.f);
    TestEqual(TEXT("Another world's tick leaves the completion pending"), Calls, 0);
    Signal->PreActorTick(Owner.Get(), LEVELTICK_All, 0.f);
    Signal->PreActorTick(Owner.Get(), LEVELTICK_All, 0.f);
    TestEqual(TEXT("The owner world's first opportunity consumes coalesced work once"), Calls, 1);
    FTaskGraphInterface::Get().ProcessThreadUntilIdle(ENamedThreads::GameThread);
    TestEqual(TEXT("A subsequent graph callback does not process already delivered work"), Calls, 1);
    Signal->Notify();
    FTaskGraphInterface::Get().ProcessThreadUntilIdle(ENamedThreads::GameThread);
    TestEqual(TEXT("A world with no intervening simulation tick still receives completions"), Calls, 2);
    Signal->Notify();
    Signal->Detach();
    FTaskGraphInterface::Get().ProcessThreadUntilIdle(ENamedThreads::GameThread);
    TestEqual(TEXT("A pending callback cannot enter the owner after teardown"), Calls, 2);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNavigationHierarchyAssetTicketOwnershipTest,
    "FlowNavigation.U2C.Hierarchy.Runtime.AssetTicketOwnership",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowNavigationHierarchyAssetTicketOwnershipTest::RunTest(const FString&)
{
    constexpr uint64 PayloadSize = 64ull * 1024;
    TStrongObjectPtr<UFlowNavigationTerrainChunk> Asset(NewObject<UFlowNavigationTerrainChunk>(
        GetTransientPackage(), NAME_None, RF_Transient));
    Asset->TerrainBytes.SetNumZeroed(int32(PayloadSize));
    // This literal fixture owns one byte buffer. Every other dynamic member is
    // default-empty. Its independent native-size oracle does not use the tracker.
    const uint64 NativeBytes = sizeof(UFlowNavigationTerrainChunk) + Asset->TerrainBytes.GetAllocatedSize();
    C::FMemoryLedger Ledger(4ull * 1024 * 1024);
    const auto Tracker = std::make_shared<FAssetCharges>(Ledger);
    constexpr uint64 AdmissionBytes = 128ull * 1024;
    auto InitialReservation = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, AdmissionBytes);
    if (!TestTrue(TEXT("Fixture load is admitted"), InitialReservation->IsValid())) return false;
    auto Initial = Tracker->Begin(FSoftObjectPath(Asset.Get()), MoveTemp(InitialReservation), AdmissionBytes);
    uint64 Unused = 0;
    if (!TestTrue(TEXT("Initial native asset charge fits"), Tracker->Finish(Initial, Asset.Get(), Unused))) return false;
    Tracker->Released(Initial); Initial.reset();
    const auto Baseline = Ledger.Snapshot();
    if (!TestEqual(TEXT("One literal native payload is charged"),
        Baseline.Bytes[size_t(C::EMemoryCategory::TerrainAsset)], NativeBytes)) return false;
    for (int32 Iteration = 0; Iteration < 1000; ++Iteration)
    {
        auto Reservation = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, AdmissionBytes);
        if (!Reservation->IsValid()) { AddError(TEXT("Duplicate load exhausted a bounded ledger")); return false; }
        auto Ticket = Tracker->Begin(FSoftObjectPath(Asset.Get()), MoveTemp(Reservation), AdmissionBytes);
        if (!Tracker->Finish(Ticket, Asset.Get(), Unused)) { AddError(TEXT("Duplicate asset charge was rejected")); return false; }
        Tracker->Released(Ticket);
        if (Tracker->Entries.Num() != 1)
        { AddError(TEXT("Completed duplicate tickets accumulated before any GC")); return false; }
        Ticket.reset(); // Models the final completion callback capture releasing.
        const auto Current = Ledger.Snapshot();
        if (Current.Total != Baseline.Total || Current.Bytes != Baseline.Bytes)
        {
            AddError(FString::Printf(TEXT("Duplicate ticket %d retained metadata or a second payload charge"), Iteration));
            return false;
        }
    }
    TestEqual(TEXT("One thousand cached loads retain one primary ticket"), Tracker->Entries.Num(), 1);

    // Cancellation may suppress the completion delegate. Without invoking GC,
    // the unresolved load allowance must remain owned by the native-GC tracker.
    constexpr uint64 CancelledBytes = 4096;
    auto CancelledReservation = MakeUnique<C::FAccountedOwner>(Ledger, C::EMemoryCategory::InFlight, CancelledBytes);
    auto Cancelled = Tracker->Begin(FSoftObjectPath(TEXT("/Engine/Transient.U2C_UnresolvedTicketFixture")),
        MoveTemp(CancelledReservation), CancelledBytes);
    Tracker->Released(Cancelled); Cancelled.reset();
    TestEqual(TEXT("Unresolved cancellation retains its complete admission"), Ledger.Snapshot().Total, Baseline.Total + CancelledBytes);
    TestEqual(TEXT("Unresolved cancellation remains tracked until native GC"), Tracker->Entries.Num(), 2);

    TStrongObjectPtr<UFlowNavigationTerrainChunk> OversizeAsset(NewObject<UFlowNavigationTerrainChunk>(
        GetTransientPackage(), NAME_None, RF_Transient));
    OversizeAsset->TerrainBytes.SetNumZeroed(int32(PayloadSize));
    const uint64 OversizeNativeBytes = sizeof(UFlowNavigationTerrainChunk) + OversizeAsset->TerrainBytes.GetAllocatedSize();
    constexpr uint64 ShortAdmission = 32ull * 1024;
    C::FMemoryLedger ShortLedger(ShortAdmission + 512);
    const auto ShortTracker = std::make_shared<FAssetCharges>(ShortLedger);
    auto ShortReservation = MakeUnique<C::FAccountedOwner>(ShortLedger, C::EMemoryCategory::InFlight, ShortAdmission);
    auto Oversize = ShortTracker->Begin(FSoftObjectPath(OversizeAsset.Get()), MoveTemp(ShortReservation), ShortAdmission);
    const uint64 AdmittedPayload = Oversize->Bytes;
    TestFalse(TEXT("Underdeclared native allocation fails closed"), ShortTracker->Finish(Oversize, OversizeAsset.Get(), Unused));
    ShortTracker->Released(Oversize); Oversize.reset();
    TestEqual(TEXT("Known native excess remains explicit"), ShortTracker->ExcessBytes(), OversizeNativeBytes - AdmittedPayload);
    const auto ShortSnapshot = ShortLedger.Snapshot();
    TestEqual(TEXT("Admitted native bytes plus explicit excess equal actual payload"),
        ShortSnapshot.Bytes[size_t(C::EMemoryCategory::TerrainAsset)] + ShortTracker->ExcessBytes(), OversizeNativeBytes);
    TestEqual(TEXT("Underdeclared payload retains its original admitted total"), ShortSnapshot.Total, ShortSnapshot.Budget);
    // No CollectGarbage or synthetic GC broadcast: native completion owns final
    // retirement after these transient strong fixture references leave scope.
    return true;
}
#endif
