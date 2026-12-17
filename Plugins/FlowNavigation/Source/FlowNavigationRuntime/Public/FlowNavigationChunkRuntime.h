#pragma once

#include "CoreMinimal.h"
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace UE::FlowNavigation::Chunked
{
inline constexpr int64 TileSide = 64;
inline constexpr uint64 DevelopmentBudgetBytes = 384ull * 1024ull * 1024ull;

struct FLOWNAVIGATIONRUNTIME_API FTileCoord
{
    int64 X = 0, Y = 0;
    friend bool operator==(const FTileCoord&, const FTileCoord&) = default;
    friend bool operator<(const FTileCoord& A, const FTileCoord& B)
    { return A.Y != B.Y ? A.Y < B.Y : A.X < B.X; }
};

struct FLOWNAVIGATIONRUNTIME_API FCellAddress
{
    FTileCoord Tile;
    int32 LocalX = 0, LocalY = 0;
};

FLOWNAVIGATIONRUNTIME_API int64 FloorDivide(int64 Value, int64 Divisor);
FLOWNAVIGATIONRUNTIME_API FCellAddress AddressCell(int64 GlobalX, int64 GlobalY);

struct FGenerationIdentity { uint64 Id = 0, Revision = 0; friend bool operator==(const FGenerationIdentity&, const FGenerationIdentity&) = default; };
struct FPublicationIdentity { uint64 Id = 0, Revision = 0; friend bool operator==(const FPublicationIdentity&, const FPublicationIdentity&) = default; };

struct FLOWNAVIGATIONRUNTIME_API FContinuationAction
{
    uint64 ActionId = 0;
    int32 SourceCell = INDEX_NONE;
    FTileCoord DestinationTile;
    int32 DestinationCell = INDEX_NONE;
    double CrossingCostSeconds = 0;
    FPublicationIdentity DownstreamPublication;
    double DownstreamValueSeconds = 0;
};

struct FLOWNAVIGATIONRUNTIME_API FContinuationOffer
{
    int32 SourceCell = INDEX_NONE;
    double ValueSeconds = 0;
    uint64 ActionId = 0;
    friend bool operator==(const FContinuationOffer&, const FContinuationOffer&) = default;
};

enum class EOfferValidation : uint8 { Valid, InvalidValue, ConflictingSourceCell };
FLOWNAVIGATIONRUNTIME_API EOfferValidation CanonicalizeOffers(
    std::span<const FContinuationAction> Actions, std::vector<FContinuationOffer>& OutOffers);

struct FLOWNAVIGATIONRUNTIME_API FRouteStage
{
    uint64 StageId = 0; // Never inferred from Tile.
    FTileCoord Tile;
    FGenerationIdentity TerrainGeneration;
    FGenerationIdentity ObjectiveGeneration;
    FGenerationIdentity InfluenceGeneration;
    std::vector<FContinuationAction> Exits;
};

struct FLOWNAVIGATIONRUNTIME_API FRoutePlan
{
    FGenerationIdentity RouteGeneration;
    std::vector<FRouteStage> Stages;
};

enum class EChunkSampleState : uint8
{
    ReadyGuidance, ContinuationAvailable, WaitingTerrain, WaitingLocalField,
    WaitingDownstream, UnavailableCoverage, Unreachable, InvalidStaleRequest,
    FinalArrival, Failed, WaitingForBudget, WaitingCoarsePolicy
};

enum class EMemoryCategory : uint8
{
    Terrain, PortableInput, CompletedField, InFlight, RetiredPinned, Debug,
    TerrainAsset, CoarseTopologyPolicy, BoundaryPublication, Metadata, DebugGpu, Count
};
struct FLOWNAVIGATIONRUNTIME_API FMemorySnapshot
{
    std::array<uint64, static_cast<size_t>(EMemoryCategory::Count)> Bytes{};
    uint64 Total = 0, Budget = DevelopmentBudgetBytes;
    // World-lifetime high-water of all accepted reservations, including worker scratch.
    uint64 PeakReservedBytes = 0;
    // Advances only when an admitted allocation is actually released.
    uint64 CapacityRevision = 0;
};

// Admission is owner-thread-only. Final lease release is thread safe. Removing a
// cache entry transfers its bytes to RetiredPinned until the final lease drops.
class FLOWNAVIGATIONRUNTIME_API FMemoryLedger
{
public:
    explicit FMemoryLedger(uint64 InBudget = DevelopmentBudgetBytes);
    bool TryReserve(EMemoryCategory Category, uint64 Bytes);
    void Release(EMemoryCategory Category, uint64 Bytes);
    void Reclassify(EMemoryCategory From, EMemoryCategory To, uint64 Bytes);
    FMemorySnapshot Snapshot() const;
private:
    // A lease may outlive the world/manager and be released on another thread.
    // Accounting state survives until that final release. It has no world owner.
    struct FState;
    std::shared_ptr<FState> State;
};

class FLOWNAVIGATIONRUNTIME_API FAccountedLease
{
public:
    FAccountedLease() = default;
    bool IsValid() const { return bool(Record); }
private:
    struct FRecord;
    std::shared_ptr<FRecord> Record;
    explicit FAccountedLease(std::shared_ptr<FRecord> In) : Record(std::move(In)) {}
    friend class FAccountedOwner;
};

// Minimal cache-ownership primitive used by terrain and field caches. Eviction
// reclassifies still-leased bytes as RetiredPinned instead of claiming them freed.
class FLOWNAVIGATIONRUNTIME_API FAccountedOwner
{
public:
    FAccountedOwner(FMemoryLedger& Ledger, EMemoryCategory Category, uint64 Bytes);
    ~FAccountedOwner();
    FAccountedOwner(const FAccountedOwner&) = delete;
    FAccountedOwner& operator=(const FAccountedOwner&) = delete;
    FAccountedLease Lease() const { return FAccountedLease(Record); }
    bool IsValid() const { return bool(Record); }
    bool HasLeases() const { return Record && Record.use_count() > 1; }
    void Evict();
private:
    std::shared_ptr<FAccountedLease::FRecord> Record;
};

struct FLOWNAVIGATIONRUNTIME_API FFieldJobKey
{
    FTileCoord Tile;
    FGenerationIdentity Terrain, Objective, Route;
    uint64 StageId = 0, BoundaryHash = 0;
    uint32 NavigationModel = 0; // 0 retained finite chain, 1 hierarchical policy.
    friend bool operator==(const FFieldJobKey&, const FFieldJobKey&) = default;
    friend bool operator<(const FFieldJobKey& A, const FFieldJobKey& B);
};

enum class EDemandPriority : uint8 { Occupied, ImminentCrossing, NextStage, Prefetch };
struct FLOWNAVIGATIONRUNTIME_API FFieldDemand
{
    FFieldJobKey Key;
    uint64 ObjectiveId = 0;
    EDemandPriority Priority = EDemandPriority::Prefetch;
    uint64 ReservationBytes = 0;
};

// Owner-thread admission only. Workers receive copied inputs after admission.
// Retained route jobs use two slots. Independent hierarchical fields may use the
// configured worker allowance. All jobs share the same memory and fairness rules.
class FLOWNAVIGATIONRUNTIME_API FFieldAdmissionQueue
{
public:
    explicit FFieldAdmissionQueue(FMemoryLedger& InLedger, uint32 InHierarchyLimit=2)
        : Ledger(InLedger), HierarchyLimit(FMath::Clamp(InHierarchyLimit, 2u, 8u)) {}
    uint32 GetHierarchyLimit() const { return HierarchyLimit; }
    bool Submit(FFieldDemand Demand);
    std::optional<FFieldDemand> Admit();
    bool RemovePending(const FFieldJobKey& Key);
    void Complete(const FFieldJobKey& Key);
    void CancelAll();
    size_t PendingCount() const { return Pending.size(); }
    size_t ActiveCount() const { return Active.size(); }
private:
    FMemoryLedger& Ledger;
    const uint32 HierarchyLimit;
    std::vector<FFieldDemand> Pending, Active;
    uint64 LastObjective = 0;
};
}
