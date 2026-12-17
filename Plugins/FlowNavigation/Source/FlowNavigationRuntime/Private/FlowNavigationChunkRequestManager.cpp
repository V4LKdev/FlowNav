#include "FlowNavigationChunkRequestManager.h"
#include "FlowFormationCrowd.h"
#include "FlowNavigationHierarchicalManager.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationChunkInspection.h"

#include "Async/Async.h"
#include "Core/FlowNavigationChunkFieldBuilder.h"
#include "Core/FlowNavigationCoreAdapter.h"
#include "Engine/AssetManager.h"
#include "Engine/StreamableManager.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationRequestSubsystem.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include <algorithm>
#include <atomic>
#include <cmath>

namespace Chunked = UE::FlowNavigation::Chunked;
namespace fn = flow_navigation;

namespace {
std::atomic<uint64> NextChunkIdentity{1};
std::atomic<int64> NextCohortIdentity{-1};
uint64 Identity() {
  return NextChunkIdentity.fetch_add(1, std::memory_order_relaxed);
}
uint64 NavigationBudgetBytes() {
  int32 MiB = 384;
  if (FParse::Value(FCommandLine::Get(), TEXT("FlowNavigationBudgetMiB="), MiB))
    MiB = FMath::Clamp(MiB, 16, 4096);
  return uint64(MiB) * 1024ull * 1024ull;
}
Chunked::FTileCoord CoreTile(const FFlowNavigationTileCoord &T) {
  return {T.X, T.Y};
}
FFlowNavigationTileCoord UnrealTile(const Chunked::FTileCoord &T) {
  return {T.X, T.Y};
}
uint64 GuidIdentity(const FGuid &G) {
  return uint64(HashCombine(
             GetTypeHash(G.A),
             HashCombine(GetTypeHash(G.B),
                         HashCombine(GetTypeHash(G.C), GetTypeHash(G.D))))) +
         1;
}

struct FLoadedPlain {
  Chunked::FTileCoord Tile;
  uint64 TerrainRevision = 0;
  FString ContentHash;
  TArray<uint8> Bytes;
};
// Sampling only reads this immutable value copy, never the manifest UObject.
struct FGridGeometry {
  FVector Origin = FVector::ZeroVector;
  double CellSize = 0;
  int64 MinX = 0, MinY = 0, CountX = 0, CountY = 0;
};
struct FBuildResult {
  bool bOk = false, bCancelled = false;
  FString Error;
  std::vector<TSharedPtr<const FFlowNavigationPreparedDomain>> Domains;
  std::vector<std::shared_ptr<const fn::IsotropicGrid>> Grids;
  std::vector<std::shared_ptr<const fn::IsotropicField>> Fields;
  std::vector<Chunked::FRouteStage> Stages;
  Chunked::FGenerationIdentity Objective, Route;
  FGuid DomainGuid, GridGeneration, SourceGeneration;
};
FString CompletedFieldKey(const FBuildResult &Built, size_t I) {
  FString K = FString::Printf(TEXT("%s:%s:%s:%llu:%llu:%lld:%lld:%llu:%llu:"),
                              *Built.DomainGuid.ToString(EGuidFormats::Digits),
                              *Built.GridGeneration.ToString(EGuidFormats::Digits),
                              *Built.SourceGeneration.ToString(EGuidFormats::Digits),
                              Built.Objective.Id, Built.Objective.Revision,
                              Built.Stages[I].Tile.X, Built.Stages[I].Tile.Y,
                              Built.Stages[I].TerrainGeneration.Id,
                              Built.Stages[I].TerrainGeneration.Revision);
  for (const auto &B : Built.Fields[I]->boundaries()) {
    uint64 Bits = 0;
    FMemory::Memcpy(&Bits, &B.value, sizeof(Bits));
    K += FString::Printf(TEXT("%llu/%llu/%llu/%u;"), uint64(B.cell), Bits,
                         B.id, uint32(B.kind));
  }
  return K;
}
} // namespace

struct FFlowNavigationChunkRequestManager::FImpl {
  struct FFieldCacheEntry {
    std::shared_ptr<const fn::IsotropicField> Field;
    TUniquePtr<Chunked::FAccountedOwner> Owner;
    uint64 LastUse = 0;
  };
  struct FRequest {
    int64 Id = 0, Revision = 0;
    TWeakObjectPtr<AFlowNavigationBoundsVolume> Bounds;
    TWeakObjectPtr<AFlowNavigationChunkManifest> Manifest;
    FGuid DomainGuid, GridGeneration, SourceGeneration;
    FGridGeometry Geometry;
    FVector Goal = FVector::ZeroVector;
    Chunked::FTileCoord GoalTile;
    int32 GoalLocal = INDEX_NONE;
    Chunked::FGenerationIdentity Objective, Route;
    FString Status = TEXT("Waiting for terrain chunk");
    EFlowNavigationRequestState State = EFlowNavigationRequestState::Pending;
    EFlowNavigationSampleStatus WaitingStatus = EFlowNavigationSampleStatus::WaitingTerrainChunk;
    std::vector<Chunked::FTileCoord> RouteTiles;
    std::vector<FLoadedPlain> Loaded;
    TArray<TSharedPtr<FStreamableHandle>> Loads;
    TFuture<FBuildResult> Future;
    Chunked::FFieldJobKey ActiveKey;
    bool bHasActiveKey = false;
    std::stop_source Stop;
    FBuildResult Published;
    FBuildResult PendingPublication;
    // Covers the entire finite route from before loading until publication.
    // This deliberately conservative allowance includes serialized assets,
    // owned copies, validation, decoded grids, fields and solver scratch.
    uint64 WorkingSetBytes = 0;
    TUniquePtr<Chunked::FAccountedOwner> WorkingSetOwner;
    TUniquePtr<Chunked::FAccountedOwner> AssetOwner;
    uint64 AssetBytes = 0;
    TArray<TUniquePtr<Chunked::FAccountedOwner>> TerrainOwners, InputOwners;
    TArray<Chunked::FAccountedLease> FieldLeases;
    TSet<FFlowNavigationTileCoord> OccupiedTiles;
    bool bReleased = false, bCancelled = false, bBuildQueued = false;
    bool bLoadQueued = false, bLoading = false;
    bool bCohortChild = false;
    int64 ParentId = 0;
    TMap<FFlowNavigationTileCoord, int64> StartCohorts;
    TMap<FFlowNavigationTileCoord, int64> Cohorts;
  };
  UFlowNavigationRequestSubsystem &Owner;
  TSharedPtr<FFlowNavigationHierarchicalManager> Hierarchical;
  TMap<int64, TUniquePtr<FRequest>> Requests;
  TArray<TUniquePtr<FRequest>> Retired;
  TMap<FString, FFieldCacheEntry> FieldCache;
  uint64 CacheClock = 0, AdmissionRevision = 1;
  Chunked::FMemoryLedger &Ledger;
  bool bStopping = false;
  bool bProcessing = false;
  bool bHierarchyChanged = false;
  explicit FImpl(UFlowNavigationRequestSubsystem &InOwner,
                 Chunked::FMemoryLedger &InLedger)
      : Owner(InOwner), Ledger(InLedger) {}

  static FGridGeometry GeometryFor(const AFlowNavigationChunkManifest &M) {
    return {M.GridOriginCm, M.CellSizeCm, M.MinGlobalCellX,
            M.MinGlobalCellY, M.CellCountX, M.CellCountY};
  }
  static bool TileFor(const FGridGeometry &G, FVector P,
                      Chunked::FTileCoord &Out, int32 *Local = nullptr) {
    if (!FMath::IsFinite(P.X) || !FMath::IsFinite(P.Y) ||
        !FMath::IsFinite(G.CellSize) || G.CellSize <= 0)
      return false;
    const double GX =
        FMath::FloorToDouble((P.X - G.Origin.X) / G.CellSize);
    const double GY =
        FMath::FloorToDouble((P.Y - G.Origin.Y) / G.CellSize);
    // Check representability before the floating-to-integer conversion.
    constexpr double Int64Limit = 9223372036854775808.0;
    if (!FMath::IsFinite(GX) || !FMath::IsFinite(GY) ||
        GX < -Int64Limit || GY < -Int64Limit ||
        GX >= Int64Limit || GY >= Int64Limit ||
        GX < double(G.MinX) || GY < double(G.MinY) ||
        GX >= double(G.MinX) + double(G.CountX) ||
        GY >= double(G.MinY) + double(G.CountY))
      return false;
    const int64 X = int64(GX), Y = int64(GY);
    const auto A = Chunked::AddressCell(X, Y);
    Out = A.Tile;
    if (Local)
      *Local = A.LocalY * 64 + A.LocalX;
    return true;
  }
  static bool Covers(const FRequest &R, Chunked::FTileCoord Tile,
                     int64 StageId = 0) {
    if (StageId > 0) {
      const size_t I = size_t(StageId - 1);
      return I < R.RouteTiles.size() && R.RouteTiles[I] == Tile;
    }
    return std::find(R.RouteTiles.begin(), R.RouteTiles.end(), Tile) !=
           R.RouteTiles.end();
  }
  static const FFlowNavigationChunkReference *
  Reference(const AFlowNavigationChunkManifest &M, Chunked::FTileCoord T) {
    for (const auto &R : M.Chunks)
      if (R.Tile.X == T.X && R.Tile.Y == T.Y)
        return &R;
    return nullptr;
  }
  static std::vector<Chunked::FTileCoord> Chain(Chunked::FTileCoord A,
                                                Chunked::FTileCoord B) {
    std::vector<Chunked::FTileCoord> R{A};
    while (A.X != B.X) {
      A.X += A.X < B.X ? 1 : -1;
      R.push_back(A);
    }
    while (A.Y != B.Y) {
      A.Y += A.Y < B.Y ? 1 : -1;
      R.push_back(A);
    }
    return R;
  }
  int64 CohortFor(const FRequest &Root, Chunked::FTileCoord Tile,
                  int64 StageId) const {
    int64 Result = 0;
    // StartCohorts has one entry per child. No temporary set in the entity
    // sampling path. The lowest handle also removes map-iteration ambiguity.
    for (const auto &Pair : Root.StartCohorts) {
      const int64 ChildId = Pair.Value;
      const auto *Child = Requests.Find(ChildId);
      if (Child && !(*Child)->bCancelled &&
          Covers(**Child, Tile, StageId) && (!Result || ChildId < Result))
        Result = ChildId;
    }
    return Result;
  }
  void StartLoad(FRequest &R,
                 const TWeakPtr<FFlowNavigationChunkRequestManager> &Weak);
  bool Publish(FRequest &R);
  void DispatchLegacy(const Chunked::FFieldDemand& Demand, Chunked::FFieldAdmissionQueue& InAdmission);
};

void FFlowNavigationChunkRequestManager::FImpl::StartLoad(
    FRequest &R, const TWeakPtr<FFlowNavigationChunkRequestManager> &Weak) {
  if (!R.bLoadQueued || R.bCancelled || R.bReleased || bStopping)
    return;
  auto *M = R.Manifest.Get();
  if (!M || !M->bCurrent || M->DomainGuid != R.DomainGuid ||
      M->GridGeneration != R.GridGeneration ||
      M->SourceGeneration != R.SourceGeneration) {
    R.bLoadQueued = false;
    R.State = EFlowNavigationRequestState::StaleDomain;
    R.Status = TEXT("Stale chunk manifest");
    return;
  }
  if (!R.WorkingSetOwner) {
    // Drop only unleased cache entries. Live requests keep their exact fields.
    while (R.WorkingSetBytes <= Ledger.Snapshot().Budget &&
           Ledger.Snapshot().Total > Ledger.Snapshot().Budget - R.WorkingSetBytes) {
      FString Victim;
      uint64 Oldest = MAX_uint64;
      for (const auto &Pair : FieldCache)
        if (!Pair.Value.Owner->HasLeases() && Pair.Value.LastUse < Oldest) {
          Victim = Pair.Key;
          Oldest = Pair.Value.LastUse;
        }
      if (Victim.IsEmpty())
        break;
      FieldCache.FindChecked(Victim).Owner->Evict();
      FieldCache.Remove(Victim);
    }
    auto Reservation = MakeUnique<Chunked::FAccountedOwner>(
        Ledger, Chunked::EMemoryCategory::InFlight, R.WorkingSetBytes);
    if (!Reservation->IsValid()) {
      R.Status = TEXT("Waiting for route budget");
      R.WaitingStatus = EFlowNavigationSampleStatus::WaitingLocalField;
      return; // Keep the planned route and retry after ownership is released.
    }
    R.WorkingSetOwner = MoveTemp(Reservation);
  }
  TArray<FSoftObjectPath> Paths;
  for (const auto &T : R.RouteTiles) {
    const auto *Ref = Reference(*M, T);
    if (!Ref) {
      R.bLoadQueued = false;
      R.WorkingSetOwner.Reset();
      R.Status = TEXT("Unavailable coverage");
      R.WaitingStatus = EFlowNavigationSampleStatus::UnavailableCoverage;
      return;
    }
    Paths.Add(Ref->Chunk.ToSoftObjectPath());
  }
  R.bLoadQueued = false;
  R.bLoading = true;
  const auto LoadRoute = R.Route;
  const auto LoadTiles = R.RouteTiles;
  const FGuid LoadGrid = R.GridGeneration, LoadSource = R.SourceGeneration;
  auto Handle = UAssetManager::GetStreamableManager().RequestAsyncLoad(
      Paths, FStreamableDelegate::CreateLambda(
                 [Weak, Id = R.Id, Revision = R.Revision, LoadRoute, LoadTiles,
                  LoadGrid, LoadSource]() {
        const auto Self = Weak.Pin();
        if (!Self || !Self->Impl || Self->Impl->bStopping)
          return;
        auto *P = Self->Impl->Requests.Find(Id);
        if (!P || (*P)->Revision != Revision || (*P)->bReleased ||
            (*P)->bCancelled || (*P)->Route != LoadRoute ||
            (*P)->RouteTiles != LoadTiles ||
            (*P)->GridGeneration != LoadGrid ||
            (*P)->SourceGeneration != LoadSource)
          return;
        auto &Q = **P;
        Q.bLoading = false;
        auto *M = Q.Manifest.Get();
        if (!M || !M->bCurrent || M->DomainGuid != Q.DomainGuid ||
            M->GridGeneration != LoadGrid || M->SourceGeneration != LoadSource) {
          Q.State = EFlowNavigationRequestState::StaleDomain;
          Q.Status = TEXT("Stale chunk manifest");
          Q.Loads.Reset();
          Q.WorkingSetOwner.Reset();
          return;
        }
        Q.Loaded.clear();
        Q.AssetBytes = 0;
        for (const auto &T : LoadTiles) {
          const auto *Ref = Reference(*M, T);
          auto *C = Ref ? Ref->Chunk.Get() : nullptr;
          FString E;
          if (!C || !ValidateFlowNavigationChunkReference(*M, *Ref, *C, E)) {
            Q.State = EFlowNavigationRequestState::Failed;
            Q.Status = E.IsEmpty() ? TEXT("Chunk generation mismatch") : E;
            Q.Loaded.clear();
            Q.Loads.Reset();
            Q.WorkingSetOwner.Reset();
            return;
          }
          Q.AssetBytes += sizeof(*C) + C->TerrainBytes.GetAllocatedSize() +
                          C->ValidCellRows.GetAllocatedSize() +
                          C->BuildKey.GetAllocatedSize() + C->ProfilePath.GetAllocatedSize() +
                          C->ContentHash.GetAllocatedSize() + C->BorderWest.GetAllocatedSize() +
                          C->BorderEast.GetAllocatedSize() + C->BorderSouth.GetAllocatedSize() +
                          C->BorderNorth.GetAllocatedSize();
          Q.Loaded.push_back({T, C->TerrainRevision, C->ContentHash, C->TerrainBytes});
        }
        Q.bBuildQueued = true;
        Q.Status = TEXT("Waiting for local field");
        Q.WaitingStatus = EFlowNavigationSampleStatus::WaitingLocalField;
      }));
  if (Handle)
    R.Loads.Add(Handle);
  else {
    R.bLoading = false;
    R.WorkingSetOwner.Reset();
    R.State = EFlowNavigationRequestState::Failed;
    R.Status = TEXT("Chunk load could not start");
  }
}

bool FFlowNavigationChunkRequestManager::FImpl::Publish(FRequest &R) {
  auto &Built = R.PendingPublication;
  if (!Built.bOk || R.bCancelled || R.bReleased)
    return false;
  const auto *M = R.Manifest.Get();
  if (!M || !M->bCurrent || M->DomainGuid != R.DomainGuid ||
      M->GridGeneration != R.GridGeneration || M->SourceGeneration != R.SourceGeneration) {
    R.State = EFlowNavigationRequestState::StaleDomain;
    R.Status = TEXT("Stale chunk manifest");
    R.PendingPublication = {};
    R.Loads.Reset();
    R.WorkingSetOwner.Reset();
    return false;
  }
  const size_t Count = Built.Domains.size();
  if (Count == 0 || Built.Grids.size() != Count || Built.Fields.size() != Count ||
      Built.Stages.size() != Count ||
      std::any_of(Built.Domains.begin(), Built.Domains.end(), [](const auto &V) { return !V; }) ||
      std::any_of(Built.Grids.begin(), Built.Grids.end(), [](const auto &V) { return !V; }) ||
      std::any_of(Built.Fields.begin(), Built.Fields.end(), [](const auto &V) { return !V; })) {
    R.State = EFlowNavigationRequestState::Failed;
    R.Status = TEXT("Field build returned an incomplete publication");
    R.PendingPublication = {};
    R.Loads.Reset();
    R.WorkingSetOwner.Reset();
    return false;
  }
  uint64 RequiredBytes = R.AssetBytes;
  TArray<FString> Keys;
  Keys.Reserve(int32(Count));
  for (size_t I = 0; I < Count; ++I) {
    RequiredBytes += Built.Domains[I]->StoredBytes() +
                     Built.Grids[I]->blocked.capacity() * sizeof(uint8) +
                     Built.Grids[I]->slowness.capacity() * sizeof(double);
    Keys.Add(CompletedFieldKey(Built, I));
    if (!FieldCache.Contains(Keys.Last()))
      RequiredBytes += Built.Fields[I]->diagnostics().owned_array_capacity_bytes;
  }
  const auto Memory = Ledger.Snapshot();
  const uint64 Reserved = R.WorkingSetOwner ? R.WorkingSetBytes : 0;
  if (RequiredBytes > Memory.Budget ||
      Memory.Total - Reserved > Memory.Budget - RequiredBytes) {
    // Keep the immutable completion AND its reservation. A later Tick can
    // publish after another request releases memory, without another solve.
    R.State = EFlowNavigationRequestState::Pending;
    R.Status = TEXT("Waiting for cache budget");
    R.WaitingStatus = EFlowNavigationSampleStatus::WaitingLocalField;
    return false;
  }
  // Owner-thread transfer: no other request can reserve between this release
  // and the measured allocations below. The conservative route reservation
  // already covered their allocation in the worker.
  R.WorkingSetOwner.Reset();
  R.AssetOwner = MakeUnique<Chunked::FAccountedOwner>(
      Ledger, Chunked::EMemoryCategory::Terrain, R.AssetBytes);
  check(R.AssetOwner->IsValid());
  for (size_t I = 0; I < Count; ++I) {
    auto Terrain = MakeUnique<Chunked::FAccountedOwner>(
        Ledger, Chunked::EMemoryCategory::Terrain, Built.Domains[I]->StoredBytes());
    auto Input = MakeUnique<Chunked::FAccountedOwner>(
        Ledger, Chunked::EMemoryCategory::PortableInput,
        Built.Grids[I]->blocked.capacity() * sizeof(uint8) +
        Built.Grids[I]->slowness.capacity() * sizeof(double));
    check(Terrain->IsValid() && Input->IsValid());
    auto *Cached = FieldCache.Find(Keys[int32(I)]);
    if (Cached) {
      Built.Fields[I] = Cached->Field;
      Cached->LastUse = ++CacheClock;
      R.FieldLeases.Add(Cached->Owner->Lease());
    } else {
      FFieldCacheEntry Entry;
      Entry.Field = Built.Fields[I];
      Entry.Owner = MakeUnique<Chunked::FAccountedOwner>(
          Ledger, Chunked::EMemoryCategory::CompletedField,
          Built.Fields[I]->diagnostics().owned_array_capacity_bytes);
      check(Entry.Owner->IsValid());
      Entry.LastUse = ++CacheClock;
      auto &Stored = FieldCache.Add(Keys[int32(I)], MoveTemp(Entry));
      R.FieldLeases.Add(Stored.Owner->Lease());
    }
    R.TerrainOwners.Add(MoveTemp(Terrain));
    R.InputOwners.Add(MoveTemp(Input));
  }
  R.Published = MoveTemp(Built);
  R.PendingPublication = {};
  R.State = EFlowNavigationRequestState::Ready;
  R.Status = TEXT("Ready");
  return true;
}

FFlowNavigationChunkRequestManager::FFlowNavigationChunkRequestManager(
    UFlowNavigationRequestSubsystem &Owner)
    : Ledger(NavigationBudgetBytes()), Admission(Ledger, FMath::Max(2, FPlatformMisc::NumberOfCores() / 2)), Impl(MakeUnique<FImpl>(Owner, Ledger)) {
  Impl->Hierarchical = MakeShared<FFlowNavigationHierarchicalManager>(Owner, Ledger, Admission,
      [this] { ProcessHierarchyCompletions(); });
}
FFlowNavigationChunkRequestManager::~FFlowNavigationChunkRequestManager() {
  Stop();
}

EFlowNavigationChunkAdmission FFlowNavigationChunkRequestManager::CreateOrUpdate(
    int64 Id, int64 Revision, AFlowNavigationBoundsVolume &Bounds,
    const TArray<FVector> &Goals, FString &Error, FVector2D HalfFront) {
  check(IsInGameThread());
  Error.Reset();
  auto *M = Bounds.GetChunkManifest();
  if (IsValid(M) && M->HierarchyVersion == FlowNavigationHierarchySchemaVersion) {
    if (Impl->Requests.Contains(Id)) Cancel(Id, true);
    const auto Result = Impl->Hierarchical->CreateOrUpdate(Id, Revision, Bounds, Goals, Error, HalfFront);
    if (Result == EFlowNavigationChunkAdmission::Accepted) ++Impl->AdmissionRevision;
    return Result;
  }
  if (Impl->Hierarchical->Contains(Id)) Impl->Hierarchical->Cancel(Id, true);
  if (Impl->bStopping || !IsValid(M) || !M->bCurrent || Goals.Num() != 1 || !FMath::IsFinite(Goals[0].X) ||
      !FMath::IsFinite(Goals[0].Y)) {
    Error = TEXT("Chunked request needs one valid goal and a current manifest");
    return EFlowNavigationChunkAdmission::Invalid;
  }
  Chunked::FTileCoord GoalTile;
  int32 GoalCell = INDEX_NONE;
  if (!FImpl::TileFor(FImpl::GeometryFor(*M), Goals[0], GoalTile, &GoalCell)) {
    Error = TEXT("Goal outside chunk coverage");
    return EFlowNavigationChunkAdmission::Invalid;
  }
  if (auto *Old = Impl->Requests.Find(Id)) {
    TArray<int64> Children;
    (*Old)->StartCohorts.GenerateValueArray(Children);
    // Remove duplicates before mutating the request map.
    { TSet<int64> Unique; for(int64 Child:Children) Unique.Add(Child); Children=Unique.Array(); }
    for (const int64 Child : Children) Cancel(Child, true);
    Old = Impl->Requests.Find(Id);
    if (!Old) return CreateOrUpdate(Id, Revision, Bounds, Goals, Error);
    (*Old)->Stop.request_stop();
    for (auto &H : (*Old)->Loads)
      if (H)
        H->CancelHandle();
    if ((*Old)->Future.IsValid()) {
      Impl->Retired.Add(MoveTemp(*Old));
      Impl->Requests.Remove(Id);
    }
  }
  auto R = MakeUnique<FImpl::FRequest>();
  R->Id = Id;
  R->Revision = Revision;
  R->Bounds = &Bounds;
  R->Manifest = M;
  R->DomainGuid = M->DomainGuid;
  R->GridGeneration = M->GridGeneration;
  R->SourceGeneration = M->SourceGeneration;
  R->Geometry = FImpl::GeometryFor(*M);
  R->Goal = Goals[0];
  R->GoalTile = GoalTile;
  R->GoalLocal = GoalCell;
  R->Objective = {uint64(Id), uint64(Revision)};
  R->Route = {Identity(), 1};
  Impl->Requests.Add(Id, MoveTemp(R));
  ++Impl->AdmissionRevision; return EFlowNavigationChunkAdmission::Accepted;
}
void FFlowNavigationChunkRequestManager::Cancel(int64 Id, bool bRelease, bool bReplacing) {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) { ++Impl->AdmissionRevision; Impl->Hierarchical->Cancel(Id, bRelease, bReplacing); return; }
  if (auto *P = Impl->Requests.Find(Id)) {
    ++Impl->AdmissionRevision;
    TArray<int64> Children;
    (*P)->StartCohorts.GenerateValueArray(Children);
    { TSet<int64> Unique; for(int64 Child:Children) Unique.Add(Child); Children=Unique.Array(); }
    for (int64 Child : Children)
      Cancel(Child, bRelease);
    P = Impl->Requests.Find(Id);
    if (!P) return;
    auto &R = **P;
    if (R.bBuildQueued && !R.RouteTiles.empty()) {
      Chunked::FFieldJobKey Key;
      Key.Tile = R.RouteTiles.front(); Key.Objective = R.Objective; Key.Route = R.Route; Key.StageId = 1;
      Admission.RemovePending(Key);
    }
    R.bCancelled = true;
    ++R.Route.Revision; // Invalidates every captured load/worker completion.
    R.bLoadQueued = R.bLoading = R.bBuildQueued = false;
    R.Stop.request_stop();
    for (auto &H : R.Loads)
      if (H)
        H->CancelHandle();
    R.Loads.Reset();
    R.Loaded.clear();
    R.PendingPublication = {};
    R.Published = {};
    R.FieldLeases.Reset();
    R.TerrainOwners.Reset();
    R.InputOwners.Reset();
    R.AssetOwner.Reset();
    if (!R.Future.IsValid())
      R.WorkingSetOwner.Reset();
    R.State = EFlowNavigationRequestState::Cancelled;
    R.Status = TEXT("Cancelled");
    R.bReleased = bRelease;
    if (!R.Future.IsValid() && bRelease)
      Impl->Requests.Remove(Id);
  }
}
bool FFlowNavigationChunkRequestManager::IsChunked(int64 Id) const {
  return Impl->Requests.Contains(Id) || Impl->Hierarchical->Contains(Id);
}

void FFlowNavigationChunkRequestManager::SetFollowerTiles(int64 Id, uint32 Consumer,
    TConstArrayView<FFlowNavigationTileCoord> Tiles)
{
    if (Impl->Hierarchical->Contains(Id)) Impl->Hierarchical->SetFollowerTiles(Id, Consumer, Tiles);
}
void FFlowNavigationChunkRequestManager::SubmitDemand(
    int64 Id, TConstArrayView<FFlowNavigationChunkDemand> Demands) {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) { Impl->Hierarchical->SubmitDemand(Id, Demands); return; }
  auto *P = Impl->Requests.Find(Id);
  if (Impl->bStopping || !P || (*P)->bReleased || (*P)->bCancelled || Demands.IsEmpty())
    return;
  auto &R = **P;
  const auto *M = R.Manifest.Get();
  if (!M || !M->bCurrent || M->DomainGuid != R.DomainGuid ||
      M->GridGeneration != R.GridGeneration || M->SourceGeneration != R.SourceGeneration) {
    R.State = EFlowNavigationRequestState::StaleDomain;
    R.Status = TEXT("Stale chunk manifest");
    return;
  }
  R.OccupiedTiles.Reset();
  for (const auto &Demand : Demands)
    if (!Demand.bImminentCrossing)
      R.OccupiedTiles.Add(Demand.Tile);

  // A demand is a residency observation, not a new route definition. Once a
  // finite chain exists its stage numbering, offers and publications stay fixed.
  bool AllCovered = !R.RouteTiles.empty();
  for (const auto &Demand : Demands)
    AllCovered &= FImpl::Covers(R, CoreTile(Demand.Tile));
  if (AllCovered)
    return;

  if (!R.bCohortChild && (!R.Cohorts.IsEmpty() ||
                         R.OccupiedTiles.Num() > 1 || !R.RouteTiles.empty())) {
    for (const auto &Demand : Demands) {
      if (Demand.bImminentCrossing || FImpl::Covers(R, CoreTile(Demand.Tile)))
        continue;
      int64 ChildId = Impl->CohortFor(R, CoreTile(Demand.Tile), 0);
      if (!ChildId) {
        ChildId = NextCohortIdentity.fetch_sub(1, std::memory_order_relaxed);
        FString ChildError;
        auto *RootBounds = R.Bounds.Get();
        if (!RootBounds || CreateOrUpdate(ChildId, R.Revision, *RootBounds,
                                           {R.Goal}, ChildError) != EFlowNavigationChunkAdmission::Accepted) {
          // Keep an already published primary route usable by its consumers.
          if (R.RouteTiles.empty()) {
            R.State = EFlowNavigationRequestState::Failed;
            R.Status = ChildError;
          }
          return;
        }
        auto &Child = **Impl->Requests.Find(ChildId);
        Child.bCohortChild = true;
        Child.ParentId = Id;
        Child.Objective = R.Objective;
        R.StartCohorts.Add(Demand.Tile, ChildId);
        R.Cohorts.Add(Demand.Tile, ChildId);
      }
      const FFlowNavigationChunkDemand One{Demand.Tile, 0, false};
      SubmitDemand(ChildId, MakeArrayView(&One, 1));
      const auto &Child = **Impl->Requests.Find(ChildId);
      for (const auto &Tile : Child.RouteTiles)
        if (!R.Cohorts.Contains(UnrealTile(Tile)))
          R.Cohorts.Add(UnrealTile(Tile), ChildId);
    }
    if (R.RouteTiles.empty()) {
      R.State = EFlowNavigationRequestState::Pending;
      R.Status = TEXT("Waiting for cohort fields");
      R.WaitingStatus = EFlowNavigationSampleStatus::WaitingLocalField;
    }
    return;
  }
  if (!R.RouteTiles.empty())
    return; // A child is immutable too. Only an explicit request update replaces it.

  auto Starts = R.OccupiedTiles.Array();
  Starts.Sort([](const auto &A, const auto &B) {
    return A.Y != B.Y ? A.Y < B.Y : A.X < B.X;
  });
  const auto Start = CoreTile(Starts.IsEmpty() ? Demands[0].Tile : Starts[0]);
  // Reject unsupported/malformed routes before allocating a potentially huge
  // chain. A valid Manhattan chain cannot visit more tiles than the manifest.
  const long double Length = std::abs(static_cast<long double>(Start.X) - R.GoalTile.X) +
                             std::abs(static_cast<long double>(Start.Y) - R.GoalTile.Y) + 1;
  if (Length > M->Chunks.Num()) {
    R.Status = TEXT("Unavailable coverage");
    R.WaitingStatus = EFlowNavigationSampleStatus::UnavailableCoverage;
    return;
  }
  // Even route metadata must be bounded before materializing the chain. The
  // minimum per-tile allowance alone rules this candidate out at this budget.
  if (Length > Ledger.Snapshot().Budget / (64ull * 1024ull)) {
    R.Status = TEXT("Waiting for route budget");
    R.WaitingStatus = EFlowNavigationSampleStatus::WaitingLocalField;
    return;
  }
  auto Route = FImpl::Chain(Start, R.GoalTile);
  uint64 ReservationBytes = 0;
  for (const auto &Tile : Route) {
    const auto *Ref = FImpl::Reference(*M, Tile);
    if (!Ref || Ref->ValidWidth <= 0 || Ref->ValidHeight <= 0 ||
        Ref->ValidWidth > FlowNavigationTileCells || Ref->ValidHeight > FlowNavigationTileCells) {
      R.Status = TEXT("Unavailable coverage");
      R.WaitingStatus = EFlowNavigationSampleStatus::UnavailableCoverage;
      return;
    }
    // Per-cell allowance: two serialized copies, validation temporaries,
    // decoded terrain, portable input/output and the four-neighbour solver's
    // bounded lazy heap. Per-tile allowance covers keys, offers and containers.
    // This is a conservative admission allowance, not an RSS measurement.
    ReservationBytes += uint64(Ref->ValidWidth) * uint64(Ref->ValidHeight) * 768ull + 64ull * 1024ull;
  }
  R.RouteTiles = MoveTemp(Route);
  ++R.Route.Revision;
  R.WorkingSetBytes = ReservationBytes;
  R.bLoadQueued = true;
  R.State = EFlowNavigationRequestState::Pending;
  R.Status = TEXT("Waiting for terrain chunk");
  R.WaitingStatus = EFlowNavigationSampleStatus::WaitingTerrainChunk;
  Impl->StartLoad(R, AsShared());
}
void FFlowNavigationChunkRequestManager::ObserveMovingBodies(FGuid Domain, TConstArrayView<UE::FlowNavigation::Crowd::FOrcaAgent> Bodies, double Delta)
{
    if (Impl->Hierarchical) Impl->Hierarchical->ObserveMovingBodies(Domain, Bodies, Delta);
}

void FFlowNavigationChunkRequestManager::SubmitPositions(
    int64 Id, TConstArrayView<FVector> Positions) {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) { Impl->Hierarchical->SubmitPositions(Id, Positions); return; }
  auto *P = Impl->Requests.Find(Id);
  if (!P || (*P)->bCancelled || (*P)->bReleased || Positions.IsEmpty())
    return;
  TArray<FFlowNavigationChunkDemand> D;
  for (const FVector &Position : Positions) {
    Chunked::FTileCoord T;
    if (FImpl::TileFor((*P)->Geometry, Position, T))
      D.AddUnique({UnrealTile(T), 0, false});
  }
  SubmitDemand(Id, D);
}

void FFlowNavigationChunkRequestManager::Tick() {
  check(IsInGameThread());
  if (Impl->bStopping || Impl->bProcessing)
    return;
  TGuardValue<bool> Processing(Impl->bProcessing, true);
  Impl->bHierarchyChanged |= Impl->Hierarchical->Tick();
  for (auto It = Impl->Retired.CreateIterator(); It; ++It)
    if (!(*It)->Future.IsValid() || (*It)->Future.IsReady()) {
      if ((*It)->Future.IsValid())
        (*It)->Future.Get();
      if ((*It)->bHasActiveKey)
        Admission.Complete((*It)->ActiveKey);
      It.RemoveCurrent();
    }
  for (auto It = Impl->Requests.CreateIterator(); It; ++It) {
    auto &R = *It.Value();
    if (R.Future.IsValid() && R.Future.IsReady()) {
      auto Built = R.Future.Get();
      R.Future = {};
      if (R.bHasActiveKey) {
        Admission.Complete(R.ActiveKey);
        R.bHasActiveKey = false;
      }
      // The barrier applies to failure/cancellation as well as success. An old
      // failed worker must not overwrite a newer request's visible state.
      const auto *M = R.Manifest.Get();
      if (R.bReleased || R.bCancelled || Built.Objective != R.Objective ||
          Built.Route != R.Route) {
        R.WorkingSetOwner.Reset();
      } else if (R.State == EFlowNavigationRequestState::StaleDomain ||
                 !M || !M->bCurrent || M->DomainGuid != R.DomainGuid ||
                 M->GridGeneration != R.GridGeneration ||
                 M->SourceGeneration != R.SourceGeneration) {
        // Staleness precedes every worker outcome, including failure. Only an
        // explicit request update can establish a new current generation.
        R.State = EFlowNavigationRequestState::StaleDomain;
        R.Status = TEXT("Stale chunk manifest");
        R.Loads.Reset();
        R.WorkingSetOwner.Reset();
      } else if (Built.bOk) {
        R.PendingPublication = MoveTemp(Built);
      } else {
        R.State = Built.bCancelled ? EFlowNavigationRequestState::Cancelled
                                   : EFlowNavigationRequestState::Failed;
        R.Status = Built.Error;
        R.Loads.Reset();
        R.WorkingSetOwner.Reset();
        if (!Built.bCancelled)
          UE_LOG(LogTemp, Error,
                 TEXT("FlowNavigation chunk request %lld build failed: %s"),
                 static_cast<long long>(R.Id), *R.Status);
      }
    }
    if (R.bReleased && !R.Future.IsValid()) {
      It.RemoveCurrent();
      continue;
    }
    if (R.bCancelled)
      continue;
    if (R.PendingPublication.bOk)
      Impl->Publish(R);
    if (R.bLoadQueued)
      Impl->StartLoad(R, AsShared());
    if (!R.bBuildQueued || R.Future.IsValid() ||
        R.Loaded.size() != R.RouteTiles.size())
      continue;
    Chunked::FFieldDemand D;
    D.Key.Tile = R.RouteTiles.front();
    D.Key.Objective = R.Objective;
    D.Key.Route = R.Route;
    D.Key.StageId = 1;
    D.ObjectiveId = R.Objective.Id;
    D.Priority = Chunked::EDemandPriority::Occupied;
    // The whole route was reserved before the first load. Admission now only
    // bounds worker concurrency. Charging it again would double-count memory.
    check(R.WorkingSetOwner && R.WorkingSetOwner->IsValid());
    D.ReservationBytes = 0;
    Admission.Submit(D);
  }
  DispatchAdmitted();
  if (Impl->bHierarchyChanged) {
    Impl->bHierarchyChanged = false;
    Impl->Owner.OnRequestsChanged.Broadcast();
  }
}

void FFlowNavigationChunkRequestManager::ProcessHierarchyCompletions() {
  check(IsInGameThread());
  if (Impl->bStopping || Impl->bProcessing || IsGarbageCollecting())
    return; // Normal world tick also reaps ready jobs.
  TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ProcessCompletions);
  TGuardValue<bool> Processing(Impl->bProcessing, true);
  Impl->bHierarchyChanged |= Impl->Hierarchical->Tick(true);
  DispatchAdmitted();
}

void FFlowNavigationChunkRequestManager::DispatchAdmitted() {
  while (Impl->Hierarchical->HasWorkerCapacity()) {
    const auto Demand = Admission.Admit();
    if (!Demand) break;
    if (Demand->Key.NavigationModel == FlowNavigationHierarchySchemaVersion)
      Impl->Hierarchical->Dispatch(*Demand);
    else if (Demand->Key.NavigationModel == 0)
      Impl->DispatchLegacy(*Demand, Admission);
    else
      Admission.Complete(Demand->Key); // Unsupported model cannot become legacy work.
  }
}

void FFlowNavigationChunkRequestManager::SubmitRegion(int64 Id, const FBox& Bounds, uint64 Consumer, bool bRequireGuidance) {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) { Impl->Hierarchical->SubmitRegion(Id, Bounds, Consumer, bRequireGuidance); return; }
  const auto* R = Impl->Requests.Find(Id);
  if (!R || !Bounds.IsValid || (*R)->bCancelled) return;
  const auto* M = (*R)->Manifest.Get(); if (!M) return;
  TArray<FFlowNavigationChunkDemand> Demands;
  for (const auto& Ref : M->Chunks) {
    const FVector Min = M->GridOriginCm + FVector((Ref.Tile.X * 64 + Ref.LocalMinX) * M->CellSizeCm,
        (Ref.Tile.Y * 64 + Ref.LocalMinY) * M->CellSizeCm, 0);
    const FVector Max = Min + FVector(Ref.ValidWidth * M->CellSizeCm, Ref.ValidHeight * M->CellSizeCm, 0);
    if (Bounds.Min.X < Max.X && Bounds.Max.X > Min.X && Bounds.Min.Y < Max.Y && Bounds.Max.Y > Min.Y)
      Demands.Add({Ref.Tile, 0, false});
  }
  SubmitDemand(Id, Demands);
}
void FFlowNavigationChunkRequestManager::ReleaseRegion(int64 Id, uint64 Consumer) {
  if (Impl->Hierarchical->Contains(Id)) Impl->Hierarchical->ReleaseRegion(Id, Consumer);
}
TSharedPtr<const FFlowNavigationChunkReadContext> FFlowNavigationChunkRequestManager::PinReadContext(int64 Id, bool bCache) const {
  return Impl->Hierarchical->Contains(Id) ? Impl->Hierarchical->PinReadContext(Id, bCache) : nullptr;
}
TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe>
FFlowNavigationChunkRequestManager::ReserveInspection(uint64 Cpu, uint64 Gpu) {
  return FFlowNavigationChunkInspectionLease::TryCreate(Ledger, Cpu, Gpu);
}

TSharedPtr<Chunked::FAccountedOwner> FFlowNavigationChunkRequestManager::ReserveTrafficRoute(uint64 Bytes) {
  return ReserveTrafficBytes(Bytes,Chunked::EMemoryCategory::CoarseTopologyPolicy);
}
TSharedPtr<Chunked::FAccountedOwner> FFlowNavigationChunkRequestManager::ReserveTrafficBytes(uint64 Bytes,Chunked::EMemoryCategory Category) {
  auto Owner = MakeShared<Chunked::FAccountedOwner>(Ledger, Category, Bytes);
  if (!Owner->IsValid()) return nullptr;
  return Owner;
}

void FFlowNavigationChunkRequestManager::FImpl::DispatchLegacy(
    const Chunked::FFieldDemand& Demand, Chunked::FFieldAdmissionQueue& InAdmission) {
  FRequest* Selected = nullptr;
  for (auto& Pair : Requests)
    if (Pair.Value->Route == Demand.Key.Route && Pair.Value->Objective == Demand.Key.Objective) {
      Selected = Pair.Value.Get(); break;
    }
  if (!Selected || Selected->bCancelled || Selected->bReleased || !Selected->bBuildQueued || Selected->Future.IsValid()) {
    InAdmission.Complete(Demand.Key); return;
  }
  auto& R = *Selected;
  R.bBuildQueued = false;
  R.ActiveKey = Demand.Key;
  R.bHasActiveKey = true;
  auto Plain = MoveTemp(R.Loaded);
  auto Tiles = R.RouteTiles;
  const FVector Goal = R.Goal;
  const auto Objective = R.Objective, Route = R.Route;
  const FGuid DomainGuid=R.DomainGuid,GridGeneration=R.GridGeneration,SourceGeneration=R.SourceGeneration;
  const auto Stop = R.Stop.get_token();
  R.Future = Async(EAsyncExecution::ThreadPool, [Plain = MoveTemp(Plain),
                                                 Tiles = MoveTemp(Tiles),
                                                 Goal,Objective,Route,DomainGuid,GridGeneration,SourceGeneration,
                                                 Stop]() mutable {
    FBuildResult O;
    O.Objective = Objective;
    O.Route = Route;
    O.DomainGuid=DomainGuid; O.GridGeneration=GridGeneration; O.SourceGeneration=SourceGeneration;
    // These exact identities participate in completed-field cache keys.
    // They are copied values and are safe for the worker.
    O.Domains.reserve(Plain.size());
    O.Grids.reserve(Plain.size());
    O.Stages.reserve(Plain.size());
    std::vector<Chunked::FStageSolveInput> Inputs;
    for (size_t I = 0; I < Plain.size(); ++I) {
      if (Stop.stop_requested()) { O.bCancelled=true; O.Error=TEXT("Cancelled"); return O; }
      FString E;
      auto D = DeserializeFlowNavigationDomain(Plain[I].Bytes, E);
      if (!D) {
        O.Error = E;
        return O;
      }
      O.Domains.push_back(D);
      auto G = std::make_shared<fn::IsotropicGrid>(
          UE::FlowNavigation::Core::MakeIsotropicGrid(
              *D, {GuidIdentity(FGuid(uint32(Plain[I].Tile.X),
                                      uint32(Plain[I].Tile.Y),
                                      uint32(Plain[I].TerrainRevision), 1)),
                   Plain[I].TerrainRevision}));
      O.Grids.push_back(G);
      Chunked::FRouteStage S;
      S.StageId = I + 1;
      S.Tile = Tiles[I];
      S.TerrainGeneration = {uint64(GetTypeHash(Plain[I].ContentHash)),Plain[I].TerrainRevision};
      S.ObjectiveGeneration = Objective;
      O.Stages.push_back(S);
      Inputs.push_back({G, S, {Identity(), 1}, {}});
    }
    // Create one literal adjacent crossing per stage from matching free
    // border cells.
    for (size_t I = 0; I + 1 < Inputs.size(); ++I) {
      if (Stop.stop_requested()) { O.bCancelled=true; O.Error=TEXT("Cancelled"); return O; }
      const auto &A = *O.Domains[I];
      const auto &B = *O.Domains[I + 1];
      bool Found = false;
      for (int32 SA = 0; SA < A.Width * A.Height; ++SA)
        if (!A.Blocked[SA]) {
          if (Stop.stop_requested()) { O.bCancelled=true; O.Error=TEXT("Cancelled"); return O; }
          const FVector P =
              A.OriginCm + FVector((SA % A.Width + .5) * A.CellSizeCm,
                                   (SA / A.Width + .5) * A.CellSizeCm, 0);
          const FVector Dxy = B.OriginCm - P;
          const int32 DBX = FMath::FloorToInt(
              (P.X + (Tiles[I + 1].X - Tiles[I].X) * A.CellSizeCm -
               B.OriginCm.X) /
              B.CellSizeCm);
          const int32 DBY = FMath::FloorToInt(
              (P.Y + (Tiles[I + 1].Y - Tiles[I].Y) * A.CellSizeCm -
               B.OriginCm.Y) /
              B.CellSizeCm);
          if (DBX >= 0 && DBY >= 0 && DBX < B.Width && DBY < B.Height) {
            const int32 SB = DBY * B.Width + DBX;
            const double HeightDelta=FMath::Abs((A.OriginCm.Z+A.GroundHeightCm[SA])-(B.OriginCm.Z+B.GroundHeightCm[SB]));
            const double MaximumRise=FMath::Tan(FMath::DegreesToRadians(FMath::Min(A.Profile.MaxSlopeDegrees,B.Profile.MaxSlopeDegrees)))*A.CellSizeCm;
            if (!B.Blocked[SB] && HeightDelta<=MaximumRise+UE_DOUBLE_SMALL_NUMBER) {
              const uint64 ActionId =
                  uint64(HashCombine(
                      HashCombine(GetTypeHash(Tiles[I].X),
                                  GetTypeHash(Tiles[I].Y)),
                      HashCombine(
                          HashCombine(GetTypeHash(Tiles[I + 1].X),
                                      GetTypeHash(Tiles[I + 1].Y)),
                          HashCombine(GetTypeHash(SA), GetTypeHash(SB))))) +
                  1;
              Inputs[I].Stage.Exits.push_back({ActionId,
                                               SA,
                                               Tiles[I + 1],
                                               SB,
                                               A.CellSizeCm / 100.,
                                               {},
                                               0});
              Found = true;
            }
          }
        }
      if (!Found) {
        O.Error = TEXT("No certified adjacent crossing");
        return O;
      }
      O.Stages[I] = Inputs[I].Stage;
    }
    const auto &Last = *O.Domains.back();
    const int32 GX = FMath::FloorToInt((Goal.X - Last.OriginCm.X) /
                                       Last.CellSizeCm),
                GY = FMath::FloorToInt((Goal.Y - Last.OriginCm.Y) /
                                       Last.CellSizeCm);
    if (GX < 0 || GY < 0 || GX >= Last.Width || GY >= Last.Height ||
        Last.Blocked[GY * Last.Width + GX]) {
      O.Error = TEXT("Goal cell unavailable");
      return O;
    }
    Inputs.back().TerminalBoundaries.push_back(
        {size_t(GY * Last.Width + GX), 0, 1, fn::BoundaryKind::terminal});
    auto Built = Chunked::BuildRouteSuffix(Inputs, Stop);
    if (Built.Status == fn::FieldBuildStatus::cancelled) {
      O.bCancelled = true;
      O.Error = TEXT("Cancelled");
      return O;
    }
    if (Built.Status != fn::FieldBuildStatus::complete) {
      O.Error = Built.Error;
      return O;
    }
    O.Fields = MoveTemp(Built.Fields);
    O.bOk = true;
    return O;
  });
}

FFlowNavigationSample
FFlowNavigationChunkRequestManager::Sample(int64 Id, FVector P,
                                           int64 StageId, int64 RouteContextId) const {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) {
    const auto View = Impl->Hierarchical->PinReadContext(Id);
    return View ? View->Sample(P, StageId, RouteContextId) : FFlowNavigationSample{};
  }
  FFlowNavigationSample O;
  const auto *Q = Impl->Requests.Find(Id);
  if (!Q)
    return O;
  const auto &R = **Q;
  if (R.bCancelled || R.bReleased) {
    O.Status = EFlowNavigationSampleStatus::Cancelled;
    return O;
  }
  if (R.State == EFlowNavigationRequestState::StaleDomain) {
    O.Status = EFlowNavigationSampleStatus::StaleDomain;
    return O;
  }
  Chunked::FTileCoord T;
  if (!FImpl::TileFor(R.Geometry, P, T)) {
    O.Status = EFlowNavigationSampleStatus::UnavailableCoverage;
    return O;
  }
  if (!R.bCohortChild && !R.Cohorts.IsEmpty() &&
      (RouteContextId || !FImpl::Covers(R, T, StageId))) {
    int64 ChildId = 0;
    if (RouteContextId) {
      if (const auto *Candidate = Impl->Requests.Find(RouteContextId)) {
        if ((*Candidate)->bCohortChild && (*Candidate)->ParentId == Id)
          ChildId = RouteContextId;
      }
    }
    if (!ChildId)
      ChildId = Impl->CohortFor(R, T, StageId);
    if (ChildId) return Sample(ChildId, P, StageId, ChildId);
    O.Status = EFlowNavigationSampleStatus::WaitingLocalField;
    return O;
  }
  if (R.State != EFlowNavigationRequestState::Ready) {
    O.Status = R.State == EFlowNavigationRequestState::Failed
                   ? EFlowNavigationSampleStatus::Failed : R.WaitingStatus;
    return O;
  }
  size_t Index = 0;
  if (StageId > 0)
    Index = size_t(StageId - 1);
  else {
    auto It = std::find(R.RouteTiles.begin(), R.RouteTiles.end(), T);
    if (It == R.RouteTiles.end()) {
      O.Status = EFlowNavigationSampleStatus::UnavailableCoverage;
      return O;
    }
    Index = size_t(It - R.RouteTiles.begin());
  }
  if (Index >= R.Published.Fields.size() || R.RouteTiles[Index] != T) {
    O.Status = EFlowNavigationSampleStatus::InvalidGoal;
    return O;
  }
  const auto &D = *R.Published.Domains[Index];
  const int32 X = FMath::FloorToInt((P.X - D.OriginCm.X) / D.CellSizeCm),
              Y = FMath::FloorToInt((P.Y - D.OriginCm.Y) / D.CellSizeCm);
  if (X < 0 || Y < 0 || X >= D.Width || Y >= D.Height) {
    O.Status = EFlowNavigationSampleStatus::UnavailableCoverage;
    return O;
  }
  const int32 C = Y * D.Width + X;
  const auto S = R.Published.Fields[Index]->sample(
      {(P.X - D.OriginCm.X) / 100., (P.Y - D.OriginCm.Y) / 100.},
      R.Published.Fields[Index]->domain_identity());
  O.Tile = UnrealTile(T);
  O.RouteStageId = Index + 1;
  O.RouteContextId = R.bCohortChild ? R.Id : RouteContextId;
  O.FieldPublication = int64(R.Published.Fields[Index]->identity().id);
  O.Cell = C;
  if (std::isfinite(S.value)) {
    O.bHasTravelTime = true;
    O.TravelTimeSeconds = S.value;
  }
  if (S.status == fn::FieldSampleStatus::arrived)
    O.Status = EFlowNavigationSampleStatus::Arrived;
  else if (S.status == fn::FieldSampleStatus::boundary_reached &&
           Index + 1 < R.Published.Fields.size() && S.boundary) {
    O.Status = EFlowNavigationSampleStatus::ContinuationAvailable;
    const auto &Actions = R.Published.Stages[Index].Exits;
    const auto ActionIt = std::find_if(Actions.begin(), Actions.end(),
                                       [&](const auto &Action) {
                                         return Action.ActionId == S.boundary->id;
                                       });
    if (ActionIt == Actions.end()) {
      O.Status = EFlowNavigationSampleStatus::Failed;
      return O;
    }
    const auto &A = *ActionIt;
    O.Continuation.bAvailable = true;
    O.Continuation.ActionId = int64(A.ActionId);
    O.Continuation.RouteContextId = O.RouteContextId;
    O.Continuation.DomainGeneration = int64(GuidIdentity(R.DomainGuid));
    O.Continuation.GridGeneration = int64(GuidIdentity(R.GridGeneration));
    O.Continuation.ObjectiveGeneration = int64(R.Objective.Revision);
    O.Continuation.RouteGeneration = R.Route.Revision;
    O.Continuation.SourceStageId = Index + 1;
    O.Continuation.DestinationStageId = Index + 2;
    O.Continuation.SourceTile = UnrealTile(T);
    O.Continuation.DestinationTile = UnrealTile(A.DestinationTile);
    O.Continuation.SourceCell = A.SourceCell;
    O.Continuation.DestinationCell = A.DestinationCell;
    O.Continuation.SourceTerrainPublication =
        int64(R.Published.Stages[Index].TerrainGeneration.Id);
    O.Continuation.DestinationTerrainPublication =
        int64(R.Published.Stages[Index + 1].TerrainGeneration.Id);
    O.Continuation.DownstreamFieldPublication =
        int64(R.Published.Fields[Index + 1]->identity().id);
    const auto &DD = *R.Published.Domains[Index + 1];
    O.Continuation.DestinationWorldPosition =
        DD.OriginCm +
        FVector((A.DestinationCell % DD.Width + .5) * DD.CellSizeCm,
                (A.DestinationCell / DD.Width + .5) * DD.CellSizeCm, 0);
  } else if (S.status == fn::FieldSampleStatus::guidance) {
    O.Status = EFlowNavigationSampleStatus::Guidance;
    O.Direction = FVector(S.unit_direction.x, S.unit_direction.y, 0);
  } else
    O.Status = S.status == fn::FieldSampleStatus::unreachable
                   ? EFlowNavigationSampleStatus::Unreachable
                   : EFlowNavigationSampleStatus::Blocked;
  return O;
}

bool FFlowNavigationChunkRequestManager::TryGuidanceStep(
    int64 Id, int64 StageId, int64 RouteContextId, FVector Current, FVector Direction, double Maximum,
    FVector &Out) const {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) {
    const auto View = Impl->Hierarchical->PinReadContext(Id);
    if (!View || View->Sample(Current, StageId, RouteContextId).Status != EFlowNavigationSampleStatus::Guidance) return false;
    FFlowNavigationSample Result;
    return View->TryAdvance(Current, Maximum, StageId, RouteContextId, Out, Result);
  }
  const auto *RootQ = Impl->Requests.Find(Id);
  if (!RootQ || (*RootQ)->bCancelled || (*RootQ)->bReleased ||
      (*RootQ)->State == EFlowNavigationRequestState::StaleDomain)
    return false;
  Chunked::FTileCoord T;
  if (!FImpl::TileFor((*RootQ)->Geometry, Current, T))
    return false;
  if (!(*RootQ)->bCohortChild && !(*RootQ)->Cohorts.IsEmpty() &&
      (RouteContextId || !FImpl::Covers(**RootQ, T, StageId))) {
    int64 ChildId=0;
    if(RouteContextId) if(const auto* Candidate=Impl->Requests.Find(RouteContextId))
      if((*Candidate)->bCohortChild&&(*Candidate)->ParentId==Id) ChildId=RouteContextId;
    if(!ChildId) ChildId=Impl->CohortFor(**RootQ,T,StageId);
    if (ChildId) return TryGuidanceStep(ChildId,StageId,ChildId,Current,Direction,Maximum,Out);
    return false;
  }
  const auto *Q = Impl->Requests.Find(Id);
  if (!Q || StageId <= 0 || !FMath::IsFinite(Maximum) || Maximum <= 0)
    return false;
  const auto &R = **Q;
  const size_t I = size_t(StageId - 1);
  if (R.State != EFlowNavigationRequestState::Ready ||
      I >= R.Published.Domains.size())
    return false;
  const auto &D = *R.Published.Domains[I];
  const double Length = Direction.Size2D();
  if (!FMath::IsFinite(Length) || Length <= 0)
    return false;
  Direction = FVector(Direction.X / Length, Direction.Y / Length, 0);
  const double Distance = FMath::Min(Maximum, D.CellSizeCm * .25);
  Out = Current + Direction * Distance;
  const auto Cell = [&](FVector P, int32 &X, int32 &Y) {
    X = FMath::FloorToInt((P.X - D.OriginCm.X) / D.CellSizeCm);
    Y = FMath::FloorToInt((P.Y - D.OriginCm.Y) / D.CellSizeCm);
    return X >= 0 && Y >= 0 && X < D.Width && Y < D.Height &&
           !D.Blocked[Y * D.Width + X];
  };
  int32 AX, AY, BX, BY;
  if (!Cell(Current, AX, AY) || !Cell(Out, BX, BY))
    return false;
  if (AX != BX && AY != BY) {
    if (D.Blocked[AY * D.Width + BX] || D.Blocked[BY * D.Width + AX])
      return false;
  }
  const int32 C = BY * D.Width + BX;
  Out.Z = D.OriginCm.Z + D.GroundHeightCm[C];
  return true;
}

bool FFlowNavigationChunkRequestManager::TryCrossing(
    int64 Id, const FFlowNavigationContinuationAction &A, FVector Current,
    FVector &Out, FString &Error) const {
  check(IsInGameThread());
  Error.Reset();
  if (Impl->Hierarchical->Contains(Id)) {
    Error = TEXT("Hierarchical handoffs require a bounded read-context TryAdvance step");
    return false;
  }
  const auto *Q = Impl->Requests.Find(Id);
  if (!Q || !A.bAvailable) {
    Error = TEXT("Continuation unavailable");
    return false;
  }
  const auto &R = **Q;
  if (R.bCancelled || R.bReleased || R.State == EFlowNavigationRequestState::StaleDomain ||
      !FMath::IsFinite(Current.X) || !FMath::IsFinite(Current.Y) || !FMath::IsFinite(Current.Z)) {
    Error = TEXT("Stale or invalid continuation");
    return false;
  }
  if (!R.bCohortChild && !R.Cohorts.IsEmpty() &&
      (A.RouteContextId || !FImpl::Covers(R, CoreTile(A.SourceTile), A.SourceStageId))) {
    int64 ChildId=0;
    if(A.RouteContextId) if(const auto* Candidate=Impl->Requests.Find(A.RouteContextId))
      if((*Candidate)->bCohortChild&&(*Candidate)->ParentId==Id) ChildId=A.RouteContextId;
    if(!ChildId) ChildId=Impl->CohortFor(R,CoreTile(A.SourceTile),A.SourceStageId);
    if (ChildId) return TryCrossing(ChildId,A,Current,Out,Error);
    Error = TEXT("Continuation cohort unavailable");
    return false;
  }
  const size_t I =
      A.SourceStageId > 0 ? size_t(A.SourceStageId - 1) : MAX_uint64;
  if (R.State != EFlowNavigationRequestState::Ready ||
      I + 1 >= R.Published.Fields.size() ||
      I >= R.Published.Stages.size()) {
    Error = TEXT("Stale continuation");
    return false;
  }
  const auto &Exits = R.Published.Stages[I].Exits;
  const auto ExitIt = std::find_if(Exits.begin(), Exits.end(),
                                   [&](const auto &Exit) {
                                     return Exit.SourceCell == A.SourceCell &&
                                            Exit.DestinationCell == A.DestinationCell &&
                                            Exit.DestinationTile == CoreTile(A.DestinationTile);
                                   });
  if (ExitIt == Exits.end()) {
    Error = TEXT("Stale continuation");
    return false;
  }
  const auto &X = *ExitIt;
  const auto &S = *R.Published.Domains[I];
  const auto &D = *R.Published.Domains[I + 1];
  const FVector Expected =
      D.OriginCm + FVector((X.DestinationCell % D.Width + .5) * D.CellSizeCm,
                           (X.DestinationCell / D.Width + .5) * D.CellSizeCm,
                           0);
  if (A.DomainGeneration != int64(GuidIdentity(R.DomainGuid)) ||
      A.GridGeneration != int64(GuidIdentity(R.GridGeneration)) ||
      A.ObjectiveGeneration != int64(R.Objective.Revision) ||
      A.RouteGeneration != int64(R.Route.Revision) ||
      A.ActionId != int64(X.ActionId) ||
      (R.bCohortChild && A.RouteContextId != R.Id) ||
      A.SourceStageId != int64(I + 1) || A.DestinationStageId != int64(I + 2) ||
      !(A.SourceTile == UnrealTile(R.RouteTiles[I])) ||
      !(A.DestinationTile == UnrealTile(X.DestinationTile)) ||
      A.SourceCell != X.SourceCell || A.DestinationCell != X.DestinationCell ||
      A.SourceTerrainPublication !=
          int64(R.Published.Stages[I].TerrainGeneration.Id) ||
      A.DestinationTerrainPublication !=
          int64(R.Published.Stages[I + 1].TerrainGeneration.Id) ||
      A.DownstreamFieldPublication !=
          int64(R.Published.Fields[I + 1]->identity().id) ||
      !A.DestinationWorldPosition.Equals(Expected, .001)) {
    Error = TEXT("Stale or altered continuation");
    return false;
  }
  if (A.SourceCell < 0 || A.SourceCell >= S.Blocked.Num() ||
      A.DestinationCell < 0 || A.DestinationCell >= D.Blocked.Num() ||
      S.Blocked[A.SourceCell] || D.Blocked[A.DestinationCell] ||
      !FMath::IsFinite(S.GroundHeightCm[A.SourceCell]) ||
      !FMath::IsFinite(D.GroundHeightCm[A.DestinationCell])) {
    Error = TEXT("Crossing support unavailable");
    return false;
  }
  const FVector Source =
      S.OriginCm + FVector((A.SourceCell % S.Width + .5) * S.CellSizeCm,
                           (A.SourceCell / S.Width + .5) * S.CellSizeCm, 0);
  if (FVector::Dist2D(Current, Source) > S.CellSizeCm * .51 ||
      FVector::Dist2D(Source, Expected) > S.CellSizeCm * 1.01 ||
      FMath::Abs((S.OriginCm.Z+S.GroundHeightCm[A.SourceCell])-
                 (D.OriginCm.Z+D.GroundHeightCm[A.DestinationCell])) >
          FMath::Tan(FMath::DegreesToRadians(FMath::Min(S.Profile.MaxSlopeDegrees,D.Profile.MaxSlopeDegrees)))*S.CellSizeCm+UE_DOUBLE_SMALL_NUMBER) {
    Error = TEXT("Continuation not physically reached");
    return false;
  }
  Out = Expected;
  Out.Z = D.OriginCm.Z + D.GroundHeightCm[A.DestinationCell];
  return true;
}
TSharedPtr<const FFlowNavigationPreparedDomain>
FFlowNavigationChunkRequestManager::PinSpawnTerrain(int64 Id, FVector P) const {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) return Impl->Hierarchical->PinSpawnTerrain(Id, P);
  const auto *Q = Impl->Requests.Find(Id);
  if (!Q)
    return nullptr;
  Chunked::FTileCoord T;
  if (!FImpl::TileFor((*Q)->Geometry,P,T)) return nullptr;
  if(!(*Q)->bCohortChild&&!(*Q)->Cohorts.IsEmpty()&&!FImpl::Covers(**Q,T)) {
    if(int64 Child=Impl->CohortFor(**Q,T,0)) return PinSpawnTerrain(Child,P);
    return nullptr;
  }
  if((*Q)->State!=EFlowNavigationRequestState::Ready) return nullptr;
  for (const auto &D : (*Q)->Published.Domains)
    if (D && D->BuildBoundsCm.IsInsideOrOn(P))
      return D;
  return nullptr;
}
TArray<TSharedPtr<const FFlowNavigationPreparedDomain>>
FFlowNavigationChunkRequestManager::PinSpawnTerrains(int64 Id,const FBox& Bounds, uint64 Consumer) const {
  check(IsInGameThread());
  if (Impl->Hierarchical->Contains(Id)) return Impl->Hierarchical->PinSpawnTerrains(Id, Bounds, Consumer);
  TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> Out;
  const auto* Q=Impl->Requests.Find(Id); if(!Q) return Out;
  TSet<const FFlowNavigationPreparedDomain*> Seen;
  const auto Add=[&](const FImpl::FRequest& R){
    if(R.State!=EFlowNavigationRequestState::Ready) return;
    for(const auto& D:R.Published.Domains) if(D && D->BuildBoundsCm.Intersect(Bounds) && !Seen.Contains(D.Get()))
      { Seen.Add(D.Get()); Out.Add(D); }
  };
  Add(**Q);
  if(!(*Q)->bCohortChild){ TSet<int64> Children; for(const auto& Pair:(*Q)->Cohorts) Children.Add(Pair.Value);
    for(int64 ChildId:Children) if(const auto* Child=Impl->Requests.Find(ChildId)) Add(**Child); }
  return Out;
}
EFlowNavigationRequestState
FFlowNavigationChunkRequestManager::RequestState(int64 Id,
                                                 FString &Status, int32* GoalCells) const {
  if (Impl->Hierarchical->Contains(Id)) return Impl->Hierarchical->RequestState(Id, Status, GoalCells);
  const auto *P = Impl->Requests.Find(Id);
  if (!P) {
    Status = TEXT("Unavailable");
    return EFlowNavigationRequestState::Invalid;
  }
  if ((*P)->bCancelled || (*P)->bReleased ||
      (*P)->State == EFlowNavigationRequestState::StaleDomain ||
      (*P)->State == EFlowNavigationRequestState::Failed) {
    Status = (*P)->Status;
    return (*P)->State;
  }
  if(!(*P)->bCohortChild && !(*P)->Cohorts.IsEmpty()) {
    bool Any=!(*P)->RouteTiles.empty();
    bool AllReady=!Any || (*P)->State==EFlowNavigationRequestState::Ready;
    TSet<int64> Children;
    for(const auto& Pair:(*P)->Cohorts) Children.Add(Pair.Value);
    for(int64 ChildId:Children) if(const auto* Child=Impl->Requests.Find(ChildId))
      {Any=true; AllReady &= (*Child)->State==EFlowNavigationRequestState::Ready;
       if((*Child)->State==EFlowNavigationRequestState::Failed){Status=(*Child)->Status;return EFlowNavigationRequestState::Failed;}}
    if(Any&&AllReady){Status=TEXT("Ready");return EFlowNavigationRequestState::Ready;}
    Status=TEXT("Waiting for cohort fields");return EFlowNavigationRequestState::Pending;
  }
  Status = (*P)->Status; return (*P)->State;
}

FFlowNavigationChunkDiagnostics FFlowNavigationChunkRequestManager::Diagnostics() const {
  check(IsInGameThread());
  FFlowNavigationChunkDiagnostics Out;
  uint32 Hash = 0;
  double Maximum = 0;
  for (const auto &Pair : Impl->Requests) {
    const auto &R = *Pair.Value;
    if (R.bReleased)
      continue;
    const auto *M = R.Manifest.Get();
    if (!M)
      continue;
    for (int32 I = 0; I < int32(R.RouteTiles.size()); ++I) {
      const auto &Tile = R.RouteTiles[size_t(I)];
      const auto *Ref = FImpl::Reference(*M, Tile);
      if (!Ref)
        continue;
      if (Out.Tiles.Num() >= 8) { ++Out.OmittedTiles; continue; }
      FFlowNavigationChunkDiagnostic D;
      D.DomainGuid = R.DomainGuid;
      D.TileX = Tile.X;
      D.TileY = Tile.Y;
      const int64 FirstX = Tile.X * int64(FlowNavigationTileCells) + Ref->LocalMinX;
      const int64 FirstY = Tile.Y * int64(FlowNavigationTileCells) + Ref->LocalMinY;
      const FVector Min(M->GridOriginCm.X + FirstX * M->CellSizeCm,
                        M->GridOriginCm.Y + FirstY * M->CellSizeCm, M->GridOriginCm.Z);
      D.WorldBounds = FBox(Min, Min + FVector(Ref->ValidWidth * M->CellSizeCm,
                                             Ref->ValidHeight * M->CellSizeCm, M->CellSizeCm));
      D.State = R.State;
      D.StageId = uint64(I + 1);
      D.TerrainRevision = Ref->TerrainRevision;
      D.bTerrainResident = std::any_of(R.Loaded.begin(), R.Loaded.end(), [&](const FLoadedPlain &L) {
        return L.Tile == Tile;
      });
      if (I < int32(R.Published.Fields.size()) && R.Published.Fields[size_t(I)]) {
        const auto &Field = *R.Published.Fields[size_t(I)];
        D.bFieldResident = true;
        D.FieldPublication = Field.identity().id;
        for (double Value : Field.values())
          if (std::isfinite(Value))
            Maximum = FMath::Max(Maximum, Value);
      }
      Hash = HashCombine(Hash, GetTypeHash(D.DomainGuid));
      Hash = HashCombine(Hash, GetTypeHash(D.TileX));
      Hash = HashCombine(Hash, GetTypeHash(D.TileY));
      Hash = HashCombine(Hash, GetTypeHash(D.FieldPublication));
      Hash = HashCombine(Hash, GetTypeHash(D.bTerrainResident));
      Out.Tiles.Add(MoveTemp(D));
    }
  }
  Out.IntegrationMaxSeconds = FMath::Max(1.0, Maximum);
  Out.Revision = uint64(Hash) + 1;
  const auto Hierarchy = Impl->Hierarchical->Diagnostics();
  Out.InFlightChunkLoads = Hierarchy.InFlightChunkLoads;
  Out.RunningGraphDecodes = Hierarchy.RunningGraphDecodes;
  Out.RunningCoarsePolicies = Hierarchy.RunningCoarsePolicies;
  Out.RunningTerrainDecodes = Hierarchy.RunningTerrainDecodes;
  Out.RunningGraphRebuilds = Hierarchy.RunningGraphRebuilds;
  Out.RunningLocalFields = Hierarchy.RunningLocalFields;
  Out.OmittedTiles += Hierarchy.OmittedTiles;
  Out.TerrainLoadRequests = Hierarchy.TerrainLoadRequests;
  Out.TerrainAssetCompletions = Hierarchy.TerrainAssetCompletions;
  Out.TerrainPublications = Hierarchy.TerrainPublications;
  Out.GraphLoadRequests = Hierarchy.GraphLoadRequests;
  Out.GraphPublications = Hierarchy.GraphPublications;
  Out.LocalFieldSolveCompletions = Hierarchy.LocalFieldSolveCompletions;
  Out.LocalFieldReuses = Hierarchy.LocalFieldReuses;
  Out.BoundarySolves = Hierarchy.BoundarySolves; Out.BoundaryReuses = Hierarchy.BoundaryReuses;
  Out.BoundaryMaterializations = Hierarchy.BoundaryMaterializations;
  Out.BatchedDependentFieldSteps = Hierarchy.BatchedDependentFieldSteps;
  Out.FieldEvictions = Hierarchy.FieldEvictions;
  Out.TerrainEvictions = Hierarchy.TerrainEvictions;
  Out.ReadViewCacheHits = Hierarchy.ReadViewCacheHits;
  Out.ReadViewCacheMisses = Hierarchy.ReadViewCacheMisses;
  Out.FieldDemandCacheHits = Hierarchy.FieldDemandCacheHits;
  Out.FieldDemandCacheMisses = Hierarchy.FieldDemandCacheMisses;
  Out.BudgetWaitTransitions = Hierarchy.BudgetWaitTransitions;
  Out.ObjectiveRequests = Hierarchy.ObjectiveRequests;
  Out.FirstDemandedFieldPublications = Hierarchy.FirstDemandedFieldPublications;

  for (const auto& Tile : Hierarchy.Tiles) {
    if (Out.Tiles.Num() < 8) Out.Tiles.Add(Tile); else ++Out.OmittedTiles;
  }
  Out.IntegrationMaxSeconds = FMath::Max(Out.IntegrationMaxSeconds, Hierarchy.IntegrationMaxSeconds);
  Out.Revision = HashCombine(GetTypeHash(Out.Revision), GetTypeHash(Hierarchy.Revision));
  const auto Snapshot = Memory(); Out.AccountedBytes = Snapshot.Total; Out.BudgetBytes = Snapshot.Budget;
  return Out;
}
bool FFlowNavigationChunkRequestManager::HasWork() const {
  if (Admission.PendingCount()) return true;
  if (Impl->Hierarchical->HasWork()) return true;
  if (!Impl->Retired.IsEmpty())
    return true;
  for (const auto &P : Impl->Requests)
    if (P.Value->Future.IsValid() || (!P.Value->bCancelled &&
        (P.Value->bBuildQueued || P.Value->bLoadQueued || P.Value->bLoading ||
         P.Value->PendingPublication.bOk)))
      return true;
  return false;
}
void FFlowNavigationChunkRequestManager::Stop() {
  if (!Impl || Impl->bStopping)
    return;
  Impl->bStopping = true;
  Impl->Hierarchical->Stop();
  for (auto &P : Impl->Requests) {
    P.Value->Stop.request_stop();
    for (auto &H : P.Value->Loads)
      if (H)
        H->CancelHandle();
  }
  for (auto &P : Impl->Retired) {
    P->Stop.request_stop();
    for (auto &H : P->Loads)
      if (H)
        H->CancelHandle();
  }
  for (auto &P : Impl->Requests)
    if (P.Value->Future.IsValid())
      P.Value->Future.Wait();
  for (auto &P : Impl->Retired)
    if (P->Future.IsValid())
      P->Future.Wait();
  Admission.CancelAll();
  Impl->Retired.Reset();
  Impl->Requests.Reset();
  Impl->FieldCache.Reset();
}

UE::FlowNavigation::Chunked::FMemorySnapshot FFlowNavigationChunkRequestManager::Memory() const
{
  auto Snapshot = Ledger.Snapshot();
  const uint64 Excess = Impl && Impl->Hierarchical ? Impl->Hierarchical->MemoryExcess() : 0;
  Snapshot.Bytes[size_t(Chunked::EMemoryCategory::TerrainAsset)] += Excess;
  Snapshot.Total += Excess;
  return Snapshot;
}
uint64 FFlowNavigationChunkRequestManager::AdmissionRevision() const
{ return Impl ? Impl->AdmissionRevision : 0; }
