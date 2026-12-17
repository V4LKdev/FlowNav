#include "FlowNavigationWorldSubsystem.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationDomainData.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationDomainValidation.h"
#include "FlowNavigationEditorBridge.h"
#include "FlowNavigationProfile.h"
#include "Engine/Level.h"
#include "Engine/World.h"
#include "EngineUtils.h"

namespace UnrealFlow::Runtime
{
bool MatchesSettings(const AFlowNavigationBoundsVolume& Volume, const FFlowNavigationPreparedDomain& D, FString& Error)
{
    Error.Reset();
    if (!IsValid(Volume.Profile)) { Error = TEXT("Assign a Flow Navigation Profile."); return false; }
    const FBox Bounds = Volume.GetCoverageBounds();
    if (!Bounds.IsValid || !FMath::IsFinite(Volume.CellSizeCm) || Volume.CellSizeCm <= 0
        || D.CellSizeCm != Volume.CellSizeCm || !D.OriginCm.Equals(Bounds.Min, 0.0)
        || !D.BuildBoundsCm.IsValid || !D.BuildBoundsCm.Min.Equals(Bounds.Min, 0.0)
        || !D.BuildBoundsCm.Max.Equals(Bounds.Max, 0.0)
        || double(D.Width) != FMath::FloorToDouble(Bounds.GetSize().X / Volume.CellSizeCm)
        || double(D.Height) != FMath::FloorToDouble(Bounds.GetSize().Y / Volume.CellSizeCm)
        || D.Profile.RadiusCm != Volume.Profile->Agent.RadiusCm
        || D.Profile.HeightCm != Volume.Profile->Agent.HeightCm
        || D.Profile.MaxSlopeDegrees != Volume.Profile->Agent.MaxSlopeDegrees)
    { Error = TEXT("Bounds, profile or cell size changed - rebuild."); return false; }
    return true;
}

bool IsSourceValidationWorld(const AFlowNavigationBoundsVolume& Volume)
{
#if WITH_EDITOR
    return Volume.GetWorld() && (Volume.GetWorld()->WorldType == EWorldType::Editor
        || Volume.GetWorld()->WorldType == EWorldType::Inactive);
#else
    return false;
#endif
}

bool ValidateEditorSource(const AFlowNavigationBoundsVolume& Volume, FString& Error)
{
#if WITH_EDITOR
    // PIE/Game only consume the bake. The editor owns raw geometry fingerprints.
    if (IsSourceValidationWorld(Volume))
    {
        if (!FFlowNavigationEditorBridge::Validate().IsBound())
        { Error = TEXT("Flow Navigation editor source validation is unavailable."); return false; }
        if (!FFlowNavigationEditorBridge::Validate().Execute(Volume, Error)) return false;
    }
#endif
    return true;
}

bool MatchesChunkSettings(const AFlowNavigationBoundsVolume& Volume,
    const AFlowNavigationChunkManifest& Manifest, FString& Error, const bool bCheckCoverage)
{
    Error.Reset();
    if (!IsValid(Volume.Profile) || Manifest.ProfilePath != Volume.Profile->GetPathName()
        || !FMath::IsFinite(Volume.CellSizeCm) || Volume.CellSizeCm <= 0
        || Manifest.CellSizeCm != Volume.CellSizeCm
        || Manifest.ProfileSnapshot.RadiusCm != Volume.Profile->Agent.RadiusCm
        || Manifest.ProfileSnapshot.HeightCm != Volume.Profile->Agent.HeightCm
        || Manifest.ProfileSnapshot.MaxSlopeDegrees != Volume.Profile->Agent.MaxSlopeDegrees)
    { Error = TEXT("Chunk manifest profile or cell spacing changed - rebuild."); return false; }
    if (!bCheckCoverage) return true;
    const FBox Bounds = Volume.GetCoverageBounds();
    if (Manifest.HierarchyVersion == FlowNavigationHierarchySchemaVersion
        && (!Bounds.IsValid || !Manifest.PreparedBoundsCm.IsValid
            || !Manifest.PreparedBoundsCm.Min.Equals(Bounds.Min, 0.)
            || !Manifest.PreparedBoundsCm.Max.Equals(Bounds.Max, 0.)))
    { Error = TEXT("Chunk manifest prepared bounds changed - rebuild."); return false; }
    const FVector PreparedMin = Manifest.GridOriginCm + FVector(
        double(Manifest.MinGlobalCellX) * Manifest.CellSizeCm,
        double(Manifest.MinGlobalCellY) * Manifest.CellSizeCm, 0);
    // Legacy schema 1 stores the prepared minimum and whole XY cell counts, not the
    // original maximum Z or fractional XY remainder. Editor source validation
    // also checks the complete original bounds through the captured build key.
    if (!Bounds.IsValid || !FMath::IsFinite(PreparedMin.X) || !FMath::IsFinite(PreparedMin.Y)
        || !FMath::IsFinite(PreparedMin.Z) || !PreparedMin.Equals(Bounds.Min, 1.e-6)
        || double(Manifest.CellCountX) != FMath::FloorToDouble(Bounds.GetSize().X / Volume.CellSizeCm)
        || double(Manifest.CellCountY) != FMath::FloorToDouble(Bounds.GetSize().Y / Volume.CellSizeCm))
    { Error = TEXT("Chunk manifest coverage changed - rebuild."); return false; }
    return true;
}

bool ValidateChunkedVolume(const AFlowNavigationBoundsVolume& Volume, FString& Error)
{
    Error.Reset();
    const AFlowNavigationChunkManifest* Manifest = Volume.GetChunkManifest();
    if (!Volume.GetWorld() || !Volume.GetDomainGuid().IsValid() || !IsValid(Manifest)
        || Manifest->GetWorld() != Volume.GetWorld() || Manifest->GetOwner() != &Volume
        || Manifest->DomainGuid != Volume.GetDomainGuid())
    { Error = TEXT("Chunk manifest is missing or incorrectly paired."); return false; }
    // Save/cook also runs in Inactive worlds, which intentionally have no world
    // subsystem. Apply the same pairing, payload, live settings and editor
    // source contract there instead of accepting a self-consistent old bake.
    return ValidateFlowNavigationManifest(*Manifest, Error, true)
        && MatchesChunkSettings(Volume, *Manifest, Error, true)
        && ValidateEditorSource(Volume, Error);
}

bool ValidateBakedVolume(const AFlowNavigationBoundsVolume& Volume, FString& Error,
    const FFlowNavigationPreparedDomain* Prepared)
{
    Error.Reset();
    const AFlowNavigationDomainData* Data = Volume.GetDomainData();
    if (!Volume.GetWorld() || !Volume.GetDomainGuid().IsValid() || !IsValid(Data)
        || Data->GetWorld() != Volume.GetWorld() || Data->GetOwner() != &Volume
        || Data->DomainGuid != Volume.GetDomainGuid() || !Data->bCurrent || Data->Revision == 0
        || Data->BakedBytes.IsEmpty() || Volume.GetBuildState() != EFlowNavigationBuildState::Ready)
    { Error = TEXT("Terrain is missing, stale or incorrectly paired."); return false; }
    if (!IsValid(Volume.Profile) || Data->ProfilePath != Volume.Profile->GetPathName())
    { Error = TEXT("The assigned profile asset changed - rebuild."); return false; }
    const auto Loaded = Prepared ? TSharedPtr<const FFlowNavigationPreparedDomain>()
        : DeserializeFlowNavigationDomain(Data->BakedBytes, Error);
    const auto* Domain = Prepared ? Prepared : Loaded.Get();
    if (!Domain || Domain->BuildKey != Data->BuildKey)
    { if (Error.IsEmpty()) Error = TEXT("Saved terrain build identity is inconsistent."); return false; }
    if (!MatchesSettings(Volume, *Domain, Error)) return false;
    return ValidateEditorSource(Volume, Error);
}
}

void UFlowNavigationWorldSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);
    LevelAddedHandle = FWorldDelegates::LevelAddedToWorld.AddUObject(this, &UFlowNavigationWorldSubsystem::LevelAdded);
    LevelRemovedHandle = FWorldDelegates::LevelRemovedFromWorld.AddUObject(this, &UFlowNavigationWorldSubsystem::LevelRemoved);
}
void UFlowNavigationWorldSubsystem::Deinitialize()
{
    bStopping = true;
    FWorldDelegates::LevelAddedToWorld.Remove(LevelAddedHandle);
    FWorldDelegates::LevelRemovedFromWorld.Remove(LevelRemovedHandle);
    FWorldDelegates::OnWorldTickStart.Remove(RegistrationTickHandle);
    RegistrationTickHandle.Reset(); PendingVolumes.Reset();
    Domains.Reset(); ChunkDomains.Reset(); bDomainsChangedPending = false; OnDomainsChanged.Clear();
    Super::Deinitialize();
}
void UFlowNavigationWorldSubsystem::OnWorldComponentsUpdated(UWorld& World)
{
    Super::OnWorldComponentsUpdated(World);
    RequestWorldRefresh(); FlushPendingRegistrations();
}
void UFlowNavigationWorldSubsystem::OnWorldBeginPlay(UWorld& World)
{
    Super::OnWorldBeginPlay(World);
    RequestWorldRefresh(); FlushPendingRegistrations();
}

void UFlowNavigationWorldSubsystem::NotifyDomainsChanged()
{
    bDomainsChangedPending = true;
    if (!bRefreshing) BroadcastPendingChanges();
}
void UFlowNavigationWorldSubsystem::BroadcastPendingChanges()
{
    if (bDomainsChangedPending && !bRefreshing && !bStopping)
    { bDomainsChangedPending = false; OnDomainsChanged.Broadcast(); }
}
void UFlowNavigationWorldSubsystem::ScheduleRegistrationFlush()
{
    if (!bStopping && !PendingVolumes.IsEmpty() && !RegistrationTickHandle.IsValid())
        RegistrationTickHandle = FWorldDelegates::OnWorldTickStart.AddUObject(this,
            &UFlowNavigationWorldSubsystem::ProcessPendingRegistrations);
}
void UFlowNavigationWorldSubsystem::ProcessPendingRegistrations(UWorld* World, ELevelTick, float)
{
    if (World == GetWorld()) FlushPendingRegistrations();
}
void UFlowNavigationWorldSubsystem::QueueVolumeRefresh(AFlowNavigationBoundsVolume& Volume)
{
    if (bStopping || Volume.GetWorld() != GetWorld() || Volume.IsActorBeingDestroyed()) return;
    const ULevel* Level = Volume.GetLevel();
    if (!Level || Level->bIsDisassociatingLevel || Level->bIsBeingRemoved
        || (Level != GetWorld()->PersistentLevel && !Level->bIsVisible)) return;
    PendingVolumes.Add(&Volume);
    ScheduleRegistrationFlush();
}
void UFlowNavigationWorldSubsystem::RequestWorldRefresh()
{
    if (!GetWorld() || bStopping) return;
    for (TActorIterator<AFlowNavigationBoundsVolume> It(GetWorld()); It; ++It) QueueVolumeRefresh(**It);
}
void UFlowNavigationWorldSubsystem::FlushPendingRegistrations()
{
    if (bStopping || bRefreshing) return;
    FWorldDelegates::OnWorldTickStart.Remove(RegistrationTickHandle);
    RegistrationTickHandle.Reset();
    const auto Pending = PendingVolumes.Array(); PendingVolumes.Reset();
    {
        TGuardValue<bool> Guard(bRefreshing, true);
        for (const auto& Weak : Pending)
            if (auto* Volume = Weak.Get(); Volume && !Volume->IsActorBeingDestroyed())
            {
                const ULevel* Level = Volume->GetLevel();
                if (Level && !Level->bIsDisassociatingLevel && !Level->bIsBeingRemoved
                    && (Level == GetWorld()->PersistentLevel || Level->bIsVisible)) ReconcileVolume(*Volume, false);
            }
    }
    BroadcastPendingChanges();
}

bool UFlowNavigationWorldSubsystem::PublishDomain(AFlowNavigationBoundsVolume& Volume,
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain, FString& Error)
{
    check(IsInGameThread());
    Error.Reset();
    if (bStopping || Volume.GetWorld() != GetWorld() || !Volume.GetDomainGuid().IsValid() || !Domain)
    { Error = TEXT("Cannot publish terrain for another world or missing domain."); return false; }
    if (const FEntry* Existing = Domains.Find(Volume.GetDomainGuid());
        Existing && Existing->Volume.IsValid() && Existing->Volume != &Volume)
    { Error = TEXT("Two volumes have the same domain identity."); return false; }
    if (!UnrealFlow::Runtime::MatchesSettings(Volume, *Domain, Error)) return false;
    TArray<uint8> Bytes;
    if (!SerializeFlowNavigationDomain(*Domain, Bytes, Error)) return false;
    // Own a fresh const copy so caller aliases cannot mutate published arrays.
    auto Owned = MakeShared<const FFlowNavigationPreparedDomain>(*Domain);
    const FString ProfilePath = Volume.Profile->GetPathName();
    const FString Status = FString::Printf(TEXT("Ready %d/%d"), Owned->WalkableCount(), Owned->Blocked.Num());
    FString BuildKey = Owned->BuildKey;
    AFlowNavigationDomainData* Data = Volume.GetDomainData();
    if (IsValid(Data) && (Data->GetWorld() != GetWorld() || Data->GetOwner() != &Volume
        || Data->DomainGuid != Volume.GetDomainGuid()))
    { Error = TEXT("Generated terrain is paired with another volume."); return false; }
    if (IsValid(Data) && Data->Revision == MAX_uint64)
    { Error = TEXT("Terrain revision exhausted."); return false; }
    Domains.Reserve(Domains.Num() + 1);
    TGuardValue<bool> RefreshGuard(bRefreshing, true);
    bool bCreated = false;
    if (!IsValid(Data))
    {
        FActorSpawnParameters Spawn;
        Spawn.OverrideLevel = Volume.GetLevel(); Spawn.ObjectFlags |= RF_Transactional;
        Data = GetWorld()->SpawnActor<AFlowNavigationDomainData>(Spawn);
        if (!Data) { Error = TEXT("Could not create generated terrain data."); return false; }
        Data->SetOwner(&Volume); bCreated = true;
    }
    Volume.Modify(); Data->Modify();
    if (AFlowNavigationChunkManifest* PreviousManifest = Volume.GetChunkManifest(); IsValid(PreviousManifest))
    {
        ChunkDomains.Remove(Volume.GetDomainGuid());
        Volume.SetChunkManifest(nullptr);
        if (PreviousManifest->GetOwner() == &Volume)
        { PreviousManifest->Modify(); PreviousManifest->bCurrent = false; PreviousManifest->Destroy(); }
    }
    Data->DomainGuid = Volume.GetDomainGuid(); Data->BakedBytes = MoveTemp(Bytes);
    Data->BuildKey = MoveTemp(BuildKey); Data->ProfilePath = ProfilePath;
    ++Data->Revision; Data->bCurrent = true;
    Volume.SetDomainData(Data);
    FEntry& Entry = Domains.FindOrAdd(Volume.GetDomainGuid());
    { TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_RegistryReplacement);
      Entry.Volume = &Volume; Entry.Data = Data; Entry.Level = Volume.GetLevel(); Entry.Domain = MoveTemp(Owned); }
    Entry.Revision = Data->Revision; Entry.BuildKey = Data->BuildKey; Entry.ProfilePath = Data->ProfilePath;
    Entry.PayloadBytes = Data->BakedBytes.Num();
    FSHA1::HashBuffer(Data->BakedBytes.GetData(), Data->BakedBytes.Num(), Entry.PayloadHash.Hash);
    Entry.bHasPayloadHash = Entry.bPayloadValid = true;
    Volume.SetBuildState(EFlowNavigationBuildState::Ready, Status);
    Volume.MarkPackageDirty(); Data->MarkPackageDirty();
    if (bCreated) Data->SetActorHiddenInGame(true);
    OnDomainsChanged.Broadcast();
    return true;
}

bool UFlowNavigationWorldSubsystem::PublishChunkManifest(AFlowNavigationBoundsVolume& Volume,
    AFlowNavigationChunkManifest& Manifest, FString& Error)
{
    check(IsInGameThread());
    Error.Reset();
    if (bStopping || Volume.GetWorld() != GetWorld() || Manifest.GetWorld() != GetWorld()
        || Volume.StorageMode != EFlowNavigationStorageMode::ChunkedExperimental
        || !Volume.GetDomainGuid().IsValid() || Manifest.DomainGuid != Volume.GetDomainGuid()
        || Manifest.GetOwner() != &Volume)
    { Error = TEXT("Cannot publish a chunk manifest for another world, mode or domain."); return false; }
    if (!ValidateFlowNavigationManifest(Manifest, Error, true)) return false;
    if (const auto* Existing=ChunkDomains.Find(Volume.GetDomainGuid());
        Existing && Existing->Volume.IsValid() && Existing->Volume!=&Volume)
    { Error=TEXT("Duplicate chunk domain identity."); return false; }
    // Publication also supports literal runtime fixtures with independent
    // coverage. Authored bounds/source validation is enforced at cook/refresh.
    if (!UnrealFlow::Runtime::MatchesChunkSettings(Volume, Manifest, Error, false)) return false;
    TGuardValue<bool> RefreshGuard(bRefreshing, true);
    Volume.Modify(); Manifest.Modify();
    AFlowNavigationChunkManifest* PreviousManifest = Volume.GetChunkManifest();
    if (AFlowNavigationDomainData* PreviousDense = Volume.GetDomainData(); IsValid(PreviousDense))
    {
        Volume.SetDomainData(nullptr);
        if (PreviousDense->GetOwner() == &Volume)
        { PreviousDense->Modify(); PreviousDense->bCurrent = false; PreviousDense->Destroy(); }
    }
    Domains.Remove(Volume.GetDomainGuid());
    Volume.SetChunkManifest(&Manifest);
    Volume.SetBuildState(EFlowNavigationBuildState::Ready,
        FString::Printf(TEXT("Ready %d chunks"), Manifest.Chunks.Num()));
    ChunkDomains.Add(Volume.GetDomainGuid(),{&Volume,&Manifest,Volume.GetLevel(),
        Manifest.SourceGeneration,Manifest.Revision,Manifest.TopologyHash});
    Volume.MarkPackageDirty(); Manifest.MarkPackageDirty();
    if (IsValid(PreviousManifest) && PreviousManifest != &Manifest && PreviousManifest->GetOwner() == &Volume)
    {
        PreviousManifest->Modify();
        PreviousManifest->bCurrent = false;
        PreviousManifest->Destroy();
    }
    OnDomainsChanged.Broadcast();
    return true;
}

void UFlowNavigationWorldSubsystem::MarkStale(AFlowNavigationBoundsVolume& Volume, const FString& Reason)
{
    check(IsInGameThread());
    if (bStopping || Volume.GetWorld() != GetWorld()) return;
    if (Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental)
    {
        AFlowNavigationChunkManifest* Manifest = Volume.GetChunkManifest();
        const bool bPaired = IsValid(Manifest) && Manifest->GetOwner() == &Volume
            && Manifest->DomainGuid == Volume.GetDomainGuid();
        Volume.Modify();
        if (bPaired) { Manifest->Modify(); Manifest->bCurrent = false; Manifest->MarkPackageDirty(); }
        const bool bOlderHierarchy = bPaired && Manifest->HierarchyVersion > 0
            && Manifest->HierarchyVersion < FlowNavigationHierarchySchemaVersion;
        Volume.SetBuildState(bPaired ? EFlowNavigationBuildState::Stale : EFlowNavigationBuildState::NotBuilt,
            bOlderHierarchy ? TEXT("Rebuild Required - older hierarchy format")
                : bPaired ? FString(TEXT("Stale - ")) + Reason : TEXT("Not Built"));
        Volume.MarkPackageDirty(); NotifyDomainsChanged();
        return;
    }
    AFlowNavigationDomainData* Data = Volume.GetDomainData();
    const auto State = Data ? EFlowNavigationBuildState::Stale : EFlowNavigationBuildState::NotBuilt;
    const FString Status = Data ? FString(TEXT("Stale - ")) + Reason : TEXT("Not Built");
    const bool bPaired = IsValid(Data) && Data->GetOwner() == &Volume && Data->DomainGuid == Volume.GetDomainGuid();
    if (Volume.GetBuildState() == State && Volume.GetBuildStatus() == Status && (!bPaired || !Data->bCurrent)) return;
    Volume.Modify();
    if (bPaired) { Data->Modify(); Data->bCurrent = false; Data->MarkPackageDirty(); }
    Volume.SetBuildState(State, Status); Volume.MarkPackageDirty(); NotifyDomainsChanged();
}

void UFlowNavigationWorldSubsystem::ClearVolume(AFlowNavigationBoundsVolume& Volume)
{
    check(IsInGameThread());
    if (Volume.GetWorld() != GetWorld()) return;
    TGuardValue<bool> RefreshGuard(bRefreshing, true);
    Volume.Modify();
    AFlowNavigationDomainData* Data = Volume.GetDomainData();
    AFlowNavigationChunkManifest* Manifest = Volume.GetChunkManifest();
    Volume.SetDomainData(nullptr); Domains.Remove(Volume.GetDomainGuid());
    Volume.SetChunkManifest(nullptr); ChunkDomains.Remove(Volume.GetDomainGuid());
    if (IsValid(Data) && Data->GetOwner() == &Volume && Data->DomainGuid == Volume.GetDomainGuid())
    { Data->Modify(); Data->bCurrent = false; Data->Destroy(); }
    if (IsValid(Manifest) && Manifest->GetOwner() == &Volume && Manifest->DomainGuid == Volume.GetDomainGuid())
    { Manifest->Modify(); Manifest->bCurrent = false; Manifest->Destroy(); }
    Volume.SetBuildState(EFlowNavigationBuildState::NotBuilt, TEXT("Not Built"));
    Volume.MarkPackageDirty(); OnDomainsChanged.Broadcast();
}

void UFlowNavigationWorldSubsystem::ReconcileVolume(AFlowNavigationBoundsVolume& Volume, bool bExplicit)
{
    check(IsInGameThread());
    if (bStopping || Volume.GetWorld() != GetWorld() || !Volume.GetDomainGuid().IsValid()) return;
    const ULevel* Level = Volume.GetLevel();
    if (!Level || Level->bIsDisassociatingLevel || Level->bIsBeingRemoved
        || (Level != GetWorld()->PersistentLevel && !Level->bIsVisible)) return;
    const FGuid Guid = Volume.GetDomainGuid();
    const auto OldState = Volume.GetBuildState();
    const FString OldStatus = Volume.GetBuildStatus();
    auto NotifyStateChange = [&]
    {
        if (OldState != Volume.GetBuildState() || OldStatus != Volume.GetBuildStatus()) NotifyDomainsChanged();
    };
    if (Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental)
    {
        Domains.Remove(Guid);
        AFlowNavigationChunkManifest* Manifest = Volume.GetChunkManifest();
        FString ChunkError;
        const FChunkEntry* Existing=ChunkDomains.Find(Guid);
        if (Existing && Existing->Volume.IsValid() && Existing->Volume!=&Volume)
        { Volume.SetBuildState(EFlowNavigationBuildState::Failed,TEXT("Failed: duplicate domain identity")); NotifyStateChange(); return; }
        // A supported prior hierarchy is retained for Undo/save, but never
        // interpreted with a new model or diagnosed as corrupt generated data.
        if (IsValid(Manifest) && Manifest->GetWorld() == GetWorld()
            && Manifest->GetOwner() == &Volume && Manifest->DomainGuid == Guid
            && Manifest->HierarchyVersion > 0 && Manifest->HierarchyVersion < FlowNavigationHierarchySchemaVersion)
        {
            if (ChunkDomains.Remove(Guid)) NotifyDomainsChanged();
            Volume.SetBuildState(EFlowNavigationBuildState::Stale, TEXT("Rebuild Required - older hierarchy format"));
            NotifyStateChange();
            return;
        }
        if (IsValid(Manifest) && Manifest->GetWorld() == GetWorld() && Manifest->GetOwner() == &Volume
            && Manifest->DomainGuid == Guid && !Manifest->bCurrent)
        {
            if (ChunkDomains.Remove(Guid)) NotifyDomainsChanged();
            // A deliberately withdrawn bake remains available for Undo and an editor rebuild.
            if (OldState != EFlowNavigationBuildState::Stale)
                Volume.SetBuildState(EFlowNavigationBuildState::Stale, TEXT("Terrain changed. Build Flow Navigation to refresh."));
            NotifyStateChange();
            return;
        }
        const bool bSame=Existing && Existing->Manifest==Manifest && IsValid(Manifest)
            && Existing->Revision==Manifest->Revision && Existing->SourceGeneration==Manifest->SourceGeneration
            && Existing->TopologyHash==Manifest->TopologyHash;
        const bool bValid = IsValid(Manifest) && Manifest->GetWorld() == GetWorld()
            && Manifest->GetOwner() == &Volume && Manifest->DomainGuid == Guid
            && Manifest->bCurrent && ((!bExplicit && bSame) || ValidateFlowNavigationManifest(*Manifest, ChunkError, false));
        if (bValid)
        {
            if (!UnrealFlow::Runtime::MatchesChunkSettings(Volume, *Manifest, ChunkError,
                    UnrealFlow::Runtime::IsSourceValidationWorld(Volume))
                || (bExplicit && !UnrealFlow::Runtime::ValidateEditorSource(Volume, ChunkError)))
            { MarkStale(Volume, ChunkError); return; }
            Volume.SetBuildState(EFlowNavigationBuildState::Ready,
                FString::Printf(TEXT("Ready %d chunks"), Manifest->Chunks.Num()));
            ChunkDomains.Add(Guid,{&Volume,Manifest,Volume.GetLevel(),Manifest->SourceGeneration,
                Manifest->Revision,Manifest->TopologyHash});
            if (!bSame) NotifyDomainsChanged();
        }
        else
        {
            if (ChunkDomains.Remove(Guid)) NotifyDomainsChanged();
            Volume.SetBuildState(IsValid(Manifest) ? EFlowNavigationBuildState::Failed : EFlowNavigationBuildState::NotBuilt,
                IsValid(Manifest) ? (ChunkError.IsEmpty() ? TEXT("Failed: corrupt generated chunk manifest") : ChunkError)
                    : TEXT("Not Built"));
        }
        NotifyStateChange();
        return;
    }
    if (ChunkDomains.Remove(Guid)) NotifyDomainsChanged();
    FEntry* Existing = Domains.Find(Guid);
    if (Existing && Existing->Volume.IsValid() && Existing->Volume != &Volume)
    {
        Volume.SetBuildState(EFlowNavigationBuildState::Failed, TEXT("Failed: duplicate domain identity"));
        NotifyStateChange(); return;
    }
    AFlowNavigationDomainData* Data = Volume.GetDomainData();
    if (!IsValid(Data) || Data->GetWorld() != GetWorld() || Data->GetOwner() != &Volume || Data->DomainGuid != Guid)
    {
        if (Domains.Remove(Guid)) NotifyDomainsChanged();
        Volume.SetBuildState(EFlowNavigationBuildState::NotBuilt, TEXT("Not Built"));
        NotifyStateChange(); return;
    }
    const bool bSameMetadata = Existing && Existing->Volume == &Volume && Existing->Data == Data
        && Existing->Level == Volume.GetLevel() && Existing->Revision == Data->Revision
        && Existing->BuildKey == Data->BuildKey && Existing->ProfilePath == Data->ProfilePath
        && Existing->PayloadBytes == Data->BakedBytes.Num();
    FString Error;
    // Published payload mutations must advance Revision. Explicit refresh/save
    // also fingerprints bytes, detecting corruption and transaction restoration
    // even when the caller has not advanced that revision.
    if (!bExplicit && bSameMetadata)
    {
        if (!Existing->bPayloadValid) return;
        if (Data->bCurrent && Volume.GetBuildState() == EFlowNavigationBuildState::Ready
            && IsValid(Volume.Profile) && Data->ProfilePath == Volume.Profile->GetPathName()
            && UnrealFlow::Runtime::MatchesSettings(Volume, *Existing->Domain, Error)) return;
    }
    FSHAHash Hash{};
    if (!bExplicit && bSameMetadata) Hash = Existing->PayloadHash;
    else FSHA1::HashBuffer(Data->BakedBytes.GetData(), Data->BakedBytes.Num(), Hash.Hash);
    const bool bSamePayload = Existing && Existing->bHasPayloadHash && Existing->PayloadHash == Hash
        && Existing->PayloadBytes == Data->BakedBytes.Num();
    const auto PreviousDomain = Existing ? Existing->Domain : nullptr;
    auto Domain = bSamePayload && Existing->bPayloadValid ? PreviousDomain
        : DeserializeFlowNavigationDomain(Data->BakedBytes, Error);
    FEntry& Entry = Domains.FindOrAdd(Guid);
    Entry.Volume = &Volume; Entry.Data = Data; Entry.Level = Volume.GetLevel();
    Entry.Revision = Data->Revision; Entry.BuildKey = Data->BuildKey; Entry.ProfilePath = Data->ProfilePath;
    Entry.PayloadBytes = Data->BakedBytes.Num(); Entry.PayloadHash = Hash; Entry.bHasPayloadHash = true;
    Entry.bPayloadValid = Domain && Domain->BuildKey == Data->BuildKey;
    if (!Entry.bPayloadValid)
    {
        // A damaged replacement cannot erase the last valid reader/debug pin.
        Data->bCurrent = false;
        Volume.SetBuildState(EFlowNavigationBuildState::Failed, TEXT("Failed: corrupt generated terrain"));
        if (!bSameMetadata || !bSamePayload) NotifyDomainsChanged();
        NotifyStateChange(); return;
    }
    if (Entry.Domain != Domain)
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_RegistryReplacement);
        Entry.Domain = MoveTemp(Domain);
        NotifyDomainsChanged();
    }
    if (!bSameMetadata) NotifyDomainsChanged();
    if (!UnrealFlow::Runtime::ValidateBakedVolume(Volume, Error, Entry.Domain.Get()))
    { MarkStale(Volume, Error); return; }
    if (OldState != EFlowNavigationBuildState::Ready || !bSamePayload)
        Volume.SetBuildState(EFlowNavigationBuildState::Ready,
            FString::Printf(TEXT("Ready %d/%d"), Entry.Domain->WalkableCount(), Entry.Domain->Blocked.Num()));
    NotifyStateChange();
}
void UFlowNavigationWorldSubsystem::RefreshVolume(AFlowNavigationBoundsVolume& Volume)
{
    if (bStopping) return;
    if (bRefreshing) { QueueVolumeRefresh(Volume); return; }
    {
        TGuardValue<bool> Guard(bRefreshing, true);
        ReconcileVolume(Volume, true);
    }
    BroadcastPendingChanges();
}
void UFlowNavigationWorldSubsystem::RefreshAll()
{
    if (!GetWorld() || bStopping || bRefreshing) return;
    {
        TGuardValue<bool> Guard(bRefreshing, true);
        for (TActorIterator<AFlowNavigationBoundsVolume> It(GetWorld()); It; ++It)
            if (!It->IsActorBeingDestroyed())
            {
                const ULevel* Level = It->GetLevel();
                if (Level && !Level->bIsDisassociatingLevel && !Level->bIsBeingRemoved
                    && (Level == GetWorld()->PersistentLevel || Level->bIsVisible)) ReconcileVolume(**It, true);
            }
    }
    BroadcastPendingChanges();
}
void UFlowNavigationWorldSubsystem::UnregisterDomain(const FGuid& Guid, const AActor* Owner)
{
    for (auto It = PendingVolumes.CreateIterator(); It; ++It)
        if (auto* Volume = It->Get(); !Volume || (Volume->GetDomainGuid() == Guid
            && (!Owner || Volume == Owner || Volume->GetDomainData() == Owner))) It.RemoveCurrent();
    const FEntry* Entry = Domains.Find(Guid);
    if (Entry && (!Owner || Entry->Volume == Owner || Entry->Data == Owner))
    {
        PendingVolumes.Remove(Entry->Volume);
        Domains.Remove(Guid); NotifyDomainsChanged();
    }
    const FChunkEntry* Chunk=ChunkDomains.Find(Guid);
    if (Chunk && (!Owner || Chunk->Volume==Owner || Chunk->Manifest==Owner))
    { PendingVolumes.Remove(Chunk->Volume); ChunkDomains.Remove(Guid); NotifyDomainsChanged(); }
    if (PendingVolumes.IsEmpty())
    { FWorldDelegates::OnWorldTickStart.Remove(RegistrationTickHandle); RegistrationTickHandle.Reset(); }
}
bool UFlowNavigationWorldSubsystem::ValidateForCook(AFlowNavigationBoundsVolume& Volume, FString& Error)
{
    if (Volume.GetWorld() != GetWorld()) { Error = TEXT("Terrain belongs to another world."); return false; }
    if (Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental)
    {
        const AFlowNavigationChunkManifest* Manifest = Volume.GetChunkManifest();
        const bool bValid = UnrealFlow::Runtime::ValidateChunkedVolume(Volume, Error);
        if (!bValid && IsValid(Manifest) && Manifest->bCurrent) MarkStale(Volume, Error);
        return bValid;
    }
    const FEntry* Entry = Domains.Find(Volume.GetDomainGuid());
    const auto* Data = Volume.GetDomainData();
    const FFlowNavigationPreparedDomain* Prepared = nullptr;
    if (Entry && Entry->Volume == &Volume && Entry->Data == Data && Entry->bPayloadValid && Entry->bHasPayloadHash && IsValid(Data))
    {
        FSHAHash Hash{}; FSHA1::HashBuffer(Data->BakedBytes.GetData(), Data->BakedBytes.Num(), Hash.Hash);
        if (Hash == Entry->PayloadHash && Data->BakedBytes.Num() == Entry->PayloadBytes) Prepared = Entry->Domain.Get();
    }
    const bool bValid = UnrealFlow::Runtime::ValidateBakedVolume(Volume, Error, Prepared);
    if (!bValid)
        if (IsValid(Data) && Data->bCurrent) MarkStale(Volume, Error);
    return bValid;
}
const AFlowNavigationChunkManifest* UFlowNavigationWorldSubsystem::GetChunkManifest(const FGuid& Guid) const
{
    check(IsInGameThread());
    const auto* Entry=ChunkDomains.Find(Guid);
    const auto* Volume=Entry ? Entry->Volume.Get() : nullptr;
    const auto* Manifest=Entry ? Entry->Manifest.Get() : nullptr;
    FString SettingsError;
    return !bStopping && Volume && Manifest && !Volume->IsActorBeingDestroyed()
        && Volume->GetWorld()==GetWorld() && Manifest->GetWorld()==GetWorld()
        && Volume->GetChunkManifest()==Manifest && Volume->GetBuildState()==EFlowNavigationBuildState::Ready
        && Manifest->bCurrent && Manifest->DomainGuid==Guid && Manifest->Revision==Entry->Revision
        && Manifest->SourceGeneration==Entry->SourceGeneration && Manifest->TopologyHash==Entry->TopologyHash
        && UnrealFlow::Runtime::MatchesChunkSettings(*Volume,*Manifest,SettingsError,
            Manifest->HierarchyVersion==FlowNavigationHierarchySchemaVersion)
        ? Manifest : nullptr;
}

TSharedPtr<const FFlowNavigationPreparedDomain> UFlowNavigationWorldSubsystem::GetDomain(const FGuid& Guid, bool bAllowStale) const
{
    const FEntry* Entry = Domains.Find(Guid);
    if (!Entry || !Entry->Volume.IsValid() || !Entry->Data.IsValid() || !Entry->Domain) return nullptr;
    const auto* Volume = Entry->Volume.Get(); const auto* Data = Entry->Data.Get();
    if (Volume->GetWorld() != GetWorld() || Volume->GetDomainGuid() != Guid || Volume->GetDomainData() != Data
        || Data->GetOwner() != Volume || Data->DomainGuid != Guid) return nullptr;
    if (bAllowStale) return Entry->Domain;
    FString Error;
    return Entry->bPayloadValid && Entry->Revision == Data->Revision && Data->bCurrent
        && Volume->GetBuildState() == EFlowNavigationBuildState::Ready
        && Data->BuildKey == Entry->Domain->BuildKey && IsValid(Volume->Profile)
        && Data->ProfilePath == Volume->Profile->GetPathName()
        && UnrealFlow::Runtime::MatchesSettings(*Volume, *Entry->Domain, Error) ? Entry->Domain : nullptr;
}
TArray<FFlowNavigationDomainView> UFlowNavigationWorldSubsystem::GetDomainViews() const
{
    TArray<FFlowNavigationDomainView> Views;
    for (const auto& Pair : Domains)
        if (const auto Domain = GetDomain(Pair.Key, true))
        {
            const auto* Volume = Pair.Value.Volume.Get();
            Views.Add({Pair.Key, Domain, Volume->GetBuildState(), Volume->GetBuildStatus()});
        }
    Views.Sort([](const FFlowNavigationDomainView& A, const FFlowNavigationDomainView& B) { return A.Guid < B.Guid; });
    return Views;
}
void UFlowNavigationWorldSubsystem::LevelAdded(ULevel* Level, UWorld* World)
{
    if (World != GetWorld() || bStopping || !Level) return;
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_LevelAdded);
    // Level notifications are discovery hints, not payload invalidations.
    for (AActor* Actor : Level->Actors)
    {
        if (auto* Volume = Cast<AFlowNavigationBoundsVolume>(Actor)) QueueVolumeRefresh(*Volume);
        else if (auto* Data = Cast<AFlowNavigationDomainData>(Actor))
            if (auto* OwnedVolume = Cast<AFlowNavigationBoundsVolume>(Data->GetOwner())) QueueVolumeRefresh(*OwnedVolume);
    }
}
void UFlowNavigationWorldSubsystem::LevelRemoved(ULevel* Level, UWorld* World)
{
    if (World != GetWorld() || bStopping) return;
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_LevelRemoved);
    bool bChanged = false;
    if (!Level)
    {
        bChanged = !Domains.IsEmpty() || !ChunkDomains.IsEmpty();
        Domains.Reset(); ChunkDomains.Reset(); PendingVolumes.Reset();
        FWorldDelegates::OnWorldTickStart.Remove(RegistrationTickHandle); RegistrationTickHandle.Reset();
        // Stop registrations before notifying consumers: a callback must not
        // resurrect pending work during the engine's world-wide cleanup.
        bStopping = true; bDomainsChangedPending = false;
        if (bChanged) OnDomainsChanged.Broadcast();
        return;
    }
    for (auto It = PendingVolumes.CreateIterator(); It; ++It)
        if (!It->IsValid() || It->Get()->GetLevel() == Level) It.RemoveCurrent();
    for (auto It = Domains.CreateIterator(); It; ++It)
        if (!It.Value().Volume.IsValid() || It.Value().Level == Level)
        { It.RemoveCurrent(); bChanged = true; }
    for (auto It = ChunkDomains.CreateIterator(); It; ++It)
        if (!It.Value().Volume.IsValid() || It.Value().Level == Level)
        { It.RemoveCurrent(); bChanged = true; }
    if (PendingVolumes.IsEmpty())
    { FWorldDelegates::OnWorldTickStart.Remove(RegistrationTickHandle); RegistrationTickHandle.Reset(); }
    if (bChanged) NotifyDomainsChanged();
}
