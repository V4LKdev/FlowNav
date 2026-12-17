#include "FlowNavigationDebugWorldSubsystem.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

#include "FlowNavigationDebugDrawComponent.h"
#include "FlowNavigationDomainDebug.h"
#include "FlowNavigationFieldDebug.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationInfluence.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationWorldSubsystem.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationTileDebug.h"
#include "FlowNavigationStampDebug.h"
#include "FlowNavigationChunkInspection.h"
#include "FlowNavigationChunkReadContext.h"
#include "Engine/World.h"
#include "DynamicMeshBuilder.h"
#include "EngineUtils.h"
#include "Subsystems/SubsystemCollection.h"

namespace
{
// Keep headroom within the shared 32 MiB inspection budget for replacement
// packets, native vertex-buffer staging, texture uploads and retired resources.
// Up to three full tiles, or more partial tiles with the same combined cost.
constexpr int32 MaximumInspectionTiles = 8;
constexpr int32 MaximumInspectionCost = 3 * (64 * 64 + FFlowNavigationChunkInspection::TileOverheadInCells);
constexpr uint64 InspectionCopyBytes = 6ull * 1024ull * 1024ull;
// Four dynamic vertices (8 UV slots), retained packet (two UV channels),
// native position/tangent/two-UV/colour/index buffers and texture bulk data.
// UE 5.8 uses 688 bytes/cell at this simultaneous CPU peak. The remaining
// allowance covers allocator slack, identity tuples and bounded metadata.
static_assert(4 * sizeof(FDynamicMeshVertex) + 144 + 184 + 8 <= 768);
static_assert(sizeof(FFlowNavigationSample) <= 320, "Revisit detached-copy admission if samples grow");
FString InspectionPrefix(const FGuid& Domain, uint64 Binding)
{ return FString::Printf(TEXT("%s:%llu:"), *Domain.ToString(EGuidFormats::Digits), static_cast<unsigned long long>(Binding)); }

void RetireOverlayComponent(UFlowNavigationDebugDrawComponent* Component)
{
    if (!IsValid(Component)) return;
    Component->ClearSnapshot();
    Component->DestroyComponent();
}
}

void UFlowNavigationDebugWorldSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);
    Runtime = Collection.InitializeDependency<UFlowNavigationWorldSubsystem>();
    Requests = Collection.InitializeDependency<UFlowNavigationRequestSubsystem>();
    if (Runtime.IsValid())
    {
        DomainsChangedHandle = Runtime->OnDomainsChanged.AddUObject(this,
            &UFlowNavigationDebugWorldSubsystem::RefreshDomains);
    }
    if (Requests.IsValid())
    {
        RequestsChangedHandle = Requests->OnRequestsChanged.AddUObject(this,
            &UFlowNavigationDebugWorldSubsystem::RefreshFields);
    }
    RefreshDomains();
}

void UFlowNavigationDebugWorldSubsystem::Deinitialize()
{
    if (Runtime.IsValid()) Runtime->OnDomainsChanged.Remove(DomainsChangedHandle);
    if (Requests.IsValid()) Requests->OnRequestsChanged.Remove(RequestsChangedHandle);
    Runtime.Reset();
    Requests.Reset();
    SelectedGoal.Reset();
    SelectedRequest = {};
    SelectedStamp.Reset();
    if (IsValid(DraftComponent)) DraftComponent->DestroyComponent();
    DraftComponent = nullptr;
    ClearDenseOverlays();
    ClearHierarchy();
    if (IsValid(TileComponent))
    {
        TileComponent->ClearTileDiagnostics();
        TileComponent->DestroyComponent();
    }
    TileComponent = nullptr; bTileReadinessEnabled = false;
    Super::Deinitialize();
}

bool UFlowNavigationDebugWorldSubsystem::DoesSupportWorldType(EWorldType::Type WorldType) const
{
    return WorldType == EWorldType::Editor || WorldType == EWorldType::PIE || WorldType == EWorldType::Game;
}

void UFlowNavigationDebugWorldSubsystem::OnWorldComponentsUpdated(UWorld& World)
{
    Super::OnWorldComponentsUpdated(World);
    SetTileReadinessEnabled(bTileReadinessEnabled);
    RefreshDomains();
}

void UFlowNavigationDebugWorldSubsystem::OnWorldBeginPlay(UWorld& World)
{
    Super::OnWorldBeginPlay(World);
    SetTileReadinessEnabled(bTileReadinessEnabled);
    RefreshDomains();
}

TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe>
UFlowNavigationDebugWorldSubsystem::GetSnapshot(const FGuid& Guid) const
{
    const auto* Component = Components.Find(Guid);
    return Component && IsValid(*Component) ? (*Component)->GetSnapshot() : nullptr;
}

TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe>
UFlowNavigationDebugWorldSubsystem::GetFieldSnapshot(const FGuid& Guid) const
{
    const auto* Component = Components.Find(Guid);
    return Component && IsValid(*Component) ? (*Component)->GetFieldSnapshot() : nullptr;
}

bool UFlowNavigationDebugWorldSubsystem::IsSelectedGoal(const AFlowNavigationGoal* Goal) const
{
    return SelectedGoal.Get() == Goal;
}

void UFlowNavigationDebugWorldSubsystem::SetSelectedGoal(AFlowNavigationGoal* Goal)
{
    check(IsInGameThread());
    if (Goal && (!IsValid(Goal) || Goal->GetWorld() != GetWorld() || Goal->IsActorBeingDestroyed())) return;
    if (SelectedGoal.Get() == Goal && !SelectedRequest.IsValid()) return;
    // Retain the weak actor even before its transient request is generated.
    // A subsequent request notification can then choose that actor's field.
    SelectedGoal = Goal;
    SelectedRequest = {};
    RefreshFields();
}

void UFlowNavigationDebugWorldSubsystem::InspectRequest(FFlowNavigationRequestHandle Request)
{
    check(IsInGameThread());
    if (Request.IsValid() && (!Requests.IsValid() || !Requests->IsRequestValid(Request))) return;
    if (SelectedRequest == Request && !SelectedGoal.IsValid()) return;
    SelectedGoal.Reset();
    SelectedRequest = Request;
    RefreshFields();
}

void UFlowNavigationDebugWorldSubsystem::SetTileReadinessEnabled(const bool bEnabled)
{
    check(IsInGameThread());
    // Interest may precede scene creation during PIE/world initialization.
    // Native lifecycle callbacks retry creation once, without a polling task.
    if (bTileReadinessEnabled == bEnabled && (!bEnabled || IsValid(TileComponent))) return;
    bTileReadinessEnabled = bEnabled;
    if (!bEnabled)
    {
        if (IsValid(TileComponent))
        {
            TileComponent->ClearTileDiagnostics();
            TileComponent->DestroyComponent();
        }
        TileComponent = nullptr;
        return;
    }
    UWorld* World = GetWorld();
    if (!World || World->bIsTearingDown || !World->Scene) return;
    TileComponent = NewObject<UFlowNavigationDebugDrawComponent>(World, NAME_None,
        RF_Transient | RF_DuplicateTransient | RF_TextExportTransient);
    TileComponent->SetWorldLocation(FVector::ZeroVector);
    TileComponent->RegisterComponentWithWorld(World);
    RefreshTileDiagnostics();
}

void UFlowNavigationDebugWorldSubsystem::SetInspectionInterest(const bool bOverlay, const bool bLargeWorld)
{
    check(IsInGameThread());
    if (bOverlayVisible != bOverlay)
    {
        bOverlayVisible = bOverlay;
        if (bOverlay)
        {
            // Read the latest navigation publications, including changes while hidden.
            RefreshDomains();
        }
        else
        {
            ClearDenseOverlays();
            ClearHierarchy();
            RefreshStampDraft();
        }
    }
    SetTileReadinessEnabled(bOverlay && bLargeWorld);
}

void UFlowNavigationDebugWorldSubsystem::ClearDenseOverlays()
{
    for (const auto& Pair : Components) RetireOverlayComponent(Pair.Value);
    Components.Reset();
    Rendered.Reset();
    RenderedFields.Reset();
}

void UFlowNavigationDebugWorldSubsystem::ClearHierarchy()
{
    for (auto& Pair : HierarchyComponents)
        RetireOverlayComponent(Pair.Value);
    HierarchyComponents.Reset(); HierarchyTerrainRevisions.Reset();
    HierarchyFieldIdentities.Reset(); InspectedRequests.Reset();
    InspectionIdentity.Empty(); InspectionIdentityLease.Reset();
}

void UFlowNavigationDebugWorldSubsystem::RefreshHierarchy()
{
    check(IsInGameThread());
    UWorld* World = GetWorld();
    if (!bOverlayVisible || !Requests.IsValid() || !World || World->bIsTearingDown || !World->Scene) return;
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_HierarchyOverlay);
    const auto Views = Requests->GetRequestViews();
    TMap<FGuid, const FFlowNavigationRequestView*> Chosen;
    for (const auto& View : Views)
        if ((!SelectedRequest.IsValid() || View.Handle == SelectedRequest) && Requests->IsHierarchicalRequest(View.Handle)
            && (View.Info.State == EFlowNavigationRequestState::Ready || View.Info.State == EFlowNavigationRequestState::Pending))
            Chosen.Add(View.DomainGuid, &View);
    if (const auto* Goal = SelectedGoal.Get(); Goal && Goal->GetWorld() == World && !Goal->IsActorBeingDestroyed())
    {
        bool bMatched = false;
        for (const auto& View : Views)
            if (View.Handle == Goal->GetRequestHandle())
            {
                if (Requests->IsHierarchicalRequest(View.Handle)) Chosen.Add(View.DomainGuid, &View);
                else Chosen.Remove(View.DomainGuid);
                bMatched = true; break;
            }
        if (!bMatched)
            for (TActorIterator<AFlowNavigationBoundsVolume> It(World); It; ++It)
                if (!It->IsActorBeingDestroyed() && It->GetCoverageBounds().IsInsideOrOn(Goal->GetActorLocation()))
                    Chosen.Remove(It->GetDomainGuid());
    }
    struct FInspectRequest
    {
        FGuid Domain;
        TSharedPtr<const FFlowNavigationChunkReadContext> Read;
    };
    TArray<FInspectRequest> Readers;
    TMap<int64, uint64> Revisions;
    // Preserve runtime view ordering. Map iteration must not choose which
    // request receives the bounded inspection capacity.
    for (const auto& View : Views)
        if (Chosen.FindRef(View.DomainGuid) == &View)
            if (auto Read = Requests->PinChunkInspectionContext(View.Handle); Read && Read->IsCurrent())
            {
                Revisions.Add(int64(Read->GetBindingGeneration()), Read->GetInspectionRevision());
                Readers.Add({View.DomainGuid, MoveTemp(Read)});
            }
    bool bSame = Revisions.Num() == InspectedRequests.Num();
    for (const auto& Pair : Revisions)
    {
        const auto* Previous = InspectedRequests.Find(Pair.Key);
        bSame &= Previous && *Previous == Pair.Value;
    }
    if (bSame) return;
    if (Readers.IsEmpty()) { ClearHierarchy(); return; }

    // A broad navigation revision can change an unrelated goal or an entity's route cursor.
    // Compare the ordered, immutable inputs of the chosen readers before copying whole tiles.
    // Oversized views keep the full-copy path. This cache never holds a navigation payload.
    constexpr int32 IdentityWordLimit = 1024;
    uint64 Words[IdentityWordLimit];
    int32 Used = 0;
    for (const auto& Reader : Readers)
    {
        const int32 Count = Reader.Read->WriteInspectionIdentity(MakeArrayView(Words).RightChop(Used));
        if (Count == INDEX_NONE) { Used = 0; break; }
        Used += Count;
    }
    if (Used > 0 && InspectionIdentity.Num() == Used
        && FMemory::Memcmp(Words, InspectionIdentity.GetData(), Used * sizeof(uint64)) == 0)
    {
        InspectedRequests = MoveTemp(Revisions);
        return;
    }
    InspectionIdentity.Empty();
    InspectionIdentityLease.Reset();
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_HierarchyCopy);
    // The read view is pinned only for this copy. Detached render packets never
    // keep simulation terrain/interior/dependency allocations resident.
    const auto CopyAccounting = Requests->TryReserveChunkInspection(
        InspectionCopyBytes, 0);
    if (!CopyAccounting)
    {
        // Revisions already differ: keeping the old goal/influence packet
        // would falsely present obsolete guidance as current under pressure.
        ClearHierarchy(); return;
    }
    TSet<FString> Present;
    int32 Remaining = MaximumInspectionTiles;
    int32 RemainingCost = MaximumInspectionCost;
    bool bComplete = true;
    for (const auto& Reader : Readers)
    {
        if (Remaining <= 0) break;
        FFlowNavigationChunkInspection Copy;
        if (!Reader.Read->CopyInspection(Remaining, RemainingCost, Copy)) { bComplete = false; continue; }
        RemainingCost -= Copy.DisplayCostInCells;
        const FString Prefix = InspectionPrefix(Reader.Domain, Reader.Read->GetBindingGeneration());
        for (auto& Tile : Copy.Tiles)
        {
            --Remaining;
            const FString Key = Prefix + FString::Printf(TEXT("%lld:%lld"), static_cast<long long>(Tile.Tile.X), static_cast<long long>(Tile.Tile.Y));
            Present.Add(Key);
            UFlowNavigationDebugDrawComponent* Component = HierarchyComponents.FindRef(Key);
            const bool bTerrainChanged = !IsValid(Component)
                || HierarchyTerrainRevisions.FindRef(Key) != Tile.TerrainRevision;
            const auto* FieldIdentity = HierarchyFieldIdentities.Find(Key);
            const bool bFieldChanged = bTerrainChanged || !FieldIdentity || *FieldIdentity != Tile.FieldIdentity;
            if (!bFieldChanged) continue;
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_HierarchyPacket);
            if (IsValid(Component))
            {
                Component->ClearFieldSnapshot();
                if (bTerrainChanged) Component->SetDomainCurrent(false);
            }
            const uint64 Cells = uint64(Tile.Terrain.Width) * uint64(Tile.Terrain.Height);
            // Native array sizes are smaller. These conservative per-cell bounds
            // also cover native CPU vertex buffers, render-thread staging,
            // index/texture resources, component/proxy metadata and uploads.
            const auto GeometryAccounting = bTerrainChanged ? Requests->TryReserveChunkInspection(
                Cells * 768ull + 65536, Cells * 256ull + 65536) : nullptr;
            const auto TextureAccounting = bTerrainChanged ? Requests->TryReserveChunkInspection(
                Cells * 8ull + 16384, Cells * 8ull + 16384) : nullptr;
            const auto FieldAccounting = Requests->TryReserveChunkInspection(Cells * 32ull + 16384, 0);
            if ((bTerrainChanged && (!GeometryAccounting || !TextureAccounting)) || !FieldAccounting)
            {
                // Never keep a previous goal/influence field visible as if it
                // matched this revision when inspection admission is denied.
                if (IsValid(Component)) { Component->ClearFieldSnapshot(); if (bTerrainChanged) Component->SetDomainCurrent(false); }
                HierarchyFieldIdentities.Remove(Key); bComplete = false; continue;
            }
            FString Error;
            FFlowNavigationDebugSnapshot Field;
            if (!UE::FlowNavigation::MakeChunkFieldSnapshot(Tile, Copy.IntegrationMaxSeconds, Field, Error))
            { if (IsValid(Component)) Component->ClearFieldSnapshot(); bComplete = false; continue; }
            Field.Accounting = FieldAccounting;
            if (bTerrainChanged)
            {
                FFlowNavigationDomainView View;
                View.Guid = Reader.Domain; View.State = EFlowNavigationBuildState::Ready;
                const FVector Origin = Tile.Terrain.OriginCm;
                View.Domain = MakeShared<const FFlowNavigationPreparedDomain>(MoveTemp(Tile.Terrain));
                FFlowNavigationDebugSnapshot Domain;
                if (!UE::FlowNavigation::MakeDomainSnapshot(View, Domain, Error)) { bComplete = false; continue; }
                Domain.Accounting = GeometryAccounting;
                Domain.TextureAccounting = TextureAccounting;
                Domain.bChunkTerrain = true;
                if (!IsValid(Component))
                {
                    Component = NewObject<UFlowNavigationDebugDrawComponent>(World, NAME_None,
                        RF_Transient | RF_DuplicateTransient | RF_TextExportTransient);
                    HierarchyComponents.Add(Key, Component);
                }
                Component->SetWorldLocation(Origin);
                if (!Component->SetSnapshot(MoveTemp(Domain), Error)) { bComplete = false; continue; }
                if (!Component->IsRegistered()) Component->RegisterComponentWithWorld(World);
                HierarchyTerrainRevisions.Add(Key, Tile.TerrainRevision);
            }
            if (!Component->SetFieldSnapshot(MoveTemp(Field), Error))
            { Component->ClearFieldSnapshot(); bComplete = false; continue; }
            HierarchyFieldIdentities.Add(Key, MoveTemp(Tile.FieldIdentity));
        }
    }
    for (auto It = HierarchyComponents.CreateIterator(); It; ++It)
        if (!Present.Contains(It.Key()))
        {
            RetireOverlayComponent(It.Value());
            HierarchyTerrainRevisions.Remove(It.Key()); HierarchyFieldIdentities.Remove(It.Key()); It.RemoveCurrent();
        }
    if (bComplete)
    {
        InspectedRequests = MoveTemp(Revisions);
        if (Used > 0)
        {
            InspectionIdentityLease = Requests->TryReserveChunkInspection(FMemory::QuantizeSize(Used * sizeof(uint64)) + 128, 0);
            if (InspectionIdentityLease)
            {
                InspectionIdentity.Reserve(Used);
                InspectionIdentity.Append(Words, Used);
            }
        }
    }
}

void UFlowNavigationDebugWorldSubsystem::RefreshTileDiagnostics()
{
    check(IsInGameThread());
    if (!bTileReadinessEnabled || !IsValid(TileComponent) || !GetWorld()) return;
    FFlowNavigationTileDiagnosticsProvider& Provider = GetFlowNavigationTileDiagnosticsProvider();
    if (!Provider.IsBound()) { TileComponent->ClearTileDiagnostics(); return; }
    if (!Requests.IsValid()) return;
    const auto Accounting = Requests->TryReserveChunkInspection(1024ull * 1024ull, 0);
    if (!Accounting) { TileComponent->ClearTileDiagnostics(); return; }
    FFlowNavigationTileDiagnosticsSnapshot Snapshot;
    if (!Provider.Execute(*GetWorld(), Snapshot)) { TileComponent->ClearTileDiagnostics(); return; }
    if (Snapshot.Revision == TileComponent->GetTileDiagnosticsRevision()) return;
    Snapshot.Accounting = Accounting;
    FString Error;
    if (!TileComponent->SetTileDiagnostics(MoveTemp(Snapshot), Error)) TileComponent->ClearTileDiagnostics();
}

void UFlowNavigationDebugWorldSubsystem::RemoveField(const FGuid& Guid)
{
    if (const auto* Component = Components.Find(Guid))
        if (IsValid(*Component)) (*Component)->ClearFieldSnapshot();
    RenderedFields.Remove(Guid);
}

void UFlowNavigationDebugWorldSubsystem::RefreshFields()
{
    check(IsInGameThread());
    UWorld* World = GetWorld();
    if (!Runtime.IsValid() || !Requests.IsValid() || !World || World->bIsTearingDown || !World->Scene) return;
    if (!bOverlayVisible)
    {
        RefreshTileDiagnostics();
        return;
    }
    const TArray<FFlowNavigationRequestView> Views = Requests->GetRequestViews();
    TMap<FGuid, const FFlowNavigationRequestView*> Chosen;
    // Runtime views are sorted by process-unique increasing request id. Newest
    // ready request wins the fallback independently for each domain.
    for (const FFlowNavigationRequestView& View : Views)
        if ((!SelectedRequest.IsValid() || View.Handle == SelectedRequest) && View.Info.State == EFlowNavigationRequestState::Ready && View.Field)
            Chosen.Add(View.DomainGuid, &View);

    if (const AFlowNavigationGoal* Goal = SelectedGoal.Get(); Goal && Goal->GetWorld() == World
        && !Goal->IsActorBeingDestroyed())
    {
        bool bHasRequest = false;
        for (const FFlowNavigationRequestView& View : Views)
            if (View.Handle == Goal->GetRequestHandle())
            {
                // Selection takes priority even while its publication is
                // withdrawn. Never substitute another goal's ready field.
                Chosen.Add(View.DomainGuid, &View);
                bHasRequest = true;
                break;
            }
        if (!bHasRequest)
            for (TActorIterator<AFlowNavigationBoundsVolume> It(World); It; ++It)
                if (!It->IsActorBeingDestroyed() && Runtime->GetDomain(It->GetDomainGuid())
                    && It->GetCoverageBounds().IsInsideOrOn(Goal->GetActorLocation()))
                    Chosen.Remove(It->GetDomainGuid());
    }

    TSet<FGuid> Present;
    for (const auto& Pair : Chosen)
    {
        const FFlowNavigationRequestView& View = *Pair.Value;
        const auto Domain = Runtime->GetDomain(View.DomainGuid);
        if (View.Info.State != EFlowNavigationRequestState::Ready || !View.Field || !Domain
            || Requests->PinField(View.Handle) != View.Field) continue;
        const auto& FieldDomain = View.Field->GetDomain();
        if (!FieldDomain || FieldDomain->BuildKey != Domain->BuildKey) continue;
        Present.Add(View.DomainGuid);
        UFlowNavigationDebugDrawComponent* Component = Components.FindRef(View.DomainGuid);
        if (!IsValid(Component)) continue;
        // Immutable field publications are their own revision identity. Broad
        // request notifications do not invalidate an unchanged display packet.
        if (RenderedFields.FindRef(View.DomainGuid) == View.Field && Component->GetFieldSnapshot()) continue;

        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_FieldPacket);
        FFlowNavigationDebugSnapshot Snapshot;
        FString Error;
        if (!UE::FlowNavigation::MakeFieldSnapshot(*View.Field, Snapshot, Error))
        { RemoveField(View.DomainGuid); continue; }
        if (!Component->SetFieldSnapshot(MoveTemp(Snapshot), Error))
        { RemoveField(View.DomainGuid); continue; }
        RenderedFields.Add(View.DomainGuid, View.Field);
    }

    TArray<FGuid> Removed;
    for (const auto& Pair : RenderedFields)
        if (!Present.Contains(Pair.Key)) Removed.Add(Pair.Key);
    for (const FGuid& Guid : Removed) RemoveField(Guid);
    RefreshHierarchy();
    RefreshTileDiagnostics();
    RefreshInfluenceOutlines();
}

void UFlowNavigationDebugWorldSubsystem::SetSelectedStamp(AFlowNavigationInfluence* Stamp)
{
    if (Stamp && (!IsValid(Stamp) || Stamp->IsActorBeingDestroyed() || Stamp->GetWorld() != GetWorld())) return;
    if (SelectedStamp.Get() == Stamp && (Stamp || !DraftComponent)) return;
    SelectedStamp = Stamp;
    RefreshStampDraft();
}

void UFlowNavigationDebugWorldSubsystem::RefreshStampDraft()
{
    const auto* Stamp = SelectedStamp.Get();
    if (!bOverlayVisible || !IsValid(Stamp) || !IsValid(Stamp->Domain) || !Stamp->bEnabled
        || !Stamp->HasUnappliedChanges() || !GetWorld()->Scene)
    {
        if (IsValid(DraftComponent)) DraftComponent->DestroyComponent();
        DraftComponent = nullptr;
        return;
    }
    FFlowNavigationInfluenceView Draft;
    Draft.DomainGuid = Stamp->Domain->GetDomainGuid();
    Draft.bEnabled = true;
    Stamp->GetDraftCorners(Draft.Corners);
    TArray<FFlowNavigationDebugOutline> Lines;
    const FVector Anchor = Stamp->GetActorLocation();
    const auto Project = [&](UFlowNavigationDebugDrawComponent* Surface)
    {
        if (!IsValid(Surface)) return;
        if (const auto Packet = Surface->GetSnapshot())
        {
            const FVector Origin = Surface->GetComponentLocation();
            auto Part = BuildStampOutlines(*Packet, Origin, Draft.DomainGuid, {&Draft, 1}, true);
            for (auto& Outline : Part)
                for (FVector& P : Outline.Points) P += Origin - Anchor;
            Lines.Append(MoveTemp(Part));
        }
    };
    Project(Components.FindRef(Draft.DomainGuid));
    const FString Prefix = Draft.DomainGuid.ToString(EGuidFormats::Digits);
    for (const auto& Pair : HierarchyComponents)
        if (Pair.Key.StartsWith(Prefix, ESearchCase::CaseSensitive)) Project(Pair.Value);
    if (!DraftComponent && !Lines.IsEmpty())
    {
        DraftComponent = NewObject<UFlowNavigationDebugDrawComponent>(GetWorld(), NAME_None,
            RF_Transient | RF_DuplicateTransient | RF_TextExportTransient);
        DraftComponent->RegisterComponentWithWorld(GetWorld());
    }
    if (DraftComponent)
    {
        DraftComponent->SetWorldLocation(Anchor);
        DraftComponent->SetInfluenceOutlines(MoveTemp(Lines));
    }
}

void UFlowNavigationDebugWorldSubsystem::RefreshInfluenceOutlines()
{
    if (!bOverlayVisible) return;
    const auto Views = Requests->GetInfluenceViews();
    const auto Apply = [&Views](UFlowNavigationDebugDrawComponent* Component, const FGuid& Guid)
    {
        if (!IsValid(Component)) return;
        TArray<FFlowNavigationDebugOutline> Outlines;
        if (const auto Packet = Component->GetSnapshot())
            Outlines = BuildStampOutlines(*Packet, Component->GetComponentLocation(), Guid, Views);
        Component->SetInfluenceOutlines(MoveTemp(Outlines));
    };
    for (const auto& Pair : Components) Apply(Pair.Value, Pair.Key);
    for (const auto& Pair : HierarchyComponents)
    {
        FGuid Guid;
        if (FGuid::ParseExact(Pair.Key.Left(32), EGuidFormats::Digits, Guid))
            Apply(Pair.Value, Guid);
    }
    RefreshStampDraft();
}

void UFlowNavigationDebugWorldSubsystem::RemoveDomain(const FGuid& Guid)
{
    RetireOverlayComponent(Components.FindRef(Guid));
    Components.Remove(Guid);
    Rendered.Remove(Guid);
    RenderedFields.Remove(Guid);
}

void UFlowNavigationDebugWorldSubsystem::RefreshDomains()
{
    check(IsInGameThread());
    UWorld* World = GetWorld();
    if (!bOverlayVisible || !Runtime.IsValid() || !World || World->bIsTearingDown || !World->Scene) return;

    TSet<FGuid> Present;
    for (const FFlowNavigationDomainView& View : Runtime->GetDomainViews())
    {
        if (!View.Domain) continue;
        Present.Add(View.Guid);
        const FRenderedState* Existing = Rendered.Find(View.Guid);
        const bool bDomainCurrent = View.State == EFlowNavigationBuildState::Ready;
        // Runtime retains the immutable terrain publication until its revision
        // changes. Readiness affects display state without rebuilding geometry.
        if (Existing && Existing->Domain == View.Domain)
        {
            if (Existing->bDomainCurrent != bDomainCurrent)
            {
                if (UFlowNavigationDebugDrawComponent* Component = Components.FindRef(View.Guid); IsValid(Component))
                    Component->SetDomainCurrent(bDomainCurrent);
                Rendered.FindChecked(View.Guid).bDomainCurrent = bDomainCurrent;
            }
            continue;
        }

        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_DomainPacket);
        FFlowNavigationDebugSnapshot Snapshot;
        FString Error;
        if (!UE::FlowNavigation::MakeDomainSnapshot(View, Snapshot, Error))
        {
            RemoveDomain(View.Guid);
            continue;
        }
        UFlowNavigationDebugDrawComponent* Component = Components.FindRef(View.Guid);
        if (!IsValid(Component))
        {
            // The component belongs directly to this world, with no saved actor or authoring-volume attachment.
            Component = NewObject<UFlowNavigationDebugDrawComponent>(World, NAME_None,
                RF_Transient | RF_DuplicateTransient | RF_TextExportTransient);
            Components.Add(View.Guid, Component);
        }
        Component->SetWorldLocation(View.Domain->OriginCm);
        if (!Component->SetSnapshot(MoveTemp(Snapshot), Error))
        {
            RemoveDomain(View.Guid);
            continue;
        }
        if (!Component->IsRegistered()) Component->RegisterComponentWithWorld(World);
        Rendered.Add(View.Guid, {View.Domain, bDomainCurrent});
    }

    TArray<FGuid> Removed;
    for (const auto& Pair : Components)
    {
        if (!Present.Contains(Pair.Key)) Removed.Add(Pair.Key);
    }
    for (const FGuid& Guid : Removed) RemoveDomain(Guid);
    RefreshFields();
}
