#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "FlowNavigationDebugSnapshot.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationDebugWorldSubsystem.generated.h"

class UFlowNavigationWorldSubsystem;
class UFlowNavigationRequestSubsystem;
class AFlowNavigationGoal;
class AFlowNavigationInfluence;
class FFlowNavigationFieldSnapshot;
class UFlowNavigationDebugDrawComponent;
struct FFlowNavigationPreparedDomain;
struct FFlowNavigationChunkInspectionLease;

/** Owns transient display components only. Navigation remains owned by the Runtime subsystem. */
UCLASS(Transient)
class FLOWNAVIGATIONDEBUG_API UFlowNavigationDebugWorldSubsystem final : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;
    virtual void OnWorldComponentsUpdated(UWorld& World) override;
    virtual void OnWorldBeginPlay(UWorld& World) override;

    int32 GetRenderedDomainCount() const { return Components.Num(); }
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> GetSnapshot(const FGuid& Guid) const;

    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> GetFieldSnapshot(const FGuid& Guid) const;
    /** Editor-only selection adapter calls this. No request is mutated by inspection. */
    void SetSelectedGoal(AFlowNavigationGoal* Goal);
    /** Inspect this move order in the active flow view. An empty handle restores automatic selection. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Debug")
    void InspectRequest(FFlowNavigationRequestHandle Request);
    bool IsSelectedGoal(const AFlowNavigationGoal* Goal) const;
    void SetSelectedStamp(AFlowNavigationInfluence* Stamp);
    void RefreshStampDraft();
    /** Enables a passive copy of already-resident tile diagnostics. Hidden releases it immediately. */
    void SetTileReadinessEnabled(bool bEnabled);
    bool IsTileReadinessEnabled() const { return bTileReadinessEnabled; }
    /** A visible viewport owns the display packets. Closing the last one releases the packets for this world. */
    void SetInspectionInterest(bool bOverlay, bool bLargeWorld);

protected:
    virtual bool DoesSupportWorldType(EWorldType::Type WorldType) const override;

private:
    struct FRenderedState
    {
        TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
        bool bDomainCurrent = false;
    };

    UPROPERTY(Transient) TMap<FGuid, TObjectPtr<UFlowNavigationDebugDrawComponent>> Components;
    TMap<FGuid, FRenderedState> Rendered;
    TWeakObjectPtr<UFlowNavigationWorldSubsystem> Runtime;
    FDelegateHandle DomainsChangedHandle;

    TMap<FGuid, TSharedPtr<const FFlowNavigationFieldSnapshot>> RenderedFields;
    TWeakObjectPtr<UFlowNavigationRequestSubsystem> Requests;
    TWeakObjectPtr<AFlowNavigationGoal> SelectedGoal;
    FFlowNavigationRequestHandle SelectedRequest;
    TWeakObjectPtr<AFlowNavigationInfluence> SelectedStamp;
    // A separate line-only proxy keeps interactive draft edits off the terrain mesh.
    UPROPERTY(Transient) TObjectPtr<UFlowNavigationDebugDrawComponent> DraftComponent;
    FDelegateHandle RequestsChangedHandle;
    UPROPERTY(Transient) TObjectPtr<UFlowNavigationDebugDrawComponent> TileComponent;
    bool bTileReadinessEnabled = false;
    bool bOverlayVisible = false;
    UPROPERTY(Transient) TMap<FString, TObjectPtr<UFlowNavigationDebugDrawComponent>> HierarchyComponents;
    TMap<FString, uint64> HierarchyTerrainRevisions;
    TMap<FString, TArray<uint64>> HierarchyFieldIdentities;
    TMap<int64, uint64> InspectedRequests;
    TArray<uint64> InspectionIdentity;
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> InspectionIdentityLease;
    void RefreshHierarchy();
    void ClearHierarchy();
    void ClearDenseOverlays();
    void RefreshTileDiagnostics();
    void RefreshFields();
    void RefreshInfluenceOutlines();
    void RemoveField(const FGuid& Guid);
    void RefreshDomains();
    void RemoveDomain(const FGuid& Guid);
};
