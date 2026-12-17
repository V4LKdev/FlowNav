#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "FlowNavigationDomain.h"
#include "Misc/SecureHash.h"
#include "FlowNavigationWorldSubsystem.generated.h"
class AFlowNavigationBoundsVolume;
class AFlowNavigationDomainData;
class AFlowNavigationChunkManifest;
class ULevel;
class AActor;
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationDomainView
{
    FGuid Guid;
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
    EFlowNavigationBuildState State = EFlowNavigationBuildState::NotBuilt;
    FString Status;
};
DECLARE_MULTICAST_DELEGATE(FFlowNavigationDomainsChanged);
UCLASS()
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationWorldSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()
public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;
    virtual void OnWorldComponentsUpdated(UWorld& World) override;
    virtual void OnWorldBeginPlay(UWorld& World) override;
    bool PublishDomain(AFlowNavigationBoundsVolume& Volume, TSharedPtr<const FFlowNavigationPreparedDomain> Domain, FString& Error);
    bool PublishChunkManifest(AFlowNavigationBoundsVolume& Volume, AFlowNavigationChunkManifest& Manifest, FString& Error);
    void MarkStale(AFlowNavigationBoundsVolume& Volume, const FString& Reason = TEXT("Terrain or settings changed - rebuild"));
    void ClearVolume(AFlowNavigationBoundsVolume& Volume);
    void RefreshVolume(AFlowNavigationBoundsVolume& Volume);
    void RefreshAll();
    /** Automatic lifecycle reconciliation. Work is coalesced until the next world boundary. */
    void QueueVolumeRefresh(AFlowNavigationBoundsVolume& Volume);
    void RequestWorldRefresh();
    void FlushPendingRegistrations();
    void UnregisterDomain(const FGuid& Guid, const AActor* Owner = nullptr);
    bool ValidateForCook(AFlowNavigationBoundsVolume& Volume, FString& Error);
    TSharedPtr<const FFlowNavigationPreparedDomain> GetDomain(const FGuid& Guid, bool bAllowStale = false) const;
    /** Registered immutable manifest only. Never loads any chunk asset. */
    const AFlowNavigationChunkManifest* GetChunkManifest(const FGuid& Guid) const;
    TArray<FFlowNavigationDomainView> GetDomainViews() const;
    FFlowNavigationDomainsChanged OnDomainsChanged;
private:
    struct FEntry
    {
        TWeakObjectPtr<AFlowNavigationBoundsVolume> Volume;
        TWeakObjectPtr<AFlowNavigationDomainData> Data;
        TWeakObjectPtr<ULevel> Level;
        TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
        uint64 Revision = 0;
        FString BuildKey, ProfilePath;
        FSHAHash PayloadHash{};
        int32 PayloadBytes = 0;
        bool bHasPayloadHash = false;
        bool bPayloadValid = false;
    };
    TMap<FGuid, FEntry> Domains;
    struct FChunkEntry
    {
        TWeakObjectPtr<AFlowNavigationBoundsVolume> Volume;
        TWeakObjectPtr<AFlowNavigationChunkManifest> Manifest;
        TWeakObjectPtr<ULevel> Level;
        FGuid SourceGeneration;
        uint64 Revision = 0;
        FString TopologyHash;
    };
    TMap<FGuid, FChunkEntry> ChunkDomains;
    FDelegateHandle LevelAddedHandle, LevelRemovedHandle;
    bool bRefreshing = false;
    bool bStopping = false;
    bool bDomainsChangedPending = false;
    TSet<TWeakObjectPtr<AFlowNavigationBoundsVolume>> PendingVolumes;
    FDelegateHandle RegistrationTickHandle;
    void ReconcileVolume(AFlowNavigationBoundsVolume& Volume, bool bExplicit);
    void NotifyDomainsChanged();
    void BroadcastPendingChanges();
    void ProcessPendingRegistrations(UWorld* World, ELevelTick TickType, float DeltaSeconds);
    void ScheduleRegistrationFlush();
    void LevelAdded(ULevel* Level, UWorld* World);
    void LevelRemoved(ULevel* Level, UWorld* World);
};
