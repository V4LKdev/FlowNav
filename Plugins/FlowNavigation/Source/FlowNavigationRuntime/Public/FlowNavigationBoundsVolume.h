#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FlowNavigationTypes.h"
#include "FlowNavigationBoundsVolume.generated.h"
class UBoxComponent;
class UFlowNavigationProfile;
class AFlowNavigationDomainData;
class AFlowNavigationChunkManifest;
UENUM(BlueprintType)
enum class EFlowNavigationStorageMode : uint8
{
    Dense UMETA(DisplayName="Dense (Default)"),
    ChunkedExperimental UMETA(DisplayName="Partitioned (Hierarchical, Experimental)")
};
UCLASS(BlueprintType, Blueprintable, hidecategories=(Actor, Collision, Input, Replication, Tick), meta=(DisplayName="Flow Navigation Bounds Volume"))
class FLOWNAVIGATIONRUNTIME_API AFlowNavigationBoundsVolume : public AActor
{
    GENERATED_BODY()
public:
    AFlowNavigationBoundsVolume();
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation") TObjectPtr<UFlowNavigationProfile> Profile;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(DisplayName="Cell Size", Units="cm", ClampMin="1")) double CellSizeCm = 50;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ToolTip="Partitioned terrain streams 64 by 64 cell tiles. Rebuild after changing storage mode."))
    EFlowNavigationStorageMode StorageMode = EFlowNavigationStorageMode::Dense;
    UFUNCTION(BlueprintPure, Category="Flow Navigation") EFlowNavigationBuildState GetBuildState() const { return BuildState; }
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FString GetBuildStatus() const { return BuildStatus; }
    FBox GetCoverageBounds() const;
    UBoxComponent* GetBoundsComponent() const { return Bounds; }
    FGuid GetDomainGuid() const { return DomainGuid; }
    AFlowNavigationDomainData* GetDomainData() const { return DomainData; }
    AFlowNavigationChunkManifest* GetChunkManifest() const { return ChunkManifest; }
    void SetDomainData(AFlowNavigationDomainData* Data);
    void SetChunkManifest(AFlowNavigationChunkManifest* Manifest);
    void SetBuildState(EFlowNavigationBuildState State, const FString& Status);
    virtual void PostActorCreated() override;
    virtual void PostLoad() override;
    virtual void PostRegisterAllComponents() override;
    virtual void PostUnregisterAllComponents() override;
    virtual void Destroyed() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void PreSave(FObjectPreSaveContext Context) override;
    virtual void Serialize(FArchive& Ar) override;
#if WITH_EDITOR
    virtual void EditorApplyScale(const FVector& DeltaScale, const FVector* PivotLocation, bool bAltDown, bool bShiftDown, bool bCtrlDown) override;
    virtual void PostEditChangeProperty(FPropertyChangedEvent& Event) override;
    virtual void PostEditMove(bool bFinished) override;
    virtual void PostEditUndo() override;
    virtual void PostEditUndo(TSharedPtr<ITransactionObjectAnnotation> TransactionAnnotation) override;
    virtual void PostDuplicate(EDuplicateMode::Type Mode) override;
#endif
private:
    UPROPERTY(VisibleAnywhere, Category="Flow Navigation", meta=(AllowPrivateAccess="true")) TObjectPtr<UBoxComponent> Bounds;
    UPROPERTY() FGuid DomainGuid;
    UPROPERTY() TObjectPtr<AFlowNavigationDomainData> DomainData;
    UPROPERTY() TObjectPtr<AFlowNavigationChunkManifest> ChunkManifest;
    UPROPERTY() EFlowNavigationBuildState BuildState = EFlowNavigationBuildState::NotBuilt;
    UPROPERTY() FString BuildStatus = TEXT("Not Built");
    bool bCookValidationFailed = false;
    bool bRestoringTransaction = false;
#if WITH_EDITOR
    bool bExtentScalePending = false;
#endif
};
