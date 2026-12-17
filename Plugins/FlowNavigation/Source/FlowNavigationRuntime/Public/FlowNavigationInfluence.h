#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FlowNavigationInfluence.generated.h"

class AFlowNavigationBoundsVolume;
class UBoxComponent;
class UFlowNavigationRequestSubsystem;

UENUM(BlueprintType)
enum class EFlowNavigationInfluenceMode : uint8
{
    SoftCost,
    NavigationExclusion UMETA(DisplayName="Navigation Exclusion")
};

// Saved applied state is separate from editable draft properties. PIE consumes
// this snapshot, so an unapplied editor move cannot silently change navigation.
USTRUCT()
struct FFlowNavigationInfluenceDefinition
{
    GENERATED_BODY()
    UPROPERTY() TObjectPtr<AFlowNavigationBoundsVolume> Domain;
    UPROPERTY() TArray<FVector> Corners;
    UPROPERTY() double Cost = 0;
    UPROPERTY() bool bEnabled = false;
    UPROPERTY() EFlowNavigationInfluenceMode Mode = EFlowNavigationInfluenceMode::SoftCost;
};

UCLASS(BlueprintType, Blueprintable, meta=(DisplayName="Flow Navigation Influence Stamp", Keywords="cost exclusion obstacle stamp"), hidecategories=(Actor,Collision,Input,Replication,Tick))
class FLOWNAVIGATIONRUNTIME_API AFlowNavigationInfluence : public AActor
{
    GENERATED_BODY()
public:
    AFlowNavigationInfluence();
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation") TObjectPtr<AFlowNavigationBoundsVolume> Domain;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(ToolTip="Soft cost changes route preference. Navigation exclusion makes cells unavailable to navigation and does not create physical collision."))
    EFlowNavigationInfluenceMode Mode = EFlowNavigationInfluenceMode::SoftCost;
    // Additive seconds/metre over the prepared base (1 s/m). Does not change
    // Mass walking speed or create blocked cells.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(ClampMin="0",EditCondition="Mode == EFlowNavigationInfluenceMode::SoftCost",EditConditionHides,ToolTip="Finite nonnegative additive traversal cost in seconds per metre")) double Cost = 4;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(DisplayName="Enabled")) bool bEnabled = true;
    UFUNCTION(BlueprintCallable, CallInEditor, Category="Flow Navigation", meta=(DisplayName="Apply / Refresh")) void ApplyInfluence();
    /** Apply this draft atomically. On failure the previous applied footprint stays active. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") bool TryApplyInfluence(FString& Error);
    UFUNCTION(BlueprintPure, Category="Flow Navigation") bool HasUnappliedChanges() const;
    void GetDraftCorners(TArray<FVector>& Out) const;
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FString GetStatus() const;
    const FString& GetLastApplyError() const { return LastApplyError; }
    UBoxComponent* GetFootprint() const { return Footprint; }
    const FFlowNavigationInfluenceDefinition* GetApplied() const { return bRegistered && bHasApplied ? &Applied : nullptr; }
    const FGuid& GetInfluenceGuid() const { return InfluenceGuid; }
    virtual void PostLoad() override;
    virtual void PostActorCreated() override;
    virtual void PostRegisterAllComponents() override;
    virtual void PostUnregisterAllComponents() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void Destroyed() override;
#if WITH_EDITOR
    virtual void PostDuplicate(EDuplicateMode::Type DuplicateMode) override;
    virtual void PostEditUndo() override;
#endif
private:
    UPROPERTY(VisibleAnywhere, Category="Flow Navigation") TObjectPtr<UBoxComponent> Footprint;
    UPROPERTY() FGuid InfluenceGuid;
    UPROPERTY() FFlowNavigationInfluenceDefinition Applied;
    UPROPERTY() bool bHasApplied = false;
    FString LastApplyError;
    bool bRegistered = false;
    TWeakObjectPtr<AFlowNavigationBoundsVolume> LastDomain;
    bool MatchesApplied(TConstArrayView<FVector> Corners) const;
    void UnregisterInfluence();
    friend class UFlowNavigationRequestSubsystem;
};
