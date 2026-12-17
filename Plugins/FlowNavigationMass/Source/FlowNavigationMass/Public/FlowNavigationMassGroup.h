#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MassEntityTemplate.h"
#include "MassEntityTypes.h"
#include "StructUtils/SharedStruct.h"
#include "UObject/SoftObjectPtr.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationMassDebug.h"
#include "FlowFormationSubsystem.h"
#include "FlowNavigationMassGroup.generated.h"

class AFlowNavigationGoal;
class AFlowNavigationMassDoorway;
class UBoxComponent;
class UMassEntityConfigAsset;
class UStaticMesh;
namespace UE::FlowNavigation::Mass { class FOrcaFrame; }

UCLASS(BlueprintType, Blueprintable, PrioritizeCategories=("Flow Navigation"), hidecategories=(Actor, Collision, Input, Replication, Tick))
class FLOWNAVIGATIONMASS_API AFlowNavigationMassGroup : public AActor
{
    GENERATED_BODY()
public:
    AFlowNavigationMassGroup();
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation")
    TSoftObjectPtr<UMassEntityConfigAsset> EntityConfig = TSoftObjectPtr<UMassEntityConfigAsset>(FSoftObjectPath(TEXT("/FlowNavigationMass/Examples/DA_FlowNavigationCylinder.DA_FlowNavigationCylinder")));
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ExposeOnSpawn="true")) TObjectPtr<AFlowNavigationGoal> Goal;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ExposeOnSpawn="true", ClampMin="1", ClampMax="2000")) int32 Count = 1000;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(DisplayName="Spacing", Units="cm", ClampMin="1")) float SpacingCm = 100;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(DisplayName="Speed", Units="cm/s", ClampMin="1", ClampMax="1000")) float SpeedCmPerSecond = 200;
    /** Formations sharing this value make room for each other. All groups still avoid physical contact. */
    UPROPERTY(EditAnywhere, AdvancedDisplay, BlueprintReadOnly, Category="Flow Navigation", meta=(ExposeOnSpawn="true"))
    int32 TrafficGroup = 0;
    /** March toward the shared goal in ranks. Move Formation gives this squad an independent destination. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ExposeOnSpawn="true", DisplayName="Formation"))
    EFlowFormationShape FormationShape = EFlowFormationShape::Loose;
    /** Maximum units across in a block or wedge. Zero fits the frontage to the roster. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation", meta=(ClampMin="0", ClampMax="2000", EditCondition="FormationShape == EFlowFormationShape::Block || FormationShape == EFlowFormationShape::Wedge", EditConditionHides))
    int32 FormationFrontage = 0;
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool MoveFormation(FVector Destination, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool StopFormation();
    /** Choose a preset at runtime. A zero facing follows the travel direction. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation", meta=(CPP_Default_Shape="Block", AdvancedDisplay="Frontage,Facing"))
    bool SetFormation(EFlowFormationShape Shape, int32 Frontage, FVector2D Facing, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool JoinFormation(FFlowFormationHandle Handle, FString& Error);
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    FFlowFormationHandle GetFormationHandle() const { return FormationHandle; }
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    FVector GetFormationDestination() const;
    const FFlowFormationOrder* GetFormationOrder() const;
    FFlowNavigationRequestHandle GetMovementRequestHandle() const;
    bool UsesFlowAvoidance() const { return bUseOrcaAvoidance || FormationHandle.IsValid(); }
    /** Resolve local traffic between opted-in Mass groups on the same prepared terrain, including across navigation tile borders. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(ExposeOnSpawn="true", DisplayName="ORCA Avoidance"))
    bool bUseOrcaAvoidance = false;
    /** Maximum visual turn speed, including alignment with a parked formation. Zero follows translation immediately and keeps the last heading at rest. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(EditCondition="bUseOrcaAvoidance", Units="deg/s", ClampMin="0", ClampMax="1440"))
    float FacingTurnRate = 360;
    /** Optional shared right-of-way controller for one dense field doorway. */
    UPROPERTY(EditAnywhere, AdvancedDisplay, BlueprintReadWrite, Category="Flow Navigation", meta=(EditCondition="bUseOrcaAvoidance"))
    TObjectPtr<AFlowNavigationMassDoorway> TrafficDoorway;
    /** Let agents held by local traffic settle within field reach of the goal. Zero requires the goal cell. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(DisplayName="ORCA Arrival Radius",
        Units="cm", ClampMin="0", ClampMax="2000", EditCondition="bUseOrcaAvoidance"))
    float OrcaArrivalRadiusCm = 0;
    /** In PIE, draw field velocity in blue and accepted movement in green for up to 24 agents. Red marks a rejected step. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation|Debug", meta=(EditCondition="bUseOrcaAvoidance", DisplayName="Show Movement Vectors"))
    bool bDrawMovementDebug = false;
    // Retain serialized mesh overrides from the first demonstration. New groups
    // author their representation in the native Mass Entity Config asset.
    UPROPERTY(meta=(DeprecatedProperty, DeprecationMessage="Use Entity Config")) TObjectPtr<UStaticMesh> Mesh;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Flow Navigation") FVector MeshScale = FVector(.5, .5, 1);
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FString GetStatus() const { return Status; }
    int32 GetSpawnedCount() const { return Entities.Num(); }
    TConstArrayView<FMassEntityHandle> GetEntities() const { return Entities; }
    UBoxComponent* GetSpawnBounds() const { return SpawnBounds; }
    void SetMovementDebugEnabled(bool bEnabled);
    const FFlowNavigationMassMovementDebug* GetMovementDebug() const;
#if WITH_DEV_AUTOMATION_TESTS
    void CaptureUnsettledAgentsForTest() { bCaptureMovementDebug = true; bCaptureUnsettledForTest = true; }
#endif
#if WITH_EDITOR
    virtual void PostActorCreated() override;
#endif
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    friend class UE::FlowNavigation::Mass::FOrcaFrame;
    bool bCaptureMovementDebug = false;
#if WITH_DEV_AUTOMATION_TESTS
    bool bCaptureUnsettledForTest = false;
#endif
    FFlowNavigationMassMovementDebug MovementDebug;
    UPROPERTY(VisibleAnywhere, Category="Flow Navigation") TObjectPtr<UBoxComponent> SpawnBounds;
    UPROPERTY(Transient) TObjectPtr<UMassEntityConfigAsset> RuntimeConfig;
    TArray<FMassEntityHandle> Entities;
    FMassEntityTemplateID TemplateId;
    FSharedStruct SharedBinding;
    FFlowNavigationRequestHandle SpawnRequest;
    UPROPERTY(VisibleInstanceOnly, Transient, Category="Flow Navigation") FString Status = TEXT("PIE only");
    UPROPERTY(Transient, DuplicateTransient) FFlowFormationHandle FormationHandle;
    bool EnsureFormation(FString& Error);
    void LeaveFormation();
    void OnFormationReleased(FFlowFormationHandle Released);
    void TrySpawn();
    void ReleaseSpawnDemand();
};
