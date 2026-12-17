#pragma once
#include "CoreMinimal.h"
#include "Engine/TargetPoint.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationGoal.generated.h"
class AFlowNavigationBoundsVolume;
class UFlowNavigationRequestSubsystem;

UCLASS(BlueprintType, Blueprintable, hidecategories=(Actor, Collision, Input, Replication, Tick), meta=(DisplayName="Flow Navigation Goal"))
class FLOWNAVIGATIONRUNTIME_API AFlowNavigationGoal : public ATargetPoint
{
    GENERATED_BODY()
public:
    AFlowNavigationGoal(const FObjectInitializer& ObjectInitializer = FObjectInitializer::Get());
    // Retained only to deserialize older goals. Goal actors always discover bounds automatically.
    UPROPERTY() TObjectPtr<AFlowNavigationBoundsVolume> Bounds;
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FFlowNavigationRequestHandle GetRequestHandle() const { return RequestHandle; }
    UFUNCTION(BlueprintPure, Category="Flow Navigation") FString GetRequestStatus() const;
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") bool GenerateField();
    /** Issue a shared move order on this goal's baked terrain. Accepted orders can still be waiting for guidance. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation", meta=(DisplayName="Move Flow Goal"))
    bool MoveGoal(FVector Destination, FString& Error);
    /** Retarget this goal on its bound dense bake. An invalid destination preserves the last order. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") bool TryMoveOnDenseField(const FVector& Destination, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation") void CancelField();
    bool IsEditingGoal() const { return bEditingGoal; }
    bool IsRequestSuppressed() const { return bRequestSuppressed; }
    virtual void PostRegisterAllComponents() override;
    virtual void BeginPlay() override;
    virtual void Destroyed() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
#if WITH_EDITOR
    virtual void PostEditChangeProperty(FPropertyChangedEvent& Event) override;
    virtual void PostEditMove(bool bFinished) override;
    virtual void PostEditUndo() override;
    virtual void PostEditUndo(TSharedPtr<ITransactionObjectAnnotation> TransactionAnnotation) override;
    virtual void PostDuplicate(EDuplicateMode::Type Mode) override;
#endif
private:
    UPROPERTY(Transient, DuplicateTransient) FFlowNavigationRequestHandle RequestHandle;
    UPROPERTY(Transient, DuplicateTransient) FString LocalStatus = TEXT("Build terrain");
    bool bEditingGoal = false;
    bool bRequestSuppressed = false;
    bool bRestoringTransaction = false;
    friend class UFlowNavigationRequestSubsystem;
};
