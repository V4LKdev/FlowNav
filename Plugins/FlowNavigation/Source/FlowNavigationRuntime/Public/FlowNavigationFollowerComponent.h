#pragma once
#include "Components/ActorComponent.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowFormationSubsystem.h"
#include "FlowNavigationFollowerComponent.generated.h"

class AFlowNavigationGoal;
class UFlowNavigationRequestSubsystem;

UENUM(BlueprintType)
enum class EFlowNavigationFollowState : uint8
{
    Idle, Waiting, Following, Arrived, Blocked, OutsideCoverage, Unavailable
};

/** Follows a shared goal with a movable actor, or supplies directions to its own movement logic. */
UCLASS(ClassGroup=(Navigation), meta=(BlueprintSpawnableComponent, DisplayName="Flow Navigation Follower"))
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationFollowerComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    UFlowNavigationFollowerComponent();

    /** Actors of the same class and role may exchange equivalent ranks after passing. None keeps this actor's rank. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, AdvancedDisplay, Category="Flow Navigation|Formation")
    FName RecoveryRole;

    /** Traffic group for independent movement. Joining a formation uses its group until this Actor leaves. */
    UPROPERTY(EditAnywhere, AdvancedDisplay, BlueprintReadWrite, Category="Flow Navigation")
    int32 TrafficGroup = 0;

    UPROPERTY(EditInstanceOnly, BlueprintReadOnly, Category="Flow Navigation")
    TObjectPtr<AFlowNavigationGoal> Goal;

private:
    /** Sweep the owner along the prepared surface during play. Disable to query guidance on demand. */
    UPROPERTY(EditAnywhere, Getter=GetMoveOwner, Setter=SetMoveOwner, BlueprintGetter=GetMoveOwner, BlueprintSetter=SetMoveOwner,
        Category="Flow Navigation", meta=(AllowPrivateAccess="true"))
    bool bMoveOwner = true;

public:
    UFUNCTION(BlueprintGetter, Category="Flow Navigation")
    bool GetMoveOwner() const { return bMoveOwner; }

    UFUNCTION(BlueprintSetter, Category="Flow Navigation")
    void SetMoveOwner(bool bNewMoveOwner);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Flow Navigation", meta=(Units="cm/s", ClampMin="0", EditCondition="bMoveOwner", EditConditionHides))
    double SpeedCmPerSecond = 300;

    /** Assign a goal in this world, or pass None to stop following. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation")
    bool FollowFlowGoal(AFlowNavigationGoal* NewGoal);

    /** Enroll the owner's actual root in a world-local formation. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool JoinFormation(FFlowFormationHandle Formation, FString& Error);

    /** Resume the component's individual goal, if assigned. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    void LeaveFormation();

    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    FFlowFormationHandle GetFormationHandle() const { return FormationHandle; }

    /** Latest reachable formation assignment, expressed in world centimetres. */
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    bool GetFormationSlot(FVector& Slot, int32& Rank) const;

    /** Query current guidance at the owner's position. In editor utilities, call again after the field is ready. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation")
    EFlowNavigationFollowState GetFlowGuidance(FVector& Direction);

    /** Sample guidance at a world position. This replaces the component's tile demand and preserves its owner's follow state. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation")
    EFlowNavigationFollowState QueryFlowAtLocation(FVector WorldLocation, FVector& Direction);

    /** Latest state from the owner's movement or Get Flow Guidance. */
    UFUNCTION(BlueprintPure, Category="Flow Navigation")
    EFlowNavigationFollowState GetFollowState() const { return State; }

    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction) override;
    virtual void SetComponentTickEnabled(bool bEnabled) override;
    virtual void OnRegister() override;
    virtual void OnUnregister() override;
#if WITH_EDITOR
    virtual void PostEditChangeProperty(FPropertyChangedEvent& Event) override;
#endif
private:
    friend class FFlowFormationActorScene;
    UPROPERTY(Transient, DuplicateTransient) FFlowFormationHandle FormationHandle;
    FVector2D FormationVelocity = FVector2D::ZeroVector;
    FVector FormationSlot = FVector::ZeroVector;
    int32 FormationRank = INDEX_NONE;
    float FormationQuietSeconds = 0.f;
    bool bFormationParked = false;
    EFlowNavigationFollowState State = EFlowNavigationFollowState::Idle;
    FFlowNavigationRequestHandle Handle;
    uint64 Generation = 0;
    int64 Stage = 0, Context = 0;
    TWeakObjectPtr<UFlowNavigationRequestSubsystem> BoundService;
    bool bInLooseCrowd = false;
    uint64 LastCrowdStepFrame = MAX_uint64;
    void LeaveLooseCrowd();
    static EFlowNavigationFollowState FollowState(EFlowNavigationSampleStatus Status);
    void ReleaseDemand();
    EFlowNavigationFollowState Update(FVector Position, double DistanceCm, FVector& Direction);
};
