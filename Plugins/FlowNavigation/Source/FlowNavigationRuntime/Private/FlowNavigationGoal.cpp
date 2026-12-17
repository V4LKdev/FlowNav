#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "Engine/World.h"
#include "UObject/UnrealType.h"

namespace
{
UFlowNavigationRequestSubsystem* RequestService(const AFlowNavigationGoal& Goal)
{
    if (Goal.IsTemplate() || Goal.IsActorBeingDestroyed()) return nullptr;
    UWorld* World = Goal.GetWorld();
    if (!World || (World->WorldType != EWorldType::Editor
        && World->WorldType != EWorldType::PIE && World->WorldType != EWorldType::Game)) return nullptr;
    return World->GetSubsystem<UFlowNavigationRequestSubsystem>();
}
}

AFlowNavigationGoal::AFlowNavigationGoal(const FObjectInitializer& ObjectInitializer)
    : Super(ObjectInitializer)
{
    PrimaryActorTick.bCanEverTick = false;
    SetCanBeDamaged(false);
}

FString AFlowNavigationGoal::GetRequestStatus() const
{
    if (const auto* Service = RequestService(*this); Service && Service->IsRequestValid(RequestHandle))
        return Service->GetRequestInfo(RequestHandle).Status;
    return LocalStatus;
}

bool AFlowNavigationGoal::GenerateField()
{
    if (IsTemplate()) return false;
    bRequestSuppressed = false;
    UWorld* World = GetWorld();
    if (!World || !World->IsInitialized() || UE::GetIsEditorLoadingPackage())
    {
        LocalStatus = TEXT("Unavailable until the world is ready");
        return false;
    }
    if (auto* Service = RequestService(*this)) return Service->RefreshGoal(*this, true);
    LocalStatus = TEXT("Unavailable in this world");
    return false;
}

bool AFlowNavigationGoal::MoveGoal(FVector Destination, FString& Error)
{
    if (auto* Service = RequestService(*this)) return Service->TryMoveGoal(*this, Destination, Error);
    Error = TEXT("Flow navigation is unavailable in this world");
    return false;
}

bool AFlowNavigationGoal::TryMoveOnDenseField(const FVector& Destination, FString& Error)
{
    if (auto* Service = RequestService(*this)) return Service->TryMoveGoal(*this, Destination, Error, true);
    Error = TEXT("Flow navigation is unavailable");
    return false;
}

void AFlowNavigationGoal::CancelField()
{
    if (IsTemplate()) return;
    bRequestSuppressed = true;
    LocalStatus = TEXT("Cancelled");
    if (auto* Service = RequestService(*this)) Service->CancelRequest(RequestHandle);
}

void AFlowNavigationGoal::PostRegisterAllComponents()
{
    Super::PostRegisterAllComponents();
    // Registration also occurs while loading and rerunning construction scripts.
    // The service retains a weak goal and submits only when its world is ready.
    if (auto* Service = RequestService(*this)) Service->RegisterGoal(*this);
}

void AFlowNavigationGoal::BeginPlay()
{
    Super::BeginPlay();
    if (auto* Service = RequestService(*this)) Service->RegisterGoal(*this);
}

void AFlowNavigationGoal::Destroyed()
{
    // Destroyed may run after EndPlay. Unregistering is deliberately idempotent.
    if (UWorld* World = GetWorld())
        if (auto* Service = World->GetSubsystem<UFlowNavigationRequestSubsystem>()) Service->UnregisterGoal(*this);
    Super::Destroyed();
}

void AFlowNavigationGoal::EndPlay(const EEndPlayReason::Type Reason)
{
    if (UWorld* World = GetWorld())
        if (auto* Service = World->GetSubsystem<UFlowNavigationRequestSubsystem>()) Service->UnregisterGoal(*this);
    Super::EndPlay(Reason);
}

#if WITH_EDITOR
void AFlowNavigationGoal::PostEditChangeProperty(FPropertyChangedEvent& Event)
{
    const bool bInteractive = (Event.ChangeType & EPropertyChangeType::Interactive) != 0;
    if (!bRestoringTransaction && bInteractive)
        if (auto* Service = RequestService(*this)) Service->InvalidateGoal(*this);
    {
        // Super may reconstruct Blueprint components and register the actor again.
        TGuardValue<bool> Editing(bEditingGoal, true);
        Super::PostEditChangeProperty(Event);
    }
    if (bRestoringTransaction) return;
    bEditingGoal = bInteractive;
    if (!bInteractive)
    {
        bRequestSuppressed = false;
        if (auto* Service = RequestService(*this)) Service->RefreshGoal(*this, true);
    }
}

void AFlowNavigationGoal::PostEditMove(bool bFinished)
{
    if (!bRestoringTransaction && !bFinished)
        if (auto* Service = RequestService(*this)) Service->InvalidateGoal(*this);
    {
        TGuardValue<bool> Editing(bEditingGoal, true);
        Super::PostEditMove(bFinished);
    }
    if (bRestoringTransaction) return;
    bEditingGoal = !bFinished;
    if (bFinished)
    {
        bRequestSuppressed = false;
        if (auto* Service = RequestService(*this)) Service->RefreshGoal(*this, true);
    }
}

void AFlowNavigationGoal::PostEditUndo()
{
    {
        TGuardValue<bool> Restoring(bRestoringTransaction, true);
        TGuardValue<bool> Editing(bEditingGoal, true);
        Super::PostEditUndo();
    }
    bEditingGoal = false;
    bRequestSuppressed = false;
    if (auto* Service = RequestService(*this)) Service->RefreshGoal(*this, true);
}

void AFlowNavigationGoal::PostEditUndo(TSharedPtr<ITransactionObjectAnnotation> TransactionAnnotation)
{
    {
        TGuardValue<bool> Restoring(bRestoringTransaction, true);
        TGuardValue<bool> Editing(bEditingGoal, true);
        Super::PostEditUndo(TransactionAnnotation);
    }
    bEditingGoal = false;
    bRequestSuppressed = false;
    if (auto* Service = RequestService(*this)) Service->RefreshGoal(*this, true);
}

void AFlowNavigationGoal::PostDuplicate(EDuplicateMode::Type Mode)
{
    RequestHandle = {};
    LocalStatus = TEXT("Build terrain");
    bEditingGoal = false;
    bRequestSuppressed = false;
    bRestoringTransaction = false;
    Super::PostDuplicate(Mode);
}
#endif
