#include "FlowNavigationDomainData.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Engine/World.h"
#include "Engine/Level.h"
#include "FlowNavigationBoundsVolume.h"

AFlowNavigationDomainData::AFlowNavigationDomainData()
{
    PrimaryActorTick.bCanEverTick = false;
    SetCanBeDamaged(false);
#if WITH_EDITORONLY_DATA
    bIsSpatiallyLoaded = false;
#endif
}
void AFlowNavigationDomainData::PostRegisterAllComponents()
{
    Super::PostRegisterAllComponents();
    if (GetWorld() && GetWorld()->AreActorsInitialized())
        if (auto* Volume = Cast<AFlowNavigationBoundsVolume>(GetOwner()))
            if (auto* Service = GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>()) Service->QueueVolumeRefresh(*Volume);
}
void AFlowNavigationDomainData::PostUnregisterAllComponents()
{
    if (IsActorBeingDestroyed() || (GetLevel() && GetLevel()->bIsDisassociatingLevel))
        if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
            Service->UnregisterDomain(DomainGuid, this);
    Super::PostUnregisterAllComponents();
}
void AFlowNavigationDomainData::Destroyed()
{
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
        Service->UnregisterDomain(DomainGuid, this);
    Super::Destroyed();
}
void AFlowNavigationDomainData::EndPlay(const EEndPlayReason::Type Reason)
{
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
        Service->UnregisterDomain(DomainGuid, this);
    Super::EndPlay(Reason);
}
#if WITH_EDITOR
void AFlowNavigationDomainData::PostEditUndo()
{
    Super::PostEditUndo();
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr) Service->RefreshAll();
}
#endif
