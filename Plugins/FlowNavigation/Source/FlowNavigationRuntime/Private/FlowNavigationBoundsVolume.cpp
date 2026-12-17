#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationDomainData.h"
#include "FlowNavigationProfile.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationDomainValidation.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "Engine/Level.h"
#include "UObject/ObjectSaveContext.h"

DEFINE_LOG_CATEGORY_STATIC(LogFlowNavigationDomain, Log, All);

namespace
{
void MarkVolumeStale(AFlowNavigationBoundsVolume& Volume)
{
    if (auto* Service = Volume.GetWorld() ? Volume.GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
        Service->MarkStale(Volume);
    else
    {
        const bool bChunked = Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental;
        if (auto* Data = Volume.GetDomainData(); IsValid(Data) && Data->GetOwner() == &Volume)
        { Data->bCurrent = false; Data->MarkPackageDirty(); }
        if (auto* Manifest = Volume.GetChunkManifest(); IsValid(Manifest) && Manifest->GetOwner() == &Volume)
        { Manifest->bCurrent = false; Manifest->MarkPackageDirty(); }
        const bool bHasData = bChunked ? IsValid(Volume.GetChunkManifest()) : IsValid(Volume.GetDomainData());
        const auto* SavedManifest = bChunked ? Volume.GetChunkManifest() : nullptr;
        const bool bOlderHierarchy = IsValid(SavedManifest) && SavedManifest->GetOwner() == &Volume
            && SavedManifest->HierarchyVersion > 0 && SavedManifest->HierarchyVersion < FlowNavigationHierarchySchemaVersion;
        Volume.SetBuildState(bHasData ? EFlowNavigationBuildState::Stale : EFlowNavigationBuildState::NotBuilt,
            bOlderHierarchy ? TEXT("Rebuild Required - older hierarchy format")
                : bHasData ? TEXT("Stale - rebuild") : TEXT("Not Built"));
        Volume.MarkPackageDirty();
    }
}
}

AFlowNavigationBoundsVolume::AFlowNavigationBoundsVolume()
{
    PrimaryActorTick.bCanEverTick = false;
    Bounds = CreateDefaultSubobject<UBoxComponent>(TEXT("Bounds"));
    Bounds->InitBoxExtent(FVector(500));
    Bounds->SetMobility(EComponentMobility::Static);
    Bounds->SetCollisionEnabled(ECollisionEnabled::NoCollision); Bounds->SetCanEverAffectNavigation(false);
    Bounds->SetHiddenInGame(true); Bounds->ShapeColor = FColor(70, 180, 245); Bounds->bDrawOnlyIfSelected = false;
#if WITH_EDITOR
    FEngineShowFlags OutlineFlags(ESFIM_All0);
    OutlineFlags.SetVolumes(true);
    Bounds->SetShowFlags(OutlineFlags);
#endif
    RootComponent = Bounds;
#if WITH_EDITORONLY_DATA
    bIsSpatiallyLoaded = false;
#endif
}
FBox AFlowNavigationBoundsVolume::GetCoverageBounds() const
{ return Bounds ? Bounds->CalcBounds(Bounds->GetComponentTransform()).GetBox() : FBox(ForceInit); }
void AFlowNavigationBoundsVolume::SetDomainData(AFlowNavigationDomainData* Data) { DomainData = Data; }
void AFlowNavigationBoundsVolume::SetChunkManifest(AFlowNavigationChunkManifest* Manifest) { ChunkManifest = Manifest; }
void AFlowNavigationBoundsVolume::SetBuildState(EFlowNavigationBuildState State, const FString& Status)
{ BuildState = State; BuildStatus = Status; }
void AFlowNavigationBoundsVolume::PostActorCreated()
{
    Super::PostActorCreated();
    if (!DomainGuid.IsValid()) DomainGuid = FGuid::NewGuid();
#if WITH_EDITOR
    if (!Profile && GetClass() == StaticClass() && GetArchetype() == GetClass()->GetDefaultObject()
        && !IsTemplate() && HasAnyFlags(RF_Transactional) && GetWorld() && GetWorld()->WorldType == EWorldType::Editor)
        Profile = LoadObject<UFlowNavigationProfile>(nullptr, TEXT("/FlowNavigation/Profiles/DA_WalkingAgent.DA_WalkingAgent"));
#endif
}
void AFlowNavigationBoundsVolume::PostLoad()
{
    Super::PostLoad();
    if (!DomainGuid.IsValid()) DomainGuid = FGuid::NewGuid();
    if (Bounds) Bounds->bDrawOnlyIfSelected = false;
}
void AFlowNavigationBoundsVolume::PostRegisterAllComponents()
{
    Super::PostRegisterAllComponents();
    if (GetWorld() && GetWorld()->AreActorsInitialized())
        if (auto* Service = GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>()) Service->QueueVolumeRefresh(*this);
}
void AFlowNavigationBoundsVolume::PostUnregisterAllComponents()
{
    // Editor component reregistration is not an owning-level unload.
    if (IsActorBeingDestroyed() || (GetLevel() && GetLevel()->bIsDisassociatingLevel))
        if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
            Service->UnregisterDomain(DomainGuid, this);
    Super::PostUnregisterAllComponents();
}
void AFlowNavigationBoundsVolume::Destroyed()
{
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
        Service->UnregisterDomain(DomainGuid, this);
    if (IsValid(DomainData) && DomainData->GetOwner() == this && !DomainData->IsActorBeingDestroyed())
    { DomainData->Modify(); DomainData->Destroy(); }
    if (IsValid(ChunkManifest) && ChunkManifest->GetOwner() == this && !ChunkManifest->IsActorBeingDestroyed())
    { ChunkManifest->Modify(); ChunkManifest->Destroy(); }
    Super::Destroyed();
}
void AFlowNavigationBoundsVolume::EndPlay(const EEndPlayReason::Type Reason)
{
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr)
        Service->UnregisterDomain(DomainGuid, this);
    Super::EndPlay(Reason);
}
void AFlowNavigationBoundsVolume::PreSave(FObjectPreSaveContext Context)
{
    Super::PreSave(Context);
    if (IsTemplate()) return;
    FString Error;
    auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr;
    const bool bValid = Service ? Service->ValidateForCook(*this, Error)
        : StorageMode == EFlowNavigationStorageMode::Dense
            ? UnrealFlow::Runtime::ValidateBakedVolume(*this, Error)
            : UnrealFlow::Runtime::ValidateChunkedVolume(*this, Error);
    bCookValidationFailed = Context.IsCooking() && !bValid;
    if (!bValid)
    {
        MarkVolumeStale(*this);
        if (bCookValidationFailed)
            UE_LOG(LogFlowNavigationDomain, Error, TEXT("%s: rebuild Flow Navigation before cooking (%s)."), *GetPathName(), *Error);
    }
}
void AFlowNavigationBoundsVolume::Serialize(FArchive& Ar)
{
    Super::Serialize(Ar);
    if (Ar.IsSaving() && Ar.IsCooking() && bCookValidationFailed) Ar.SetError();
}
#if WITH_EDITOR
void AFlowNavigationBoundsVolume::EditorApplyScale(const FVector& DeltaScale, const FVector* PivotLocation,
    bool bAltDown, bool bShiftDown, bool bCtrlDown)
{
    if (!Bounds || DeltaScale.ContainsNaN()) return;
    Modify(); Bounds->Modify();
    // Use the engine's scaling, pivot and percentage-mode behavior unchanged.
    Super::EditorApplyScale(DeltaScale, PivotLocation, bAltDown, bShiftDown, bCtrlDown);
    bExtentScalePending = true;
    MarkVolumeStale(*this);
}
void AFlowNavigationBoundsVolume::PostEditChangeProperty(FPropertyChangedEvent& Event)
{
    Super::PostEditChangeProperty(Event);
    if (!bRestoringTransaction) MarkVolumeStale(*this);
}
void AFlowNavigationBoundsVolume::PostEditMove(bool bFinished)
{
    if (bFinished && bExtentScalePending && Bounds)
    {
        Bounds->Modify();
        // Commit the native drag to shape dimensions once, after release.
        const FVector Extent = Bounds->GetUnscaledBoxExtent() * Bounds->GetRelativeScale3D().GetAbs();
        Bounds->SetRelativeScale3D(FVector::OneVector);
        Bounds->SetBoxExtent(Extent);
        bExtentScalePending = false;
    }
    Super::PostEditMove(bFinished);
    MarkVolumeStale(*this);
}
void AFlowNavigationBoundsVolume::PostEditUndo()
{
    bExtentScalePending = false;
    {
        // UObject's Undo implementation invokes virtual PostEditChangeProperty.
        // Do not dirty the just-restored bake through that synthetic edit event,
        // current bytes, settings and source fingerprints are verified below.
        TGuardValue<bool> Guard(bRestoringTransaction, true);
        Super::PostEditUndo();
    }
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr) Service->RefreshAll();
}
void AFlowNavigationBoundsVolume::PostEditUndo(TSharedPtr<ITransactionObjectAnnotation> TransactionAnnotation)
{
    bExtentScalePending = false;
    {
        TGuardValue<bool> Guard(bRestoringTransaction, true);
        Super::PostEditUndo(TransactionAnnotation);
    }
    if (auto* Service = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr) Service->RefreshAll();
}
void AFlowNavigationBoundsVolume::PostDuplicate(EDuplicateMode::Type Mode)
{
    Super::PostDuplicate(Mode);
    if (Mode != EDuplicateMode::PIE)
    { DomainGuid = FGuid::NewGuid(); DomainData = nullptr; ChunkManifest = nullptr;
      SetBuildState(EFlowNavigationBuildState::NotBuilt, TEXT("Not Built")); }
}
#endif
