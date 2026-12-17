#include "FlowNavigationInfluence.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationRequestSubsystem.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#if WITH_EDITOR
#include "EngineUtils.h"
#endif

AFlowNavigationInfluence::AFlowNavigationInfluence()
{
    PrimaryActorTick.bCanEverTick=false;
    Footprint=CreateDefaultSubobject<UBoxComponent>(TEXT("Footprint"));
    Footprint->InitBoxExtent(FVector(500,500,100));
    Footprint->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Footprint->SetCanEverAffectNavigation(false);
    Footprint->SetHiddenInGame(true);
    Footprint->ShapeColor=FColor(255,170,30);
    RootComponent=Footprint;
}
void AFlowNavigationInfluence::PostLoad()
{ Super::PostLoad(); if (!IsTemplate() && !InfluenceGuid.IsValid()) InfluenceGuid=FGuid::NewGuid(); }
void AFlowNavigationInfluence::PostActorCreated()
{
    Super::PostActorCreated();
    if (IsTemplate()) return;
    if (!InfluenceGuid.IsValid()) InfluenceGuid = FGuid::NewGuid();
#if WITH_EDITOR
    if (Domain || !HasAnyFlags(RF_Transactional) || !GetWorld() || GetWorld()->WorldType != EWorldType::Editor
        || GetArchetype() != GetClass()->GetDefaultObject()) return;
    AFlowNavigationBoundsVolume* Candidate = nullptr;
    for (TActorIterator<AFlowNavigationBoundsVolume> It(GetWorld()); It; ++It)
    {
        if (It->GetLevel() != GetLevel()) continue;
        if (Candidate) return;
        Candidate = *It;
    }
    Domain = Candidate;
#endif
}
void AFlowNavigationInfluence::PostRegisterAllComponents()
{
    Super::PostRegisterAllComponents();
    if (IsTemplate() || bRegistered || !GetWorld()) return;
    bRegistered=true;
    if (bHasApplied)
    {
        LastDomain=Applied.Domain;
        if (auto* Requests=GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>()) Requests->InfluenceChanged(Applied.Domain);
    }
}
void AFlowNavigationInfluence::ApplyInfluence()
{
    FString Error;
    TryApplyInfluence(Error);
}
bool AFlowNavigationInfluence::TryApplyInfluence(FString& Error)
{
    auto* Requests = GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>() : nullptr;
    if (Requests && Requests->ApplyInfluence(*this, Error)) return true;
    if (!Requests) Error = TEXT("Navigation unavailable");
    LastApplyError = Error;
    return false;
}
FString AFlowNavigationInfluence::GetStatus() const
{
    if (!LastApplyError.IsEmpty()) return LastApplyError;
    if (!bHasApplied) return TEXT("Apply influence");
    if (HasUnappliedChanges()) return TEXT("Unapplied changes");
    return Applied.bEnabled ? TEXT("Applied") : TEXT("Disabled");
}
namespace
{
void ReadFootprint(const UBoxComponent& Box, FVector (&Corners)[4])
{
    const FVector E = Box.GetUnscaledBoxExtent();
    const FTransform& T = Box.GetComponentTransform();
    Corners[0] = T.TransformPosition(FVector(-E.X, -E.Y, 0));
    Corners[1] = T.TransformPosition(FVector( E.X, -E.Y, 0));
    Corners[2] = T.TransformPosition(FVector( E.X,  E.Y, 0));
    Corners[3] = T.TransformPosition(FVector(-E.X,  E.Y, 0));
    const FVector A = Corners[1] - Corners[0], B = Corners[3] - Corners[0];
    if (A.X * B.Y < A.Y * B.X) Swap(Corners[1], Corners[3]);
}
}

void AFlowNavigationInfluence::GetDraftCorners(TArray<FVector>& Out) const
{
    FVector Corners[4];
    ReadFootprint(*Footprint, Corners);
    Out.Reset(4);
    Out.Append(Corners, 4);
}

bool AFlowNavigationInfluence::MatchesApplied(TConstArrayView<FVector> Corners) const
{
    if (!bHasApplied || Applied.Domain != Domain || Applied.Mode != Mode || Applied.bEnabled != bEnabled
        || (Mode == EFlowNavigationInfluenceMode::SoftCost && Applied.Cost != Cost)
        || Applied.Corners.Num() != Corners.Num()) return false;
    // Navigation projects the footprint onto the ground. Only XY affects the raster.
    for (int32 I = 0; I < Corners.Num(); ++I)
        if (FVector2D(Corners[I]) != FVector2D(Applied.Corners[I])) return false;
    return true;
}

bool AFlowNavigationInfluence::HasUnappliedChanges() const
{
    FVector Corners[4];
    ReadFootprint(*Footprint, Corners);
    return !MatchesApplied(Corners);
}
void AFlowNavigationInfluence::PostUnregisterAllComponents()
{
    UnregisterInfluence();
    Super::PostUnregisterAllComponents();
}
void AFlowNavigationInfluence::UnregisterInfluence()
{
    if (!bRegistered) return;
    bRegistered=false;
    if (bHasApplied && GetWorld() && !GetWorld()->bIsTearingDown)
        if (auto* Requests=GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>()) Requests->InfluenceChanged(Applied.Domain);
}
void AFlowNavigationInfluence::EndPlay(const EEndPlayReason::Type Reason)
{ UnregisterInfluence(); Super::EndPlay(Reason); }
void AFlowNavigationInfluence::Destroyed()
{ UnregisterInfluence(); Super::Destroyed(); }
#if WITH_EDITOR
void AFlowNavigationInfluence::PostDuplicate(EDuplicateMode::Type DuplicateMode)
{
    Super::PostDuplicate(DuplicateMode); bRegistered=false;
    if (DuplicateMode!=EDuplicateMode::PIE) { InfluenceGuid=FGuid::NewGuid(); bHasApplied=false; LastApplyError.Reset(); }
}
void AFlowNavigationInfluence::PostEditUndo()
{
    Super::PostEditUndo();
    LastApplyError.Reset();
    if (GetWorld()) if (auto* R=GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>())
    { R->InfluenceChanged(LastDomain.Get()); if (Applied.Domain!=LastDomain.Get()) R->InfluenceChanged(Applied.Domain); }
    LastDomain=bHasApplied ? Applied.Domain.Get() : nullptr;
}
#endif
