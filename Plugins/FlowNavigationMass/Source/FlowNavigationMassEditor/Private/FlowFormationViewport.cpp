#include "FlowFormationViewport.h"
#include "Debug/DebugDrawService.h"
#include "Editor.h"
#include "Engine/Canvas.h"
#include "Engine/Selection.h"
#include "FlowFormationLayout.h"
#include "FlowFormationSubsystem.h"
#include "FlowNavigationDebug.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationMassFragments.h"
#include "FlowNavigationMassGroup.h"
#include "MassCommonFragments.h"
#include "MassEntitySubsystem.h"
#include "SceneInterface.h"
#include "SceneView.h"

namespace
{
constexpr int32 MaxMarkers = 256;
const FLinearColor SlotColor(.22f, 1.f, .62f);
const FLinearColor UnavailableColor(1.f, .67f, .18f);
const FLinearColor BlockedColor(1.f, .22f, .14f);

void WorldLine(UCanvas& Canvas, FVector A, FVector B, const FLinearColor& Color, float Thickness)
{
    const FVector P = Canvas.Project(A), Q = Canvas.Project(B);
    if (P.Z > 0 && Q.Z > 0) Canvas.K2_DrawLine(FVector2D(P), FVector2D(Q), Thickness, Color);
}

void SlotMark(UCanvas& Canvas, FVector Position, const FLinearColor& Color)
{
    const FVector P = Canvas.Project(Position);
    if (P.Z <= 0.) return;
    const FVector2D Point(P);
    Canvas.K2_DrawLine(Point - FVector2D(3,0), Point + FVector2D(3,0), 1.5f, Color);
    Canvas.K2_DrawLine(Point - FVector2D(0,3), Point + FVector2D(0,3), 1.5f, Color);
}

void DrawPreview(UCanvas& Canvas, const AFlowNavigationMassGroup& Group)
{
    if (!IsValid(Group.Goal)) return;
    const auto* Registry = Group.GetWorld()->GetSubsystem<UFlowFormationSubsystem>();
    if (!Registry) return;
    const FVector Center = Group.Goal->GetActorLocation();
    const FVector2D Axis = FVector2D(Center - Group.GetActorLocation()).GetSafeNormal();
    const FVector2D Forward = Axis.IsNearlyZero() ? FVector2D(1,0) : Axis;
    TArray<FFlowFormationPreviewSlot> Slots;
    if (!Registry->BuildFormationPreview(Group.Goal, Center, Forward, Group.Count, Group.FormationShape,
        Group.FormationFrontage, Group.SpacingCm, MaxMarkers, Slots)) return;
    for (const auto& Slot : Slots)
    {
        const auto State = Slot.GroundStatus;
        auto Color = UnavailableColor;
        if (State == EFlowNavigationSampleStatus::Blocked || State == EFlowNavigationSampleStatus::Unreachable
            || State == EFlowNavigationSampleStatus::Outside) Color = BlockedColor;
        else if (State == EFlowNavigationSampleStatus::Arrived || State == EFlowNavigationSampleStatus::Guidance
            || State == EFlowNavigationSampleStatus::ContinuationAvailable) Color = SlotColor;
        SlotMark(Canvas, Slot.Position + FVector(0,0,10), Color);
    }
    WorldLine(Canvas, Center, Center + FVector(Forward * Group.SpacingCm, 0), SlotColor, 2.f);
    UE::FlowNavigation::DrawFormationDestination(Canvas, Center, FLinearColor(1.f,.82f,.23f));
}

void DrawLive(UCanvas& Canvas, const AFlowNavigationMassGroup& Group)
{
    const auto* Mass = Group.GetWorld()->GetSubsystem<UMassEntitySubsystem>();
    if (!Mass || Mass->GetEntityManager().IsProcessing()) return;
    const auto& Manager = Mass->GetEntityManager();
    const auto* Order = Group.GetFormationOrder();
    if (!Order) return;
    struct FMarker { FMassEntityHandle Entity; const FFlowNavigationMassMovementFragment* State; };
    TArray<FMarker, TInlineAllocator<64>> Members;
    Members.Reserve(Group.GetEntities().Num());
    for (const auto Entity : Group.GetEntities())
    {
        if (!Manager.IsEntityValid(Entity) || !Manager.IsEntityBuilt(Entity)) continue;
        const auto* State = Manager.GetFragmentDataPtr<FFlowNavigationMassMovementFragment>(Entity);
        if (State && State->FormationId == Order->Handle.Id && State->FormationRank != INDEX_NONE)
            Members.Add({Entity, State});
    }
    // Entity creation order can differ from the slots assigned after a turn or a roster edit.
    if (Members.Num() > MaxMarkers)
        Members.Sort([](const FMarker& A, const FMarker& B) { return A.State->FormationRank < B.State->FormationRank; });
    FVector Center = FVector::ZeroVector;
    FVector2D Heading = FVector2D::ZeroVector;
    int32 Seen = 0;
    UE::FlowNavigation::Formation::VisitPreviewMembers(Order->Shape, Members.Num(), Order->Frontage, MaxMarkers, [&](int32 I)
    {
        const auto* State = Members[I].State;
        const auto* Transform = Manager.GetFragmentDataPtr<FTransformFragment>(Members[I].Entity);
        if (!Transform) return;
        const FVector P = Transform->GetTransform().GetLocation();
        const FVector Slot(State->FormationSlot, P.Z);
        WorldLine(Canvas, P, Slot, FLinearColor(.24f,.61f,.93f), 1.f);
        SlotMark(Canvas, Slot, SlotColor);
        Center += Slot;
        Heading += State->FormationFacing;
        ++Seen;
    });
    const auto* Registry = Group.GetWorld()->GetSubsystem<UFlowFormationSubsystem>();
    if (Registry)
        UE::FlowNavigation::DrawFormationOrderMarker(Canvas, *Registry, Group.GetFormationHandle(),
            Seen ? Center / Seen : Group.GetActorLocation());
    if (Seen)
    {
        Center /= Seen;
        WorldLine(Canvas, Center, Center + FVector(Heading.GetSafeNormal() * Group.SpacingCm, 0), SlotColor, 2.f);
        FFlowFormationTravelInfo Travel;
        if (Registry && Registry->GetFormationTravel(Group.GetFormationHandle(), Travel) && Travel.bHasPassage)
            WorldLine(Canvas, FVector(Travel.PassageLeft, Center.Z), FVector(Travel.PassageRight, Center.Z), UnavailableColor, 2.f);
    }
}
}

void DrawFlowFormationViewport(UCanvas* Canvas, APlayerController*)
{
    if (!GEditor || !Canvas || !Canvas->SceneView || !Canvas->SceneView->Family) return;
    const auto& Family = *Canvas->SceneView->Family;
    if (!Family.Scene || !UE::FlowNavigation::IsShown(Family.EngineShowFlags)) return;
    const UWorld* World = Family.Scene->GetWorld();
    if (!World || World->bIsTearingDown) return;
    USelection* Selected = GEditor->GetSelectedActors();
    if (!Selected) return;
    for (FSelectionIterator It(*Selected); It; ++It)
    {
        auto* Group = Cast<AFlowNavigationMassGroup>(*It);
        if (!Group) continue;
        if (Group->GetWorld() != World && World->WorldType == EWorldType::PIE)
            Group = Cast<AFlowNavigationMassGroup>(EditorUtilities::GetSimWorldCounterpartActor(Group));
        if (!Group || Group->GetWorld() != World || Group->FormationShape == EFlowFormationShape::Loose) continue;
        if (World->IsGameWorld()) DrawLive(*Canvas, *Group);
        else DrawPreview(*Canvas, *Group);
    }
}
