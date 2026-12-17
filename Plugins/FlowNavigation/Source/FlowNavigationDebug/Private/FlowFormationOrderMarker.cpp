#include "FlowNavigationDebug.h"
#include "FlowFormationSubsystem.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"

#define LOCTEXT_NAMESPACE "FlowFormationOrderMarker"

void UE::FlowNavigation::DrawFormationDestination(UCanvas& Canvas, FVector Center, const FLinearColor& Color)
{
    const FVector P = Canvas.Project(Center);
    if (P.Z <= 0.) return;
    const FVector2D V(P), X(8,0), Y(0,8);
    Canvas.K2_DrawLine(V-X, V-Y, 2.f, Color);
    Canvas.K2_DrawLine(V-Y, V+X, 2.f, Color);
    Canvas.K2_DrawLine(V+X, V+Y, 2.f, Color);
    Canvas.K2_DrawLine(V+Y, V-X, 2.f, Color);
}

void UE::FlowNavigation::DrawFormationOrderMarker(UCanvas& Canvas, const UFlowFormationSubsystem& Formations,
    FFlowFormationHandle Handle, FVector GroupLocation)
{
    EFlowFormationLanding Landing;
    FVector Center;
    if (!Formations.GetFormationLanding(Handle, Landing, Center)) return;
    FLinearColor Color(1.f,.82f,.23f);
    if (Landing == EFlowFormationLanding::InsufficientSpace) Color = FLinearColor(1.f,.24f,.15f);
    else if (Landing == EFlowFormationLanding::AwaitingTerrain) Color = FLinearColor::Gray;
    DrawFormationDestination(Canvas, Center, Color);
    if (Landing == EFlowFormationLanding::Adjusted)
    {
        const auto* Order = Formations.Find(Handle);
        const FVector Requested = Canvas.Project(Order->GetDestination());
        const FVector Accepted = Canvas.Project(Center);
        if (Requested.Z > 0. && Accepted.Z > 0.)
            Canvas.K2_DrawLine(FVector2D(Requested), FVector2D(Accepted), 1.f, Color.Desaturate(.6f));
    }
    FFlowFormationTravelInfo Travel;
    if (!GEngine || !Formations.GetFormationTravel(Handle, Travel)) return;
    FText Text;
    switch (Travel.State)
    {
    case EFlowFormationTravel::Yielding: Text = LOCTEXT("Yielding","Making room"); break;
    case EFlowFormationTravel::WaitingForTraffic: Text = LOCTEXT("Waiting","Waiting for traffic"); break;
    case EFlowFormationTravel::TakingAlternateRoute: Text = LOCTEXT("Alternate","Taking alternate route"); break;
    case EFlowFormationTravel::Reforming: Text = LOCTEXT("Reforming","Reforming"); break;
    default: return;
    }
    const FVector Anchor = Canvas.Project(GroupLocation);
    if (Anchor.Z <= 0.) return;
    FCanvasTextItem Item(FVector2D(Anchor) + FVector2D(0,-18), Text, GEngine->GetSmallFont(), FLinearColor::White);
    Item.bCentreX = true;
    Item.EnableShadow(FLinearColor::Black);
    Canvas.DrawItem(Item);
}
#undef LOCTEXT_NAMESPACE
