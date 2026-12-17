#include "FlowNavigationMassSpawnLayout.h"
#include "FlowFormationLayout.h"
#include "Math/ConvexHull2d.h"

namespace UE::FlowNavigation::Mass
{
bool TryFormationSpawn(const FFlowFormationOrder& Order, int32 Count, double Radius, double CellSize,
    const FBox& Bounds, const FVector& Scale, TFunctionRef<bool(FVector&)> Project, TArray<FTransform>& Out)
{
    Out.Reset();
    const double Pitch = FMath::Max<double>(Order.SpacingCm, 2. * Radius + 1.);
    TArray<FVector2D> Layout;
    const int32 Files = Formation::BuildLayout(Order.Shape, Count, Order.Frontage, Pitch, Layout);
    if (!Files) return false;

    // Only the two ends of each rank can be on the footprint hull. Lines and
    // columns reduce to a single segment even for a two-thousand-body roster.
    TArray<FVector2D> Ends;
    if (Files == 1 || (Files == Count && Order.Shape != EFlowFormationShape::Wedge))
    {
        Ends.Add(Layout[0]);
        if (Count > 1) Ends.Add(Layout.Last());
    }
    else for (int32 Row = 0, First = 0; First < Count; ++Row)
    {
        const int32 Width = FMath::Min(Formation::RowCapacity(Order.Shape, Row, Files), Count - First);
        Ends.Add(Layout[First]);
        if (Width > 1) Ends.Add(Layout[First + Width - 1]);
        First += Width;
    }
    TArray<int32> Hull;
    ConvexHull2D::ComputeConvexHull(Ends, Hull);
    const double DiameterSquared = Bounds.GetSize().SizeSquared2D();
    for (int32 I = 0; I < Hull.Num(); ++I)
        for (int32 J = I + 1; J < Hull.Num(); ++J)
            if (FVector2D::DistSquared(Ends[Hull[I]], Ends[Hull[J]]) > DiameterSquared) return false;

    const FVector2D Center(Bounds.GetCenter());
    const FVector2D Goal(Order.GetDestination());
    const FVector2D Facing = Order.Facing.GetSafeNormal();
    const FVector2D BoxSize(Bounds.GetSize());
    const FBox2D Box(FVector2D(Bounds.Min), FVector2D(Bounds.Max));
    int32 Budget = FMath::Max(512, 4 * Count);
    bool bImpossible = false;
    Out.Reserve(Count);
    const auto TryAt = [&](FVector2D Anchor)
    {
        --Budget;
        FVector2D Forward = Facing;
        if (Forward.IsNearlyZero())
            Forward = FVector2D::DistSquared(Anchor, Goal) > Pitch * Pitch
                ? (Goal - Anchor).GetSafeNormal() : FVector2D(1., 0.);
        const FVector2D Right(-Forward.Y, Forward.X);
        const auto Position = [&](FVector2D Offset) { return Anchor + Forward * Offset.X + Right * Offset.Y; };

        FBox2D Footprint(ForceInit);
        for (int32 Corner : Hull) Footprint += Position(Ends[Corner]);
        if (!Box.IsInsideOrOn(Footprint.Min) || !Box.IsInsideOrOn(Footprint.Max))
        {
            const FVector2D Span = Footprint.GetSize();
            bImpossible = !Facing.IsNearlyZero() && (Span.X > BoxSize.X || Span.Y > BoxSize.Y);
            return false;
        }
        const FQuat Rotation = FVector(Forward, 0.).Rotation().Quaternion();
        Out.Reset();
        for (const FVector2D& Slot : Layout)
        {
            FVector P(Position(Slot), 0.);
            if (--Budget < 0 || !Project(P)) return false;
            Out.Emplace(Rotation, P, Scale);
        }
        return true;
    };
    if (TryAt(Center)) return true;

    // Search nearby translations on the prepared cell scale. Bound the total
    // work for unsuccessful layouts before resuming the ordinary free-site sampler.
    const FVector Extent = Bounds.GetExtent();
    const int32 Rings = FMath::CeilToInt(FMath::Min(double(Budget), FMath::Max(Extent.X, Extent.Y) / CellSize));
    for (int32 Ring = 1; Ring <= Rings && Budget > 0 && !bImpossible; ++Ring)
    {
        for (int32 K = -Ring; K < Ring && Budget > 0 && !bImpossible; ++K)
        {
            for (const FIntPoint P : {FIntPoint(Ring,K), FIntPoint(-K,Ring), FIntPoint(-Ring,-K), FIntPoint(K,-Ring)})
            {
                const FVector2D Shift(P.X * CellSize, P.Y * CellSize);
                if (FMath::Abs(Shift.X) > Extent.X || FMath::Abs(Shift.Y) > Extent.Y) { --Budget; continue; }
                if (TryAt(Center + Shift)) return true;
                if (Budget <= 0 || bImpossible) break;
            }
        }
    }
    Out.Reset();
    return false;
}
}
