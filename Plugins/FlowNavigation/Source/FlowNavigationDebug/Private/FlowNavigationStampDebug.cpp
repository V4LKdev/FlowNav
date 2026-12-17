#include "FlowNavigationStampDebug.h"

namespace
{
bool ClipAxis(double Origin, double Delta, double Extent, double& First, double& Last)
{
    if (Delta == 0) return Origin >= 0 && Origin <= Extent;
    const double A = -Origin / Delta, B = (Extent - Origin) / Delta;
    First = FMath::Max(First, FMath::Min(A, B));
    Last = FMath::Min(Last, FMath::Max(A, B));
    return First < Last;
}

double SurfaceZ(const FFlowNavigationDebugSnapshot& Packet, const FVector& P, double Spacing)
{
    using UE::FlowNavigation::OverlayMeshSide;
    const int32 X = FMath::Clamp(FMath::FloorToInt(P.X / Spacing), 0, Packet.Width - 1);
    const int32 Y = FMath::Clamp(FMath::FloorToInt(P.Y / Spacing), 0, Packet.Height - 1);
    const int32 BlockX = X / OverlayMeshSide, BlockY = Y / OverlayMeshSide;
    const int32 BlocksWide = FMath::DivideAndRoundUp(Packet.Width, OverlayMeshSide);
    const auto& Mesh = Packet.Meshes[BlockY * BlocksWide + BlockX];
    const int32 Width = FMath::Min(OverlayMeshSide, Packet.Width - BlockX * OverlayMeshSide);
    const int32 First = 4 * ((Y % OverlayMeshSide) * Width + X % OverlayMeshSide);
    const auto* V = Mesh.Vertices.GetData() + First;
    const double U = FMath::Clamp(P.X / Spacing - X, 0., 1.);
    const double W = FMath::Clamp(P.Y / Spacing - Y, 0., 1.);
    // Match the rendered A-C diagonal. Bilinear interpolation would lift or
    // bury an outline on nonplanar cells.
    return U >= W ? (1-U)*V[0].Z + (U-W)*V[1].Z + W*V[2].Z
                  : (1-W)*V[0].Z + U*V[2].Z + (W-U)*V[3].Z;
}
}

TArray<FFlowNavigationDebugOutline> BuildStampOutlines(const FFlowNavigationDebugSnapshot& Packet,
    const FVector& Origin, const FGuid& Domain, TConstArrayView<FFlowNavigationInfluenceView> Views, bool bDraft)
{
    TArray<FFlowNavigationDebugOutline> Out;
    // Terrain packets use the regular 32-cell mesh blocks from MakeDomainSnapshot.
    if (Packet.Meshes.IsEmpty() || Packet.Meshes[0].Vertices.Num() < 4) return Out;
    const double Spacing = Packet.Meshes[0].Vertices[1].X;
    if (Spacing <= 0) return Out;
    const auto Drape = [&](FVector P)
    {
        P.Z = SurfaceZ(Packet, P, Spacing) + (bDraft ? 15. : 12.);
        return P;
    };
    for (const auto& Stamp : Views)
    {
        if (Stamp.DomainGuid != Domain || !Stamp.bEnabled || Stamp.Corners.Num() != 4) continue;
        FFlowNavigationDebugOutline Outline;
        Outline.Color = bDraft ? FLinearColor(.05f, .85f, 1.f) : Stamp.bExclusion ? FLinearColor(1, .09f, .05f) : FLinearColor(1, .63f, .09f);
        for (int32 Edge = 0; Edge < 4; ++Edge)
        {
            const FVector Start = Stamp.Corners[Edge] - Origin;
            const FVector End = Stamp.Corners[(Edge + 1) % 4] - Origin;
            const FVector Delta = End - Start;
            double First = 0, Last = 1;
            if (!ClipAxis(Start.X, Delta.X, Packet.Width * Spacing, First, Last)
                || !ClipAxis(Start.Y, Delta.Y, Packet.Height * Spacing, First, Last)) continue;
            const double TotalLength = Delta.Size2D();
            if (TotalLength <= UE_DOUBLE_SMALL_NUMBER) continue;
            const auto Stroke = [&](double From, double To)
            {
                const int32 Steps = int32(FMath::Clamp(FMath::CeilToDouble(TotalLength * (To - From) / Spacing * 2.), 1., 192.));
                FVector A = Drape(Start + Delta * From);
                for (int32 I = 1; I <= Steps; ++I)
                {
                    const FVector B = Drape(Start + Delta * FMath::Lerp(From, To, double(I) / Steps));
                    Outline.Points.Add(A);
                    Outline.Points.Add(B);
                    A = B;
                }
            };
            if (!bDraft) { Stroke(First, Last); continue; }
            // Anchor the pattern at the authored corner so clipped tile edges
            // retain the same dash phase. Bound the work for oversized stamps.
            const double Period = FMath::Max(1.5 * Spacing / TotalLength, 1. / 128.);
            for (int32 I = FMath::FloorToInt(First / Period); I * Period < Last; ++I)
            {
                const double From = FMath::Max(First, I * Period);
                const double To = FMath::Min(Last, (I + .58) * Period);
                if (From < To) Stroke(From, To);
            }
        }
        if (!Outline.Points.IsEmpty()) Out.Add(MoveTemp(Outline));
    }
    return Out;
}
