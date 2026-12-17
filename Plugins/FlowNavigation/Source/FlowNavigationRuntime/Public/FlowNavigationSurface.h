#pragma once

#include "FlowNavigationDomain.h"
#include "FlowNavigationFieldSnapshot.h"

namespace UE::FlowNavigation::Surface
{
inline int32 CellAt(const FFlowNavigationPreparedDomain& D, const FVector& P)
{
    const double X = FMath::FloorToDouble((P.X-D.OriginCm.X)/D.CellSizeCm);
    const double Y = FMath::FloorToDouble((P.Y-D.OriginCm.Y)/D.CellSizeCm);
    return FMath::IsFinite(X) && FMath::IsFinite(Y) && X >= 0 && Y >= 0 && X < D.Width && Y < D.Height
        ? int32(Y)*D.Width+int32(X) : INDEX_NONE;
}
inline double HeightAt(const FFlowNavigationPreparedDomain& D, const FVector& P, int32 Cell)
{
    const double U = FMath::Clamp((P.X-D.OriginCm.X)/D.CellSizeCm-Cell%D.Width, 0., 1.);
    const double V = FMath::Clamp((P.Y-D.OriginCm.Y)/D.CellSizeCm-Cell/D.Width, 0., 1.);
    const double* H = D.CornerHeightsCm.GetData()+4*Cell;
    return D.OriginCm.Z+FMath::Lerp(FMath::Lerp(H[0],H[1],U),FMath::Lerp(H[3],H[2],U),V);
}
inline FVector CellCenter(const FFlowNavigationPreparedDomain& D, int32 Cell)
{
    return D.OriginCm+FVector((Cell%D.Width+.5)*D.CellSizeCm,(Cell/D.Width+.5)*D.CellSizeCm,0);
}
// A movement substep spans at most a quarter cell. Its XY bounding rectangle
// covers at most four prepared squares, including diagonal side cells. Requiring
// every square to be profile-certified free is conservative and prevents cuts.
inline bool StepIsClear(const FFlowNavigationPreparedDomain& D, const FVector& A, const FVector& B,
    const FFlowNavigationFieldSnapshot* Field = nullptr)
{
    if (FMath::Max(FMath::Abs(B.X-A.X),FMath::Abs(B.Y-A.Y)) > D.CellSizeCm*.250001) return false;
    const int32 C0 = CellAt(D,A), C1 = CellAt(D,B);
    if (C0 == INDEX_NONE || C1 == INDEX_NONE) return false;
    const int32 X0 = FMath::Min(C0%D.Width,C1%D.Width), X1 = FMath::Max(C0%D.Width,C1%D.Width);
    const int32 Y0 = FMath::Min(C0/D.Width,C1/D.Width), Y1 = FMath::Max(C0/D.Width,C1/D.Width);
    for (int32 Y=Y0;Y<=Y1;++Y)
        for (int32 X=X0;X<=X1;++X)
        {
            const int32 Cell = Y * D.Width + X;
            if (D.Blocked[Cell] || (Field && Field->IsCellBlocked(Cell))) return false;
        }
    return true;
}
}
