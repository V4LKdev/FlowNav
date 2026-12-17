#include "FlowNavigationPassage.h"

#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationSurface.h"

namespace UE::FlowNavigation::Crowd::Passage
{
double CellSize(const FOrcaAgent& A)
{
    return A.ChunkRead ? A.ChunkRead->GetCellSizeCm() : A.Field ? A.Field->GetDomain()->CellSizeCm : 0.;
}
bool GridCenter(const FOrcaAgent& A, FVector2D P, FVector2D& Out)
{
    if (A.ChunkRead) return A.ChunkRead->GetFormationCellCenter(FVector(P, A.Start.Z), Out);
    if (!A.Field) return false;
    const auto& D = *A.Field->GetDomain();
    const int32 Cell = Surface::CellAt(D, FVector(P, A.Start.Z));
    if (Cell == INDEX_NONE) return false;
    Out = FVector2D(D.OriginCm) + D.CellSizeCm * FVector2D(Cell%D.Width + .5, Cell/D.Width + .5);
    return true;
}
bool ClearSegment(const FOrcaAgent& A, FVector2D From, FVector2D To)
{
    const FVector P(From, A.Start.Z), Q(To, A.Start.Z);
    return (A.ChunkRead ? A.ChunkRead->TestFormationCorridor(P,Q) : A.Field ? A.Field->TestFormationCorridor(P,Q)
        : EFlowFormationCorridor::Unknown)==EFlowFormationCorridor::Clear;
}

namespace
{
using ECell = EFlowFormationCorridor;
ECell CellAt(const FOrcaAgent& A, FVector2D P)
{
    if (A.ChunkRead) return A.ChunkRead->GetTraversalCell(FVector(P, A.Start.Z));
    const int32 I = Surface::CellAt(*A.Field->GetDomain(), FVector(P, A.Start.Z));
    if (I == INDEX_NONE) return ECell::Unknown;
    return A.Field->IsCellBlocked(I) ? ECell::Closed : ECell::Clear;
}
// The domain already excludes wall clearance for a profile-sized disc. Two
// centres still need their radii summed in freely traversable lateral space.
ECell CrossSection(const FOrcaAgent& A, FVector2D P, FVector2D Side, double Required, double Cell, FVector2D& Center, double& Width)
{
    double Extents[2];
    bool bUnknown=false;
    for (int32 I=0; I<2; ++I)
    {
        const FVector2D Dir = I == 0 ? Side : -Side;
        const double Limit=Required+.1;
        double Low=0., High=FMath::Min(Cell,Limit);
        ECell Edge=CellAt(A,P+Dir*High);
        while (Edge==ECell::Clear && High<Limit)
        {
            Low=High;
            High=FMath::Min(Limit,High+.5*Cell);
            Edge=CellAt(A,P+Dir*High);
        }
        if (Edge==ECell::Clear) return ECell::Clear;
        if (Edge==ECell::Unknown) bUnknown=true;
        for (int32 Step=0; Step<8; ++Step)
        {
            const double M=(Low+High)*.5;
            const auto State=CellAt(A,P+Dir*M);
            if (State==ECell::Clear) Low=M; else High=M;
        }
        Extents[I]=(Low+High)*.5;
    }
    Width=Extents[0]+Extents[1];
    Center=P+Side*(.5*(Extents[0]-Extents[1]));
    if (Width > Required + (Required+.1)/256.) return ECell::Clear;
    return bUnknown ? ECell::Unknown : ECell::Closed;
}

bool Measure(const FOrcaAgent& A, FVector2D P, FVector2D Axis, double Required, double Cell, FChannel& Out)
{
    const FVector2D Side(-Axis.Y,Axis.X);
    FVector2D Mid;
    double Width;
    if (CrossSection(A,P,Side,Required,Cell,Mid,Width)!=ECell::Closed) return false;
    FVector2D Mouths[2];
    for (int32 End=0; End<2; ++End)
    {
        FVector2D Last=Mid;
        const FVector2D Direction=End==0 ? Axis : -Axis;
        bool bOpenBank=false;
        // A missing bank cannot establish independent entry and exit. Stop at
        // the pinned corridor query horizon without claiming exclusivity.
        for (int32 I=0; I<32; ++I)
        {
            const FVector2D Next=Last+Direction*Cell;
            if (CellAt(A,Next)!=ECell::Clear || !ClearSegment(A,Last,Next)) return false;
            FVector2D Center;
            double W;
            const auto WidthState=CrossSection(A,Next,Side,Required,Cell,Center,W);
            if (WidthState==ECell::Unknown) return false;
            if (WidthState==ECell::Clear)
            {
                Mouths[End]=(Last+Next)*.5;
                bOpenBank=true;
                break;
            }
            Width=FMath::Min(Width,W);
            Last=Center;
        }
        if (!bOpenBank) return false;
    }
    const FVector2D Span=Mouths[0]-Mouths[1];
    const double Length=Span.Size();
    if (Length < Cell*.9 || !ClearSegment(A,Mouths[0],Mouths[1])) return false;
    Out.Center=.5*(Mouths[0]+Mouths[1]);
    Out.Axis=Span/Length;
    if (Out.Axis.X < -.001 || (FMath::Abs(Out.Axis.X)<=.001 && Out.Axis.Y<0.)) Out.Axis*=-1.;
    Out.HalfLength=.5*Length;
    Out.CenterWidth=Width;
    Out.Cell=Cell;
    return true;
}
}
bool StillExclusive(const FOrcaAgent& A, const FChannel& Geometry,double CombinedRadius)
{
    FChannel Current;
    return Measure(A,Geometry.Center,Geometry.Axis,CombinedRadius,CellSize(A),Current) &&
        FVector2D::DistSquared(Current.Center,Geometry.Center)<FMath::Square(.25*Geometry.Cell) &&
        FMath::Abs(Current.HalfLength-Geometry.HalfLength)<.5*Geometry.Cell;
}

bool FindChannel(const FOrcaAgent& A, double OtherRadius, FChannel& Out)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowPassage_ProbeCapacity);
    const double Cell=CellSize(A), Required=A.Radius+OtherRadius;
    if (Cell<=0. || Required<=0.) return false;
    FVector2D P(A.Start), Heading=A.FieldVelocity.GetSafeNormal();
    if (Heading.IsNearlyZero()) return false;
    const double Reach=FMath::Min(32.*Cell,FMath::Max(6.*Cell,A.MaxSpeed+2.*Required));
    const double Step=FMath::Max(Cell,Reach/24.);
    for (double Distance=0.; Distance<=Reach; Distance+=Step)
    {
        FVector2D Center;
        if (!GridCenter(A,P,Center) || CellAt(A,Center)!=ECell::Clear) return false;
        const FVector2D Axis = FMath::Abs(Heading.X)>=FMath::Abs(Heading.Y) ? FVector2D(1.,0.) : FVector2D(0.,1.);
        if (Measure(A,Center,Axis,Required,Cell,Out)) return true;
        if (FMath::Abs(Heading | Axis)<.94 && Measure(A,Center,Heading,Required,Cell,Out)) return true;
        const FVector Point(P,A.Start.Z);
        const auto Sample=A.ChunkRead ? A.ChunkRead->SampleTerrainBaseline(Point) : A.Field->SampleTerrainBaseline(Point);
        if (Sample.bHasTravelTime && !FVector2D(Sample.Direction).IsNearlyZero()) Heading=FVector2D(Sample.Direction).GetSafeNormal();
        P+=Heading*Step;
    }
    return false;
}
}
