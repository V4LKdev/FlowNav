#include "FlowNavigationPassage.h"

#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFieldSnapshot.h"

namespace UE::FlowNavigation::Crowd::Passage
{
FVector2D FPassagePotential::Position(int32 I) const
{
    return Origin+Channel.Cell*FVector2D(I%Side, I/Side);
}
int32 FPassagePotential::Index(FVector2D P) const
{
    const FVector2D L=(P-Origin)/Channel.Cell;
    if (L.X<-.5 || L.Y<-.5 || L.X>=Side-.5 || L.Y>=Side-.5) return INDEX_NONE;
    return FMath::RoundToInt(L.Y)*Side+FMath::RoundToInt(L.X);
}
bool FPassagePotential::Edge(const FOrcaAgent& A, FVector2D From, FVector2D To) const
{
    const double L=Channel.Along(From), R=Channel.Along(To);
    if (FMath::Min(L,R)<=0. && FMath::Max(L,R)>=0.)
    {
        const double T=FMath::IsNearlyEqual(L,R) ? .5 : L/(L-R);
        if (FMath::Abs(Channel.Across(FMath::Lerp(From,To,T)))<=.5*(Channel.CenterWidth+Channel.Cell)) return false;
    }
    // This local comparison prices ordinary ground by distance. Stamped costs
    // still belong to the owning field and are never silently underpriced.
    const FVector P(From,A.Start.Z), Q(To,A.Start.Z);
    const auto Result=A.ChunkRead ? A.ChunkRead->TestFormationCorridor(P,Q,true) : A.Field->TestFormationCorridor(P,Q,true);
    return Result==EFlowFormationCorridor::Clear;
}
bool FPassagePotential::Begin(const FOrcaAgent& A, const FChannel& Throat, int32 Direction)
{
    Channel=Throat;
    FVector2D Center;
    if (!GridCenter(A,Channel.Center,Center)) return false;
    Origin=Center-FVector2D(Side/2,Side/2)*Channel.Cell;
    const FVector2D Exit=Channel.Center+Direction*Channel.Axis*(Channel.HalfLength+FMath::Max(2.*A.Radius,2.*Channel.Cell));
    if (!GridCenter(A,Exit,Rejoin) || !ClearSegment(A,Exit,Rejoin)) return false;
    const int32 Target=Index(Rejoin);
    if (Target==INDEX_NONE) return false;
    Nodes.Init({MAX_flt,-1,-1},Count);
    Heap.Reset(Count);
    Nodes[Target]={0.f,int16(Target),0};
    Heap.Add(int16(Target));
    return true;
}
void FPassagePotential::SwapHeap(int32 A, int32 B)
{
    Heap.Swap(A,B);
    Nodes[Heap[A]].HeapIndex=int16(A);
    Nodes[Heap[B]].HeapIndex=int16(B);
}
void FPassagePotential::Promote(int16 I)
{
    int32 At=Nodes[I].HeapIndex;
    if (At==INDEX_NONE) { At=Heap.Add(I); Nodes[I].HeapIndex=int16(At); }
    while (At>0)
    {
        const int32 Parent=(At-1)/2;
        if (Nodes[Heap[Parent]].Cost<=Nodes[I].Cost) break;
        SwapHeap(Parent,At);
        At=Parent;
    }
}
int16 FPassagePotential::Pop()
{
    const int16 I=Heap[0];
    SwapHeap(0,Heap.Num()-1);
    Heap.Pop(EAllowShrinking::No);
    Nodes[I].HeapIndex=-2;
    int32 At=0;
    while (2*At+1<Heap.Num())
    {
        int32 Child=2*At+1;
        if (Child+1<Heap.Num() && Nodes[Heap[Child+1]].Cost<Nodes[Heap[Child]].Cost) ++Child;
        if (Nodes[Heap[At]].Cost<=Nodes[Heap[Child]].Cost) break;
        SwapHeap(At,Child);
        At=Child;
    }
    return I;
}
void FPassagePotential::Expand(const FOrcaAgent& A, int32& FrameWork)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowPassage_IntegrateNearby);
    static constexpr int32 Steps[8][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    int32 Limit=FMath::Min(48,FrameWork);
    while (Limit-->0 && Heap.Num())
    {
        --FrameWork;
        const int32 I=Pop();
        const FVector2D P=Position(I);
        for (const auto& Step : Steps)
        {
            const int32 X=I%Side+Step[0],Y=I/Side+Step[1];
            if (X<0 || Y<0 || X>=Side || Y>=Side) continue;
            const int32 J=Y*Side+X;
            const float Candidate=Nodes[I].Cost+float(Channel.Cell*(Step[0]&&Step[1] ? FMath::Sqrt(2.) : 1.));
            if (Nodes[J].HeapIndex==-2 || Candidate>=Nodes[J].Cost || !Edge(A,Position(J),P)) continue;
            Nodes[J].Cost=Candidate;
            Nodes[J].Next=int16(I);
            Promote(int16(J));
        }
    }
}
bool FPassagePotential::Sample(const FOrcaAgent& A, FVector2D& OutHeading, double& Distance) const
{
    const FVector2D P(A.Start);
    const int32 I=Index(P);
    if (!Nodes.IsValidIndex(I) || Nodes[I].HeapIndex!=-2) return false;
    int32 Next=Nodes[I].Next;
    if (!Edge(A,P,Position(Next))) Next=I;
    // A short visible downhill chord removes lattice-corner steering.
    for (int32 J=0; J<6; ++J)
    {
        const int32 Candidate=Nodes[Next].Next;
        if (Candidate==Next || !Edge(A,P,Position(Candidate))) break;
        Next=Candidate;
    }
    const FVector2D Offset=Position(Next)-P;
    Distance=Offset.Size()+Nodes[Next].Cost;
    OutHeading=Offset.GetSafeNormal();
    return !OutHeading.IsNearlyZero();
}
}
