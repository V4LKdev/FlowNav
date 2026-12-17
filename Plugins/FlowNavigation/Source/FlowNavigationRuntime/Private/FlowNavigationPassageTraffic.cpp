#include "FlowNavigationPassage.h"
#include "FlowNavigationOrcaMargin.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationRequestSubsystem.h"

namespace UE::FlowNavigation::Crowd
{
namespace
{
using namespace Passage;
struct FChannelTraffic
{
    FChannel Geometry;
    FFlowNavigationRequestHandle SourceRequest;
    uint64 SourceBinding=0;
    double CertifiedRadii=0.;
    TSet<uint64> Admitted;
    TSet<uint64> FollowingAlternative;
    TUniquePtr<FPassagePotential> Alternative;
    FFlowNavigationRequestHandle AlternativeRequest;
    FVector AlternativeDestination = FVector::ZeroVector;
    uint64 AlternativeBinding = 0;
    int32 Direction = 0, AlternativeDirection = 0;
    bool bSawOccupant = false, bTakingAlternative = false, bSearched = false;
    double Idle = 0.;
};
bool Travelling(const FOrcaAgent& A)
{
    return (A.ChunkRead || A.Field) && A.MaxSpeed>0. && !A.bTrafficControlled && !A.BrakingTerrain &&
        !A.FieldVelocity.IsNearlyZero() && (!A.Formation || (!A.Formation->Order->bStopped && !A.Formation->bTerminal));
}
int32 Sense(const FOrcaAgent& A, const FChannel& G)
{
    if (!Travelling(A)) return 0;
    const FVector2D P(A.Start);
    const double At=G.Along(P), Goal=G.Along(FVector2D(A.Destination));
    const int32 Dir=Goal>=At ? 1 : -1;
    const double ToEntry=-Dir*At-G.HalfLength;
    if (Dir*Goal < G.HalfLength || Dir*At>G.HalfLength+3.*A.Radius+A.MaxSpeed*BrakingSeconds || ToEntry>64.*G.Cell) return 0;
    if (FMath::Abs(G.Across(P)) > FMath::Max(0.,ToEntry)+3.*A.Radius+G.Cell) return 0;
    if (ToEntry>0.)
    {
        const auto Mouth=G.Center-Dir*G.Axis*G.HalfLength;
        const auto Heading=A.FieldVelocity.GetSafeNormal();
        const auto To=Mouth-P;
        const double Along=FMath::Max(0.,To|Heading);
        if ((To-Along*Heading).Size()>3.*A.Radius+G.Cell) return 0;
    }
    return (A.FieldVelocity | G.Axis)*Dir >= -.05*A.MaxSpeed ? Dir : 0;
}
uint64 Binding(const FOrcaAgent& A)
{
    return A.ChunkRead ? A.ChunkRead->GetBindingGeneration() : uint64(A.Field->GetRevision());
}
void Report(const FOrcaAgent& A, const FChannel& G, EFlowFormationTravel State)
{
    if (!A.Formation) return;
    FFlowFormationTravelInfo Info;
    Info.State=State;
    Info.Files=1;
    Info.bHasPassage=true;
    Info.PassageLeft=G.Center-.5*G.CenterWidth*G.Lateral();
    Info.PassageRight=G.Center+.5*G.CenterWidth*G.Lateral();
    A.Formation->Order->ObserveTravel(Info);
}
struct FApproach
{
    FOrcaAgent* Body;
    int32 Direction;
    double EntrySeconds;
    bool bInside;
    bool bBeforeEntry;
};
bool CanAdvanceInFile(const FApproach& E, const FChannel& G)
{
    const auto* File = E.Body->Formation;
    return !File || File->FileHeadwaySpeed > UE_SMALL_NUMBER
        || E.Direction * (G.Axis | File->FileHeadwayDirection) <= UE_SMALL_NUMBER;
}

int32 LocalFileLeader(TConstArrayView<FApproach> Approaches, int32 First, const FChannel& G)
{
    const auto& A = *Approaches[First].Body;
    if (!A.Formation || A.Formation->Columns != 1) return First;
    const int32 Direction = Approaches[First].Direction;
    const auto Axis = Direction * G.Axis;
    const auto Mouth = G.Center - Axis * G.HalfLength;
    const auto WithinBrakingDistance = [&](const FOrcaAgent& B)
    {
        return FVector2D::DistSquared(FVector2D(B.Start), Mouth) <= FMath::Square(B.MaxSpeed * BrakingSeconds + 2. * B.Radius);
    };
    if (!WithinBrakingDistance(A)) return First;

    // At one opening the terrain fields on opposite lips can point toward
    // each other. A visible, adjacent member of this file can still take
    // its place in front. Distant members and other orders remain independent.
    TArray<int32, TInlineAllocator<8>> Ahead;
    for (int32 I = 0; I < Approaches.Num(); ++I)
    {
        const auto& E = Approaches[I];
        const auto& B = *E.Body;
        if (!E.bBeforeEntry || E.Direction != Direction || !B.Formation || B.Formation->Order != A.Formation->Order) continue;
        if (((B.Formation->Terminal - A.Formation->Terminal) | Axis) > UE_SMALL_NUMBER && WithinBrakingDistance(B)) Ahead.Add(I);
    }
    Ahead.Sort([&](int32 Left, int32 Right)
    {
        return (Approaches[Left].Body->Formation->Terminal | Axis) < (Approaches[Right].Body->Formation->Terminal | Axis);
    });
    int32 Leader = First, Previous = First;
    for (int32 I : Ahead)
    {
        const auto& Prev = *Approaches[Previous].Body;
        const auto& Next = *Approaches[I].Body;
        if (FMath::Abs(Prev.Formation->Rank - Next.Formation->Rank) != 1
            || !ClearSegment(Prev, FVector2D(Prev.Start), FVector2D(Next.Start))) break;
        Previous = I;
        if (CanAdvanceInFile(Approaches[I], G)) Leader = I;
    }
    return Leader;
}

void EnterChannel(FOrcaAgent& A, const FChannel& G, int32 Direction, double EntryAllowance)
{
    const FVector2D P(A.Start), Axis=Direction*G.Axis;
    const double At=Direction*G.Along(P);
    const FVector2D Mouth=G.Center-Axis*G.HalfLength, Exit=G.Center+Axis*G.HalfLength;
    const double Apron=3.*A.Radius+A.MaxSpeed*BrakingSeconds;
    if (At>G.HalfLength+Apron || At<-G.HalfLength-A.MaxSpeed*2.-2.*A.Radius) return;
    // Transport remains a velocity through the egress apron. A point target
    // on its boundary can make the leading disc turn sideways and stop.
    if (At>=-G.HalfLength && At<=G.HalfLength+Apron)
    {
        const auto Centering=G.Lateral()*(-G.Across(P)/BrakingSeconds);
        const auto Along=(A.MaxSpeed*Axis+Centering).GetClampedToMaxSize(A.MaxSpeed);
        if (ClearSegment(A,P,P+Along.GetSafeNormal()*.5*G.Cell))
        {
            A.Preferred=Along;
            if (At<=G.HalfLength) Report(A,G,EFlowFormationTravel::InPassage);
            return;
        }
    }
    FVector2D Target=Exit;
    if (!ClearSegment(A,P,Target))
    {
        Target=Mouth+Axis*.5*G.Cell;
        if (!ClearSegment(A,P,Target))
        {
            // Against a rock face, the accessible approach is along the bank.
            Target=P-G.Lateral()*G.Across(P);
            if (!ClearSegment(A,P,Target)) { A.Preferred=A.FieldVelocity; return; }
        }
    }
    const FVector2D Heading=(Target-P).GetSafeNormal();
    if (Heading.IsNearlyZero()) { A.Preferred=A.FieldVelocity; return; }
    const double Speed=FMath::Clamp(EntryAllowance/BrakingSeconds,0.,A.MaxSpeed);
    A.Preferred=Heading*Speed;
    if (At>=-G.HalfLength) Report(A,G,EFlowFormationTravel::InPassage);
}
void OpenTurn(FChannelTraffic& T, int32 Direction, TConstArrayView<FApproach> Approaches,TConstArrayView<FOrcaAgent> Bodies)
{
    T.Direction=Direction;
    T.bSawOccupant=false;
    T.Admitted.Reset();
    // Close the admission cohort when opposite demand first appears. Later
    // arrivals cannot renew this turn indefinitely.
    TSet<FFlowNavigationRequestHandle> Entering;
    for (const auto& Entry : Approaches)
        if (Entry.Direction==Direction) Entering.Add(Entry.Body->GoalHandle);
    for (const auto& Body : Bodies)
        if (Entering.Contains(Body.GoalHandle) && Travelling(Body)) T.Admitted.Add(Body.BodyId);
    if (!T.bTakingAlternative)
    {
        T.Alternative.Reset();
        T.AlternativeDirection=0;
        T.bSearched=false;
    }
}
void StandClear(FOrcaAgent& A, const FChannel& G, int32 Direction, double OpposingRadius,double Release)
{
    const FVector2D P(A.Start);
    const FVector2D Forward=Direction*G.Axis, Side=G.Lateral();
    const double Ahead=-Direction*G.Along(P)-G.HalfLength;
    const double Separation=A.Radius+OpposingRadius+.5*G.Cell;
    const double BankDistance=A.Radius+OpposingRadius;
    // Only the exit apron needs to clear. Farther away, the native field and
    // same-direction avoidance continue to feed the bank.
    if (Ahead>BankDistance+Separation+A.MaxSpeed*BrakingSeconds) return;
    const double Across=G.Across(P);
    const double Sign=FMath::Abs(Across)>.05*G.Cell ? FMath::Sign(Across) : Direction;
    double Lateral=FMath::Max(0.,Separation-FMath::Abs(Across))*Sign;
    if (Lateral!=0. && !ClearSegment(A,P,P+Side*Lateral))
    {
        if (ClearSegment(A,P,P-Side*Sign*(Separation+FMath::Abs(Across)))) Lateral=-Sign*(Separation+FMath::Abs(Across));
        else Lateral=0.;
    }
    // Approach the bank over the observed discharge time. A distant waiter need
    // not stop as soon as the first disc enters. A disc already in the exit clears now.
    const double Advance=(Ahead-BankDistance)/(Ahead>=BankDistance ? FMath::Max(BrakingSeconds,Release) : BrakingSeconds);
    A.Preferred=(Forward*Advance+Side*(Lateral/BrakingSeconds)).GetClampedToMaxSize(A.MaxSpeed);
    Report(A,G,EFlowFormationTravel::WaitingForTraffic);
}
double BaseDistance(const FOrcaAgent& A, FVector2D P)
{
    const FVector Point(P,A.Start.Z);
    const auto S=A.ChunkRead ? A.ChunkRead->SampleTerrainBaseline(Point) : A.Field->SampleTerrainBaseline(Point);
    return S.bHasTravelTime && FMath::IsFinite(S.TravelTimeSeconds) ? 100.*S.TravelTimeSeconds : -1.;
}
void ClearBankSweep(TArrayView<FOrcaAgent> Bodies,const FOrcaAgent& First,const FChannel& G,int32 Dir,double Padding,bool bExiting)
{
    const FVector2D Start(First.Start), Entry=G.Center-Dir*G.Axis*(G.HalfLength-.5*G.Cell);
    // Measure the occupied sweep of the admitted disc. At the entrance it
    // joins the channel. At the exit it discharges into the waiting traffic.
    const auto Segment=First.Preferred.GetSafeNormal()*(bExiting ? First.Radius+First.Preferred.Size()*BrakingSeconds
        : FVector2D::Distance(Start,Entry)+G.Cell);
    if (Segment.SizeSquared()<.01) return;
    struct FDisc { FOrcaAgent* Body; double Along,Across,Offset=0.; };
    TArray<FDisc,TInlineAllocator<16>> Bank[2];
    bool Contested[2]={false,false};
    double LargestRadius=First.Radius;
    for (auto& A : Bodies)
    {
        if (&A==&First || !Travelling(A)) continue;
        if (bExiting ? Dir*G.Along(FVector2D(A.Destination))>=-G.HalfLength : A.GoalHandle!=First.GoalHandle) continue;
        const auto P=FVector2D(A.Start);
        const double Axial=Dir*G.Along(P);
        const double Reach=A.Radius+First.Radius+3.*Padding;
        const double StartAlong=Dir*G.Along(Start);
        const double EndAlong=bExiting ? StartAlong+Dir*(Segment|G.Axis)+Reach : -G.HalfLength+.1;
        if (Axial>EndAlong || Axial<StartAlong-Reach) continue;
        const auto Closest=Start+FMath::Clamp(((P-Start)|Segment)/Segment.SizeSquared(),0.,1.)*Segment;
        const double Signed=(P-Closest)|G.Lateral();
        const int32 S=int32(Signed>=0.);
        Bank[S].Add({&A,Axial,FMath::Abs(Signed)});
        LargestRadius=FMath::Max(LargestRadius,A.Radius);
        Contested[S]|=FVector2D::DistSquared(P,Closest)<Reach*Reach;
    }
    for (int32 S=0; S<2; ++S)
    {
        if (!Contested[S]) continue;
        auto& Queue=Bank[S];
        Queue.Sort([](const FDisc& A,const FDisc& B){return A.Across<B.Across;});
        const auto Side=S ? G.Lateral() : -G.Lateral();
        double LargestShift=0.;
        for (int32 I=0; I<Queue.Num(); ++I)
        {
            auto& Here=Queue[I];
            auto& A=*Here.Body;
            const FVector2D P(A.Start);
            // ORCA pads each disc. A further numerical margin leaves positive
            // clearance under finite precision during the approach to rest.
            const double Gap=A.Radius+First.Radius+3.*Padding;
            const auto GapSquared=[&](double Shift)
            {
                const auto Q=P+Side*Shift;
                const auto At=Start+FMath::Clamp(((Q-Start)|Segment)/Segment.SizeSquared(),0.,1.)*Segment;
                return FVector2D::DistSquared(Q,At);
            };
            double Need=0.;
            if (GapSquared(0.)<Gap*Gap)
            {
                double Low=0., High=2.*Gap;
                for (int32 J=0; J<8; ++J)
                {
                    const double M=.5*(Low+High);
                    if (GapSquared(M)<Gap*Gap) Low=M; else High=M;
                }
                Need=High;
            }
            // Propagate only the displacement that a touching disc actually
            // needs. Farther rows keep their own field and avoidance velocity.
            for (int32 J=I-1; J>=0; --J)
            {
                const auto& Prior=Queue[J];
                if (Here.Across-Prior.Across>2.*LargestRadius+LargestShift+FMath::Abs(Segment|Side)+3.*Padding) break;
                if (Prior.Offset<=.01) continue;
                const double PairGap=A.Radius+Prior.Body->Radius+3.*Padding, Axial=Here.Along-Prior.Along;
                if (FMath::Abs(Axial)>=PairGap) continue;
                const double Width=FMath::Sqrt(PairGap*PairGap-Axial*Axial);
                const double Lateral=(P-FVector2D(Prior.Body->Start))|Side;
                Need=FMath::Max(Need,Prior.Offset+Width-Lateral);
            }
            if (Need<=.01 || !ClearSegment(A,P,P+Side*Need)) continue;
            Here.Offset=Need;
            LargestShift=FMath::Max(LargestShift,Need);
            A.bUsingPassage=true;
            A.Preferred=Side*FMath::Min(A.MaxSpeed,Need/BrakingSeconds);
        }
    }
}
void UpdateAlternative(FChannelTraffic& T, FApproach& Front, double ReleaseSeconds, UFlowNavigationRequestSubsystem& Requests,int32& Work)
{
    auto& A=*Front.Body;
    if (T.Alternative && (T.AlternativeRequest!=A.GoalHandle || !T.AlternativeDestination.Equals(A.Destination,.01)
        || T.AlternativeBinding!=Binding(A))) { T.Alternative.Reset(); T.bTakingAlternative=false; T.bSearched=false; }
    if (!T.Alternative && !T.bSearched && !Front.bInside && ReleaseSeconds>FMath::Max(0.,Front.EntrySeconds)+T.Geometry.Cell/A.MaxSpeed)
    {
        T.bSearched=true;
        if (auto Lease=Requests.ReserveTrafficRoute(FPassagePotential::BudgetBytes))
        {
            auto Potential=MakeUnique<FPassagePotential>();
            Potential->Memory=MoveTemp(Lease);
            if (Potential->Begin(A,T.Geometry,Front.Direction))
            {
                T.Alternative=MoveTemp(Potential);
                T.AlternativeRequest=A.GoalHandle;
                T.AlternativeDestination=A.Destination;
                T.AlternativeBinding=Binding(A);
                T.AlternativeDirection=Front.Direction;
            }
        }
    }
    if (!T.Alternative || T.bTakingAlternative) return;
    T.Alternative->Expand(A,Work);
    FVector2D Heading;
    double Around;
    if (T.Alternative->Sample(A,Heading,Around))
    {
        const double Current=BaseDistance(A,FVector2D(A.Start)), After=BaseDistance(A,T.Alternative->Rejoin);
        const double Wait=FMath::Max(0.,ReleaseSeconds-FMath::Max(0.,Front.EntrySeconds));
        // One cell is the local integration's resolution of travel distance.
        if (Current>=0. && After>=0. && Around+After+T.Geometry.Cell < Current+Wait*A.MaxSpeed)
            T.bTakingAlternative=true;
        else T.Alternative.Reset();
    }
    else if (T.Alternative->IsFinished()) T.Alternative.Reset();
}
void ApplyChannel(FChannelTraffic& T, TArray<FOrcaAgent>& Agents, double Delta, UFlowNavigationRequestSubsystem& Requests,int32& Work,double Padding)
{
    const auto& G=T.Geometry;
    TArray<FApproach,TInlineAllocator<64>> Approaches;
    int32 Front[2]={INDEX_NONE,INDEX_NONE};
    double Largest[2]={0.,0.};
    for (auto& A : Agents)
    {
        const int32 Dir=Sense(A,G);
        if (!Dir) continue;
        const int32 Side=int32(Dir>0);
        const double X=Dir*G.Along(FVector2D(A.Start));
        const double Entry=(-G.HalfLength-X)/A.MaxSpeed;
        const double Across=FMath::Abs(G.Across(FVector2D(A.Start)));
        const bool bBeforeEntry=X < -G.HalfLength+.1 ||
            (X<0. && Across>.5*G.CenterWidth+.1);
        const int32 I=Approaches.Add({&A,Dir,Entry, FMath::Abs(X)<G.HalfLength+A.Radius
            && Across<=.5*G.CenterWidth+A.Radius,bBeforeEntry});
        if (Front[Side]==INDEX_NONE || Entry<Approaches[Front[Side]].EntrySeconds) Front[Side]=I;
        Largest[Side]=FMath::Max(Largest[Side],A.Radius);
    }
    const bool bOpposed=Front[0]!=INDEX_NONE && Front[1]!=INDEX_NONE && Largest[0]+Largest[1]+.1>=G.CenterWidth;
    if (Front[0]!=INDEX_NONE && Front[1]!=INDEX_NONE && !bOpposed) { T.Idle+=Delta; return; }
    if (!bOpposed && !T.bTakingAlternative)
    {
        T.Alternative.Reset();
        T.bSearched=false;
        T.Admitted.Reset();
        T.Direction=0;
        T.Idle=Approaches.IsEmpty() ? T.Idle+Delta : 0.;
        if (Approaches.IsEmpty()) return;
    }
    else T.Idle=0.;
    double Release=0.;
    if (bOpposed)
    {
        const auto& L=Approaches[Front[0]];
        const auto& R=Approaches[Front[1]];
        if (!T.Direction)
        {
            const bool bLeft=L.bInside!=R.bInside ? L.bInside :
                FMath::Abs(L.EntrySeconds-R.EntrySeconds)>Delta ? L.EntrySeconds<R.EntrySeconds : L.Body->BodyId<R.Body->BodyId;
            OpenTurn(T,bLeft ? -1 : 1,Approaches,Agents);
        }
        double NextEntry=DBL_MAX;
        bool bOccupied=false;
        for (const auto& E : Approaches)
            if (E.Direction==T.Direction && T.Admitted.Contains(E.Body->BodyId))
            {
                NextEntry=FMath::Min(NextEntry,E.EntrySeconds);
                bOccupied|=E.bInside;
            }
        T.bSawOccupant|=bOccupied;
        const auto& Opposing=Approaches[Front[T.Direction<0]];
        const double OpposingCrossing=(2.*G.HalfLength+2.*Opposing.Body->Radius)/Opposing.Body->MaxSpeed;
        if (!bOccupied && (NextEntry==DBL_MAX || (T.bSawOccupant && NextEntry>OpposingCrossing)))
            OpenTurn(T,-T.Direction,Approaches,Agents);
        for (const auto& E : Approaches)
            if (E.Direction==T.Direction && T.Admitted.Contains(E.Body->BodyId))
                Release=FMath::Max(Release,E.EntrySeconds+(2.*G.HalfLength+2.*E.Body->Radius)/E.Body->MaxSpeed);
        if (!T.bTakingAlternative)
        {
            UpdateAlternative(T,Approaches[Front[T.Direction<0]],Release,Requests,Work);
            if (T.bTakingAlternative) for (const auto& E : Approaches)
                if (E.Direction==T.AlternativeDirection && E.Body->GoalHandle==T.AlternativeRequest)
                    T.FollowingAlternative.Add(E.Body->BodyId);
        }
    }
    int32 AtEntrance[2]={INDEX_NONE,INDEX_NONE};
    double Closest[2]={DBL_MAX,DBL_MAX};
    bool HasDirect[2]={false,false};
    for (int32 I=0; I<Approaches.Num(); ++I)
    {
        const auto& E=Approaches[I];
        if (!E.bBeforeEntry || (bOpposed && (E.Direction!=T.Direction || !T.Admitted.Contains(E.Body->BodyId)))) continue;
        if (!CanAdvanceInFile(E,G)) continue;
        const int32 S=int32(E.Direction>0);
        const auto Entry=G.Center-E.Direction*G.Axis*(G.HalfLength-.5*G.Cell);
        const auto Position=FVector2D(E.Body->Start);
        const double Distance=FVector2D::Distance(Position,Entry);
        const bool bDirect=Distance<4.*E.Body->Radius+G.Cell && ClearSegment(*E.Body,Position,Entry);
        if ((bDirect && !HasDirect[S]) || (bDirect==HasDirect[S] && Distance<Closest[S]))
        { Closest[S]=Distance; AtEntrance[S]=I; HasDirect[S]=bDirect; }
    }
    bool FileTakingTurn[2] = {};
    for (int32 S=0; S<2; ++S) if (AtEntrance[S]!=INDEX_NONE)
    {
        const int32 Leader = LocalFileLeader(Approaches,AtEntrance[S],G);
        const auto& E = Approaches[Leader];
        if (Leader==AtEntrance[S] || (bOpposed && !T.Admitted.Contains(E.Body->BodyId))) continue;
        AtEntrance[S]=Leader;
        const auto Entry=G.Center-E.Direction*G.Axis*(G.HalfLength-.5*G.Cell);
        Closest[S]=FVector2D::Distance(FVector2D(E.Body->Start),Entry);
        FileTakingTurn[S]=true;
    }
    for (const auto& E : Approaches)
    {
        auto& A=*E.Body;
        A.bUsingPassage=true;
        if (bOpposed && (E.Direction!=T.Direction || !T.Admitted.Contains(A.BodyId)))
            StandClear(A,G,E.Direction,Largest[E.Direction<0],Release);
        else
        {
            double Allowance=DBL_MAX;
            const int32 S=int32(E.Direction>0);
            if (E.bBeforeEntry && AtEntrance[S]!=INDEX_NONE && Approaches[AtEntrance[S]].Body!=&A)
            {
                const auto& First=*Approaches[AtEntrance[S]].Body;
                const auto Entry=G.Center-E.Direction*G.Axis*(G.HalfLength-.5*G.Cell);
                const auto P=FVector2D(A.Start);
                const double Clearance=A.Radius+First.Radius+.1;
                Allowance=FVector2D::Distance(P,Entry)-Closest[S]-Clearance;
            }
            EnterChannel(A,G,E.Direction,Allowance);
            if (A.Formation && A.Formation->FileHeadwaySpeed<MAX_flt)
            {
                const FVector2D Axis=E.Direction*G.Axis;
                const double Alignment=Axis|A.Formation->FileHeadwayDirection;
                const double Excess=(A.Preferred|A.Formation->FileHeadwayDirection)-A.Formation->FileHeadwaySpeed;
                if (Excess>0. && Alignment>UE_SMALL_NUMBER)
                    A.Preferred-=Axis*FMath::Min(FMath::Max(0.,A.Preferred|Axis), Excess/Alignment);
            }
        }
    }
    for (int32 S=0; S<2; ++S) if (HasDirect[S] || FileTakingTurn[S])
    {
        const auto& E=Approaches[AtEntrance[S]];
        ClearBankSweep(Agents,*E.Body,G,E.Direction,Padding,false);
    }
    if (bOpposed)
    {
        const FOrcaAgent* Discharging=nullptr;
        double Furthest=-DBL_MAX;
        for (const auto& E : Approaches)
        {
            const auto& A=*E.Body;
            const double Progress=T.Direction*G.Along(FVector2D(A.Start));
            if (E.Direction==T.Direction && T.Admitted.Contains(A.BodyId) && Progress>=G.HalfLength-A.Radius
                && Progress>Furthest && (A.Preferred|G.Axis)*T.Direction>0.)
            { Furthest=Progress; Discharging=&A; }
        }
        if (Discharging) ClearBankSweep(Agents,*Discharging,G,T.Direction,Padding,true);
    }
    if (T.bTakingAlternative)
    {
        bool bHasAlternateUser=false;
        const FOrcaAgent* Guide=nullptr;
        for (auto& A : Agents)
        {
            if (!T.FollowingAlternative.Contains(A.BodyId) || !Travelling(A) || A.GoalHandle!=T.AlternativeRequest
                || !T.AlternativeDestination.Equals(A.Destination,.01) || Binding(A)!=T.AlternativeBinding
                || T.AlternativeDirection*G.Along(FVector2D(A.Start))>G.HalfLength+A.Radius) continue;
            bHasAlternateUser=true;
            Guide=&A;
            FVector2D Heading;
            double Distance;
            if (!T.Alternative->Sample(A,Heading,Distance)) continue;
            A.bUsingPassage=true;
            A.Preferred=Heading*A.MaxSpeed;
            Report(A,G,EFlowFormationTravel::TakingAlternateRoute);
        }
        if (Guide) T.Alternative->Expand(*Guide,Work);
        if (!bHasAlternateUser) { T.bTakingAlternative=false; T.FollowingAlternative.Reset(); T.Alternative.Reset(); }
    }
}
}

struct FPassageTraffic
{
    TArray<FChannelTraffic> Channels;
    double UntilProbe = 0.;
    int32 StreamCursor = 0;
    int32 ChannelCursor = 0;
};

void FFormationSteering::ApplyPassageTraffic(FGuid Domain, TArray<FOrcaAgent>& Agents, double Delta, UFlowNavigationRequestSubsystem& Requests)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_PassageTraffic);
    if (Agents.Num()<2) return;
    const FOrcaAgent* First=nullptr;
    bool bHasPeers=false;
    for (const auto& A : Agents) if (Travelling(A))
    {
        if (First && First->GoalHandle!=A.GoalHandle) { bHasPeers=true; break; }
        First=&A;
    }
    if (!bHasPeers && !PassageDomains.Contains(Domain)) return;
    ObservedPassageDomains.Add(Domain);
    auto& Stored=PassageDomains.FindOrAdd(Domain);
    if (!Stored) Stored=MakeShared<FPassageTraffic>();
    auto& Scene=*Stored;
    Scene.UntilProbe-=Delta;
    if (Scene.UntilProbe<=0. && bHasPeers)
    {
        Scene.UntilProbe=.125;
        // A geometry change or newly bound request must re-certify the banks.
        // Ordinary traffic-cost publications preserve their terrain binding.
        Scene.Channels.RemoveAll([&](FChannelTraffic& T)
        {
            const auto* Same=Agents.FindByPredicate([&](const auto& A){return Travelling(A) && A.GoalHandle==T.SourceRequest;});
            const auto* A=Same ? Same : Agents.FindByPredicate([&](const auto& B){return Sense(B,T.Geometry)!=0;});
            if (!A || (Same && Binding(*A)==T.SourceBinding)) return false;
            if (!Passage::StillExclusive(*A,T.Geometry,T.CertifiedRadii)) return true;
            T.SourceRequest=A->GoalHandle;
            T.SourceBinding=Binding(*A);
            return false;
        });
        // Broad phase uses independent orders and their nearest physical
        // approach. A rotating body also probes disjoint pieces of a stream.
        TArray<const FOrcaAgent*,TInlineAllocator<8>> Fronts;
        TMap<FFlowNavigationRequestHandle,int32> OrderIndex;
        for (const auto& A : Agents) if (Travelling(A))
        {
            int32* Found=OrderIndex.Find(A.GoalHandle);
            if (!Found) { OrderIndex.Add(A.GoalHandle,Fronts.Add(&A)); continue; }
            const auto* Old=Fronts[*Found];
            if (FVector::DistSquaredXY(A.Start,A.Destination)<FVector::DistSquaredXY(Old->Start,Old->Destination)) Fronts[*Found]=&A;
        }
        const int32 N=Fronts.Num();
        if (N>1)
        {
            const int32 Cursor=Scene.StreamCursor;
            Scene.StreamCursor=(Scene.StreamCursor+1)%FMath::Max(Agents.Num(),N);
            for (int32 I=0; I<=FMath::Min(4,N); ++I)
            {
                const auto& A=I==0 ? Agents[Cursor%Agents.Num()] : *Fronts[(Cursor+I-1)%N];
                if (!Travelling(A)) continue;
                const double Cell=Passage::CellSize(A);
                const double Range=FMath::Min(64.*Cell,2.*A.MaxSpeed+8.*A.Radius+8.*Cell);
                const auto* Opposing=Fronts.FindByPredicate([&](const FOrcaAgent* B)
                {
                    return B->GoalHandle!=A.GoalHandle && (A.FieldVelocity | B->FieldVelocity)<0. &&
                        FVector::DistSquaredXY(A.Start,B->Start)<=FMath::Square(Range);
                });
                if (!Opposing) continue;
                if (Scene.Channels.ContainsByPredicate([&](const FChannelTraffic& T){return Sense(A,T.Geometry)!=0;})) continue;
                Passage::FChannel New;
                if (!Passage::FindChannel(A,(*Opposing)->Radius,New)) continue;
                if (Scene.Channels.ContainsByPredicate([&](const FChannelTraffic& T)
                    {return FVector2D::DistSquared(T.Geometry.Center,New.Center)<=FMath::Square(New.Cell);})) continue;
                auto& Record=Scene.Channels.AddDefaulted_GetRef();
                Record.Geometry=New;
                Record.SourceRequest=A.GoalHandle;
                Record.SourceBinding=Binding(A);
                Record.CertifiedRadii=A.Radius+(*Opposing)->Radius;
            }
        }
    }
    const int32 Count=Scene.Channels.Num();
    double Span=0.;
    if (Count) for (const auto& A : Agents)
    {
        const FVector2D Local=FVector2D(A.Start-Agents[0].Start);
        Span=FMath::Max3(Span,FMath::Abs(Local.X),FMath::Abs(Local.Y));
    }
    for (int32 I=0; I<Count; ++I)
        ApplyChannel(Scene.Channels[(I+Scene.ChannelCursor)%Count],Agents,Delta,Requests,PassageSearchWork,OrcaContactMargin(Span));
    if (Count) Scene.ChannelCursor=(Scene.ChannelCursor+1)%Count;
    Scene.Channels.RemoveAll([](const FChannelTraffic& T){ return T.Idle>.5; });
    if (!bHasPeers && Scene.Channels.IsEmpty()) PassageDomains.Remove(Domain);
}
}
