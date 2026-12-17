#include "FlowNavigationOccupiedApproach.h"

#include "FlowNavigationPassage.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

namespace UE::FlowNavigation::Crowd
{
namespace
{
struct FArc { double Low,High; };
double TimeToContact(const FOrcaAgent& A,const FOrcaAgent& B,FVector2D Candidate,double Padding)
{
    const FVector2D Offset(B.Start-A.Start), Relative=Candidate-B.Velocity;
    const double Closing=Offset|Relative;
    if (Closing<=0.) return OrcaTimeHorizon;
    const double Radius=A.Radius+B.Radius+2.*Padding;
    const double Gap=FMath::Max(0.,Offset.SizeSquared()-Radius*Radius);
    const double Discriminant=Closing*Closing-Relative.SizeSquared()*Gap;
    return Discriminant>0. ? Gap/(Closing+FMath::Sqrt(Discriminant)) : OrcaTimeHorizon;
}
}
void SteerAroundArrivals(TArrayView<FOrcaAgent> Bodies,FVector2D Origin,double MaxRadius,double MaxSpeed,double Padding)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_OccupiedGoalApproach);
    if (!Bodies.ContainsByPredicate([](const auto& A){return A.bPassArrivedBodies && A.MaxSpeed>0.;})) return;
    const double ParkedBucket=2.*(MaxRadius+Padding)+OrcaTimeHorizon*MaxSpeed;
    const double MobileBucket=ParkedBucket+OrcaTimeHorizon*MaxSpeed;
    const auto CellOf=[&](FVector Position,double Bucket)
    {
        const auto P=(FVector2D(Position)-Origin)/Bucket;
        return FInt64Point(FMath::FloorToInt64(P.X),FMath::FloorToInt64(P.Y));
    };
    using FBucket=TArray<const FOrcaAgent*,TInlineAllocator<4>>;
    TMap<FInt64Point,FBucket> Parked,Mobile;
    const auto Holding=[Padding](const FOrcaAgent& B)
    {
        // A body already standing in its arrival area contributes the same
        // outline during its quiet confirmation as after the arrival event.
        // A measured departure beyond the contact tolerance restores motion.
        return (B.Status==EFlowNavigationSampleStatus::Arrived && B.MaxSpeed==0.)
            || (B.bCanSettle && B.QuietSeconds>0.f && B.Velocity.SizeSquared()<=FMath::Square(Padding/OrcaTimeHorizon));
    };
    for (const auto& B : Bodies)
        if (Holding(B))
            Parked.FindOrAdd(CellOf(B.Start,ParkedBucket)).Add(&B);
    if (Parked.IsEmpty()) return;

    TArray<FArc,TInlineAllocator<32>> Arcs;
    bool bIndexedMobile=false;
    for (auto& A : Bodies)
    {
        const double Speed=A.Preferred.Size();
        if (!A.bPassArrivedBodies || A.bUsingPassage || A.bCanSettle || Speed<=UE_SMALL_NUMBER) continue;
        const FVector2D Forward=A.Preferred/Speed, Left(-Forward.Y,Forward.X);
        // A tangent must remain clear over the same interval checked by the
        // following velocity solve, including the rest of the parked crowd.
        const double Look=Speed*OrcaTimeHorizon;
        const auto Cell=CellOf(A.Start,ParkedBucket);
        Arcs.Reset();
        bool bObstructed=false;
        for (int32 DY=-1; DY<=1; ++DY) for (int32 DX=-1; DX<=1; ++DX)
        {
            const auto* Neighbors=Parked.Find(Cell+FInt64Point(DX,DY));
            if (!Neighbors) continue;
            for (const auto* B : *Neighbors)
            {
                const FVector2D Offset(B->Start-A.Start);
                const double D=Offset.Size(), Radius=A.Radius+B->Radius+2.*Padding;
                if (D>=Look+Radius || D<=UE_SMALL_NUMBER) continue;
                const double Angle=FMath::Atan2(Offset|Left,Offset|Forward);
                // The forbidden arc is delimited by the two true tangents, or
                // by intersections with the horizon circle if it ends earlier.
                double Half=.5*UE_DOUBLE_PI;
                if (D>Radius)
                    Half=D*D-Radius*Radius<=Look*Look ? FMath::Asin(Radius/D)
                        : FMath::Acos(FMath::Clamp((D*D+Look*Look-Radius*Radius)/(2.*D*Look),-1.,1.));
                const auto Add=[&](double Mid)
                {
                    if (Mid+Half< -UE_DOUBLE_PI || Mid-Half>UE_DOUBLE_PI) return;
                    Arcs.Add({Mid-Half,Mid+Half});
                    bObstructed|=FMath::Abs(Mid)<Half;
                };
                Add(Angle);
                if (Angle+Half>UE_DOUBLE_PI) Add(Angle-2.*UE_DOUBLE_PI);
                if (Angle-Half< -UE_DOUBLE_PI) Add(Angle+2.*UE_DOUBLE_PI);
            }
        }
        if (!bObstructed) continue;
        if (!bIndexedMobile)
        {
            for (const auto& B : Bodies)
                if (B.Radius>0. && !Holding(B))
                    Mobile.FindOrAdd(CellOf(B.Start,MobileBucket)).Add(&B);
            bIndexedMobile=true;
        }
        Arcs.Sort([](const FArc& X,const FArc& Y){return X.Low<Y.Low;});
        FArc Union=Arcs[0];
        for (const auto& Arc : Arcs)
        {
            if (Arc.Low>Union.High)
            {
                if (Union.Low<=0. && Union.High>=0.) break;
                Union=Arc;
            }
            else Union.High=FMath::Max(Union.High,Arc.High);
        }
        FVector2D Best=FVector2D::ZeroVector;
        double BestScore=-DBL_MAX,BestFreeTime=-1.;
        // Both candidate speeds are equal. The sum of squared deviations from
        // desired and measured velocity is minimized along their vector sum.
        // A body at rest takes the shortest turn, while a moving body can keep
        // skirting the obstacle through a nearly symmetric choice.
        const FVector2D Desired=A.Preferred+A.Velocity.GetClampedToMaxSize(Speed);
        const auto MobileCell=CellOf(A.Start,MobileBucket);
        for (const double Turn : {Union.Low,Union.High})
        {
            if (FMath::Abs(Turn)>UE_DOUBLE_PI) continue;
            const FVector2D Heading=FMath::Cos(Turn)*Forward+FMath::Sin(Turn)*Left;
            const auto Candidate=Heading*Speed;
            if (A.VelocityBounds.bIsValid && !A.VelocityBounds.IsInsideOrOn(Candidate)) continue;
            const FVector2D Start(A.Start);
            if ((A.Field || A.ChunkRead) && !Passage::ClearSegment(A,Start,Start+Heading*Look)) continue;
            // A legal tangent to the parked front can run straight into the
            // rear of a separate queue. Prefer its clear side using neighbours'
            // executed velocities over the same finite horizon.
            double FreeTime=OrcaTimeHorizon;
            for (int32 DY=-1;DY<=1;++DY) for (int32 DX=-1;DX<=1;++DX)
            {
                const auto* Neighbors=Mobile.Find(MobileCell+FInt64Point(DX,DY));
                if (!Neighbors) continue;
                for (const auto* B : *Neighbors)
                    if (B!=&A) FreeTime=FMath::Min(FreeTime,TimeToContact(A,*B,Candidate,Padding));
            }
            const double Score=Heading|Desired;
            if (FreeTime>BestFreeTime+UE_SMALL_NUMBER || (FMath::IsNearlyEqual(FreeTime,BestFreeTime,UE_SMALL_NUMBER)
                && Score>BestScore))
            { BestFreeTime=FreeTime; BestScore=Score; Best=Candidate; }
        }
        if (!Best.IsNearlyZero()) A.Preferred=Best;
    }
}
}
