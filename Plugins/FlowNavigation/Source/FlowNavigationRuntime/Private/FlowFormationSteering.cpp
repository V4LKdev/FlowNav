#include "FlowFormationCrowd.h"
#include "FlowFormationAssembly.h"
#include "FlowFormationLayout.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFieldSnapshot.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

namespace UE::FlowNavigation::Crowd
{
namespace
{
using EStatus = EFlowNavigationSampleStatus;
struct FSquadFrame
{
    TArray<FOrcaAgent*> Members;
    FMovingFormation* Pose = nullptr;
    bool bHasTravellers = false;
    bool bNearbyForeignBody = false;
};
// A rank correction needs room. Defer it at the approaching bodies that
// physically occupy its route, including ordinary Actors in the same scene.
void MarkCrossingTraffic(TArrayView<FOrcaAgent> Bodies)
{
    constexpr double Horizon = .5;
    double MaxRadius = 0., MaxSpeed = 0., MaxPitch = 0.;
    bool bHasUnsettledMember = false;
    for (const auto& Body : Bodies)
    {
        MaxRadius = FMath::Max(MaxRadius, Body.Radius);
        MaxSpeed = FMath::Max(MaxSpeed, Body.FieldVelocity.Size());
        if (Body.Formation)
        {
            MaxPitch = FMath::Max(MaxPitch, double(Body.Formation->Order->SpacingCm));
            bHasUnsettledMember |= !Body.Formation->bParked && !Body.Formation->Order->bStopped && Body.MaxSpeed > 0.;
        }
    }
    if (MaxSpeed <= UE_SMALL_NUMBER && !bHasUnsettledMember) return;

    const double Range = FMath::Max3(1., 3. * MaxRadius + 2. * MaxSpeed * Horizon, MaxPitch + 2. * MaxRadius);
    const FVector Origin = Bodies[0].Start;
    TMap<FIntPoint, TArray<int32, TInlineAllocator<8>>> Bins;
    for (int32 I = 0; I < Bodies.Num(); ++I)
    {
        auto& A = Bodies[I];
        const FVector2D Local = FVector2D(A.Start - Origin) / Range;
        const FIntPoint Cell(FMath::FloorToInt(Local.X), FMath::FloorToInt(Local.Y));
        for (int32 X = -1; X <= 1; ++X)
        {
            for (int32 Y = -1; Y <= 1; ++Y)
            {
                const auto* Bin = Bins.Find(Cell + FIntPoint(X, Y));
                if (!Bin) continue;
                for (const int32 J : *Bin)
                {
                    auto& B = Bodies[J];
                    if ((!A.Formation && !B.Formation) || (A.Formation && B.Formation && A.Formation->Order == B.Formation->Order)) continue;
                    const FVector2D Offset(B.Start - A.Start);
                    // A foreign body within reach of an adjacent slot can block
                    // an exchange even while it moves away or waits for a new route.
                    const double Gap = A.Radius + B.Radius;
                    if (A.Formation && Offset.SizeSquared() <= FMath::Square(Gap + A.Formation->Order->SpacingCm))
                        A.Formation->bNearbyForeignBody = true;
                    if (B.Formation && Offset.SizeSquared() <= FMath::Square(Gap + B.Formation->Order->SpacingCm))
                        B.Formation->bNearbyForeignBody = true;
                    if ((A.FieldVelocity | B.FieldVelocity) >= 0.) continue;
                    const FVector2D RelativeVelocity = A.FieldVelocity - B.FieldVelocity;
                    const double Time = FMath::Clamp((Offset | RelativeVelocity)
                        / FMath::Max(UE_SMALL_NUMBER, RelativeVelocity.SizeSquared()), 0., Horizon);
                    if ((Offset - Time * RelativeVelocity).SizeSquared() > FMath::Square(1.5 * (A.Radius + B.Radius))) continue;
                    for (auto* Member : {A.Formation, B.Formation}) if (Member)
                    {
                        Member->bCrossingTraffic = true;
                        Member->CrossingClearance = FMath::Max(Member->CrossingClearance, float(Gap));
                    }
                }
            }
        }
        Bins.FindOrAdd(Cell).Add(I);
    }
}
FVector2D RightOf(FVector2D Forward) { return {-Forward.Y, Forward.X}; }
FVector2D WorldOffset(FVector2D Offset, FVector2D Facing)
{
    return Facing * Offset.X + RightOf(Facing) * Offset.Y;
}
bool HasGuidance(EStatus Status)
{
    return Status == EStatus::Guidance || Status == EStatus::ContinuationAvailable || Status == EStatus::Arrived;
}
EFlowFormationCorridor TestGround(const FOrcaAgent& A, FVector From, FVector To, bool bBaseCostOnly = false)
{
    if (A.ChunkRead) return A.ChunkRead->TestFormationCorridor(From, To, bBaseCostOnly);
    return A.Field ? A.Field->TestFormationCorridor(From, To, bBaseCostOnly) : EFlowFormationCorridor::Unknown;
}
void OrderByPhysicalRows(TArrayView<FOrcaAgent*> Bodies, TConstArrayView<FVector2D> Layout, FVector2D Facing)
{
    const auto SortAlong = [](TArrayView<FOrcaAgent*> Row, FVector2D Axis)
    {
        Row.Sort([Axis](const FOrcaAgent& A, const FOrcaAgent& B)
        {
            const double X = FVector2D(A.Start) | Axis;
            const double Y = FVector2D(B.Start) | Axis;
            return X != Y ? X < Y : A.BodyId < B.BodyId;
        });
    };
    SortAlong(Bodies, -Facing);
    for (int32 Begin = 0; Begin < Bodies.Num();)
    {
        int32 End = Begin + 1;
        while (End < Bodies.Num() && Layout[End].X == Layout[Begin].X) ++End;
        SortAlong(Bodies.Slice(Begin, End - Begin), RightOf(Facing));
        Begin = End;
    }
}

void UpdateRanks(FSquadFrame& Squad, const FFlowFormationOrder& Order)
{
    auto& P = *Squad.Pose;
    auto& Bodies = Squad.Members;
    const int32 Count = Bodies.Num();
    TBitArray<> Used(false, Count);
    TArray<FOrcaAgent*,TInlineAllocator<16>> Unassigned;
    for (FOrcaAgent* A : Bodies)
    {
        const auto& F = *A->Formation;
        if (F.PreviousId != Order.Handle.Id || !Used.IsValidIndex(F.Rank) || Used[F.Rank])
            Unassigned.Add(A);
        else Used[F.Rank] = true;
    }
    if (Unassigned.IsEmpty()) return;
    P.bHasHeldRoster = false;
    P.bHasAssembled = false;
    P.ExchangedRanks.Reset();
    if (Unassigned.Num() < Count)
    {
        // Keep surviving owners. For a large edit the same spatial ordering
        // used by a fresh block assigns just its vacant rows and files.
        if (Unassigned.Num() > 64)
        {
            TArray<FVector2D> Vacancies;
            Vacancies.Reserve(Unassigned.Num());
            for (int32 Rank = 0; Rank < Count; ++Rank)
                if (!Used[Rank]) Vacancies.Add(P.Layout[Rank]);
            OrderByPhysicalRows(Unassigned, Vacancies, P.Facing);
            int32 Next = 0;
            for (int32 Rank = 0; Rank < Count; ++Rank)
                if (!Used[Rank]) Unassigned[Next++]->Formation->Rank = Rank;
            return;
        }
        for (int32 Rank = 0; Rank < Count; ++Rank)
        {
            if (Used[Rank]) continue;
            const FVector2D Target = P.Anchor + WorldOffset(P.Layout[Rank], P.Facing);
            int32 Best = 0;
            for (int32 I = 1; I < Unassigned.Num(); ++I)
                if (FVector2D::DistSquared(FVector2D(Unassigned[I]->Start), Target)
                    < FVector2D::DistSquared(FVector2D(Unassigned[Best]->Start), Target)) Best = I;
            Unassigned[Best]->Formation->Rank = Rank;
            Unassigned.RemoveAtSwap(Best, 1, EAllowShrinking::No);
        }
        return;
    }

    OrderByPhysicalRows(Bodies, P.Layout, P.Facing);
    for (int32 Rank = 0; Rank < Count; ++Rank) Bodies[Rank]->Formation->Rank = Rank;
}

// Each connected set of nearby, mutually visible neighbours estimates its own
// pose from the actual bodies. Its rotation and translation are free, including
// when part of a squad is separated. Only the velocity changes.
void KeepLocalSpacing(const FSquadFrame& Squad)
{
    const auto& P = *Squad.Pose;
    struct FFit
    {
        FOrcaAgent* Body = nullptr;
        int32 Parent = INDEX_NONE, Count = 0;
        int32 FlowCount = 0;
        FVector2D NeighborFlow = FVector2D::ZeroVector;
        FVector2D Actual = FVector2D::ZeroVector, Nominal = FVector2D::ZeroVector;
        FVector2D Rotation = FVector2D::ZeroVector;
    };
    TArray<FFit, TInlineAllocator<64>> Fits;
    Fits.SetNum(Squad.Members.Num());
    for (auto* A : Squad.Members)
    {
        const int32 Rank = A->Formation->Rank;
        Fits[Rank].Body = A;
        Fits[Rank].Parent = Rank;
    }
    const auto Root = [&](int32 I)
    {
        while (Fits[I].Parent != I)
        {
            Fits[I].Parent = Fits[Fits[I].Parent].Parent;
            I = Fits[I].Parent;
        }
        return I;
    };
    const auto Link = [&](int32 I, int32 J)
    {
        const int32 First = Root(I), Second = Root(J);
        const auto& A = *Fits[I].Body;
        const auto& B = *Fits[J].Body;
        const bool bLocalTraffic = A.Formation->bNearbyForeignBody || B.Formation->bNearbyForeignBody;
        if (First == Second && !bLocalTraffic) return;
        if (A.Formation->bTerminal || B.Formation->bTerminal || A.BrakingTerrain || B.BrakingTerrain
            || A.MaxSpeed <= 0. || B.MaxSpeed <= 0. || (A.FieldVelocity | B.FieldVelocity) <= 0.) return;
        if (FVector::DistSquaredXY(A.Start,B.Start) > 9.*FVector2D::DistSquared(P.Layout[I],P.Layout[J])) return;
        const auto Corridor = TestGround(A, A.Start, B.Start);
        if (Corridor != EFlowFormationCorridor::Clear) return;
        Fits[Second].Parent = First;
        if (bLocalTraffic)
        {
            Fits[I].NeighborFlow += .5 * (B.FieldVelocity + B.Velocity);
            Fits[J].NeighborFlow += .5 * (A.FieldVelocity + A.Velocity);
            ++Fits[I].FlowCount;
            ++Fits[J].FlowCount;
        }
    };
    int32 PrevBegin = 0, PrevCount = 0;
    for (int32 Begin = 0; Begin < Fits.Num();)
    {
        int32 End = Begin+1;
        while (End < Fits.Num() && P.Layout[End].X == P.Layout[Begin].X) ++End;
        for (int32 I = Begin; I < End; ++I)
        {
            if (I != Begin) Link(I-1,I);
            if (PrevCount)
            {
                const double Column = (P.Layout[I].Y-P.Layout[PrevBegin].Y)/P.Pitch;
                Link(PrevBegin+FMath::Clamp(FMath::RoundToInt(Column),0,PrevCount-1),I);
            }
        }
        PrevBegin = Begin; PrevCount = End-Begin; Begin = End;
    }
    for (int32 I = 0; I < Fits.Num(); ++I)
    {
        Fits[I].Parent = Root(I);
        auto& Group = Fits[Fits[I].Parent];
        Group.Actual += FVector2D(Fits[I].Body->Start) - P.Anchor;
        Group.Nominal += P.Layout[I];
        ++Group.Count;
    }
    for (auto& Group : Fits)
        if (Group.Count > 1) { Group.Actual /= Group.Count; Group.Nominal /= Group.Count; }
    for (int32 I = 0; I < Fits.Num(); ++I)
    {
        auto& Group = Fits[Fits[I].Parent];
        if (Group.Count <= 1) continue;
        const auto Span = FVector2D(Fits[I].Body->Start) - P.Anchor - Group.Actual;
        const auto Rest = P.Layout[I] - Group.Nominal;
        Group.Rotation += FVector2D(Rest | Span, FVector2D::CrossProduct(Rest,Span));
    }
    for (auto& Group : Fits) Group.Rotation.Normalize();
    for (int32 I = 0; I < Fits.Num(); ++I)
    {
        const auto& Group = Fits[Fits[I].Parent];
        if (Group.Count <= 1 || Group.Rotation.IsNearlyZero()) continue;
        auto& A = *Fits[I].Body;
        const auto Ideal = P.Anchor + Group.Actual + WorldOffset(P.Layout[I]-Group.Nominal,Group.Rotation);
        auto Offset = Ideal - FVector2D(A.Start);
        if (A.Formation->bNearbyForeignBody && Fits[I].FlowCount)
        {
            // Predict the spacing error one rank ahead. Immediate, visible
            // neighbours still sample their own field and avoidance remains local.
            const auto Motion = .5 * (A.FieldVelocity + A.Velocity);
            const auto Flow = (Motion + Fits[I].NeighborFlow) / (1. + Fits[I].FlowCount);
            Offset += (Flow - Motion) * (P.Pitch / A.MaxSpeed);
        }
        if (A.Formation->bCrossingTraffic)
        {
            // A neighbour can occupy the former track until both discs clear.
            // Keep the relative pace while leaving their exclusion width free.
            const auto Heading = A.FieldVelocity.GetSafeNormal();
            const auto Lateral = Offset - (Offset | Heading)*Heading;
            Offset -= Lateral.GetClampedToMaxSize(A.Formation->CrossingClearance);
        }
        if (Offset.SizeSquared() < 1.) continue;
        // Test the whole correction. A member can take the field around a
        // corner before a straight return toward its neighbours is possible.
        const FVector End(FVector2D(A.Start) + Offset, A.Start.Z);
        const auto Corridor = TestGround(A, A.Start, End, true);
        if (Corridor != EFlowFormationCorridor::Clear) continue;
        const auto Correction = (2.*Offset).GetClampedToMaxSize(.5*A.MaxSpeed);
        A.Preferred = (A.Preferred + Correction).GetClampedToMaxSize(A.MaxSpeed);
    }

    // In a single file the adjacent rank provides a moving headway. Let
    // the front keep its field path. A follower can slow without a rank
    // swap when the gap ahead compresses at a turn or narrow opening.
    if (P.Width == 1)
        for (int32 I = 1; I < Fits.Num(); ++I)
        {
            if (Fits[I].Parent != Fits[I-1].Parent) continue;
            auto* Lead = Fits[I-1].Body;
            auto* Follower = Fits[I].Body;
            const auto Heading = (Lead->FieldVelocity.GetSafeNormal() + Follower->FieldVelocity.GetSafeNormal()).GetSafeNormal();
            const double SignedHeadway = P.Pitch * (Fits[Fits[I].Parent].Rotation | Heading);
            if (SignedHeadway < 0.) Swap(Lead, Follower);
            const double Headway = FMath::Abs(SignedHeadway);
            const double Gap = FVector2D(Lead->Start - Follower->Start) | Heading;
            if (Gap < Headway)
            {
                const double LeadSpeed = Lead->Velocity | Heading;
                const double Limit = FMath::Max(0., LeadSpeed + (Gap - Headway) * Follower->MaxSpeed / P.Pitch);
                Follower->Formation->FileHeadwayDirection = Heading;
                Follower->Formation->FileHeadwaySpeed = float(Limit);
                const double Excess = (Follower->Preferred | Heading) - Limit;
                if (Excess > 0.) Follower->Preferred -= Excess * Heading;
            }
            else if (Gap > Headway)
            {
                // Once the file stretches, reserve catch-up speed for its
                // trailing neighbour. The leading body keeps moving through
                // a constriction even if the body behind is stationary.
                const double Cruise = FMath::Max(0., Lead->FieldVelocity | Heading);
                const double Limit = Cruise * P.Pitch / (P.Pitch + Gap - Headway);
                const double Excess = (Lead->Preferred | Heading) - Limit;
                if (Excess > 0.) Lead->Preferred -= Excess * Heading;
            }
        }
}

// On ground wide enough for the unit's own rank, pace a member that has
// physically overtaken the front of its squad. A trailing member still has its
// full navigation speed. The speed correction never asks a body to reverse.
void LimitOverrun(const FSquadFrame& Squad)
{
    const auto& P = *Squad.Pose;
    if (Squad.Members.Num() < 2) return;
    const double Depth = FMath::Max(FMath::Abs(P.Layout[0].X),FMath::Abs(P.Layout.Last().X));
    const double Width = .5*(P.Width-1)*P.Pitch;
    const double RangeSq = 9.*(Depth*Depth+Width*Width+P.Pitch*P.Pitch);
    FVector2D MeanVelocity = FVector2D::ZeroVector;
    FVector2D ContactFacing = FVector2D::ZeroVector;
    double AngularMomentum = 0., Inertia = 0.;
    double RearAlong = 0., FrontAlong = 0.;
    for (const auto* A : Squad.Members)
    {
        MeanVelocity += A->Velocity;
        const auto Actual = FVector2D(A->Start) - P.Anchor;
        const double Along = Actual | P.Facing;
        RearAlong = FMath::Min(RearAlong, Along);
        FrontAlong = FMath::Max(FrontAlong, Along);
        if (!Squad.bNearbyForeignBody || P.Width == 1) continue;
        const auto Rest = P.Layout[A->Formation->Rank];
        ContactFacing += FVector2D(Rest | Actual, FVector2D::CrossProduct(Rest,Actual));
        AngularMomentum += FVector2D::CrossProduct(Actual, A->Velocity);
        Inertia += Actual.SizeSquared();
    }
    MeanVelocity /= Squad.Members.Num();
    bool bFullWidth = true;
    if (Width > 0.)
    {
        // The receiving bank may be wide while the rear still straddles the
        // cut. Members reaching wide ground must keep room for that tail.
        if (!P.bHasAssembled && FMath::Square(FMath::Max(-RearAlong, FrontAlong)) > RangeSq) return;
        const auto& Probe = *Squad.Members[0];
        bool bUnknown = false;
        const auto Check = [&](FVector2D From, FVector2D To)
        {
            const FVector Start(From, Probe.Start.Z), End(To, Probe.Start.Z);
            const auto Ground = TestGround(Probe, Start, End);
            bFullWidth &= Ground == EFlowFormationCorridor::Clear;
            bUnknown |= Ground == EFlowFormationCorridor::Unknown;
        };
        const auto Span = Width * RightOf(P.Facing);
        Check(P.Anchor - Span, P.Anchor + Span);
        for (double Side : {-1., 1.})
        {
            const auto Flank = P.Anchor + Side * Span;
            Check(Flank + RearAlong * P.Facing, Flank + FrontAlong * P.Facing);
        }
        if (bUnknown || (!bFullWidth && !P.bHasAssembled)) return;
    }
    const bool bMeasuredPose = bFullWidth && ContactFacing.Normalize() && Inertia > UE_SMALL_NUMBER;
    for (auto* A : Squad.Members)
    {
        if (A->Formation->bTerminal || A->BrakingTerrain || A->MaxSpeed <= 0.) continue;
        const FVector2D Heading = A->FieldVelocity.GetSafeNormal();
        const FVector2D Relative = FVector2D(A->Start)-P.Anchor;
        if (Relative.SizeSquared() > RangeSq && (bFullWidth || !P.bHasAssembled)) continue;
        if (bMeasuredPose)
        {
            // Project the headway by one pitch of travel. A member can keep
            // its lateral passing movement, but does not keep marching away
            // from a cohort that actual contact has slowed or turned.
            const auto Error = Relative - WorldOffset(P.Layout[A->Formation->Rank], ContactFacing);
            const auto RigidVelocity = MeanVelocity + (AngularMomentum / Inertia) * RightOf(Relative);
            const double Allowance = .5 * P.Pitch - A->Radius;
            const double Reserve = (Allowance - (Error | Heading)) * A->MaxSpeed / P.Pitch;
            const double ExcessSpeed = ((A->Preferred - RigidVelocity) | Heading) - Reserve;
            if (ExcessSpeed > 0.)
            {
                const FVector Target(FVector2D(A->Start) - Error, A->Start.Z);
                if (TestGround(*A, A->Start, Target, true) == EFlowFormationCorridor::Clear)
                {
                    // Preserve one body radius of forward travel over the
                    // rank response time. Only physical avoidance may halt
                    // a member while a live field still leads through traffic.
                    const double Progress = A->Radius * A->MaxSpeed / P.Pitch;
                    A->Preferred -= FMath::Min(ExcessSpeed, FMath::Max(0., (A->Preferred | Heading) - Progress)) * Heading;
                }
            }
        }
        if (A->Formation->bCrossingTraffic) continue;
        const double Front = Depth * FMath::Abs(Heading|P.Facing) + Width * FMath::Abs(Heading|RightOf(P.Facing));
        const double Excess = (Relative|Heading) - Front - P.Pitch;
        if (Excess <= 0.) continue;
        const FVector Span(RightOf(Heading)*Width,0.);
        const auto Corridor = TestGround(*A, A->Start - Span, A->Start + Span);
        if (Corridor != EFlowFormationCorridor::Clear) continue;
        const FVector2D Side = RightOf(Heading);
        const double Advance = FMath::Max(0., A->Preferred|Heading);
        const double GroupSpeed = FMath::Clamp(MeanVelocity|Heading,0.,Advance);
        // At the same unit spacing, a full-width receiving bank can accept a
        // single file while marching at one file's share of its cruise speed.
        const double ExitSpeed = bFullWidth ? 0. : FMath::Min(Advance, A->FieldVelocity.Size() / P.Width);
        const double Limit = FMath::Max3(GroupSpeed, Advance-2.*Excess, ExitSpeed);
        const auto Offset = WorldOffset(P.Layout[A->Formation->Rank],P.Facing)-Relative;
        const double Lateral = FMath::Clamp(2.*(Offset|Side),-.5*A->MaxSpeed,.5*A->MaxSpeed);
        A->Preferred = FMath::Lerp(A->Preferred,Limit*Heading + Lateral*Side,FMath::Min(1.,Excess/P.Pitch)).GetClampedToMaxSize(A->MaxSpeed);
    }
}

// Test a translated block against the currently readable ground. A distant
// cohort and a formation in a constriction keep their individual field paths.
bool FitMovingFootprint(const FSquadFrame& Squad)
{
    auto& P = *Squad.Pose;
    if (Squad.Members.Num() < 2) return false;
    const auto& Probe = *Squad.Members[0];
    const auto Clear = [](const FOrcaAgent& A, FVector2D From, FVector2D To)
    {
        const FVector Start(From,A.Start.Z), End(To,A.Start.Z);
        return TestGround(A, Start, End, true) == EFlowFormationCorridor::Clear;
    };
    const double Depth = FMath::Max(FMath::Abs(P.Layout[0].X),FMath::Abs(P.Layout.Last().X));
    const double Width = .5*(P.Width-1)*P.Pitch;
    const double MaxReachSq = 9.*(Depth*Depth+Width*Width+P.Pitch*P.Pitch);
    // A fresh selection may span unrelated routes. An observed assembled
    // roster can stretch through a cut and recover as soon as every member
    // has a proven path back to the moving footprint.
    FVector2D TravelFacing = FVector2D::ZeroVector;
    for (const auto* A : Squad.Members)
    {
        const auto Actual = FVector2D(A->Start) - P.Anchor;
        if (A->Formation->bCrossingTraffic || A->Formation->bTerminal || A->BrakingTerrain || A->FieldVelocity.IsNearlyZero()
            || (!P.bHasAssembled && Actual.SizeSquared() > MaxReachSq)) return false;
        if (!P.ExchangedRanks.IsEmpty())
        {
            const auto Nominal = P.Layout[A->Formation->Rank];
            TravelFacing += FVector2D(Nominal | Actual, FVector2D::CrossProduct(Nominal, Actual));
        }
    }
    // Keep an already coherent turn while in transit. Final facing still
    // belongs to the order when members begin taking their destinations.
    const TGuardValue<FVector2D> TravelFrame(P.Facing, TravelFacing.Normalize() ? TravelFacing : P.Facing);
    const auto Displacement = [&](const FOrcaAgent& A)
    {
        return P.Anchor + WorldOffset(P.Layout[A.Formation->Rank], P.Facing) - FVector2D(A.Start);
    };
    double Worst = 0.;
    for (const auto* A : Squad.Members)
        Worst = FMath::Max(Worst, Displacement(*A).Size());
    if (Worst < .5 * P.Pitch)
    {
        P.bHasAssembled = true;
        if (Worst < .25 * P.Pitch && !Squad.bNearbyForeignBody && !P.ExchangedRanks.IsEmpty())
            P.bRecoveredAfterTraffic = true;
        return false;
    }

    const FVector2D HalfWidth = RightOf(P.Facing) * Width;
    for (double Forward : {-Depth, 0., Depth})
    {
        const auto Center = P.Anchor + P.Facing * Forward;
        if (!Clear(Probe, Center - HalfWidth, Center + HalfWidth)) return false;
    }
    for (const auto* A : Squad.Members)
        if (!Clear(*A, FVector2D(A->Start), FVector2D(A->Start) + Displacement(*A))) return false;

    if (P.Width > 1 && !P.bHasHeldRoster && !Squad.bNearbyForeignBody)
    {
        TArray<const FOrcaAgent*, TInlineAllocator<64>> ByRank;
        ByRank.SetNumUninitialized(Squad.Members.Num());
        for (const auto* A : Squad.Members) ByRank[A->Formation->Rank] = A;
        bool bSorted = false;
        if (P.ExchangedRanks.IsEmpty())
        {
            // Physically sorted rows propose a complete one-to-one assignment, which
            // also resolves cycles where no pair can exchange without a temporary loss.
            auto Ordered = Squad.Members;
            OrderByPhysicalRows(Ordered, P.Layout, P.Facing);
            int32 Changed = 0;
            double Gain = 0.;
            bool bAllowed = true;
            for (int32 Rank=0; Rank<Ordered.Num(); ++Rank)
            {
                const auto& A = *Ordered[Rank];
                if (Rank == A.Formation->Rank) continue;
                const auto Target = P.Anchor+WorldOffset(P.Layout[Rank],P.Facing);
                if (!CanExchangeRecoverySlots(A,*ByRank[Rank]) || !Clear(A,FVector2D(A.Start),Target))
                {
                    bAllowed = false;
                    break;
                }
                ++Changed;
                Gain += Displacement(A).SizeSquared()-FVector2D::DistSquared(FVector2D(A.Start),Target);
            }
            bSorted = bAllowed && Gain > Changed*FMath::Square(.25*P.Pitch);
            if (bSorted)
                for (int32 Rank=0; Rank<Ordered.Num(); ++Rank) Ordered[Rank]->Formation->Rank = Rank;
        }
        // After close traffic each participant may take a nearer clear slot.
        if (!bSorted) ReassignRecoveryRanks(ByRank, P);
    }

    double March = FMath::Max(.6, 1. / (1. + Worst / P.Pitch));
    if (P.bHasAssembled)
    {
        // Reserve collective speed for the physical spread of this block. A
        // member exchanging ranks inside its occupied footprint still corrects
        // its own slot without slowing an otherwise coherent march.
        const auto ToGoal = (P.Destination - P.Anchor).GetSafeNormal();
        const auto Side = RightOf(P.Facing);
        double Front = 0., Rear = 0., SpreadSq = 0., BodyRadius = 0.;
        for (const auto* A : Squad.Members)
        {
            const auto Relative = FVector2D(A->Start) - P.Anchor;
            Front = FMath::Max(Front, Relative | ToGoal);
            Rear = FMath::Max(Rear, (P.Destination - A->Formation->Terminal) | ToGoal);
            BodyRadius = FMath::Max(BodyRadius, A->Radius);
            SpreadSq += FMath::Square(FMath::Max(0., FMath::Abs(Relative | P.Facing) - Depth))
                + FMath::Square(FMath::Max(0., FMath::Abs(Relative | Side) - Width));
        }
        // The two projected footprints can already intersect during a turn.
        // Preserve a body's own advance while its neighbours finish closing.
        const double Reserve = BodyRadius > 0. ? BodyRadius : P.Pitch;
        const double FreeRun = FMath::Max(Reserve, FVector2D::Distance(P.Anchor, P.Destination) - Front - Rear);
        const double Spread = FMath::Sqrt(SpreadSq / Squad.Members.Num());
        const double ArrivalPace = FreeRun / (FreeRun + Spread);
        if (ArrivalPace < March && Clear(Probe, P.Anchor, P.Destination)) March = ArrivalPace;
    }
    // Clip internal corrections before centring them. Saturating a straggler's
    // catch-up speed must not translate every other rank away from its goal.
    FVector2D MeanCorrection = FVector2D::ZeroVector;
    for (auto* A : Squad.Members)
    {
        A->Preferred = (2.*Displacement(*A)).GetClampedToMaxSize((1.-March)*A->MaxSpeed);
        MeanCorrection += A->Preferred;
    }
    MeanCorrection /= Squad.Members.Num();
    for (auto* A : Squad.Members)
    {
        auto Desired = March*A->FieldVelocity + A->Preferred - MeanCorrection;
        const auto Heading = A->FieldVelocity.GetSafeNormal();
        // A trailing rank can catch the front without asking a traveller to
        // reverse along its legal field just to reach a moving slot.
        Desired -= FMath::Min(0., Desired | Heading) * Heading;
        A->Preferred = Desired.GetClampedToMaxSize(A->MaxSpeed);
    }
    return true;
}

void PrepareDestination(FSquadFrame& Squad, double Delta)
{
    auto& P = *Squad.Pose;
    const auto& Members = Squad.Members;
    const auto& Order = *Members[0]->Formation->Order;
    const FVector2D Destination(Order.GetDestination());
    FVector2D Center = FVector2D::ZeroVector;
    const FOrcaAgent* Guide = nullptr;
    double LargestRadius = 0.;
    bool bEveryMemberHasRoute = true;
    for (auto* A : Members)
    {
        Center += FVector2D(A->Start);
        Squad.bNearbyForeignBody |= A->Formation->bNearbyForeignBody;
        LargestRadius = FMath::Max(LargestRadius, A->Radius);
        bEveryMemberHasRoute &= A->Formation->bParked || (HasGuidance(A->Status) && !A->BrakingTerrain);
        if (!Guide && HasGuidance(A->Status) && !A->BrakingTerrain && (A->Field || A->ChunkRead)) Guide = A;
        if (A->ChunkRead && A->SourceCursor.Stage > 0) Order.ObserveOccupiedTile(A->SourceCursor.Tile, A->Start);
    }
    Center /= Members.Num();
    P.Anchor = Center;
    P.bSeen = true;
    const double Pitch = FMath::Max<double>(Order.SpacingCm, 2. * LargestRadius + 1.);
    const bool bNewOrder = P.Revision != Order.Revision || P.RequestedDestination != Destination;
    if (bNewOrder || Members.Num() != P.Layout.Num() || Pitch != P.Pitch)
    {
        if (Members.Num() != P.Layout.Num()) P.bHasAssembled = false;
        const auto PriorFacing = P.Facing;
        const auto SpecifiedFacing = Order.Facing.GetSafeNormal();
        const bool bLayoutChange = P.Shape != Order.Shape || P.Pitch != Pitch
            || P.Width != Formation::LayoutColumns(Order.Shape, Members.Num(), Order.Frontage)
            || (!SpecifiedFacing.IsNearlyZero() && !SpecifiedFacing.Equals(P.FinalFacing));
        if (bLayoutChange || Members.Num() != P.Layout.Num()) P.ExchangedRanks.Reset();
        P.Revision = Order.Revision;
        P.RequestedDestination = P.Destination = Destination;
        P.Shape = Order.Shape;
        P.Pitch = Pitch;
        P.FinalFacing = SpecifiedFacing.IsNearlyZero() ? (Destination - Center).GetSafeNormal() : SpecifiedFacing;
        if (P.FinalFacing.IsNearlyZero()) P.FinalFacing = PriorFacing.IsNearlyZero() ? FVector2D(1.,0.) : PriorFacing;
        P.Facing = P.FinalFacing;
        P.Width = Formation::BuildLayout(Order.Shape, Members.Num(), Order.Frontage, Pitch, P.Layout);
        // A complete rectangle occupies the same ground after a half turn.
        // For automatic facing keep the nearer orientation of its *ranks*.
        // The units themselves still turn to face the new direction of travel.
        const bool bSymmetric = Order.Shape != EFlowFormationShape::Wedge && Members.Num() % P.Width == 0;
        if (SpecifiedFacing.IsNearlyZero() && bSymmetric && (PriorFacing | P.FinalFacing) < 0.)
            P.Facing = -P.FinalFacing;
        P.Landing = EFlowFormationLanding::AwaitingTerrain;
        P.LandingDelay = 0.;
        P.bHasHeldRoster = false;
        if (bNewOrder)
        {
            const bool bAtRest = !Members.ContainsByPredicate([](const FOrcaAgent* A) { return !A->Formation->bParked; });
            const auto* First = Members[0]->Formation;
            // Keep the relative positions of established roles when a settled
            // mixed squad receives a new shape or destination.
            const bool bCanReorder = bAtRest && First->RecoveryCohort && !Members.ContainsByPredicate([First](const FOrcaAgent* A)
            {
                return A->Formation->RecoveryCohort != First->RecoveryCohort || A->Formation->RecoveryRole != First->RecoveryRole;
            });
            P.bHasHeldRoster = bAtRest && !bCanReorder;
            for (auto* A : Members)
            {
                if (bCanReorder && bLayoutChange) A->Formation->Rank = INDEX_NONE;
                A->Formation->QuietSeconds = 0.f;
                A->Formation->bParked = false;
            }
        }
    }
    if (P.Layout.IsEmpty()) return;
    Order.ObserveFootprint(Center, .5 * (P.Width - 1) * Pitch);
    UpdateRanks(Squad, Order);
    // Keep an already recovered pose and its owners over open ground.
    // Another nearby group may start a fresh exchange after that recovery.
    if (Squad.bNearbyForeignBody && (P.ExchangedRanks.IsEmpty() || P.bRecoveredAfterTraffic))
    {
        P.ExchangedRanks.Init(false, Members.Num());
        P.bRecoveredAfterTraffic = false;
    }
    const double LandingReach = FMath::Max(P.Layout[0].Size(), P.Layout.Last().Size()) + 2. * Pitch;
    const auto CountInReach = [&](FVector2D At)
    {
        int32 Count = 0;
        for (const auto* A : Members)
            Count += FVector2D::DistSquared(FVector2D(A->Start), At) <= FMath::Square(LandingReach);
        return Count;
    };
    const int32 NearRequest = CountInReach(Destination);
    const bool bApproaching = NearRequest != 0;
    P.LandingDelay -= Delta;
    if (Guide && P.LandingDelay <= 0. && !Order.bStopped)
    {
        P.Landing = Order.FitLanding(P.Facing, P.Layout, LargestRadius, Guide->ChunkRead, Guide->Field, P.Destination, bApproaching);
        if (bApproaching && (P.Landing == EFlowFormationLanding::Fits || P.Landing == EFlowFormationLanding::Adjusted))
        {
            TArray<const FOrcaAgent*, TInlineAllocator<64>> ByRank;
            ByRank.SetNumUninitialized(Members.Num());
            for (const auto* A : Members) ByRank[A->Formation->Rank] = A;
            ReassignRecoveryRanks(ByRank, P, LandingReach);
        }
        P.LandingDelay = .25;
    }
    const bool bFits = P.Landing == EFlowFormationLanding::Fits || P.Landing == EFlowFormationLanding::Adjusted;
    // A leader from a stretched block can reach the landing circle while the
    // rest are still marching. Once the centre or at least half the roster
    // arrives, an isolated straggler cannot hold their landing.
    const bool bLandingInReach = !P.bHasAssembled || !bEveryMemberHasRoute
        || FVector2D::DistSquared(Center, P.Destination) <= FMath::Square(LandingReach)
        || (P.Destination == Destination ? NearRequest : CountInReach(P.Destination)) * 2 >= Members.Num();
    bool bTakingPositions = false;
    bool bAllParked = true;
    for (auto* A : Members)
    {
        auto& Body = *A->Formation;
        const FVector2D XY(A->Start);
        Body.Facing = P.FinalFacing;
        Body.Columns = P.Width;
        Body.Terminal = P.Destination + WorldOffset(P.Layout[Body.Rank], P.Facing);
        // During travel the field sampled under this body owns its preferred direction.
        Body.Slot = XY;
        if (Order.bStopped)
        {
            A->MaxSpeed = 0.;
            A->Preferred = FVector2D::ZeroVector;
            A->Status = EStatus::Cancelled;
            continue;
        }
        bAllParked &= Body.bParked;
        if (A->BrakingTerrain || !HasGuidance(A->Status) || A->MaxSpeed <= 0.) continue;
        if (!bFits || FVector2D::DistSquared(XY, P.Destination) > FMath::Square(LandingReach)) continue;
        if (!bLandingInReach && !Body.bParked
            && TestGround(*A, A->Start, FVector(Center, A->Start.Z), true) == EFlowFormationCorridor::Clear) continue;
        const FVector End(Body.Terminal, A->Start.Z);
        const auto Corridor = TestGround(*A, A->Start, End);
        if (Corridor != EFlowFormationCorridor::Clear) continue;
        Body.bTerminal = true;
        Body.Slot = Body.Terminal;
        bTakingPositions = true;
        // Hold remains a zero preference with the same local avoidance constraints as travel.
        A->Preferred = ((Body.Terminal - XY) / FMath::Max(Delta, .15)).GetClampedToMaxSize(A->MaxSpeed);
    }
    Squad.bHasTravellers = !Order.bStopped && !bAllParked;
    FFlowFormationTravelInfo Info;
    if (bAllParked && !Order.bStopped)
    {
        P.bHasHeldRoster = true;
        P.bHasAssembled = true;
    }
    Info.Files = P.Width;
    if (Order.bStopped) Info.State = EFlowFormationTravel::Stopped;
    else if (bAllParked) Info.State = EFlowFormationTravel::Holding;
    else if (bTakingPositions) Info.State = EFlowFormationTravel::TakingPositions;
    else if (Guide) Info.State = EFlowFormationTravel::Marching;
    Order.ObserveTravel(Info);
}
}

void FFormationSteering::BeginFrame()
{
    ObservedPassageDomains.Reset();
    PassageSearchWork=64;
    for (auto& Pair : Poses) Pair.Value.bSeen = false;
}

void FFormationSteering::Apply(TArray<FOrcaAgent>& Agents, double Delta)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowMass_FormationSteering);
    TMap<FGuid, FSquadFrame> Squads;
    bool bHasIndependentBody = false;
    for (auto& A : Agents)
    {
        if (A.Formation) Squads.FindOrAdd(A.Formation->Order->Handle.Id).Members.Add(&A);
        else bHasIndependentBody = true;
    }
    if (Squads.Num() > 1 || (bHasIndependentBody && !Squads.IsEmpty())) MarkCrossingTraffic(Agents);
    for (auto& Pair : Squads)
    {
        Pair.Value.Pose = &Poses.FindOrAdd(Pair.Key);
        PrepareDestination(Pair.Value, Delta);
        if (Pair.Value.bHasTravellers)
        {
            if (!FitMovingFootprint(Pair.Value))
            {
                KeepLocalSpacing(Pair.Value);
                LimitOverrun(Pair.Value);
            }
        }
    }
}

void FFormationSteering::EndFrame()
{
    for (auto It = PassageDomains.CreateIterator(); It; ++It)
        if (!ObservedPassageDomains.Contains(It.Key())) It.RemoveCurrent();
    for (auto It = Poses.CreateIterator(); It; ++It)
        if (!It.Value().bSeen) It.RemoveCurrent();
}

void FinishFormationStep(FOrcaAgent& A, double Delta)
{
    auto& F = *A.Formation;
    bool bCanHold = !F.Order->bStopped && F.bTerminal && HasGuidance(A.Status);
#if WITH_DEV_AUTOMATION_TESTS
    bCanHold &= !F.bYielding && !F.bFootprintBlocked;
#endif
    if (!bCanHold)
    {
        F.QuietSeconds = 0.f;
        F.bParked = false;
        if (A.Status == EStatus::Arrived) A.Status = EStatus::Guidance;
        return;
    }
    const bool bInPlace = FVector2D::DistSquared(FVector2D(A.End), F.Terminal) <= FMath::Square(5.);
    const bool bQuiet = FVector::DistSquaredXY(A.Start, A.End) <= FMath::Square(6.5 * Delta);
    F.QuietSeconds = bInPlace && bQuiet ? F.QuietSeconds + float(Delta) : 0.f;
    F.bParked = F.QuietSeconds >= .5f;
    A.Status = F.bParked ? EStatus::Arrived : EStatus::Guidance;
}
}
