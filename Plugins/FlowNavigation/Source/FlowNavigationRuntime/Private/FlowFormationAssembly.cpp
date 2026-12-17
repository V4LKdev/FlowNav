#include "FlowFormationAssembly.h"
#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationFieldSnapshot.h"

namespace UE::FlowNavigation::Crowd
{
static bool HaveEquivalentSlots(const FOrcaAgent& A, const FOrcaAgent& B)
{
    const auto& Left = *A.Formation;
    const auto& Right = *B.Formation;
    return Left.RecoveryCohort && Left.RecoveryCohort == Right.RecoveryCohort && Left.RecoveryRole == Right.RecoveryRole
        && !A.BrakingTerrain && !B.BrakingTerrain
        && A.MaxSpeed > 0. && A.MaxSpeed == B.MaxSpeed && A.Radius == B.Radius && A.TurnRate == B.TurnRate
        && A.GroundOffset == B.GroundOffset;
}

bool CanExchangeRecoverySlots(const FOrcaAgent& A, const FOrcaAgent& B)
{
    return HaveEquivalentSlots(A, B) && !A.Formation->bParked && !B.Formation->bParked
        && !A.Formation->bTerminal && !B.Formation->bTerminal;
}

int32 ReassignRecoveryRanks(TArrayView<const FOrcaAgent*> ByRank, FMovingFormation& P, double LandingReach)
{
    const int32 Count = ByRank.Num();
    // Members of a single file retain their sequence through a passage.
    if (Count < 2 || Count != P.Layout.Num() || P.Width == 1 || P.bHasHeldRoster) return 0;
    const bool bLanding = LandingReach > 0.;
    // A previous passing exchange stays fixed during travel. At the final
    // footprint, a stationary owner may clear a real packing obstruction.
    // Each accepted landing exchange still reduces both total work and the
    // longest correction, with a clear terrain path for both owners.
    TBitArray<> LocalSwaps;
    if (P.ExchangedRanks.IsEmpty()) LocalSwaps.Init(false, Count);
    else if (bLanding)
    {
        LocalSwaps = P.ExchangedRanks;
        for (int32 Rank = 0; Rank < Count; ++Rank)
        {
            const auto& A = *ByRank[Rank];
            if (FVector2D::DistSquared(FVector2D(A.Start), P.Destination) <= FMath::Square(LandingReach)
                && !A.Formation->bNearbyForeignBody && A.Velocity.SizeSquared() <= FMath::Square(6.5))
                LocalSwaps[Rank] = false;
        }
    }
    TBitArray<>& Swapped = LocalSwaps.IsEmpty() ? P.ExchangedRanks : LocalSwaps;
    const FVector2D Center = bLanding ? P.Destination : P.Anchor;
    const FVector2D Side(-P.Facing.Y, P.Facing.X);
    struct FRow { int32 First, Last; };
    TArray<FRow, TInlineAllocator<16>> Rows;
    TArray<FVector2D, TInlineAllocator<64>> Slots;
    TArray<double, TInlineAllocator<64>> Distance;
    TArray<int32, TInlineAllocator<64>> Work;
    const bool bPlanTransitExchange = !bLanding && !P.ExchangedRanks.IsEmpty();
    const double SettledDistance = .25 * P.Pitch;
    const double CorrectionDistance = .5 * P.Pitch;
    for (int32 Rank = 0; Rank < Count; ++Rank)
    {
        const auto Offset = P.Layout[Rank];
        if (Rank == 0 || Offset.X != P.Layout[Rank-1].X) Rows.Add({Rank, Rank});
        else Rows.Last().Last = Rank;
        const FVector2D Slot = Center + P.Facing * Offset.X + Side * Offset.Y;
        Slots.Add(Slot);
        const auto& A = *ByRank[Rank];
        const double ToSlot = FVector2D::Distance(FVector2D(A.Start), Slot);
        Distance.Add(ToSlot);
        if (ToSlot > (bPlanTransitExchange ? SettledDistance : CorrectionDistance)
            && A.Formation->RecoveryCohort && !A.Formation->bParked && !A.Formation->bNearbyForeignBody
            && !Swapped[Rank]
            && !A.BrakingTerrain && A.MaxSpeed > 0.
            && (bLanding ? FVector2D::DistSquared(FVector2D(A.Start), Center) <= FMath::Square(LandingReach)
                         : !A.Formation->bTerminal)) Work.Add(Rank);
    }
    // Visit the longest corrections first. Only the nine geometrically nearest row/column neighbours
    // are candidates, independent of formation size. Every accepted exchange is disjoint.
    Work.Sort([&](int32 A, int32 B) { return Distance[A] != Distance[B] ? Distance[A] > Distance[B] : A < B; });
    int32 Exchanges = 0;
    const auto Clear = [](const FOrcaAgent& A, FVector2D Slot)
    {
        const FVector End(Slot, A.Start.Z);
        const auto Result = A.ChunkRead ? A.ChunkRead->TestFormationCorridor(A.Start, End, true)
            : A.Field ? A.Field->TestFormationCorridor(A.Start, End, true) : EFlowFormationCorridor::Unknown;
        return Result == EFlowFormationCorridor::Clear;
    };
    const auto ForNearbySlots = [&](FVector2D Position, auto Visit)
    {
        const auto Relative = Position - Center;
        const int32 CenterRow = FMath::Clamp(FMath::RoundToInt((P.Layout[0].X - (Relative | P.Facing)) / P.Pitch), 0, Rows.Num()-1);
        for (int32 R = FMath::Max(0, CenterRow-1); R <= FMath::Min(CenterRow+1, Rows.Num()-1); ++R)
        {
            const auto Row = Rows[R];
            const int32 NearestRank = FMath::Clamp(Row.First + FMath::RoundToInt(((Relative | Side) - P.Layout[Row.First].Y) / P.Pitch), Row.First, Row.Last);
            for (int32 B = FMath::Max(Row.First, NearestRank-1); B <= FMath::Min(Row.Last, NearestRank+1); ++B)
                Visit(B);
        }
    };
    if (bPlanTransitExchange)
    {
        // A tight block can leave one traveller behind another's slot.
        // Plan exchanges against the measured pose first. A short sequence
        // of local improvements may resolve a cycle, but each member observes
        // at most one new rank for the whole encounter.
        TArray<int32, TInlineAllocator<64>> Assigned;
        Assigned.Reserve(Count);
        for (int32 Rank = 0; Rank < Count; ++Rank) Assigned.Add(Rank);
        const double MinimumGain = FMath::Square(.25 * P.Pitch);
        for (uint32 Pass = 0; Pass < FMath::CeilLogTwo(uint32(Count)); ++Pass)
        {
            bool bImproved = false;
            for (const int32 Original : Work)
            {
                const int32 Current = Assigned[Original];
                const auto& A = *ByRank[Current];
                const FVector2D Position(A.Start);
                const double OldA = FVector2D::DistSquared(Position, Slots[Current]);
                // A member that accepted a neighbour's slot can now have a
                // longer correction than it had at the start of this plan.
                if (OldA <= FMath::Square(CorrectionDistance)) continue;
                int32 Best = INDEX_NONE;
                double BestGain = MinimumGain;
                ForNearbySlots(Position, [&](int32 Candidate)
                {
                    if (Candidate == Current) return;
                    const auto& B = *ByRank[Candidate];
                    const int32 Other = B.Formation->Rank;
                    if (Swapped[Other] || Distance[Other] <= SettledDistance || B.Formation->bNearbyForeignBody
                        || !CanExchangeRecoverySlots(A, B)) return;
                    const FVector2D OtherXY(B.Start);
                    const double NewA = FVector2D::DistSquared(Position, Slots[Candidate]);
                    const double NewB = FVector2D::DistSquared(OtherXY, Slots[Current]);
                    const double OldB = FVector2D::DistSquared(OtherXY, Slots[Candidate]);
                    const double Gain = OldA + OldB - NewA - NewB;
                    if (NewA >= OldA || Gain <= BestGain || FMath::Max(NewA, NewB) >= FMath::Max(OldA, OldB)) return;
                    Best = Candidate;
                    BestGain = Gain;
                });
                if (Best == INDEX_NONE || !Clear(A, Slots[Best]) || !Clear(*ByRank[Best], Slots[Current])) continue;
                Assigned[ByRank[Best]->Formation->Rank] = Current;
                Assigned[Original] = Best;
                Swap(ByRank[Current], ByRank[Best]);
                bImproved = true;
                ++Exchanges;
            }
            if (!bImproved) break;
        }
        for (int32 Rank = 0; Rank < Count; ++Rank)
        {
            auto& Member = *ByRank[Rank]->Formation;
            if (Member.Rank == Rank) continue;
            Member.Rank = Rank;
            Member.QuietSeconds = 0.f;
            Swapped[Rank] = true;
        }
        return Exchanges;
    }
    if (bLanding && Work.Num() >= 3)
    {
        // A closed ring of arrivals can each be nearer the next unit's slot.
        // Pair swaps alone cannot resolve it without lengthening someone's walk.
        TArray<int32, TInlineAllocator<64>> Next, Visit;
        Next.Init(INDEX_NONE, Count);
        Visit.Init(INDEX_NONE, Count);
        for (const int32 Rank : Work)
        {
            const auto& A = *ByRank[Rank];
            const FVector2D XY(A.Start);
            double Best = FMath::Square(Distance[Rank]);
            ForNearbySlots(XY, [&](int32 B)
            {
                if (B == Rank || Swapped[B] || ByRank[B]->Formation->bNearbyForeignBody || ByRank[B]->Formation->bParked || !HaveEquivalentSlots(A, *ByRank[B])) return;
                const double D = FVector2D::DistSquared(XY, Slots[B]);
                if (D + UE_KINDA_SMALL_NUMBER < Best) { Next[Rank] = B; Best = D; }
            });
        }
        for (const int32 Start : Work)
        {
            if (Visit[Start] != INDEX_NONE) continue;
            int32 I = Start;
            while (I != INDEX_NONE && Visit[I] == INDEX_NONE)
            {
                Visit[I] = Start;
                I = Next[I];
            }
            if (I == INDEX_NONE || Visit[I] != Start) continue;
            const int32 First = I;
            if (Next[Next[First]] == First) continue; // Ordinary pairs are handled below.
            double OldLongest = 0., NewLongest = 0.;
            do
            {
                OldLongest = FMath::Max(OldLongest, Distance[I]);
                NewLongest = FMath::Max(NewLongest, FVector2D::Distance(FVector2D(ByRank[I]->Start), Slots[Next[I]]));
                I = Next[I];
            } while (I != First);
            if (OldLongest - NewLongest < .125 * P.Pitch) continue;
            bool bAllClear = true;
            do
            {
                if (!Clear(*ByRank[I], Slots[Next[I]])) { bAllClear = false; break; }
                I = Next[I];
            } while (I != First);
            if (!bAllClear) continue;
            const FOrcaAgent* Body = ByRank[First];
            do
            {
                const int32 Target = Next[I];
                Body->Formation->Rank = Target;
                Body->Formation->QuietSeconds = 0.f;
                Swap(Body, ByRank[Target]);
                Swapped[I] = true;
                ++Exchanges;
                I = Target;
            } while (I != First);
        }
    }
    for (const int32 Rank : Work)
    {
        if (Swapped[Rank]) continue;
        const auto& A = *ByRank[Rank];
        const FVector2D Position(A.Start);
        int32 Best = INDEX_NONE;
        double BestGain = bLanding ? FMath::Square(.25 * P.Pitch) : .5 * P.Pitch;
        ForNearbySlots(Position, [&](int32 B)
        {
            if (B == Rank || Swapped[B] || ByRank[B]->Formation->bNearbyForeignBody) return;
            const auto& Other = *ByRank[B];
            const FVector2D OtherXY(Other.Start);
            double Gain;
            if (bLanding)
            {
                if (!HaveEquivalentSlots(A, Other) || FVector2D::DistSquared(OtherXY, P.Destination) > FMath::Square(LandingReach)) return;
                const double NewA = FVector2D::DistSquared(Position, Slots[B]);
                const double NewB = FVector2D::DistSquared(OtherXY, Slots[Rank]);
                const double MaxDistance = FMath::Max(Distance[Rank], Distance[B]);
                // The longest correction must shorten by a meaningful physical
                // distance. Near-equal alternatives retain their current owners.
                if (FMath::Max(NewA, NewB) >= FMath::Square(MaxDistance-.125*P.Pitch)) return;
                if (Other.Formation->bParked && FVector2D::DistSquared(Position, OtherXY) >
                    FMath::Square(A.Radius + Other.Radius + .1 * P.Pitch)) return;
                Gain = FMath::Square(Distance[Rank]) + FMath::Square(Distance[B]) - NewA - NewB;
            }
            else
            {
                if (!CanExchangeRecoverySlots(A, Other)) return;
                const double SavedA = Distance[Rank] - FVector2D::Distance(Position, Slots[B]);
                const double SavedB = Distance[B] - FVector2D::Distance(OtherXY, Slots[Rank]);
                Gain = SavedA + SavedB;
                if (SavedA <= 0. || SavedB <= 0. || Gain < .2 * (Distance[Rank] + Distance[B])) return;
            }
            if (Gain <= BestGain) return;
            Best = B;
            BestGain = Gain;
        });
        // At most two bounded terrain walks per member. Unknown ground retains the current assignment.
        if (Best == INDEX_NONE || !Clear(A, Slots[Best]) || !Clear(*ByRank[Best], Slots[Rank])) continue;
        A.Formation->Rank = Best;
        ByRank[Best]->Formation->Rank = Rank;
        A.Formation->bParked = ByRank[Best]->Formation->bParked = false;
        A.Formation->QuietSeconds = ByRank[Best]->Formation->QuietSeconds = 0.f;
        Swap(ByRank[Rank], ByRank[Best]);
        Swapped[Rank] = true;
        Swapped[Best] = true;
        ++Exchanges;
    }
    if (bLanding && Exchanges && !P.ExchangedRanks.IsEmpty())
        P.ExchangedRanks.CombineWithBitwiseOR(Swapped, EBitwiseOperatorFlags::MinSize);
    return Exchanges;
}
}
