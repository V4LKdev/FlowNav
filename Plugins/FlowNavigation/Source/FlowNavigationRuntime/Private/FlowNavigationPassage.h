#pragma once

#include "FlowFormationCrowd.h"

namespace UE::FlowNavigation::Crowd::Passage
{
struct FChannel
{
    FVector2D Center, Axis;
    double HalfLength = 0., CenterWidth = 0., Cell = 0.;
    FVector2D Lateral() const { return {-Axis.Y, Axis.X}; }
    double Along(FVector2D P) const { return (P-Center) | Axis; }
    double Across(FVector2D P) const { return (P-Center) | Lateral(); }
};

// Immutable data from the request already pinned by the movement adapter.
double CellSize(const FOrcaAgent& A);
bool GridCenter(const FOrcaAgent& A, FVector2D P, FVector2D& Out);
bool ClearSegment(const FOrcaAgent& A, FVector2D From, FVector2D To);
bool FindChannel(const FOrcaAgent& A, double OtherRadius, FChannel& Out);
bool StillExclusive(const FOrcaAgent& A, const FChannel& Geometry, double CombinedRadius);

/** Reverse local integration over walkable terrain with the occupied cross section removed.
 * The field belongs to an entrance, never to an individual agent. */
struct FPassagePotential
{
    static constexpr int32 Side = 49;
    static constexpr int32 Count = Side * Side;
    static constexpr uint64 BudgetBytes = 48 * 1024;
    TSharedPtr<Chunked::FAccountedOwner> Memory;
    bool Begin(const FOrcaAgent& A, const FChannel& Throat, int32 Direction);
    void Expand(const FOrcaAgent& A, int32& FrameWork);
    bool Sample(const FOrcaAgent& A, FVector2D& OutHeading, double& Distance) const;
    FVector2D Rejoin = FVector2D::ZeroVector;
    bool IsFinished() const { return Heap.IsEmpty(); }
private:
    struct FNode { float Cost; int16 Next, HeapIndex; };
    TArray<FNode> Nodes;
    TArray<int16> Heap;
    FChannel Channel;
    FVector2D Origin;
    FVector2D Position(int32 I) const;
    int32 Index(FVector2D P) const;
    bool Edge(const FOrcaAgent& A, FVector2D From, FVector2D To) const;
    void SwapHeap(int32 A, int32 B);
    void Promote(int16 Index);
    int16 Pop();
};
}
