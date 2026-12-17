#include "Geometry/FlowNavigationPreparation.h"

#include "Misc/SecureHash.h"
#include "Serialization/MemoryWriter.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace UnrealFlow::Geometry
{
namespace
{
using FReal = long double;
using FPolygon = TArray<FVector2D>;
constexpr double SupportSkinCm = .1;
bool Finite(const FVector& P) { return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && FMath::IsFinite(P.Z); }
FVector2D XY(const FVector& P) { return {P.X, P.Y}; }
FReal Side(FVector2D A, FVector2D B, FVector2D P)
{ return (FReal(B.X) - A.X) * (FReal(P.Y) - A.Y) - (FReal(B.Y) - A.Y) * (FReal(P.X) - A.X); }
FBox2D Bounds(const FTriangle& T)
{ FBox2D B(ForceInit); B += XY(T.A); B += XY(T.B); B += XY(T.C); return B; }
bool Overlaps(const FBox2D& A, const FBox2D& B)
{ return A.Min.X <= B.Max.X && A.Max.X >= B.Min.X && A.Min.Y <= B.Max.Y && A.Max.Y >= B.Min.Y; }
double Guard(double Scale)
{ return 512 * std::numeric_limits<double>::epsilon() * std::max(1.0, Scale); }

FPolygon Clip(const FPolygon& Input, FVector2D A, FVector2D B, bool bInside = true)
{
    FPolygon Out;
    if (Input.IsEmpty()) return Out;
    FVector2D Previous = Input.Last();
    FReal PreviousSide = Side(A, B, Previous) * (bInside ? 1 : -1);
    for (const FVector2D& Current : Input)
    {
        const FReal CurrentSide = Side(A, B, Current) * (bInside ? 1 : -1);
        if ((PreviousSide < 0) != (CurrentSide < 0))
        {
            const FReal Alpha = PreviousSide / (PreviousSide - CurrentSide);
            Out.Add(FVector2D(double(FReal(Previous.X) + Alpha * (FReal(Current.X) - Previous.X)),
                double(FReal(Previous.Y) + Alpha * (FReal(Current.Y) - Previous.Y))));
        }
        if (CurrentSide >= 0) Out.Add(Current);
        Previous = Current; PreviousSide = CurrentSide;
    }
    return Out;
}
FReal Area(const FPolygon& P)
{
    FReal Sum = 0;
    for (int32 I = 1; I + 1 < P.Num(); ++I) Sum += Side(P[0], P[I], P[I + 1]);
    return std::abs(Sum) * .5L;
}
FPolygon Square(const FBox2D& B)
{ return {B.Min, {B.Max.X, B.Min.Y}, B.Max, {B.Min.X, B.Max.Y}}; }
FPolygon ClipToTriangle(FPolygon P, const FTriangle& T)
{ P = Clip(P, XY(T.A), XY(T.B)); P = Clip(P, XY(T.B), XY(T.C)); return Clip(P, XY(T.C), XY(T.A)); }
FPolygon ClipToPolygon(FPolygon P, const FPolygon& Boundary)
{
    for (int32 I = 0; I < Boundary.Num() && !P.IsEmpty(); ++I)
        P = Clip(P, Boundary[I], Boundary[(I + 1) % Boundary.Num()]);
    return P;
}
bool Plane(const FTriangle& T, FReal& GX, FReal& GY)
{
    const FReal AX = FReal(T.B.X) - T.A.X, AY = FReal(T.B.Y) - T.A.Y, AZ = FReal(T.B.Z) - T.A.Z;
    const FReal BX = FReal(T.C.X) - T.A.X, BY = FReal(T.C.Y) - T.A.Y, BZ = FReal(T.C.Z) - T.A.Z;
    const FReal D = AX * BY - AY * BX;
    if (!(D > 0)) return false;
    GX = (AZ * BY - AY * BZ) / D; GY = (AX * BZ - AZ * BX) / D;
    return std::isfinite(GX) && std::isfinite(GY);
}
double Height(const FTriangle& T, FVector2D P)
{
    FReal GX, GY;
    if (!Plane(T, GX, GY)) return std::numeric_limits<double>::quiet_NaN();
    return double(FReal(T.A.Z) + GX * (FReal(P.X) - T.A.X) + GY * (FReal(P.Y) - T.A.Y));
}
bool Contains(const FTriangle& T, FVector2D P)
{ return Side(XY(T.A), XY(T.B), P) >= 0 && Side(XY(T.B), XY(T.C), P) >= 0 && Side(XY(T.C), XY(T.A), P) >= 0; }
bool Contains(const FPolygon& Boundary, FVector2D P)
{
    for (int32 I = 0; I < Boundary.Num(); ++I)
        if (Side(Boundary[I], Boundary[(I + 1) % Boundary.Num()], P) < 0) return false;
    return Boundary.Num() >= 3;
}

template<class SignedDistance>
FPolygon ClipSigned(const FPolygon& Input, SignedDistance Distance, bool bInside)
{
    FPolygon Out;
    if (Input.IsEmpty()) return Out;
    FVector2D Previous = Input.Last(); FReal Prev = Distance(Previous) * (bInside ? 1 : -1);
    for (const FVector2D& Current : Input)
    {
        const FReal Value = Distance(Current) * (bInside ? 1 : -1);
        if ((Prev > 0) != (Value > 0))
        {
            const FReal Alpha = Prev / (Prev - Value);
            Out.Add({double(FReal(Previous.X) + Alpha * (FReal(Current.X) - Previous.X)),
                double(FReal(Previous.Y) + Alpha * (FReal(Current.Y) - Previous.Y))});
        }
        if (Value <= 0) Out.Add(Current);
        Previous = Current; Prev = Value;
    }
    return Out;
}

// Remove only regions strictly inside a real native convex solid. Coincident
// exterior sheets remain. A bridge with air below cannot erase the lower floor.
TArray<FPolygon> ExteriorPatches(const FTriangle& Support, FPolygon Input,
    const TArray<int32>& NearbySolids, const FRawGeometry& Raw, double Epsilon)
{
    TArray<FPolygon> Patches{MoveTemp(Input)};
    for (int32 SolidId : NearbySolids)
    {
        const FConvexSolid& Solid = Raw.ConvexSolids[SolidId];
        TArray<FPolygon> Remaining;
        for (FPolygon Inside : Patches)
        {
            bool bEntirelyOutside = false;
            for (const FPlane& Plane : Solid.Planes)
            {
                FReal Minimum = std::numeric_limits<FReal>::infinity();
                for (const FVector2D& P : Inside)
                    Minimum = std::min(Minimum, FReal(Plane.X) * P.X + FReal(Plane.Y) * P.Y
                        + FReal(Plane.Z) * Height(Support, P) - Plane.W);
                // An affine halfspace reaches its minimum at a polygon vertex.
                // No point can be strictly inside this solid. Preserve the
                // original polygon instead of generating rounded edge slivers
                // on its own/coplanar supporting solid.
                if (Minimum >= -Epsilon) { bEntirelyOutside = true; break; }
            }
            if (bEntirelyOutside) { Remaining.Add(MoveTemp(Inside)); continue; }
            for (const FPlane& Plane : Solid.Planes)
            {
                if (Inside.IsEmpty()) break;
                const auto Signed = [&](FVector2D P) -> FReal
                {
                    return FReal(Plane.X) * P.X + FReal(Plane.Y) * P.Y
                        + FReal(Plane.Z) * Height(Support, P) - Plane.W + Epsilon;
                };
                FPolygon Outside = ClipSigned(Inside, Signed, false);
                if (Area(Outside) > 0) Remaining.Add(MoveTemp(Outside));
                Inside = ClipSigned(Inside, Signed, true);
            }
        }
        Patches = MoveTemp(Remaining);
        if (Patches.IsEmpty()) break;
    }
    return Patches;
}

// A bounded XY index is shared by cell queries. Large triangles are stored in
// each intersected bin. There is no triangle-pair pass over the entire world.
class FSpatialBins
{
public:
    FSpatialBins(double InSide, FBox2D InExtent) : BinSide(InSide), Extent(InExtent) {}
    void Add(int32 Id, FBox2D Box)
    {
        if (!Overlaps(Box, Extent)) return;
        const FIntPoint Min = Bin({FMath::Max(Box.Min.X, Extent.Min.X), FMath::Max(Box.Min.Y, Extent.Min.Y)});
        const FIntPoint Max = Bin({FMath::Min(Box.Max.X, Extent.Max.X), FMath::Min(Box.Max.Y, Extent.Max.Y)});
        for (int32 Y = Min.Y; Y <= Max.Y; ++Y) for (int32 X = Min.X; X <= Max.X; ++X)
            Data.FindOrAdd({X, Y}).Add(Id);
    }
    TArray<int32> Query(FBox2D Box) const
    {
        TSet<int32> Found;
        const FIntPoint Min = Bin(Box.Min), Max = Bin(Box.Max);
        for (int32 Y = Min.Y; Y <= Max.Y; ++Y) for (int32 X = Min.X; X <= Max.X; ++X)
            if (const TArray<int32>* Values = Data.Find({X, Y})) for (int32 Id : *Values) Found.Add(Id);
        TArray<int32> Result = Found.Array(); Result.Sort(); return Result;
    }
private:
    FIntPoint Bin(FVector2D P) const
    { return {FMath::FloorToInt(P.X / BinSide), FMath::FloorToInt(P.Y / BinSide)}; }
    double BinSide;
    FBox2D Extent;
    TMap<FIntPoint, TArray<int32>> Data;
};

using FPolygon3 = TArray<FVector>;
FPolygon3 Clip3(const FPolygon3& Input, const FPlane& Plane)
{
    FPolygon3 Out;
    if (Input.IsEmpty()) return Out;
    FVector Previous = Input.Last(); FReal Prev = Plane.PlaneDot(Previous);
    for (const FVector& Current : Input)
    {
        const FReal Value = Plane.PlaneDot(Current);
        if ((Prev > 0) != (Value > 0))
        {
            const FReal Alpha = Prev / (Prev - Value);
            Out.Add(Previous + (Current - Previous) * double(Alpha));
        }
        if (Value <= 0) Out.Add(Current);
        Previous = Current; Prev = Value;
    }
    return Out;
}
bool BlocksAbove(const FTriangle& Obstacle, const FTriangle& Support, const FPolygon& Patch,
    const FBox2D& Box, double Top, double Epsilon)
{
    FReal GX, GY;
    if (!Plane(Support, GX, GY)) return true;
    const FPlane AboveSupport(Support.A + FVector(0, 0, Epsilon), FVector(double(GX), double(GY), -1));
    // An affine halfspace cannot intersect a triangle whose vertices all lie
    // strictly outside it. Use the same plane as the final clip, including its
    // epsilon. Ordinary ground facets then need no polygon allocations.
    if ((AboveSupport.PlaneDot(Obstacle.A)>0 && AboveSupport.PlaneDot(Obstacle.B)>0 && AboveSupport.PlaneDot(Obstacle.C)>0)
        || (Obstacle.A.Z>Top && Obstacle.B.Z>Top && Obstacle.C.Z>Top)) return false;
    FPolygon3 P{Obstacle.A, Obstacle.B, Obstacle.C};
    P = Clip3(P, FPlane(FVector(Box.Min.X, 0, 0), FVector(-1, 0, 0)));
    P = Clip3(P, FPlane(FVector(Box.Max.X, 0, 0), FVector(1, 0, 0)));
    P = Clip3(P, FPlane(FVector(0, Box.Min.Y, 0), FVector(0, -1, 0)));
    P = Clip3(P, FPlane(FVector(0, Box.Max.Y, 0), FVector(0, 1, 0)));
    for (int32 I = 0; I < Patch.Num(); ++I)
    {
        const FVector2D D = Patch[(I + 1) % Patch.Num()] - Patch[I];
        P = Clip3(P, FPlane(FVector(Patch[I], 0), FVector(D.Y, -D.X, 0)));
    }
    P = Clip3(P, FPlane(FVector(0, 0, Top), FVector(0, 0, 1)));
    // Keep only surfaces strictly above the supported terrain sheet. Same
    // ground facets are excluded without excusing a finite post/ceiling.
    P = Clip3(P, AboveSupport);
    return !P.IsEmpty();
}

bool Covered(const FBox2D& Box, const TArray<FPolygon>& Patches)
{
    TArray<FPolygon> Remaining{Square(Box)};
    for (const FPolygon& Patch : Patches)
    {
        TArray<FPolygon> Next;
        for (FPolygon Inside : Remaining)
        {
            for (int32 Edge = 0; Edge < Patch.Num() && !Inside.IsEmpty(); ++Edge)
            {
                FPolygon Outside = Clip(Inside, Patch[Edge], Patch[(Edge + 1) % Patch.Num()], false);
                if (Area(Outside) > 0) Next.Add(MoveTemp(Outside));
                Inside = Clip(Inside, Patch[Edge], Patch[(Edge + 1) % Patch.Num()]);
            }
        }
        Remaining = MoveTemp(Next);
        if (Remaining.IsEmpty()) return true;
        // Pathological overlap complexity rejects conservatively instead of
        // consuming unbounded temporary polygon storage for one cell.
        if (Remaining.Num() > 1024) return false;
    }
    return Remaining.IsEmpty();
}

bool InsideSolid(const FConvexSolid& Solid, const FVector& Point, double Epsilon)
{
    if (!Solid.BoundsCm.IsInsideOrOn(Point) || Solid.Planes.IsEmpty()) return false;
    for (const FPlane& P : Solid.Planes) if (P.PlaneDot(Point) > Epsilon) return false;
    return true;
}
}

static FString ComputeGeometryBuildKeyImpl(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& ProfilePath, bool bHierarchy)
{
    TArray<uint8> Bytes;
    FMemoryWriter Ar(Bytes, true);
    uint32 Version = FlowNavigationDomainVersion; Ar << Version;
    FVector Origin = Raw.OriginCm; FBox Bounds = Options.BoundsCm;
    double Radius = Profile.RadiusCm, HeightCm = Profile.HeightCm, Slope = Profile.MaxSlopeDegrees;
    double Cell = CellSizeCm, Footprint = Options.FootprintMarginCm, Headroom = Options.HeadroomMarginCm;
    FString Path = ProfilePath;
    Ar << Origin << Bounds << Radius << HeightCm << Slope << Cell << Footprint << Headroom << Path;
    int32 Count = Raw.Sources.Num(); Ar << Count;
    for (const FSource& Source : Raw.Sources)
    {
        FString Id = Source.Id, Reason = Source.UnsupportedReason;
        FBox SourceBounds = Source.BoundsCm; uint8 Representation = uint8(Source.Representation);
        bool bSingleSheet = Source.bComplexSingleSheet;
        Ar << Id;
        // Preserve the exact legacy stream when bHierarchy is false. Supported
        // source broadphase bounds can vary with native physics availability,
        // preparation consumes the exact triangles/solid bounds/planes below.
        // Unsupported and closed complex sources DO consume their source box.
        const bool bUsesSourceBounds = !Source.UnsupportedReason.IsEmpty()
            || (Source.Representation == ERepresentation::ComplexAsSimple && !Source.bComplexSingleSheet);
        if (!bHierarchy || bUsesSourceBounds) Ar << SourceBounds;
        Ar << Representation << Reason << bSingleSheet;
    }
    Count = Raw.Triangles.Num(); Ar << Count;
    for (const FTriangle& Triangle : Raw.Triangles)
    { FVector A = Triangle.A, B = Triangle.B, C = Triangle.C; int32 Source = Triangle.SourceIndex; Ar << A << B << C << Source; }
    Count = Raw.ConvexSolids.Num(); Ar << Count;
    for (const FConvexSolid& Solid : Raw.ConvexSolids)
    {
        FBox SolidBounds = Solid.BoundsCm; int32 Source = Solid.SourceIndex, Planes = Solid.Planes.Num();
        Ar << SolidBounds << Source << Planes;
        for (FPlane Plane : Solid.Planes) Ar << Plane;
    }
    uint8 Hash[FSHA1::DigestSize]; FSHA1::HashBuffer(Bytes.GetData(), Bytes.Num(), Hash);
    return BytesToHex(Hash, UE_ARRAY_COUNT(Hash));
}

FString ComputeGeometryBuildKey(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& ProfilePath)
{
    return ComputeGeometryBuildKeyImpl(Raw, Options, Profile, CellSizeCm, ProfilePath, false);
}

FString ComputeHierarchyGeometryBuildKey(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& ProfilePath)
{
    return FString(HierarchySourceKeyPrefix)
        + ComputeGeometryBuildKeyImpl(Raw, Options, Profile, CellSizeCm, ProfilePath, true);
}

bool PreparationDimensions(const FBox& Bounds, double CellSizeCm, FIntPoint& Out, FString& Error,
    const int32 MaximumCells)
{
    if (MaximumCells <= 0 || MaximumCells > FlowNavigationMaxChunkedPreparationCells
        || !Bounds.IsValid || !Finite(Bounds.Min) || !Finite(Bounds.Max) || !FMath::IsFinite(CellSizeCm) || CellSizeCm<=0)
    { Error=TEXT("Invalid bounds or cell size"); return false; }
    const double W=std::floor(Bounds.GetSize().X/CellSizeCm), H=std::floor(Bounds.GetSize().Y/CellSizeCm);
    if (!FMath::IsFinite(W) || !FMath::IsFinite(H) || W<1 || H<1 || W>MaximumCells || H>MaximumCells || W*H>MaximumCells)
    { Error=FString::Printf(TEXT("Use 1 to %d cells"),MaximumCells); return false; }
    Out=FIntPoint(int32(W),int32(H)); return true;
}

bool PrepareDomain(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& BuildKey,
    TSharedPtr<const FFlowNavigationPreparedDomain>& Out, FString& Error,
    TFunctionRef<bool()> ShouldCancel, const int32 MaximumCells)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainPreparation);
    Error.Reset();
    if (!Options.BoundsCm.IsValid || !Finite(Options.BoundsCm.Min) || !Finite(Options.BoundsCm.Max)
        || !Raw.OriginCm.Equals(Options.BoundsCm.Min, 0) || !FMath::IsFinite(CellSizeCm) || CellSizeCm <= 0
        || !FMath::IsFinite(Profile.RadiusCm) || Profile.RadiusCm <= 0
        || !FMath::IsFinite(Profile.HeightCm) || Profile.HeightCm < 2 * Profile.RadiusCm
        || !FMath::IsFinite(Profile.MaxSlopeDegrees) || Profile.MaxSlopeDegrees < 0 || Profile.MaxSlopeDegrees >= 90
        || Options.FootprintMarginCm < Profile.RadiusCm || Options.HeadroomMarginCm < Profile.HeightCm || BuildKey.IsEmpty())
    { Error = TEXT("Invalid preparation settings or insufficient capture footprint/headroom margin."); return false; }
    FIntPoint Dimensions;
    if (!PreparationDimensions(Options.BoundsCm,CellSizeCm,Dimensions,Error,MaximumCells)) return false;
    const int32 Width = Dimensions.X, HeightCells = Dimensions.Y, Count = Width * HeightCells;
    auto Domain = MakeShared<FFlowNavigationPreparedDomain>();
    Domain->OriginCm = Raw.OriginCm; Domain->BuildBoundsCm = Options.BoundsCm;
    Domain->Width = Width; Domain->Height = HeightCells;
    Domain->CellSizeCm = CellSizeCm; Domain->Profile = Profile; Domain->BuildKey = BuildKey;
    Domain->UnsupportedSources = Raw.UnsupportedCount;
    Domain->Blocked.Init(1, Count); Domain->Reasons.Init(uint8(EFlowNavigationCellReason::NoSupport), Count);
    Domain->GroundHeightCm.Init(0, Count); Domain->CornerHeightsCm.Init(0, Count * 4);
    const double Radius = Profile.RadiusCm;
    const FBox2D Extent(FVector2D(-Radius), FVector2D(Width * CellSizeCm + Radius, HeightCells * CellSizeCm + Radius));
    FSpatialBins TriangleBins(FMath::Max(CellSizeCm, 100.0), Extent);
    FSpatialBins SolidBins(FMath::Max(CellSizeCm, 100.0), Extent);
    FSpatialBins UnsupportedBins(FMath::Max(CellSizeCm, 100.0), Extent);
    for (int32 I = 0; I < Raw.Triangles.Num(); ++I)
    {
        if ((I & 255) == 0 && ShouldCancel()) { Error = TEXT("Preparation cancelled."); return false; }
        const FTriangle& T = Raw.Triangles[I];
        if (!Finite(T.A) || !Finite(T.B) || !Finite(T.C) || !Raw.Sources.IsValidIndex(T.SourceIndex))
        { Error = TEXT("Malformed owned collision snapshot."); return false; }
        TriangleBins.Add(I, Bounds(T));
    }
    for (int32 I = 0; I < Raw.ConvexSolids.Num(); ++I)
        SolidBins.Add(I, FBox2D(XY(Raw.ConvexSolids[I].BoundsCm.Min), XY(Raw.ConvexSolids[I].BoundsCm.Max)));
    for (int32 I = 0; I < Raw.Sources.Num(); ++I)
    {
        const FSource& Source = Raw.Sources[I];
        // General triangle collision does not supply a closed-solid interior
        // certificate. Do not infer free space inside an enclosing mesh from
        // the absence of nearby faces. Native box/convex and Landscape paths
        // remain supported. Closed/mixed complex meshes are Unsupported in MVP B.
        const bool bComplex = Source.Representation == ERepresentation::ComplexAsSimple && !Source.bComplexSingleSheet;
        if (!Source.UnsupportedReason.IsEmpty() || bComplex)
            UnsupportedBins.Add(I, FBox2D(XY(Source.BoundsCm.Min), XY(Source.BoundsCm.Max)));
        if (bComplex && Source.UnsupportedReason.IsEmpty()) ++Domain->UnsupportedSources;
    }
    const FReal SlopeLimit = Profile.MaxSlopeDegrees == 45 ? 1.0L
        : std::pow(std::tan(FReal(Profile.MaxSlopeDegrees) * std::acos(-1.0L) / 180), 2);
    const double LocalTop = Options.BoundsCm.GetSize().Z;
    double DisplayReferenceHeight = std::numeric_limits<double>::infinity();
    for (const FTriangle& T : Raw.Triangles)
    {
        FReal GX, GY;
        if (!Plane(T, GX, GY)) continue;
        const double Z = (T.A.Z + T.B.Z + T.C.Z) / 3;
        if (std::isfinite(Z) && Z >= 0 && Z <= LocalTop)
            DisplayReferenceHeight = FMath::Min(DisplayReferenceHeight, Z);
    }
    if (!std::isfinite(DisplayReferenceHeight)) DisplayReferenceHeight = 0;
    for (int32 Y = 0; Y < HeightCells; ++Y) for (int32 X = 0; X < Width; ++X)
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainCell);
        if (ShouldCancel()) { Error = TEXT("Preparation cancelled."); return false; }
        const int32 Cell = Y * Width + X;
        const FBox2D Box(FVector2D(X * CellSizeCm - Radius, Y * CellSizeCm - Radius),
            FVector2D((X + 1) * CellSizeCm + Radius, (Y + 1) * CellSizeCm + Radius));
        const TArray<int32> Nearby = TriangleBins.Query(Box);
        const TArray<int32> NearbySolids = SolidBins.Query(Box);
        const double Epsilon = Guard(std::max({std::abs(Box.Min.X), std::abs(Box.Min.Y),
            std::abs(Box.Max.X), std::abs(Box.Max.Y), std::abs(LocalTop)}));
        TArray<int32> Supports;
        TArray<FPolygon> Polygons;
        TArray<FPolygon> LocalPolygons;
        EFlowNavigationCellReason Reason = EFlowNavigationCellReason::Free;
        double MinGround = std::numeric_limits<double>::infinity(), MaxGround = -MinGround;
        for (int32 Id : Nearby)
        {
            const FTriangle& T = Raw.Triangles[Id];
            FReal GX, GY;
            if (!Plane(T, GX, GY)) continue;
            FPolygon P = ClipToTriangle(Square(Box), T);
            if (!(Area(P) > 0)) continue;
            // Retain original triangle boundaries when no solid subtraction is
            // needed. Clipping a patch to the cell and then clipping that rounded
            // polygon a second time creates artificial support gaps.
            TArray<FPolygon> Exposed = ExteriorPatches(T, {XY(T.A), XY(T.B), XY(T.C)}, NearbySolids, Raw, Epsilon);
            for (FPolygon& Patch : Exposed)
            {
                const FPolygon LocalPatch = ClipToPolygon(Square(Box), Patch);
                if (!(Area(LocalPatch) > 0)) continue;
                double Min = std::numeric_limits<double>::infinity(), Max = -Min;
                for (const FVector2D& Point : LocalPatch) { const double Z = Height(T, Point); Min = FMath::Min(Min, Z); Max = FMath::Max(Max, Z); }
                if (Max < 0 || Min > LocalTop) continue;
                if (Min < 0 || Max > LocalTop) { Reason = EFlowNavigationCellReason::Discontinuity; break; }
                if (GX * GX + GY * GY > SlopeLimit) { Reason = EFlowNavigationCellReason::TooSteep; break; }
                MinGround = FMath::Min(MinGround, Min); MaxGround = FMath::Max(MaxGround, Max);
                Supports.Add(Id); Polygons.Add(MoveTemp(Patch)); LocalPolygons.Add(LocalPatch);
            }
            if (Reason != EFlowNavigationCellReason::Free) break;
        }
        if (Reason == EFlowNavigationCellReason::Free)
        {
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainCoverage);
            for (int32 I = 0; I < Supports.Num() && Reason == EFlowNavigationCellReason::Free; ++I)
                for (int32 J = 0; J < I; ++J)
                {
                    const FPolygon Intersection = ClipToPolygon(LocalPolygons[I], Polygons[J]);
                    bool bDifferent = false;
                    // Convex clipping/classification performs several rounded
                    // plane operations. Retain their bounded roundoff guard.
                    for (const FVector2D& P : Intersection)
                        bDifferent |= std::abs(Height(Raw.Triangles[Supports[I]], P) - Height(Raw.Triangles[Supports[J]], P)) > 4 * Epsilon;
                    if (bDifferent) { Reason = Area(Intersection) > 0 ? EFlowNavigationCellReason::AmbiguousLayer : EFlowNavigationCellReason::Discontinuity; break; }
                }
            if (Reason == EFlowNavigationCellReason::Free && !Covered(Box, Polygons)) Reason = EFlowNavigationCellReason::NoSupport;
        }
        if (Reason == EFlowNavigationCellReason::Free)
        {
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainUnsupported);
            for (int32 Id : UnsupportedBins.Query(Box))
            {
                const FBox& B = Raw.Sources[Id].BoundsCm;
                if (Overlaps(Box, FBox2D(XY(B.Min), XY(B.Max)))
                    && B.Min.Z <= MaxGround + Profile.HeightCm + SupportSkinCm && B.Max.Z >= MinGround)
                { Reason = EFlowNavigationCellReason::Unsupported; break; }
            }
        }
        if (Reason == EFlowNavigationCellReason::Free)
        {
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainClearance);
            for (int32 I = 0; I < Supports.Num() && Reason == EFlowNavigationCellReason::Free; ++I)
            {
                const FTriangle& Support = Raw.Triangles[Supports[I]];
                for (int32 SolidId : NearbySolids)
                {
                    const FConvexSolid& Solid = Raw.ConvexSolids[SolidId];
                    for (const FVector2D& P : LocalPolygons[I])
                        if (InsideSolid(Solid, FVector(P.X, P.Y, Height(Support, P) + SupportSkinCm), Epsilon))
                        { Reason = EFlowNavigationCellReason::Clearance; break; }
                    if (Reason != EFlowNavigationCellReason::Free) break;
                }
                for (int32 Obstacle : Nearby)
                    if (Reason == EFlowNavigationCellReason::Free && BlocksAbove(Raw.Triangles[Obstacle], Support,
                        Polygons[I], Box, MaxGround + Profile.HeightCm + SupportSkinCm, 4 * Epsilon)) Reason = EFlowNavigationCellReason::Clearance;
            }
        }
        Domain->Reasons[Cell] = uint8(Reason);
        const bool bSafetyFree = Reason == EFlowNavigationCellReason::Free;
        const FVector2D Centre((X + .5) * CellSizeCm, (Y + .5) * CellSizeCm);
        const FVector2D Points[]{Centre, {X * CellSizeCm, Y * CellSizeCm},
            {(X + 1) * CellSizeCm, Y * CellSizeCm}, {(X + 1) * CellSizeCm, (Y + 1) * CellSizeCm},
            {X * CellSizeCm, (Y + 1) * CellSizeCm}};
        bool bHeightValid = true;
        for (int32 I = 0; I < 5; ++I)
        {
            bool bFound = false;
            double DisplayHeight = std::numeric_limits<double>::infinity();
            // Display placement is separate from certification. Blocked cells
            // use the lowest captured upward surface at each point, so a post
            // or overhead sheet does not place the blocked overlay on its top.
            const TArray<int32>& HeightCandidates = bSafetyFree ? Supports : Nearby;
            for (int32 CandidateIndex = 0; CandidateIndex < HeightCandidates.Num(); ++CandidateIndex)
            {
                const int32 Id = HeightCandidates[CandidateIndex];
                const FTriangle& T = Raw.Triangles[Id]; FReal GX, GY;
                if (!Plane(T, GX, GY)
                    || (bSafetyFree ? !Contains(Polygons[CandidateIndex], Points[I]) : !Contains(T, Points[I]))) continue;
                const double Z = Height(T, Points[I]);
                if (std::isfinite(Z) && Z >= 0 && Z <= LocalTop)
                { DisplayHeight = FMath::Min(DisplayHeight, Z); bFound = true; }
            }
            if (!bFound) DisplayHeight = std::isfinite(MinGround) ? MinGround : DisplayReferenceHeight;
            if (I == 0) Domain->GroundHeightCm[Cell] = DisplayHeight;
            else Domain->CornerHeightsCm[Cell * 4 + I - 1] = DisplayHeight;
            bHeightValid &= bFound;
        }
        if (bSafetyFree && bHeightValid) Domain->Blocked[Cell] = 0;
        else if (bSafetyFree) Domain->Reasons[Cell] = uint8(EFlowNavigationCellReason::NoSupport);
    }
    if (ShouldCancel()) { Error = TEXT("Preparation cancelled."); return false; }
    if (!ValidateFlowNavigationDomain(*Domain, Error, MaximumCells)) return false;
    Out = MoveTemp(Domain); return true;
}
}
