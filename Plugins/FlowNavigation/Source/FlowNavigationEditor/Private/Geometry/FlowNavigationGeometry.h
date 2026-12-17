#pragma once

#include "CoreMinimal.h"

class UWorld;

namespace UnrealFlow::Geometry
{
enum class ERepresentation : uint8
{
    SimpleCollision, ComplexAsSimple, LandscapeSimple, LandscapeFull, Unsupported
};

struct FTriangle
{
    FVector A, B, C; // Domain-local centimetres. Owned, with no physics pointers.
    int32 SourceIndex = INDEX_NONE;
};

struct FSource
{
    FString Id; // Component object path, stable within this map's source snapshot.
    FBox BoundsCm = FBox(ForceInit); // Domain-local broadphase bounds.
    ERepresentation Representation = ERepresentation::Unsupported;
    FString UnsupportedReason;
    int32 FirstTriangle = 0;
    int32 TriangleCount = 0;
    bool bFoundInOctree = false;
    // Computed over the complete selected complex mesh BEFORE bounds trimming.
    // Only upward-facing sheet geometry can use the narrow MVP surface path.
    bool bComplexSingleSheet = false;
    bool IsSupported() const { return UnsupportedReason.IsEmpty() && TriangleCount > 0; }
};

struct FConvexSolid
{
    int32 SourceIndex = INDEX_NONE;
    FBox BoundsCm = FBox(ForceInit);
    TArray<FPlane> Planes; // Outward local-space halfspaces. Interior <= 0.
};

struct FGatherOptions
{
    FBox BoundsCm = FBox(ForceInit);
    double FootprintMarginCm = 0;
    double HeadroomMarginCm = 0;
};

struct FRawGeometry
{
    FVector OriginCm = FVector::ZeroVector;
    FBox GatherBoundsCm = FBox(ForceInit); // World-space expanded bounds.
    TArray<FSource> Sources;
    TArray<FTriangle> Triangles;
    TArray<FConvexSolid> ConvexSolids;
    int32 OctreeCandidateCount = 0;
    int32 CensusCandidateCount = 0;
    FString NonStaticMesh; // Editor diagnostic only. Excluded from the geometry key.
    int32 UnsupportedCount = 0;
    bool bUsedNavigationOctree = false;
};

// Editor build-time/game-thread only. Physical Pawn-blocking static sources are
// included even when CanEverAffectNavigation is false or collision is PhysicsOnly.
// One component census supplements the optional octree. Never one scan per cell.
// Unsupported sources remain visible and must be blocked by profile preparation.
// Failure/cancellation leaves Out unchanged. No UObjects survive in the result.
bool GatherCollision(UWorld& World, const FGatherOptions& Options, FRawGeometry& Out,
    FString& OutError, TFunctionRef<bool()> ShouldCancel);
}
