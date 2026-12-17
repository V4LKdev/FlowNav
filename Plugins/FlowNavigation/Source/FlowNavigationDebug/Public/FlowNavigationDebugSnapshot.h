#pragma once
#include "CoreMinimal.h"
#include "Math/Float16Color.h"

struct FFlowNavigationPreparedDomain;
struct FFlowNavigationChunkInspectionLease;

struct FFlowNavigationDebugOutline
{
    // Independent line pairs, clipped to the retained surface.
    TArray<FVector> Points;
    FLinearColor Color;
};

/** Immutable, domain-local terrain geometry. UV0 is cell-local, UV1 is its packed data texel centre. */
struct FLOWNAVIGATIONDEBUG_API FFlowNavigationDebugMesh
{
    TArray<FVector3f> Vertices;
    TArray<FVector2f> CellUVs;
    TArray<FVector2f> DataUVs;
    TArray<uint32> Indices;
};

/** Render-only CPU packet. No UObjects or live navigation references. Field packets contain texels but no geometry. */
struct FLOWNAVIGATIONDEBUG_API FFlowNavigationDebugSnapshot
{
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> Accounting;
    // Texture bulk data/resource can outlive the geometry packet through GC.
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> TextureAccounting;
    TArray<FFlowNavigationDebugMesh> Meshes;
    TArray<FFloat16Color> Texels;
    int32 Width = 0, Height = 0, AtlasWidth = 0, AtlasHeight = 0;
    bool bDomainCurrent = true;
    bool bChunkTerrain = false;
    bool bHasField = false;
    bool bPartialField = false; // Hierarchical waiting components remain absent, never unreachable.
    bool Validate(FString& OutError) const;
    FBox CalculateLocalBounds() const;
    bool IsEmpty() const { return Meshes.IsEmpty() && Texels.IsEmpty(); }
};

namespace UE::FlowNavigation
{
// RGBA16F: normalized cost, direction X/Y, exact integer (domainClass << 4) | fieldStatus.
// Domain: 0 free, 1 blocked, 2 unsupported. Field: 0 guidance, 1 arrived, 2 blocked, 3 unreachable, 15 absent.
inline constexpr int32 OverlayAtlasRow = 1024;
inline constexpr int32 OverlayMeshSide = 32;
inline constexpr double OverlayTerrainOffsetCm = 2.5;
FLOWNAVIGATIONDEBUG_API bool InitializeOverlayTexels(const FFlowNavigationPreparedDomain& Domain,
    FFlowNavigationDebugSnapshot& Out, FString& Error);
}
