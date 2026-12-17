#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UObject/SoftObjectPtr.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationTypes.h"
#include "Serialization/BulkData.h"
#include "FlowNavigationChunkData.generated.h"

inline constexpr int32 FlowNavigationTileCells = 64;
inline constexpr uint32 FlowNavigationChunkSchemaVersion = 1;
inline constexpr uint32 FlowNavigationPackedManifestSchemaVersion = 2;
inline constexpr uint32 FlowNavigationPreparationVersion = 2;
inline constexpr uint32 FlowNavigationHierarchySchemaVersion = 2;

/** Mathematical floor division. The remainder is always in [0, Divisor). */
FLOWNAVIGATIONRUNTIME_API int64 FlowNavigationFloorDiv(int64 Value, int64 Divisor);
FLOWNAVIGATIONRUNTIME_API int64 FlowNavigationFloorMod(int64 Value, int64 Divisor);

UCLASS(NotBlueprintable, NotBlueprintType, hidecategories=(Object))
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationTerrainChunk final : public UObject
{
    GENERATED_BODY()
public:
    virtual void Serialize(FArchive& Ar) override;
    UPROPERTY() FGuid DomainGuid;
    UPROPERTY() FGuid GridGeneration;
    UPROPERTY() FGuid SourceGeneration;
    UPROPERTY() uint32 SchemaVersion = FlowNavigationChunkSchemaVersion;
    UPROPERTY() uint32 PreparationVersion = FlowNavigationPreparationVersion;
    UPROPERTY() FString BuildKey;
    UPROPERTY() FString ProfilePath;
    UPROPERTY() FFlowNavigationProfileValues ProfileSnapshot;
    UPROPERTY() double CellSizeCm = 0;
    UPROPERTY() FVector GridOriginCm = FVector::ZeroVector;
    UPROPERTY() int64 FirstGlobalCellX = 0;
    UPROPERTY() int64 FirstGlobalCellY = 0;
    UPROPERTY() FFlowNavigationTileCoord Tile;
    UPROPERTY() int32 LocalMinX = 0;
    UPROPERTY() int32 LocalMinY = 0;
    UPROPERTY() int32 ValidWidth = 0;
    UPROPERTY() int32 ValidHeight = 0;
    /** One 64-bit row per tile row. Set bits are owned valid cells. */
    UPROPERTY() TArray<uint64> ValidCellRows;
    /** Canonical serialized prepared-domain payload for the valid rectangle only. */
    UPROPERTY() TArray<uint8> TerrainBytes;
    UPROPERTY() uint64 TerrainRevision = 0;
    UPROPERTY() FString ContentHash;
    UPROPERTY() FString BorderWest;
    UPROPERTY() FString BorderEast;
    UPROPERTY() FString BorderSouth;
    UPROPERTY() FString BorderNorth;
    /** Zero on retained U2B finite-chain data. Older hierarchies require Build. */
    UPROPERTY() uint32 HierarchyVersion = 0;
    UPROPERTY() TArray<uint8> TopologyBytes;
    UPROPERTY() FString TopologyHash;
};

/** Independently loaded compact connectivity. It never owns terrain chunks. */
UCLASS(NotBlueprintable, NotBlueprintType, hidecategories=(Object))
class FLOWNAVIGATIONRUNTIME_API UFlowNavigationCoarseTopologyData final : public UObject
{
    GENERATED_BODY()
public:
    UPROPERTY() FGuid DomainGuid;
    UPROPERTY() FGuid GridGeneration;
    UPROPERTY() FGuid SourceGeneration;
    UPROPERTY() uint32 HierarchyVersion = 0;
    UPROPERTY() FString ProfilePath;
    UPROPERTY() FFlowNavigationProfileValues ProfileSnapshot;
    UPROPERTY() double CellSizeCm = 0;
    UPROPERTY() FVector GridOriginCm = FVector::ZeroVector;
    UPROPERTY() TArray<uint8> TopologyBytes;
    UPROPERTY() FString ContentHash;
};

USTRUCT()
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkReference
{
    GENERATED_BODY()
    UPROPERTY() FFlowNavigationTileCoord Tile;
    UPROPERTY() int32 LocalMinX = 0;
    UPROPERTY() int32 LocalMinY = 0;
    UPROPERTY() int32 ValidWidth = 0;
    UPROPERTY() int32 ValidHeight = 0;
    UPROPERTY() uint64 TerrainRevision = 0;
    UPROPERTY() FString ContentHash;
    UPROPERTY() FString BorderWest;
    UPROPERTY() FString BorderEast;
    UPROPERTY() FString BorderSouth;
    UPROPERTY() FString BorderNorth;
    UPROPERTY() TSoftObjectPtr<UFlowNavigationTerrainChunk> Chunk;
    UPROPERTY() int64 TerrainPayloadBytes = 0;
    UPROPERTY() int64 TopologyPayloadBytes = 0;
    UPROPERTY() FString TopologyHash;
};

UCLASS(NotPlaceable, NotBlueprintable, hidecategories=(Actor, Rendering, Collision, Input, Replication, Tick))
class FLOWNAVIGATIONRUNTIME_API AFlowNavigationChunkManifest final : public AActor
{
    GENERATED_BODY()
public:
    AFlowNavigationChunkManifest();
    virtual void Serialize(FArchive& Ar) override;
    /** A non-inline, immutable cook payload. Byte ranges follow the sealed manifest array order. */
    FByteBulkData PackedTileBytes;
    static constexpr int32 PackedHeaderBytes = 20;
    void PackedTileIdentity(const FFlowNavigationChunkReference& Ref, uint8 (&Out)[PackedHeaderBytes]) const;
    bool HasPackedTiles() const { return SchemaVersion == FlowNavigationPackedManifestSchemaVersion; }
#if WITH_EDITOR
    bool BuildPackedTiles(FString& Error);
#endif
    bool HasPersistentPackedTiles() const { return HasPackedTiles() && bLoadedPackedTiles; }

private:
    bool bLoadedPackedTiles = false;

public:
    UPROPERTY() FGuid DomainGuid;
    UPROPERTY() FGuid GridGeneration;
    UPROPERTY() FGuid SourceGeneration;
    UPROPERTY() uint32 SchemaVersion = FlowNavigationChunkSchemaVersion;
    UPROPERTY() uint32 PreparationVersion = FlowNavigationPreparationVersion;
    UPROPERTY() FString BuildKey;
    UPROPERTY() FString ProfilePath;
    UPROPERTY() FFlowNavigationProfileValues ProfileSnapshot;
    UPROPERTY() double CellSizeCm = 0;
    UPROPERTY() FVector GridOriginCm = FVector::ZeroVector;
    UPROPERTY() int64 MinGlobalCellX = 0;
    UPROPERTY() int64 MinGlobalCellY = 0;
    UPROPERTY() int64 CellCountX = 0;
    UPROPERTY() int64 CellCountY = 0;
    UPROPERTY() uint64 Revision = 0;
    UPROPERTY() bool bCurrent = false;
    UPROPERTY() TArray<FFlowNavigationChunkReference> Chunks;
    UPROPERTY() uint32 HierarchyVersion = 0;
    UPROPERTY() FBox PreparedBoundsCm = FBox(ForceInit);
    UPROPERTY() TSoftObjectPtr<UFlowNavigationCoarseTopologyData> CoarseTopology;
    UPROPERTY() FString TopologyHash;
    UPROPERTY() int64 TopologyPayloadBytes = 0;
#if WITH_EDITOR
    virtual bool IsListedInSceneOutliner() const override { return false; }
    virtual void PostEditUndo() override;
#endif
};

FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationChunk(
    const UFlowNavigationTerrainChunk& Chunk, FString& Error);
FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationManifest(
    const AFlowNavigationChunkManifest& Manifest, FString& Error, bool bLoadChunks);
/** Identical persisted identity checks for cook validation and async publication. */
FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationChunkReference(
    const AFlowNavigationChunkManifest& Manifest, const FFlowNavigationChunkReference& Reference,
    const UFlowNavigationTerrainChunk& Chunk, FString& Error, bool bValidatePayload = true);
FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationCoarseTopologyReference(
    const AFlowNavigationChunkManifest& Manifest, const UFlowNavigationCoarseTopologyData& Topology,
    FString& Error, bool bValidatePayload = true);
