#include "FlowNavigationChunkData.h"

#include "FlowNavigationDomain.h"
#include "FlowNavigationHierarchy.h"
#include "FlowNavigationHierarchicalValidation.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Engine/World.h"
#include "Misc/SecureHash.h"
#include "Serialization/ArchiveProxy.h"
#include "Serialization/MemoryWriter.h"
#include "Serialization/CustomVersion.h"
#include "UObject/UnrealType.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
const FGuid ChunkPayloadVersion(0x9FE887B1, 0x86A94D18, 0xA9139EC2, 0x6C4A52B5);
constexpr int32 BulkByteArrays = 1;
FCustomVersionRegistration RegisterChunkPayloadVersion(ChunkPayloadVersion, BulkByteArrays, TEXT("FlowNavigationChunkPayload"));

class FChunkHeaderArchive final : public FArchiveProxy
{
public:
    explicit FChunkHeaderArchive(FArchive& Ar) : FArchiveProxy(Ar) {}
    virtual bool ShouldSkipProperty(const FProperty* Property) const override
    {
        const FName Name = Property->GetFName();
        const bool TileBuffer = Property->GetOwnerStruct() == UFlowNavigationTerrainChunk::StaticClass()
            && (Name == GET_MEMBER_NAME_CHECKED(UFlowNavigationTerrainChunk, TerrainBytes)
                || Name == GET_MEMBER_NAME_CHECKED(UFlowNavigationTerrainChunk, TopologyBytes));
        return TileBuffer || FArchiveProxy::ShouldSkipProperty(Property);
    }
};

void SerializeTileBytes(FArchive& Ar, TArray<uint8>& Bytes, int32 MaxBytes)
{
    int32 Count = Bytes.Num();
    Ar << Count;
    const int64 MaxArchiveBytes = Ar.GetMaxSerializeSize();
    const int64 Position = Ar.IsLoading() ? Ar.Tell() : -1;
    const int64 Size = Ar.IsLoading() ? Ar.TotalSize() : -1;
    if (Ar.IsError() || Count < 0 || Count > MaxBytes || (MaxArchiveBytes > 0 && Count > MaxArchiveBytes)
        || (Position >= 0 && Size >= 0 && (Position > Size || Count > Size - Position)))
    {
        Ar.SetError();
        return;
    }
    if (Ar.IsLoading()) Bytes.SetNumUninitialized(Count);
    if (Count) Ar.Serialize(Bytes.GetData(), Count);
}

bool FiniteVector(const FVector& V)
{
    return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
}

FString HashBytes(const TArray<uint8>& Bytes)
{
    FSHAHash Hash{};
    FSHA1::HashBuffer(Bytes.GetData(), Bytes.Num(), Hash.Hash);
    return Hash.ToString();
}

bool AddInt64(const int64 A, const int64 B, int64& Out)
{
    if ((B > 0 && A > MAX_int64 - B) || (B < 0 && A < MIN_int64 - B)) return false;
    Out = A + B; return true;
}

bool MultiplyPositiveInt64(const int64 A, const int64 B, int64& Out)
{
    if (A <= 0 || B <= 0 || A > MAX_int64 / B) return false;
    Out = A * B; return true;
}

bool TileBase(const int64 Tile, int64& Out)
{
    if (Tile > MAX_int64 / FlowNavigationTileCells || Tile < MIN_int64 / FlowNavigationTileCells) return false;
    Out = Tile * FlowNavigationTileCells; return true;
}

bool ValidProfile(const FFlowNavigationProfileValues& Profile)
{
    return FMath::IsFinite(Profile.RadiusCm) && Profile.RadiusCm > 0
        && FMath::IsFinite(Profile.HeightCm) && Profile.HeightCm >= 2 * Profile.RadiusCm
        && FMath::IsFinite(Profile.MaxSlopeDegrees) && Profile.MaxSlopeDegrees >= 0
        && Profile.MaxSlopeDegrees < 90;
}

bool ValidLocalRectangle(const int32 MinX, const int32 MinY, const int32 Width, const int32 Height)
{
    // Check each operand before subtraction, addition or mask shifts. Serialized
    // int32 values are untrusted and can otherwise overflow before rejection.
    return MinX >= 0 && MinX < FlowNavigationTileCells
        && MinY >= 0 && MinY < FlowNavigationTileCells
        && Width > 0 && Width <= FlowNavigationTileCells - MinX
        && Height > 0 && Height <= FlowNavigationTileCells - MinY;
}

bool ManifestExtent(const AFlowNavigationChunkManifest& Manifest, int64& MaxGlobalX,
    int64& MaxGlobalY, int64& ExpectedCells, FString& Error)
{
    if (Manifest.HierarchyVersion == 1)
    { Error = TEXT("Rebuild Required - older hierarchy format"); return false; }
    if (Manifest.HierarchyVersion!=0 && (Manifest.BuildKey.Len()>1024 || Manifest.ProfilePath.Len()>1024
        || Manifest.TopologyHash.Len()>128 || Manifest.CoarseTopology.ToSoftObjectPath().GetSubPathUtf8String().Len()>1024))
    { Error=TEXT("Hierarchical manifest metadata exceeds its bounded string contract."); return false; }
    if (!Manifest.DomainGuid.IsValid() || !Manifest.GridGeneration.IsValid() || !Manifest.SourceGeneration.IsValid()
        || (Manifest.SchemaVersion != FlowNavigationChunkSchemaVersion
            && !(Manifest.HasPackedTiles() && Manifest.HierarchyVersion == FlowNavigationHierarchySchemaVersion))
        || Manifest.PreparationVersion != FlowNavigationPreparationVersion || Manifest.BuildKey.IsEmpty()
        || Manifest.ProfilePath.IsEmpty() || !ValidProfile(Manifest.ProfileSnapshot)
        || !FMath::IsFinite(Manifest.CellSizeCm) || Manifest.CellSizeCm <= 0
        || !FiniteVector(Manifest.GridOriginCm) || Manifest.CellCountX <= 0 || Manifest.CellCountY <= 0
        || Manifest.Revision == 0 || !Manifest.bCurrent || Manifest.Chunks.IsEmpty())
    { Error = TEXT("Chunk manifest identity or grid is invalid."); return false; }
    if (!AddInt64(Manifest.MinGlobalCellX, Manifest.CellCountX, MaxGlobalX)
        || !AddInt64(Manifest.MinGlobalCellY, Manifest.CellCountY, MaxGlobalY)
        || !MultiplyPositiveInt64(Manifest.CellCountX, Manifest.CellCountY, ExpectedCells))
    { Error = TEXT("Chunk manifest grid extent or cell product overflows."); return false; }
    if (Manifest.HierarchyVersion == 0)
    {
        if (!Manifest.CoarseTopology.IsNull() || !Manifest.TopologyHash.IsEmpty() || Manifest.TopologyPayloadBytes != 0)
        { Error = TEXT("Legacy manifest contains mixed hierarchy metadata."); return false; }
    }
    else if (Manifest.HierarchyVersion == FlowNavigationHierarchySchemaVersion)
    {
        const auto& Bounds = Manifest.PreparedBoundsCm;
        const FVector ExpectedMin = Manifest.GridOriginCm + FVector(
            double(Manifest.MinGlobalCellX) * Manifest.CellSizeCm,
            double(Manifest.MinGlobalCellY) * Manifest.CellSizeCm, 0);
        if (Manifest.CoarseTopology.IsNull() || Manifest.TopologyHash.IsEmpty()
            || Manifest.TopologyPayloadBytes <= 0
            || uint64(Manifest.TopologyPayloadBytes) > UE::FlowNavigation::Hierarchy::FLimits{}.MaximumSerializedBytes
            || Manifest.Chunks.Num() > int32(UE::FlowNavigation::Hierarchy::FLimits{}.MaximumTiles)
            || !Bounds.IsValid || !FiniteVector(Bounds.Min) || !FiniteVector(Bounds.Max)
            || !Bounds.Min.Equals(ExpectedMin, 1.e-6) || Bounds.Max.Z <= Bounds.Min.Z
            || FMath::FloorToDouble(Bounds.GetSize().X / Manifest.CellSizeCm) != double(Manifest.CellCountX)
            || FMath::FloorToDouble(Bounds.GetSize().Y / Manifest.CellSizeCm) != double(Manifest.CellCountY))
        { Error = TEXT("Hierarchy manifest metadata, bounds or payload limit is invalid."); return false; }
    }
    else { Error = TEXT("Unsupported hierarchy version."); return false; }
    return true;
}

bool ReferenceExtent(const AFlowNavigationChunkManifest& Manifest, const FFlowNavigationChunkReference& Reference,
    const int64 MaxGlobalX, const int64 MaxGlobalY, int64& FirstX, int64& FirstY, FString& Error)
{
    if (Manifest.HierarchyVersion!=0 && (Reference.ContentHash.Len()>128 || Reference.TopologyHash.Len()>128
        || Reference.BorderWest.Len()>128 || Reference.BorderEast.Len()>128
        || Reference.BorderSouth.Len()>128 || Reference.BorderNorth.Len()>128
        || Reference.Chunk.ToSoftObjectPath().GetSubPathUtf8String().Len()>1024))
    { Error=TEXT("Hierarchical chunk reference exceeds its bounded string contract."); return false; }
    if (!ValidLocalRectangle(Reference.LocalMinX, Reference.LocalMinY, Reference.ValidWidth, Reference.ValidHeight)
        || Reference.TerrainRevision == 0 || Reference.ContentHash.IsEmpty() || Reference.Chunk.IsNull()
        || Reference.BorderWest.IsEmpty() || Reference.BorderEast.IsEmpty()
        || Reference.BorderSouth.IsEmpty() || Reference.BorderNorth.IsEmpty())
    { Error = TEXT("Chunk manifest contains an incomplete entry."); return false; }
    if ((Manifest.HierarchyVersion == 0 &&
            (Reference.TopologyPayloadBytes != 0 || !Reference.TopologyHash.IsEmpty()))
        || (Manifest.HierarchyVersion != 0 &&
            (Reference.TerrainPayloadBytes <= 0 || Reference.TopologyPayloadBytes <= 0
             || Reference.TopologyHash.IsEmpty()
             || Reference.TopologyPayloadBytes > 1024 * 1024)))
    { Error = TEXT("Chunk reference contains missing or mixed hierarchy payload metadata."); return false; }
    int64 TileCellX = 0, TileCellY = 0, TileLastX = 0, TileLastY = 0;
    if (!TileBase(Reference.Tile.X, TileCellX) || !TileBase(Reference.Tile.Y, TileCellY)
        || !AddInt64(TileCellX, FlowNavigationTileCells, TileLastX)
        || !AddInt64(TileCellY, FlowNavigationTileCells, TileLastY))
    { Error = TEXT("Chunk manifest tile extent overflows."); return false; }
    FirstX = FMath::Max<int64>(Manifest.MinGlobalCellX, TileCellX);
    FirstY = FMath::Max<int64>(Manifest.MinGlobalCellY, TileCellY);
    const int64 LastX = FMath::Min<int64>(MaxGlobalX, TileLastX);
    const int64 LastY = FMath::Min<int64>(MaxGlobalY, TileLastY);
    // A nonempty intersection bounds every difference below to one tile.
    if (LastX <= FirstX || LastY <= FirstY
        || Reference.LocalMinX != FirstX - TileCellX || Reference.LocalMinY != FirstY - TileCellY
        || Reference.ValidWidth != LastX - FirstX || Reference.ValidHeight != LastY - FirstY)
    { Error = TEXT("Chunk manifest entry does not exactly own its half-open grid intersection."); return false; }
    return true;
}
}

void UFlowNavigationTerrainChunk::Serialize(FArchive& Ar)
{
    Ar.UsingCustomVersion(ChunkPayloadVersion);
    // Cooked unversioned property serialization already bulk-copies bytes.
    // Keep reflection and the original format for old packages and all
    // non-package operations, including transactions, duplication and GC.
    const bool VersionedPackage = Ar.IsPersistent() && !Ar.UseUnversionedPropertySerialization()
        && !Ar.IsTextFormat() && !Ar.IsSaveGame() && !Ar.IsTransacting() && !Ar.IsObjectReferenceCollector() && !Ar.IsCountingMemory()
        && !(Ar.GetPortFlags() & (PPF_Duplicate | PPF_DuplicateForPIE))
        && (Ar.IsSaving() || Ar.IsLoading());
    if (!VersionedPackage || (Ar.IsLoading() && Ar.CustomVer(ChunkPayloadVersion) < BulkByteArrays))
    {
        Super::Serialize(Ar);
        return;
    }
    FChunkHeaderArchive Header(Ar);
    Super::Serialize(Header);
    SerializeTileBytes(Ar, TerrainBytes, MAX_int32);
    if (!Ar.IsError()) SerializeTileBytes(Ar, TopologyBytes, 1024 * 1024);
}

int64 FlowNavigationFloorDiv(const int64 Value, const int64 Divisor)
{
    check(Divisor > 0);
    const int64 Quotient = Value / Divisor;
    const int64 Remainder = Value % Divisor;
    return Quotient - (Remainder < 0 ? 1 : 0);
}

int64 FlowNavigationFloorMod(const int64 Value, const int64 Divisor)
{
    return Value - FlowNavigationFloorDiv(Value, Divisor) * Divisor;
}

AFlowNavigationChunkManifest::AFlowNavigationChunkManifest()
{
    PrimaryActorTick.bCanEverTick = false;
    SetCanBeDamaged(false);
#if WITH_EDITORONLY_DATA
    bIsSpatiallyLoaded = false;
#endif
}

void AFlowNavigationChunkManifest::Serialize(FArchive& Ar)
{
    Super::Serialize(Ar);
    // The existing reflected schema also survives unversioned cooked property serialization.
    // Older packed-property-free manifests end immediately after the Actor properties.
    if (!HasPackedTiles() || !Ar.IsPersistent() || !(Ar.IsLoading() || Ar.IsSaving())
        || Ar.IsTransacting() || Ar.IsObjectReferenceCollector() || Ar.IsCountingMemory()
        || Ar.IsTextFormat() || Ar.IsSaveGame() || HasAnyFlags(RF_ClassDefaultObject)
        || (Ar.GetPortFlags() & (PPF_Duplicate | PPF_DuplicateForPIE))) return;
    if (Ar.IsSaving()) PackedTileBytes.SetBulkDataFlags(BULKDATA_Force_NOT_InlinePayload);
    PackedTileBytes.Serialize(Ar, this);
    if (Ar.IsLoading()) bLoadedPackedTiles = true;
}

void AFlowNavigationChunkManifest::PackedTileIdentity(const FFlowNavigationChunkReference& Ref, uint8 (&Out)[PackedHeaderBytes]) const
{
    TArray<uint8> Canonical;
    FMemoryWriter Writer(Canonical);
    auto Add=[&Writer](auto Value) { Writer << Value; };
    Add(DomainGuid); Add(GridGeneration); Add(SourceGeneration); Add(FlowNavigationPackedManifestSchemaVersion); Add(PreparationVersion); Add(HierarchyVersion);
    Add(BuildKey); Add(ProfilePath); Add(ProfileSnapshot.RadiusCm); Add(ProfileSnapshot.HeightCm); Add(ProfileSnapshot.MaxSlopeDegrees);
    Add(CellSizeCm); Add(GridOriginCm); Add(MinGlobalCellX); Add(MinGlobalCellY); Add(CellCountX); Add(CellCountY);
    Add(Ref.Tile.X); Add(Ref.Tile.Y); Add(Ref.LocalMinX); Add(Ref.LocalMinY); Add(Ref.ValidWidth); Add(Ref.ValidHeight);
    Add(Ref.TerrainRevision); Add(Ref.TerrainPayloadBytes); Add(Ref.TopologyPayloadBytes);
    Add(Ref.ContentHash); Add(Ref.TopologyHash); Add(Ref.BorderWest); Add(Ref.BorderEast); Add(Ref.BorderSouth); Add(Ref.BorderNorth);
    Add(Ref.Chunk.ToSoftObjectPath().ToString());
    FSHA1::HashBuffer(Canonical.GetData(),Canonical.Num(),Out);
}

#if WITH_EDITOR
bool AFlowNavigationChunkManifest::BuildPackedTiles(FString& Error)
{
    if (!ValidateFlowNavigationManifest(*this,Error,false)) return false;
    int64 Total=0;
    for (const auto& Ref : Chunks)
    {
        if (Ref.TerrainPayloadBytes<=0 || Ref.TerrainPayloadBytes>1024*1024 || Ref.TopologyPayloadBytes<=0 || Ref.TopologyPayloadBytes>1024*1024)
        { Error=TEXT("Invalid terrain range dimensions"); return false; }
        Total+=PackedHeaderBytes+Ref.TerrainPayloadBytes+Ref.TopologyPayloadBytes;
    }
    // Large generated domains retain their individually streamed files. This is only an editor bake allocation.
    if (!Total || Total > 512ll * 1024 * 1024)
    {
        PackedTileBytes = FByteBulkData();
        bLoadedPackedTiles = false;
        SchemaVersion = FlowNavigationChunkSchemaVersion;
        return true;
    }
    TArray<TStrongObjectPtr<UFlowNavigationTerrainChunk>> Sources;
    Sources.Reserve(Chunks.Num());
    for (const FFlowNavigationChunkReference& Ref : Chunks)
    {
        UFlowNavigationTerrainChunk* Tile = Ref.Chunk.LoadSynchronous();
        if (!Tile || !ValidateFlowNavigationChunkReference(*this, Ref, *Tile, Error, true)) return false;
        Sources.Emplace(Tile);
    }

    // Detach any previous archive and reset its physical chunk ID before rewriting.
    PackedTileBytes = FByteBulkData();
    bLoadedPackedTiles = false;
    PackedTileBytes.Lock(LOCK_READ_WRITE);
    uint8* Dest = static_cast<uint8*>(PackedTileBytes.Realloc(Total));
    for (int32 Index = 0; Index < Chunks.Num(); ++Index)
    {
        uint8 Identity[PackedHeaderBytes];
        PackedTileIdentity(Chunks[Index], Identity);
        FMemory::Memcpy(Dest, Identity, PackedHeaderBytes);
        Dest += PackedHeaderBytes;
        for (const TArray<uint8>* Payload : {&Sources[Index]->TerrainBytes, &Sources[Index]->TopologyBytes})
        {
            FMemory::Memcpy(Dest, Payload->GetData(), Payload->Num());
            Dest += Payload->Num();
        }
    }
    PackedTileBytes.Unlock();
    PackedTileBytes.SetBulkDataFlags(BULKDATA_Force_NOT_InlinePayload);
    SchemaVersion = FlowNavigationPackedManifestSchemaVersion;
    return true;
}
void AFlowNavigationChunkManifest::PostEditUndo()
{
    Super::PostEditUndo();
    if (UWorld* World = GetWorld())
        if (UFlowNavigationWorldSubsystem* Service = World->GetSubsystem<UFlowNavigationWorldSubsystem>())
            Service->RefreshAll();
}
#endif

namespace
{
bool ValidateChunkHeader(const UFlowNavigationTerrainChunk& Chunk, FString& Error)
{
    Error.Reset();
    if (Chunk.HierarchyVersion == 1)
    { Error = TEXT("Rebuild Required - older hierarchy format"); return false; }
    if (Chunk.HierarchyVersion!=0 && (Chunk.BuildKey.Len()>1024 || Chunk.ProfilePath.Len()>1024
        || Chunk.ContentHash.Len()>128 || Chunk.TopologyHash.Len()>128
        || Chunk.BorderWest.Len()>128 || Chunk.BorderEast.Len()>128
        || Chunk.BorderSouth.Len()>128 || Chunk.BorderNorth.Len()>128))
    { Error=TEXT("Hierarchical chunk metadata exceeds its bounded string contract."); return false; }
    if (!Chunk.DomainGuid.IsValid() || !Chunk.GridGeneration.IsValid() || !Chunk.SourceGeneration.IsValid()
        || Chunk.SchemaVersion != FlowNavigationChunkSchemaVersion
        || Chunk.PreparationVersion != FlowNavigationPreparationVersion
        || Chunk.BuildKey.IsEmpty() || Chunk.ProfilePath.IsEmpty() || !ValidProfile(Chunk.ProfileSnapshot)
        || !FMath::IsFinite(Chunk.CellSizeCm) || Chunk.CellSizeCm <= 0
        || !FiniteVector(Chunk.GridOriginCm)
        || !ValidLocalRectangle(Chunk.LocalMinX, Chunk.LocalMinY, Chunk.ValidWidth, Chunk.ValidHeight)
        || Chunk.ValidCellRows.Num() != FlowNavigationTileCells || Chunk.TerrainBytes.IsEmpty()
        || Chunk.TerrainRevision == 0 || Chunk.ContentHash.IsEmpty() || Chunk.BorderWest.IsEmpty()
        || Chunk.BorderEast.IsEmpty() || Chunk.BorderSouth.IsEmpty() || Chunk.BorderNorth.IsEmpty())
    { Error = TEXT("Chunk identity, dimensions or payload are invalid."); return false; }
    if ((Chunk.HierarchyVersion == 0 && (!Chunk.TopologyBytes.IsEmpty() || !Chunk.TopologyHash.IsEmpty()))
        || (Chunk.HierarchyVersion == FlowNavigationHierarchySchemaVersion &&
            (Chunk.TopologyBytes.IsEmpty() || Chunk.TopologyHash.IsEmpty()
             || Chunk.TopologyBytes.Num() > 1024 * 1024))
        || (Chunk.HierarchyVersion != 0 && Chunk.HierarchyVersion != FlowNavigationHierarchySchemaVersion))
    { Error = TEXT("Chunk contains missing, mixed or unsupported hierarchy data."); return false; }
    const uint64 WidthMask = Chunk.ValidWidth == 64 ? MAX_uint64 : ((uint64(1) << Chunk.ValidWidth) - 1);
    const uint64 RowMask = WidthMask << Chunk.LocalMinX;
    for (int32 Y = 0; Y < FlowNavigationTileCells; ++Y)
        if (Chunk.ValidCellRows[Y] != (Y >= Chunk.LocalMinY && Y < Chunk.LocalMinY + Chunk.ValidHeight ? RowMask : 0))
        { Error = TEXT("Chunk valid-cell mask is not its canonical half-open rectangle."); return false; }
    int64 TileCellX = 0, TileCellY = 0, ExpectedFirstX = 0, ExpectedFirstY = 0;
    if (!TileBase(Chunk.Tile.X, TileCellX) || !TileBase(Chunk.Tile.Y, TileCellY)
        || !AddInt64(TileCellX, Chunk.LocalMinX, ExpectedFirstX)
        || !AddInt64(TileCellY, Chunk.LocalMinY, ExpectedFirstY)
        || Chunk.FirstGlobalCellX != ExpectedFirstX || Chunk.FirstGlobalCellY != ExpectedFirstY)
    { Error = TEXT("Chunk global-cell address overflows or disagrees with its tile-local address."); return false; }
    return true;
}
}

bool ValidateFlowNavigationChunk(const UFlowNavigationTerrainChunk& Chunk, FString& Error)
{
    if (!ValidateChunkHeader(Chunk, Error)) return false;
    FString DomainError;
    const auto Domain = DeserializeFlowNavigationDomain(Chunk.TerrainBytes, DomainError);
    const int64 ExpectedFirstX = Chunk.FirstGlobalCellX, ExpectedFirstY = Chunk.FirstGlobalCellY;
    const FVector ExpectedOrigin = Chunk.GridOriginCm + FVector(double(ExpectedFirstX) * Chunk.CellSizeCm,
        double(ExpectedFirstY) * Chunk.CellSizeCm, 0);
    const FString ExpectedPayloadKey = FString::Printf(TEXT("%s|tile:%lld,%lld|generation:%s"), *Chunk.BuildKey,
        static_cast<long long>(Chunk.Tile.X), static_cast<long long>(Chunk.Tile.Y),
        *Chunk.SourceGeneration.ToString(EGuidFormats::Digits));
    if (!Domain || Domain->Width != Chunk.ValidWidth || Domain->Height != Chunk.ValidHeight
        || Domain->CellSizeCm != Chunk.CellSizeCm || Domain->Profile.RadiusCm != Chunk.ProfileSnapshot.RadiusCm
        || Domain->Profile.HeightCm != Chunk.ProfileSnapshot.HeightCm
        || Domain->Profile.MaxSlopeDegrees != Chunk.ProfileSnapshot.MaxSlopeDegrees
        || !Domain->OriginCm.Equals(ExpectedOrigin, 1.e-6) || Domain->BuildKey != ExpectedPayloadKey)
    { Error = DomainError.IsEmpty() ? TEXT("Chunk terrain payload disagrees with its header.") : DomainError; return false; }
    if (HashBytes(Chunk.TerrainBytes) != Chunk.ContentHash)
    { Error = TEXT("Chunk content hash does not match its terrain payload."); return false; }
    if (Chunk.HierarchyVersion != 0)
    {
        namespace H = UE::FlowNavigation::Hierarchy;
        H::FTileTopology Topology;
        if (HashBytes(Chunk.TopologyBytes) != Chunk.TopologyHash)
        { Error = TEXT("Chunk topology hash does not match its payload."); return false; }
        if (!H::DeserializeTileTopology(Chunk.TopologyBytes, Topology, Error)) return false;
        const auto& Summary = Topology.Summary;
        if (Summary.Tile.X != Chunk.Tile.X || Summary.Tile.Y != Chunk.Tile.Y
            || Summary.MinX != Chunk.LocalMinX || Summary.MinY != Chunk.LocalMinY
            || Summary.Width != Chunk.ValidWidth || Summary.Height != Chunk.ValidHeight
            || Summary.CellSizeMetres != Chunk.CellSizeCm / 100.
            || Summary.MaximumSlopeDegrees != Chunk.ProfileSnapshot.MaxSlopeDegrees)
        { Error = TEXT("Chunk topology shape disagrees with its terrain header."); return false; }
        // Full validation seals the numerical topology to the prepared terrain,
        // not merely to another self-consistent set of component labels/costs.
        if (!UE::FlowNavigation::HierarchicalValidation::ValidatePreparedTopology(
            *Domain, Topology, Chunk.TopologyBytes, Error)) return false;
    }
    return true;
}

bool ValidateFlowNavigationChunkReference(const AFlowNavigationChunkManifest& Manifest,
    const FFlowNavigationChunkReference& Reference, const UFlowNavigationTerrainChunk& Chunk, FString& Error,
    const bool bValidatePayload)
{
    Error.Reset();
    int64 MaxGlobalX = 0, MaxGlobalY = 0, ExpectedCells = 0, FirstX = 0, FirstY = 0;
    if (!ManifestExtent(Manifest, MaxGlobalX, MaxGlobalY, ExpectedCells, Error)
        || !ReferenceExtent(Manifest, Reference, MaxGlobalX, MaxGlobalY, FirstX, FirstY, Error)
        || !ValidateChunkHeader(Chunk, Error)) return false;
    if (Reference.Chunk.Get() != &Chunk
        || Chunk.DomainGuid != Manifest.DomainGuid || Chunk.GridGeneration != Manifest.GridGeneration
        || Chunk.SourceGeneration != Manifest.SourceGeneration || !(Chunk.Tile == Reference.Tile)
        || Chunk.PreparationVersion != Manifest.PreparationVersion
        || Chunk.HierarchyVersion != Manifest.HierarchyVersion
        || Chunk.BuildKey != Manifest.BuildKey || Chunk.ProfilePath != Manifest.ProfilePath
        || Chunk.ProfileSnapshot.RadiusCm != Manifest.ProfileSnapshot.RadiusCm
        || Chunk.ProfileSnapshot.HeightCm != Manifest.ProfileSnapshot.HeightCm
        || Chunk.ProfileSnapshot.MaxSlopeDegrees != Manifest.ProfileSnapshot.MaxSlopeDegrees
        || Chunk.CellSizeCm != Manifest.CellSizeCm || !Chunk.GridOriginCm.Equals(Manifest.GridOriginCm, 0)
        || Chunk.FirstGlobalCellX != FirstX || Chunk.FirstGlobalCellY != FirstY
        || Chunk.LocalMinX != Reference.LocalMinX || Chunk.LocalMinY != Reference.LocalMinY
        || Chunk.ValidWidth != Reference.ValidWidth || Chunk.ValidHeight != Reference.ValidHeight
        || Chunk.ContentHash != Reference.ContentHash || Chunk.TerrainRevision != Reference.TerrainRevision
        || Chunk.BorderWest != Reference.BorderWest || Chunk.BorderEast != Reference.BorderEast
        || Chunk.BorderSouth != Reference.BorderSouth || Chunk.BorderNorth != Reference.BorderNorth
        || (Manifest.HierarchyVersion != 0 &&
            (Reference.TerrainPayloadBytes != Chunk.TerrainBytes.Num()
             || Reference.TopologyPayloadBytes != Chunk.TopologyBytes.Num()
             || Reference.TopologyHash != Chunk.TopologyHash)))
    { Error = TEXT("Chunk disagrees with its manifest generation or reference."); return false; }
    return !bValidatePayload || ValidateFlowNavigationChunk(Chunk, Error);
}

bool ValidateFlowNavigationCoarseTopologyReference(const AFlowNavigationChunkManifest& Manifest,
    const UFlowNavigationCoarseTopologyData& Topology, FString& Error, const bool bValidatePayload)
{
    Error.Reset();
    if (Topology.HierarchyVersion == 1)
    { Error = TEXT("Rebuild Required - older hierarchy format"); return false; }
    int64 MaxGlobalX = 0, MaxGlobalY = 0, ExpectedCells = 0;
    if (!ManifestExtent(Manifest, MaxGlobalX, MaxGlobalY, ExpectedCells, Error)) return false;
    if (Manifest.HierarchyVersion != FlowNavigationHierarchySchemaVersion
        || Manifest.CoarseTopology.Get() != &Topology || Topology.HierarchyVersion != Manifest.HierarchyVersion
        || Topology.DomainGuid != Manifest.DomainGuid || Topology.GridGeneration != Manifest.GridGeneration
        || Topology.SourceGeneration != Manifest.SourceGeneration || Topology.ProfilePath != Manifest.ProfilePath
        || Topology.ProfileSnapshot.RadiusCm != Manifest.ProfileSnapshot.RadiusCm
        || Topology.ProfileSnapshot.HeightCm != Manifest.ProfileSnapshot.HeightCm
        || Topology.ProfileSnapshot.MaxSlopeDegrees != Manifest.ProfileSnapshot.MaxSlopeDegrees
        || Topology.CellSizeCm != Manifest.CellSizeCm || !Topology.GridOriginCm.Equals(Manifest.GridOriginCm, 0)
        || Topology.ContentHash != Manifest.TopologyHash || Topology.TopologyBytes.Num() != Manifest.TopologyPayloadBytes)
    { Error = TEXT("Coarse topology disagrees with its manifest generation or reference."); return false; }
    if (!bValidatePayload) return true;
    if (HashBytes(Topology.TopologyBytes) != Topology.ContentHash)
    { Error = TEXT("Coarse topology hash does not match its payload."); return false; }
    UE::FlowNavigation::Hierarchy::FGraph Graph;
    if (!UE::FlowNavigation::Hierarchy::DeserializeCoarseTopology(Topology.TopologyBytes, Graph, Error)) return false;
    if (Graph.Tiles.size() != size_t(Manifest.Chunks.Num()))
    { Error = TEXT("Coarse topology does not contain the manifest's complete tile set."); return false; }
    TMap<FFlowNavigationTileCoord, const FFlowNavigationChunkReference*> References;
    for (const auto& Reference : Manifest.Chunks)
    {
        int64 FirstX = 0, FirstY = 0;
        if (!ReferenceExtent(Manifest, Reference, MaxGlobalX, MaxGlobalY, FirstX, FirstY, Error)) return false;
        if (References.Contains(Reference.Tile))
        { Error = TEXT("Coarse topology manifest contains duplicate tile references."); return false; }
        References.Add(Reference.Tile, &Reference);
    }
    for (const auto& Tile : Graph.Tiles)
    {
        FFlowNavigationTileCoord Key; Key.X = Tile.Tile.X; Key.Y = Tile.Tile.Y;
        const auto* Entry = References.Find(Key);
        if (!Entry || Tile.MinX != (*Entry)->LocalMinX || Tile.MinY != (*Entry)->LocalMinY
            || Tile.Width != (*Entry)->ValidWidth || Tile.Height != (*Entry)->ValidHeight
            || Tile.CellSizeMetres != Manifest.CellSizeCm / 100.
            || Tile.MaximumSlopeDegrees != Manifest.ProfileSnapshot.MaxSlopeDegrees)
        { Error = TEXT("Coarse topology tile membership or shape disagrees with its manifest."); return false; }
    }
    return true;
}

bool ValidateFlowNavigationManifest(const AFlowNavigationChunkManifest& Manifest, FString& Error,
    const bool bLoadChunks)
{
    Error.Reset();
    int64 MaxGlobalX = 0, MaxGlobalY = 0, ExpectedCells = 0;
    if (!ManifestExtent(Manifest, MaxGlobalX, MaxGlobalY, ExpectedCells, Error)) return false;
    TSet<FFlowNavigationTileCoord> Seen;
    int64 CoveredCells = 0;
    std::vector<UE::FlowNavigation::Hierarchy::FTileSummary> Summaries;
    if (bLoadChunks && Manifest.HierarchyVersion != 0) Summaries.reserve(Manifest.Chunks.Num());
    TMap<FFlowNavigationTileCoord, const FFlowNavigationChunkReference*> ByTile;
    for (const FFlowNavigationChunkReference& Reference : Manifest.Chunks)
    {
        if (Seen.Contains(Reference.Tile))
        { Error = TEXT("Chunk manifest contains a duplicate entry."); return false; }
        Seen.Add(Reference.Tile);
        int64 FirstX = 0, FirstY = 0;
        if (!ReferenceExtent(Manifest, Reference, MaxGlobalX, MaxGlobalY, FirstX, FirstY, Error)) return false;
        const int64 ReferenceCells = int64(Reference.ValidWidth) * Reference.ValidHeight;
        if (!AddInt64(CoveredCells, ReferenceCells, CoveredCells))
        { Error = TEXT("Chunk manifest covered-cell total overflows."); return false; }
        ByTile.Add(Reference.Tile, &Reference);
        if (!bLoadChunks) continue;
        const UFlowNavigationTerrainChunk* Chunk = Reference.Chunk.LoadSynchronous();
        if (!Chunk) { Error = TEXT("Chunk package is missing."); return false; }
        if (!ValidateFlowNavigationChunkReference(Manifest, Reference, *Chunk, Error)) return false;
        if (Manifest.HierarchyVersion != 0)
        {
            UE::FlowNavigation::Hierarchy::FTileTopology Topology;
            if (!UE::FlowNavigation::Hierarchy::DeserializeTileTopology(Chunk->TopologyBytes, Topology, Error)) return false;
            Summaries.push_back(MoveTemp(Topology.Summary));
        }
    }
    if (CoveredCells != ExpectedCells)
    { Error = TEXT("Chunk manifest does not cover every domain cell exactly once."); return false; }
    for (const auto& Pair : ByTile)
    {
        FFlowNavigationTileCoord East; East.X = Pair.Key.X + 1; East.Y = Pair.Key.Y;
        FFlowNavigationTileCoord North; North.X = Pair.Key.X; North.Y = Pair.Key.Y + 1;
        if (const FFlowNavigationChunkReference* const* Other = ByTile.Find(East);
            Other && Pair.Value->BorderEast != (*Other)->BorderWest)
        { Error = TEXT("Adjacent chunks have conflicting east/west border signatures."); return false; }
        if (const FFlowNavigationChunkReference* const* Other = ByTile.Find(North);
            Other && Pair.Value->BorderNorth != (*Other)->BorderSouth)
        { Error = TEXT("Adjacent chunks have conflicting north/south border signatures."); return false; }
    }
    if (bLoadChunks && Manifest.HierarchyVersion != 0)
    {
        const auto* Topology = Manifest.CoarseTopology.LoadSynchronous();
        if (!Topology) { Error = TEXT("Coarse topology package is missing."); return false; }
        if (!ValidateFlowNavigationCoarseTopologyReference(Manifest, *Topology, Error)) return false;
        // Cook/build validation compares the complete graph to the summaries
        // sealed into every independently loaded terrain chunk. No soft terrain
        // references are retained by the coarse asset itself.
        UE::FlowNavigation::Hierarchy::FGraph Expected;
        const auto Status = UE::FlowNavigation::Hierarchy::PrepareGraph(Summaries, Expected);
        if (!Status) { Error = UTF8_TO_TCHAR(Status.Error.c_str()); return false; }
        TArray<uint8> ExpectedBytes;
        if (!UE::FlowNavigation::Hierarchy::SerializeCoarseTopology(Expected, ExpectedBytes, Error)) return false;
        if (ExpectedBytes != Topology->TopologyBytes)
        { Error = TEXT("Coarse topology does not match the terrain chunk summaries."); return false; }
    }
    return true;
}
