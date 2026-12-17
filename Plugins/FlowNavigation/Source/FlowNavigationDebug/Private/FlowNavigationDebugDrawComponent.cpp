#include "FlowNavigationDebugDrawComponent.h"
#include "TextureResource.h"

#include "FlowNavigationDebugSceneProxy.h"
#include "FlowNavigationOverlayMaterial.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/App.h"
#include "RHIGlobals.h"
#include "UObject/UObjectGlobals.h"

namespace
{
// Transient textures can outlive their component and render proxy while GC and
// the texture's release fence finish. The callback owns only accounting and a
// weak UObject identity. It never keeps the texture or its world resident.
struct FTextureAccounting
{
    TWeakObjectPtr<UTexture2D> Texture;
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> Accounting;
    FDelegateHandle Handle;
};
void RetainTextureAccounting(UTexture2D& Texture,
    TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> Accounting)
{
    if (!Accounting) return;
    const auto Tracker = MakeShared<FTextureAccounting, ESPMode::ThreadSafe>();
    Tracker->Texture = &Texture; Tracker->Accounting = MoveTemp(Accounting);
    Tracker->Handle = FCoreUObjectDelegates::GarbageCollectComplete.AddLambda([Tracker]
    {
        // The thread-safe identity test ignores Unreachable/Garbage flags and
        // becomes false only after the allocation is actually gone.
        if (Tracker->Texture.IsValid(true, true)) return;
        const FDelegateHandle Handle = Tracker->Handle;
        Tracker->Handle.Reset(); Tracker->Accounting.Reset();
        FCoreUObjectDelegates::GarbageCollectComplete.Remove(Handle);
    });
}
}

UFlowNavigationDebugDrawComponent::UFlowNavigationDebugDrawComponent()
{
    PrimaryComponentTick.bCanEverTick = false;
    SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SetCanEverAffectNavigation(false);
    SetHiddenInGame(false);
    CastShadow = false;
}

bool UFlowNavigationDebugDrawComponent::InitializeMaterial(FString& Error)
{
    if (!IsValid(OverlayMaterial)) OverlayMaterial = LoadFlowNavigationOverlayMaterial();
    if (!OverlayMaterial)
    { Error = TEXT("Flow Navigation overlay material is unavailable."); return false; }
    UMaterialInstanceDynamic* Instance = UMaterialInstanceDynamic::Create(OverlayMaterial, this);
    if (!Instance)
    { Error = TEXT("Could not create the Flow Navigation overlay material instance."); return false; }
    OverlayMID = Instance;
    return true;
}

bool UFlowNavigationDebugDrawComponent::UploadTexels(const FFlowNavigationDebugSnapshot& Data, FString& Error)
{
    if (!OverlayMID || Data.AtlasWidth > int32(GetMax2DTextureDimension())
        || Data.AtlasHeight > int32(GetMax2DTextureDimension()))
    { Error = TEXT("Overlay data texture exceeds this renderer's supported dimensions."); return false; }
    const uint32 BytesPerPixel = sizeof(FFloat16Color);
    const uint32 Pitch = uint32(Data.AtlasWidth) * BytesPerPixel;
    const SIZE_T Bytes = SIZE_T(Data.Texels.Num()) * BytesPerPixel;
    if (!OverlayData)
    {
        UTexture2D* Texture = UTexture2D::CreateTransient(Data.AtlasWidth, Data.AtlasHeight, PF_FloatRGBA);
        if (!Texture)
        { Error = TEXT("Could not create the Flow Navigation overlay data texture."); return false; }
        RetainTextureAccounting(*Texture, Data.TextureAccounting);
        Texture->SRGB = false;
        Texture->NeverStream = true;
        Texture->Filter = TF_Nearest;
        Texture->AddressX = TA_Clamp;
        Texture->AddressY = TA_Clamp;
        Texture->LODGroup = TEXTUREGROUP_Pixels2D;
#if WITH_EDITORONLY_DATA
        Texture->MipGenSettings = TMGS_NoMipmaps;
#endif
        FTexture2DMipMap& Mip = Texture->GetPlatformData()->Mips[0];
        void* Destination = Mip.BulkData.Lock(LOCK_READ_WRITE);
        FMemory::Memcpy(Destination, Data.Texels.GetData(), Bytes);
        Mip.BulkData.Unlock();
        Texture->UpdateResource();
        if (FApp::CanEverRender() && !Texture->GetResource())
        { Error = TEXT("Overlay data texture has no render resource."); return false; }
        OverlayData = Texture;
        OverlayMID->SetTextureParameterValue(TEXT("FN_OverlayData"), OverlayData);
        return true;
    }
    if (OverlayData->GetSizeX() != Data.AtlasWidth || OverlayData->GetSizeY() != Data.AtlasHeight
        || (FApp::CanEverRender() && !OverlayData->GetResource()))
    { Error = TEXT("Overlay field texture dimensions or resource changed."); return false; }

    // Native commandlet/NullRHI runs deliberately create no texture resource.
    // Keep their publication/lifetime checks usable without pretending to draw.
    if (!FApp::CanEverRender()) return true;

    // The native API uses both pointers asynchronously. Its RHI cleanup callback
    // owns their lifetime and never touches a UObject or the component.
    auto* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, Data.AtlasWidth, Data.AtlasHeight);
    uint8* Pixels = static_cast<uint8*>(FMemory::Malloc(Bytes));
    FMemory::Memcpy(Pixels, Data.Texels.GetData(), Bytes);
    OverlayData->UpdateTextureRegions(0, 1, Region, Pitch, BytesPerPixel, Pixels,
        [Accounting = Data.Accounting](uint8* Source, const FUpdateTextureRegion2D* UpdateRegion)
        { FMemory::Free(Source); delete UpdateRegion; });
    return true;
}

bool UFlowNavigationDebugDrawComponent::SetSnapshot(FFlowNavigationDebugSnapshot InSnapshot, FString& OutError)
{
    check(IsInGameThread());
    if (!InSnapshot.Validate(OutError)) return false;
    if (InSnapshot.IsEmpty())
    { ClearSnapshot(); return true; }
    if (InSnapshot.bHasField)
    { OutError = TEXT("A terrain overlay requires a domain geometry packet."); return false; }
    const FBox NewBounds = InSnapshot.CalculateLocalBounds();
    UMaterialInstanceDynamic* PreviousMID = OverlayMID;
    UTexture2D* PreviousData = OverlayData;
    // A new geometry publication gets its own material/texture pair, so retiring
    // proxies cannot observe different domain dimensions or atlas contents.
    if (!InitializeMaterial(OutError)) return false;
    OverlayData = nullptr;
    if (!UploadTexels(InSnapshot, OutError))
    {
        OverlayMID = PreviousMID;
        OverlayData = PreviousData;
        return false;
    }
    OverlayMID->SetVectorParameterValue(TEXT("FN_Domain"), FLinearColor(float(InSnapshot.Width),
        float(InSnapshot.Height), float(InSnapshot.AtlasWidth), float(InSnapshot.AtlasHeight)));
    OverlayMID->SetScalarParameterValue(TEXT("FN_DomainCurrent"), InSnapshot.bDomainCurrent ? 1.0f : 0.0f);
    OverlayMID->SetScalarParameterValue(TEXT("FN_FieldReady"), 0.0f);
    Snapshot = MakeShared<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe>(MoveTemp(InSnapshot));
    FieldSnapshot.Reset();
    LocalSnapshotBounds = NewBounds;
    UpdateBounds();
    MarkRenderStateDirty();
    return true;
}

bool UFlowNavigationDebugDrawComponent::SetFieldSnapshot(FFlowNavigationDebugSnapshot InSnapshot, FString& OutError)
{
    check(IsInGameThread());
    if (!InSnapshot.Validate(OutError)) return false;
    if (!Snapshot || !OverlayMID || !InSnapshot.bHasField || !InSnapshot.Meshes.IsEmpty()
        || InSnapshot.Width != Snapshot->Width || InSnapshot.Height != Snapshot->Height
        || InSnapshot.AtlasWidth != Snapshot->AtlasWidth || InSnapshot.AtlasHeight != Snapshot->AtlasHeight)
    { OutError = TEXT("Overlay field packet does not match the retained terrain geometry."); return false; }
    if (!UploadTexels(InSnapshot, OutError)) return false;
    FieldSnapshot = MakeShared<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe>(MoveTemp(InSnapshot));
    OverlayMID->SetScalarParameterValue(TEXT("FN_FieldReady"), 1.0f);
    return true;
}

void UFlowNavigationDebugDrawComponent::ClearFieldSnapshot()
{
    check(IsInGameThread());
    FieldSnapshot.Reset();
    if (OverlayMID) OverlayMID->SetScalarParameterValue(TEXT("FN_FieldReady"), 0.0f);
}

void UFlowNavigationDebugDrawComponent::SetDomainCurrent(bool bCurrent)
{
    check(IsInGameThread());
    if (OverlayMID) OverlayMID->SetScalarParameterValue(TEXT("FN_DomainCurrent"), bCurrent ? 1.0f : 0.0f);
}

void UFlowNavigationDebugDrawComponent::ClearSnapshot()
{
    check(IsInGameThread());
    Snapshot.Reset();
    FieldSnapshot.Reset();
    OverlayMID = nullptr;
    OverlayData = nullptr;
    LocalSnapshotBounds = FBox(ForceInit);
    InfluenceOutlines.Reset();
    UpdateBounds();
    MarkRenderStateDirty();
}

void UFlowNavigationDebugDrawComponent::GetUsedMaterials(TArray<UMaterialInterface*>& OutMaterials, bool bGetDebugMaterials) const
{
    Super::GetUsedMaterials(OutMaterials, bGetDebugMaterials);
    if (OverlayMID) OutMaterials.Add(OverlayMID);
    else if (OverlayMaterial) OutMaterials.Add(OverlayMaterial);
}

FBoxSphereBounds UFlowNavigationDebugDrawComponent::CalcBounds(const FTransform& LocalToWorld) const
{
    FBox Bounds = LocalSnapshotBounds;
    if (TileDiagnostics)
        for (const FFlowNavigationTileDiagnostic& Tile : TileDiagnostics->Tiles)
        {
            Bounds += Tile.WorldBounds.TransformBy(LocalToWorld.Inverse()).ExpandBy(64);
            for (const auto* Points : {&Tile.CertifiedExitWorldPositions, &Tile.CrossingWindows, &Tile.PolicyEdges})
                for (const FVector& Point : *Points) Bounds += LocalToWorld.InverseTransformPosition(Point);
        }
    for (const auto& Outline : InfluenceOutlines)
        for (const FVector& Point : Outline.Points) Bounds += Point;
    return Bounds.IsValid
        ? FBoxSphereBounds(Bounds).TransformBy(LocalToWorld)
        : FBoxSphereBounds(LocalToWorld.GetLocation(), FVector::ZeroVector, 0.0);
}

void UFlowNavigationDebugDrawComponent::SetInfluenceOutlines(TArray<FFlowNavigationDebugOutline> Outlines)
{
    bool bSame=Outlines.Num()==InfluenceOutlines.Num();
    for (int32 I=0;bSame && I<Outlines.Num();++I)
        bSame=Outlines[I].Color==InfluenceOutlines[I].Color && Outlines[I].Points==InfluenceOutlines[I].Points;
    if (bSame) return;
    InfluenceOutlines=MoveTemp(Outlines); UpdateBounds(); MarkRenderStateDirty();
}
bool UFlowNavigationDebugDrawComponent::SetTileDiagnostics(
    FFlowNavigationTileDiagnosticsSnapshot InSnapshot, FString& OutError)
{
    check(IsInGameThread());
    if (!InSnapshot.Validate(OutError)) return false;
    if (TileDiagnostics && TileDiagnostics->Revision == InSnapshot.Revision) return true;
    TileDiagnostics = MakeShared<const FFlowNavigationTileDiagnosticsSnapshot, ESPMode::ThreadSafe>(MoveTemp(InSnapshot));
    UpdateBounds();
    MarkRenderStateDirty();
    return true;
}

void UFlowNavigationDebugDrawComponent::ClearTileDiagnostics()
{
    check(IsInGameThread());
    if (!TileDiagnostics) return;
    TileDiagnostics.Reset();
    UpdateBounds();
    MarkRenderStateDirty();
}

FDebugRenderSceneProxy* UFlowNavigationDebugDrawComponent::CreateDebugSceneProxy()
{
    if (Snapshot && !Snapshot->Meshes.IsEmpty() && OverlayMID)
        return new FFlowNavigationDebugSceneProxy(this, Snapshot, OverlayMID, InfluenceOutlines, TileDiagnostics);
    if (TileDiagnostics || !InfluenceOutlines.IsEmpty())
        return new FFlowNavigationDebugSceneProxy(this, nullptr, nullptr, InfluenceOutlines, TileDiagnostics);
    return nullptr;
}
