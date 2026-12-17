#pragma once
#include "CoreMinimal.h"
#include "Debug/DebugDrawComponent.h"
#include "FlowNavigationDebugSnapshot.h"
#include "FlowNavigationTileDebug.h"
#include "FlowNavigationDebugDrawComponent.generated.h"
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UTexture2D;

/** Transient presentation only. Never owns navigation requests. */
UCLASS(Transient, NotBlueprintable)
class FLOWNAVIGATIONDEBUG_API UFlowNavigationDebugDrawComponent final : public UDebugDrawComponent
{
    GENERATED_BODY()
public:
    UFlowNavigationDebugDrawComponent();
    bool SetSnapshot(FFlowNavigationDebugSnapshot InSnapshot, FString& OutError);
    bool SetFieldSnapshot(FFlowNavigationDebugSnapshot InSnapshot, FString& OutError);
    void ClearFieldSnapshot();
    void SetDomainCurrent(bool bCurrent);
    void ClearSnapshot();
    void SetInfluenceOutlines(TArray<FFlowNavigationDebugOutline> Outlines);
    bool SetTileDiagnostics(FFlowNavigationTileDiagnosticsSnapshot InSnapshot, FString& OutError);
    void ClearTileDiagnostics();
    uint64 GetTileDiagnosticsRevision() const { return TileDiagnostics ? TileDiagnostics->Revision : 0; }
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> GetSnapshot() const { return Snapshot; }
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> GetFieldSnapshot() const { return FieldSnapshot; }
    virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
    virtual void GetUsedMaterials(TArray<UMaterialInterface*>& OutMaterials, bool bGetDebugMaterials = false) const override;
protected:
    virtual FDebugRenderSceneProxy* CreateDebugSceneProxy() override;
private:
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> Snapshot;
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> FieldSnapshot;
    FBox LocalSnapshotBounds = FBox(ForceInit);
    TArray<FFlowNavigationDebugOutline> InfluenceOutlines;
    TSharedPtr<const FFlowNavigationTileDiagnosticsSnapshot, ESPMode::ThreadSafe> TileDiagnostics;
    UPROPERTY(Transient) TObjectPtr<UMaterialInterface> OverlayMaterial;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> OverlayMID;
    UPROPERTY(Transient) TObjectPtr<UTexture2D> OverlayData;
    bool InitializeMaterial(FString& Error);
    bool UploadTexels(const FFlowNavigationDebugSnapshot& Data, FString& Error);
};
