#pragma once

#include "DebugRenderSceneProxy.h"
#include "FlowNavigationDebugSnapshot.h"
#include "FlowNavigationTileDebug.h"
#include "Materials/MaterialRelevance.h"

class UMaterialInterface;

class FFlowNavigationDebugSceneProxy final : public FDebugRenderSceneProxy
{
public:
    FFlowNavigationDebugSceneProxy(const UPrimitiveComponent* Component,
        TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> InSnapshot,
        UMaterialInterface* Material = nullptr, const TArray<FFlowNavigationDebugOutline>& InOutlines = {},
        TSharedPtr<const FFlowNavigationTileDiagnosticsSnapshot, ESPMode::ThreadSafe> InTileDiagnostics = nullptr);
    virtual ~FFlowNavigationDebugSceneProxy() override;

    virtual void CreateRenderThreadResources(FRHICommandListBase& RHICmdList) override;
    virtual void DestroyRenderThreadResources() override;

    virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override;
    virtual SIZE_T GetTypeHash() const override;

    const FFlowNavigationDebugSnapshot& GetSnapshot() const { check(Snapshot); return *Snapshot; }

protected:
    virtual void GetDynamicMeshElementsForView(const FSceneView* View, int32 ViewIndex,
        const FSceneViewFamily& ViewFamily, uint32 VisibilityMap, FMeshElementCollector& Collector,
        FMaterialCache& DefaultMaterialCache, FMaterialCache& SolidMeshMaterialCache) const override;

private:
    struct FChunk;
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> Snapshot;
    TArray<TUniquePtr<FChunk>> Chunks;
    const FMaterialRenderProxy* MaterialProxy = nullptr;
    FMaterialRelevance MaterialRelevance;
    TArray<FFlowNavigationDebugOutline> Outlines;
    TSharedPtr<const FFlowNavigationTileDiagnosticsSnapshot, ESPMode::ThreadSafe> TileDiagnostics;
};
