#include "FlowNavigationDebugSceneProxy.h"

#include "FlowNavigationDebug.h"
#include "DynamicMeshBuilder.h"
#include "LocalVertexFactory.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameters.h"
#include "Materials/MaterialRenderProxy.h"
#include "MeshElementCollector.h"
#include "PrimitiveUniformShaderParametersBuilder.h"
#include "PrimitiveViewRelevance.h"
#include "RawIndexBuffer.h"
#include "SceneInterface.h"
#include "SceneManagement.h"
#include "SceneView.h"
#include "ShowFlags.h"
#include "StaticMeshResources.h"

namespace
{
// One density for the whole terrain packet keeps slope derivatives from
// switching the arrow stride halfway through a glyph.
float ProjectOverlay(const FSceneView& View, const FBoxSphereBounds& Bounds, int32 Columns, FMatrix& DrawTransform)
{
    const double HalfCell = Bounds.BoxExtent.X / Columns;
    const double Scale = FMath::Max(1.e-6, View.UnscaledViewRect.Width() * FMath::Abs(View.ViewMatrices.GetViewToClip().M[0][0]));
    const FVector Eye = View.ViewMatrices.GetViewOrigin();
    const FVector Offset = Bounds.Origin - Eye;
    const FVector Forward = View.GetViewDirection();
    // At an oblique angle use the centre ray's intersection with the
    // terrain plane. Near horizontal views use the packet centre instead.
    const double Depth = View.IsPerspectiveProjection() ? FMath::Max(1., FMath::Abs(Forward.Z) > .1 && Offset.Z * Forward.Z > 0.
        ? Offset.Z / Forward.Z : Offset.Dot(Forward)) : 1.;
    // At overview distances a coarser landscape can intersect the baked
    // contact mesh. Bias depth by at most half a displayed pixel and one cell.
    // Scaling about the eye preserves each projected XY and the world depth test.
    const double Bias = FMath::Clamp(Depth / Scale - UE::FlowNavigation::OverlayTerrainOffsetCm, 0., 2. * HalfCell);
    if (Bias > 0.)
        DrawTransform = View.IsPerspectiveProjection()
            ? DrawTransform * FTranslationMatrix(-Eye) * FScaleMatrix(1. - Bias / Depth) * FTranslationMatrix(Eye)
            : DrawTransform.ConcatTranslation(-Forward * Bias);
    return float(HalfCell * Scale / Depth);
}

// Each view receives its own immutable uniform-expression cache. The shared
// parent MID carries domain data only and is never changed to select a viewport.
class FFlowNavigationViewMaterialProxy final : public FMaterialRenderProxy
{
public:
    FFlowNavigationViewMaterialProxy(const FMaterialRenderProxy* InParent, const FLinearColor& InView)
        : FMaterialRenderProxy(InParent->GetMaterialName()), Parent(InParent), View(InView) {}

    virtual const FMaterial* GetMaterialNoFallback(ERHIFeatureLevel::Type FeatureLevel) const override
    { return Parent->GetMaterialNoFallback(FeatureLevel); }
    virtual const FMaterialRenderProxy* GetFallback(ERHIFeatureLevel::Type FeatureLevel) const override
    { return Parent->GetFallback(FeatureLevel); }
    virtual UMaterialInterface* GetMaterialInterface() const override
    { return Parent->GetMaterialInterface(); }
    virtual bool GetParameterValue(EMaterialParameterType Type, const FHashedMaterialParameterInfo& Info,
        FMaterialParameterValue& OutValue, const FMaterialRenderContext& Context) const override
    {
        static const FName ViewParameter(TEXT("FN_View"));
        if (Type == EMaterialParameterType::Vector && Info.Name == ViewParameter
            && Info.Association == EMaterialParameterAssociation::GlobalParameter)
        { OutValue = View; return true; }
        return Parent->GetParameterValue(Type, Info, OutValue, Context);
    }
private:
    const FMaterialRenderProxy* Parent;
    const FLinearColor View;
};
}

struct FFlowNavigationDebugSceneProxy::FChunk
{
    explicit FChunk(ERHIFeatureLevel::Type FeatureLevel)
        : VertexFactory(FeatureLevel, "FlowNavigationTerrainOverlay") {}

    FStaticMeshVertexBuffers VertexBuffers;
    FRawStaticIndexBuffer IndexBuffer;
    FLocalVertexFactory VertexFactory;
    FBox Bounds = FBox(ForceInit);
    int32 NumIndices = 0;
    int32 SourceIndex = 0;

    void ReleaseResources()
    {
        VertexBuffers.PositionVertexBuffer.ReleaseResource();
        VertexBuffers.StaticMeshVertexBuffer.ReleaseResource();
        VertexBuffers.ColorVertexBuffer.ReleaseResource();
        IndexBuffer.ReleaseResource();
        VertexFactory.ReleaseResource();
    }
};

FFlowNavigationDebugSceneProxy::FFlowNavigationDebugSceneProxy(const UPrimitiveComponent* Component,
    TSharedPtr<const FFlowNavigationDebugSnapshot, ESPMode::ThreadSafe> InSnapshot, UMaterialInterface* Material,
    const TArray<FFlowNavigationDebugOutline>& InOutlines,
    TSharedPtr<const FFlowNavigationTileDiagnosticsSnapshot, ESPMode::ThreadSafe> InTileDiagnostics)
    : FDebugRenderSceneProxy(Component), Snapshot(MoveTemp(InSnapshot)), Outlines(InOutlines),
      TileDiagnostics(MoveTemp(InTileDiagnostics))
{
    ViewFlagName = UE::FlowNavigation::GetShowFlagName();
    ViewFlagIndex = static_cast<uint32>(FEngineShowFlags::FindIndexByName(*ViewFlagName));
    bWillEverBeLit = false;
    if (Material)
    {
        // These UObject calls occur only during game-thread proxy construction.
        MaterialProxy = Material->GetRenderProxy();
        MaterialRelevance = Material->GetRelevance_Concurrent(GetScene().GetShaderPlatform());
    }
    if (!Snapshot) return;
    Chunks.Reserve(Snapshot->Meshes.Num());
    for (int32 MeshIndex = 0; MeshIndex < Snapshot->Meshes.Num(); ++MeshIndex)
    {
        const FFlowNavigationDebugMesh& Source = Snapshot->Meshes[MeshIndex];
        TUniquePtr<FChunk> Chunk = MakeUnique<FChunk>(GetScene().GetFeatureLevel());
        Chunk->VertexBuffers.StaticMeshVertexBuffer.SetUseFullPrecisionUVs(true);
        for (const FVector3f& Position : Source.Vertices) Chunk->Bounds += FVector(Position);
        Chunk->NumIndices = Source.Indices.Num();
        Chunk->SourceIndex = MeshIndex;
        Chunks.Add(MoveTemp(Chunk));
    }
}

FFlowNavigationDebugSceneProxy::~FFlowNavigationDebugSceneProxy()
{
    // Normal scene removal already released these. ReleaseResource is also safe
    // for an uninitialized proxy or an interrupted render-resource lifecycle.
    for (const auto& Chunk : Chunks) Chunk->ReleaseResources();
}

void FFlowNavigationDebugSceneProxy::CreateRenderThreadResources(FRHICommandListBase& RHICmdList)
{
    FDebugRenderSceneProxy::CreateRenderThreadResources(RHICmdList);
    for (const auto& Chunk : Chunks)
    {
        const FFlowNavigationDebugMesh& Source = Snapshot->Meshes[Chunk->SourceIndex];
        TArray<FDynamicMeshVertex> Vertices;
        Vertices.Reserve(Source.Vertices.Num());
        for (int32 Index = 0; Index < Source.Vertices.Num(); ++Index)
        {
            FDynamicMeshVertex Vertex;
            Vertex.Position = Source.Vertices[Index];
            Vertex.TextureCoordinate[0] = Source.CellUVs[Index];
            Vertex.TextureCoordinate[1] = Source.DataUVs[Index];
            Vertex.Color = FColor::White;
            Vertex.SetTangents(FVector3f::ForwardVector, FVector3f::RightVector, FVector3f::UpVector);
            Vertices.Add(Vertex);
        }
        Chunk->IndexBuffer.SetIndices(Source.Indices, EIndexBufferStride::AutoDetect);
        Chunk->VertexBuffers.InitFromDynamicVertex(RHICmdList, &Chunk->VertexFactory, Vertices, 2);
        Chunk->IndexBuffer.InitResource(RHICmdList);
    }
}

void FFlowNavigationDebugSceneProxy::DestroyRenderThreadResources()
{
    for (const auto& Chunk : Chunks) Chunk->ReleaseResources();
    FDebugRenderSceneProxy::DestroyRenderThreadResources();
}

FPrimitiveViewRelevance FFlowNavigationDebugSceneProxy::GetViewRelevance(const FSceneView* View) const
{
    FPrimitiveViewRelevance Result;
    const FEngineShowFlags& Flags = View->Family->EngineShowFlags;
    Result.bDrawRelevance = (MaterialProxy || !Outlines.IsEmpty() || (TileDiagnostics && UE::FlowNavigation::AreRoutesShown(Flags))) && IsShown(View)
        && UE::FlowNavigation::IsShown(Flags);
    Result.bDynamicRelevance = true;
    Result.bRenderInMainPass = ShouldRenderInMainPass();
    MaterialRelevance.SetPrimitiveViewRelevance(Result);
    return Result;
}

SIZE_T FFlowNavigationDebugSceneProxy::GetTypeHash() const
{
    static uint8 TypeIdentity;
    return reinterpret_cast<SIZE_T>(&TypeIdentity);
}

void FFlowNavigationDebugSceneProxy::GetDynamicMeshElementsForView(const FSceneView* View, int32 ViewIndex,
    const FSceneViewFamily&, uint32, FMeshElementCollector& Collector, FMaterialCache&, FMaterialCache&) const
{
    const FEngineShowFlags& Flags = View->Family->EngineShowFlags;
    if (!UE::FlowNavigation::IsShown(Flags)) return;

    // Keep editable influence footprints visible in level views and terrain
    // inspection. Gameplay field views show their effect on navigation.
    const auto Mode = UE::FlowNavigation::GetMode(Flags);
    FPrimitiveDrawInterface* PDI=Collector.GetPDI(ViewIndex);
    if (!View->bIsGameView || Flags.Editor || Mode == EFlowNavigationDebugMode::Domain)
    {
        for (const auto& Outline:Outlines)
            for (int32 I = 0; I + 1 < Outline.Points.Num(); I += 2)
                PDI->DrawLine(GetLocalToWorld().TransformPosition(Outline.Points[I]),
                    GetLocalToWorld().TransformPosition(Outline.Points[I + 1]),Outline.Color,SDPG_World,3,0,true);
    }

    if (TileDiagnostics && UE::FlowNavigation::AreRoutesShown(Flags))
    {
        for (const FFlowNavigationTileDiagnostic& Tile : TileDiagnostics->Tiles)
        {
            const FLinearColor Readiness = Tile.State == EFlowNavigationTileReadiness::Ready
                ? FLinearColor(.15f, .8f, .55f) : FLinearColor(1.f, .6f, .12f);
            const FVector Lift(0, 0, 24);
            if (Tile.bHasPolicyNode)
                PDI->DrawPoint(Tile.PolicyNode + Lift, Readiness, 9, SDPG_World);
            for (int32 I = 0; I + 1 < Tile.CrossingWindows.Num(); I += 2)
            {
                const FVector A = Tile.CrossingWindows[I] + Lift, B = Tile.CrossingWindows[I + 1] + Lift;
                const FLinearColor Cyan(.1f, .85f, 1.f);
                if (A.Equals(B)) PDI->DrawPoint(A, Cyan, 6, SDPG_World);
                else PDI->DrawLine(A, B, Cyan, SDPG_World, 2, 0, true);
            }
            for (int32 I = 0; I + 1 < Tile.PolicyEdges.Num(); I += 2)
            {
                const FVector A = Tile.PolicyEdges[I] + Lift, B = Tile.PolicyEdges[I + 1] + Lift;
                const FVector Along = (B - A).GetSafeNormal();
                const FVector Side = FVector::CrossProduct(Along, FVector::UpVector).GetSafeNormal();
                const FLinearColor Pink(1, .28f, .72f);
                PDI->DrawLine(A, B, Pink, SDPG_World, 2, 0, true);
                PDI->DrawLine(B, B - Along * 45 + Side * 20, Pink, SDPG_World, 2, 0, true);
                PDI->DrawLine(B, B - Along * 45 - Side * 20, Pink, SDPG_World, 2, 0, true);
            }
        }
    }

    if (!MaterialProxy) return;

    FMatrix DrawTransform = GetLocalToWorld();
    const float CellPixels = ProjectOverlay(*View, GetBounds(), Snapshot->Width, DrawTransform);
    const FLinearColor ViewParameters(static_cast<float>(Mode),
        UE::FlowNavigation::IsGridShown(Flags) ? 1.0f : 0.0f,
        UE::FlowNavigation::AreArrowsShown(Flags) ? CellPixels : 0.0f,
        Snapshot->bChunkTerrain && UE::FlowNavigation::AreTilesShown(Flags) ? 1.0f : 0.0f);
    const FMaterialRenderProxy* ViewMaterial = &Collector.AllocateOneFrameResource<FFlowNavigationViewMaterialProxy>(
        MaterialProxy, ViewParameters);
    FDynamicPrimitiveUniformBuffer& Uniform = Collector.AllocateOneFrameResource<FDynamicPrimitiveUniformBuffer>();
    FPrimitiveUniformShaderParametersBuilder UniformBuilder;
    BuildUniformShaderParameters(UniformBuilder);
    UniformBuilder.LocalToWorld(DrawTransform).PreviousLocalToWorld(DrawTransform);
    Uniform.Set(Collector.GetRHICommandList(), UniformBuilder);

    for (const auto& Chunk : Chunks)
    {
        if (!Chunk->VertexFactory.IsInitialized()
            || !BoxInFrustum(Chunk->Bounds.TransformBy(GetLocalToWorld()), View->ViewFrustum)) continue;
        FMeshBatch& Mesh = Collector.AllocateMesh();
        FMeshBatchElement& Element = Mesh.Elements[0];
        Element.IndexBuffer = &Chunk->IndexBuffer;
        Element.PrimitiveUniformBufferResource = &Uniform.UniformBuffer;
        Element.FirstIndex = 0;
        Element.NumPrimitives = Chunk->NumIndices / 3;
        Element.MinVertexIndex = 0;
        Element.MaxVertexIndex = Chunk->VertexBuffers.PositionVertexBuffer.GetNumVertices() - 1;
        Mesh.VertexFactory = &Chunk->VertexFactory;
        Mesh.MaterialRenderProxy = ViewMaterial;
        Mesh.ReverseCulling = IsLocalToWorldDeterminantNegative();
        Mesh.Type = PT_TriangleList;
        Mesh.DepthPriorityGroup = SDPG_World;
        Mesh.CastShadow = false;
        Mesh.bCanApplyViewModeOverrides = false;
        Collector.AddMesh(ViewIndex, Mesh);
    }
}
