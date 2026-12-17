#include "FlowNavigationMassTrait.h"
#include "FlowNavigationMassFragments.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"
#if WITH_EDITOR
#include "UObject/ObjectSaveContext.h"
#endif
#include "MassActorSubsystem.h"
#include "MassCommonFragments.h"
#include "MassEntityTemplateRegistry.h"
#include "MassLODFragments.h"
#include "MassMovementFragments.h"

UFlowNavigationMassTrait::UFlowNavigationMassTrait()
{
    for (int32 I = 0; I < EMassLOD::Max; ++I)
    {
        Params.LODRepresentation[I] = I == EMassLOD::Off ? EMassRepresentationType::None : EMassRepresentationType::StaticMeshInstance;
        LODParams.LODMaxCount[I] = MAX_int32;
    }
    LODParams.BaseLODDistance[EMassLOD::Off] = 100000;
    LODParams.VisibleLODDistance[EMassLOD::Off] = 100000;
}

#if WITH_EDITOR
namespace
{
void MeasureRenderLODs(const UStaticMesh& Mesh, const FStaticMeshRenderData& Data, FBox& OutBounds, double& OutRadius)
{
    OutBounds = FBox(ForceInit);
    OutRadius = 0;
    // Nanite fallback vertices need not enclose the visible Nanite geometry.
    // Use the render bounds at spawn if exact conventional LODs are unavailable.
    if (Mesh.IsNaniteEnabled()) return;
    FBox Bounds(ForceInit);
    double MaxRadiusSquared = 0;
    for (const FStaticMeshLODResources& LOD : Data.LODResources)
    {
        const auto& Vertices = LOD.VertexBuffers.PositionVertexBuffer;
        if (!Vertices.GetVertexData() || !Vertices.GetNumVertices()) return;
        for (uint32 I=0; I<Vertices.GetNumVertices(); ++I)
        {
            const FVector Vertex(Vertices.VertexPosition(I));
            if (Vertex.ContainsNaN()) return;
            Bounds += Vertex;
            MaxRadiusSquared = FMath::Max(MaxRadiusSquared, Vertex.SizeSquared2D());
        }
    }
    OutBounds = Bounds;
    OutRadius = FMath::Sqrt(MaxRadiusSquared);
}
}

void UFlowNavigationMassTrait::PreSave(FObjectPreSaveContext SaveContext)
{
    Super::PreSave(SaveContext);
    UStaticMesh* Mesh = StaticMeshInstanceDesc.Meshes.Num() == 1 ? StaticMeshInstanceDesc.Meshes[0].Mesh.Get() : nullptr;
    const FStaticMeshRenderData* Data = Mesh ? Mesh->GetRenderData() : nullptr;
    if (Data && SaveContext.GetTargetPlatform())
    {
        Mesh->IsCachedCookedPlatformDataLoaded(SaveContext.GetTargetPlatform());
        while (Data && !Data->SupportedPlatforms.Contains(SaveContext.GetTargetPlatform()))
            Data = Data->NextCachedRenderData.Get();
    }
    FootprintSource = Mesh;
    FootprintDerivedDataKey = Data ? Data->DerivedDataKey : FString();
    FootprintBounds = FBox(ForceInit);
    FootprintRadiusCm = 0;
    if (Data) MeasureRenderLODs(*Mesh, *Data, FootprintBounds, FootprintRadiusCm);
}
#endif

bool UFlowNavigationMassTrait::MeasureBody(UStaticMesh& Mesh, const FVector& EntityScale, FFlowNavigationMassBody& Out) const
{
    Out = {};
    if (StaticMeshInstanceDesc.Meshes.Num() != 1 || EntityScale.ContainsNaN() || EntityScale.GetMin() <= 0) return false;
    const auto& Entry = StaticMeshInstanceDesc.Meshes[0];
    if (!Entry.LocalTransform.IsValid() || (StaticMeshInstanceDesc.bUseTransformOffset && !StaticMeshInstanceDesc.TransformOffset.IsValid())) return false;
    // Match UMassUpdateISMProcessor and FMassISMCSharedData, including the order
    // of transform composition when a rotated mesh uses a nonuniform group scale.
    FTransform Instance(FQuat::Identity, FVector::ZeroVector, EntityScale);
    if (StaticMeshInstanceDesc.bUseTransformOffset) Instance = StaticMeshInstanceDesc.TransformOffset * Instance;
    Instance = Entry.LocalTransform * Instance;
    if (!Instance.IsValid() || Instance.GetScale3D().GetAbsMin() <= UE_DOUBLE_SMALL_NUMBER) return false;
    const auto* Data = Mesh.GetRenderData();
    FBox Bounds = FootprintSource == &Mesh ? FootprintBounds : FBox(ForceInit);
    double LocalRadius = FootprintSource == &Mesh ? FootprintRadiusCm : 0;
#if WITH_EDITOR
    // Unsaved, reimported, and legacy override meshes must use today's geometry.
    if (Data && (FootprintSource != &Mesh || Data->DerivedDataKey.IsEmpty() || Data->DerivedDataKey != FootprintDerivedDataKey))
        MeasureRenderLODs(Mesh, *Data, Bounds, LocalRadius);
#endif
    if (!Bounds.IsValid)
    {
        if (Data) Bounds = Data->Bounds.GetBox();
        else
        {
            // A cooked NullRHI process can keep only the mesh's serialized bounds.
            // Undo any authored shrink so culling adjustments cannot shrink a body.
            Bounds = Mesh.GetBoundingBox();
            Bounds.Min += Mesh.GetNegativeBoundsExtension().ComponentMin(FVector::ZeroVector);
            Bounds.Max -= Mesh.GetPositiveBoundsExtension().ComponentMin(FVector::ZeroVector);
        }
    }
    if (!Bounds.IsValid || Bounds.Min.ContainsNaN() || Bounds.Max.ContainsNaN()) return false;
    double MaxRadiusSquared = 0;
    FBox PlacedBounds(ForceInit);
    for (int32 Corner=0; Corner<8; ++Corner)
    {
        const FVector P = Instance.TransformPosition(FVector(
            Corner & 1 ? Bounds.Max.X : Bounds.Min.X, Corner & 2 ? Bounds.Max.Y : Bounds.Min.Y,
            Corner & 4 ? Bounds.Max.Z : Bounds.Min.Z));
        PlacedBounds += P;
        MaxRadiusSquared = FMath::Max(MaxRadiusSquared, P.SizeSquared2D());
    }
    Out.RadiusCm = FMath::Sqrt(MaxRadiusSquared);
    if (LocalRadius > 0)
    {
        // Each vertex is the sum of a point on the transformed vertical axis and
        // a horizontal vector bounded by the mesh radius and widest planar scale.
        const double AxisReach = FMath::Max(Instance.TransformPosition(FVector(0,0,Bounds.Min.Z)).Size2D(),
            Instance.TransformPosition(FVector(0,0,Bounds.Max.Z)).Size2D());
        const FVector Scale = Instance.GetScale3D().GetAbs();
        const double CylinderReach = AxisReach + LocalRadius * FMath::Max(Scale.X, Scale.Y);
        Out.RadiusCm = FMath::Min(Out.RadiusCm, CylinderReach);
    }
    Out.HeightCm = PlacedBounds.GetSize().Z;
    Out.GroundOffsetCm = -PlacedBounds.Min.Z;
    return FMath::IsFinite(Out.RadiusCm) && Out.RadiusCm > 0 && FMath::IsFinite(Out.HeightCm)
        && FMath::IsFinite(Out.GroundOffsetCm);
}

void UFlowNavigationMassTrait::BuildTemplate(FMassEntityTemplateBuildContext& BuildContext, const UWorld& World) const
{
    BuildContext.AddFragment<FTransformFragment>();
    BuildContext.AddFragment<FMassVelocityFragment>();
    BuildContext.AddFragment<FMassDesiredMovementFragment>();
    BuildContext.AddFragment<FFlowNavigationMassMovementFragment>();
    BuildContext.AddFragment<FMassViewerInfoFragment>();
    BuildContext.AddFragment<FMassActorFragment>();
    BuildContext.AddTag<FMassCollectLODViewerInfoTag>();
    // Native ApplyMovement/SpringMovement explicitly exclude this tag. The
    // example SimpleMovement tag is intentionally never added.
    BuildContext.AddTag<FMassCustomMovementTag>();
    Super::BuildTemplate(BuildContext, World);
}
