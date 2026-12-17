#include "Geometry/FlowNavigationGeometry.h"
#include "FlowNavigationGoal.h"

#include "AI/NavigationSystemHelpers.h"
#include "Chaos/Convex.h"
#include "Chaos/HeightField.h"
#include "Chaos/TriangleMeshImplicitObject.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/ShapeComponent.h"
#include "Components/StaticMeshComponent.h"
#include "ActorEditorUtils.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "LandscapeHeightfieldCollisionComponent.h"
#include "NavigationOctree.h"
#include "NavigationSystem.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/BodySetup.h"

namespace UnrealFlow::Geometry
{
namespace
{
bool Finite(const FVector& P)
{
    return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && FMath::IsFinite(P.Z);
}

bool BlocksPawn(const UPrimitiveComponent& Component)
{
    return Component.GetCollisionResponseToChannel(ECC_Pawn) == ECR_Block
        && (CollisionEnabledHasQuery(Component.GetCollisionEnabled())
            || CollisionEnabledHasPhysics(Component.GetCollisionEnabled()));
}

// Landscape collision is constructed from signed 16-bit integer samples
// (uint16 height minus 32768). Chaos then truncates those samples into a
// per-component min/range encoding. GetHeight() returns its reconstruction,
// whose sub-unit error differs at an otherwise identical shared edge.
// Recover the unique integer that round-trips through that native encoding,
// do not introduce a world-space step/gap tolerance or modify non-Landscape
// collision. The original sample interval is at most one integer unit wide.
bool LandscapeHeightSample(const Chaos::FHeightField& Field, int32 Index, double& Out)
{
    const auto& Data = Field.GeomData;
    const double Min = Data.MinValue, Max = Data.MaxValue, Step = Data.HeightPerUnit;
    if (!Data.Heights.IsValidIndex(Index) || !FMath::IsFinite(Min) || !FMath::IsFinite(Max)
        || Min < -32768. || Max > 32767. || Min > Max
        || Min != FMath::FloorToDouble(Min) || Max != FMath::FloorToDouble(Max)) return false;
    if (Min == Max) { Out = Min; return true; }
    if (!FMath::IsFinite(Step) || Step <= 0. || Step > 1.
        || Step != (Max - Min) / double(Chaos::FHeightField::FDataType::StorageRange)) return false;
    const double Reconstructed = Field.GetHeight(Index);
    if (!FMath::IsFinite(Reconstructed) || Reconstructed < Min || Reconstructed > Max) return false;
    const double First = FMath::CeilToDouble(Reconstructed) - 1.;
    int32 Matches = 0;
    for (int32 I = 0; I < 3; ++I)
    {
        const double Candidate = First + I;
        if (Candidate < Min || Candidate > Max) continue;
        const double Code = (Candidate - Min) / Step;
        if (Code >= 0. && Code < 65536. && uint16(Code) == Data.Heights[Index])
        { Out = Candidate; ++Matches; }
    }
    return Matches == 1;
}

// One common collector accepts the public Unreal export interface. Native body
// export below intentionally ignores authored NavCollision proxies/modifiers:
// those can differ from the collision representation we are certifying.
class FOwnedGeometryExport final : public FNavigableGeometryExport
{
public:
    FOwnedGeometryExport(FRawGeometry& InRaw, int32 InSource)
        : Raw(InRaw), SourceIndex(InSource) {}

    void Unsupported(const TCHAR* Reason)
    {
        FSource& Source = Raw.Sources[SourceIndex];
        if (Source.UnsupportedReason.IsEmpty()) Source.UnsupportedReason = Reason;
    }

    void Triangle(FVector A, FVector B, FVector C, bool bOrientUp = false)
    {
        if (!Finite(A) || !Finite(B) || !Finite(C))
        { Unsupported(TEXT("Collision export contains nonfinite vertices.")); return; }
        const FVector Normal = FVector::CrossProduct(B - A, C - A);
        if (!Finite(Normal) || Normal.IsNearlyZero()) return;
        if (bOrientUp && Normal.Z < 0) Swap(B, C);
        if (ActiveSolid)
        {
            const FVector LocalA = A - Raw.OriginCm;
            ActiveSolid->BoundsCm += LocalA;
            ActiveSolid->BoundsCm += B - Raw.OriginCm;
            ActiveSolid->BoundsCm += C - Raw.OriginCm;
            ActiveSolid->Planes.Add(FPlane(LocalA, FVector::CrossProduct(B - A, C - A).GetSafeNormal()));
        }
        FBox TriangleBounds(ForceInit); TriangleBounds += A; TriangleBounds += B; TriangleBounds += C;
        if (!TriangleBounds.Intersect(Raw.GatherBoundsCm)) return;
        Raw.Triangles.Add({A - Raw.OriginCm, B - Raw.OriginCm, C - Raw.OriginCm, SourceIndex});
    }

    virtual void ExportChaosTriMesh(const Chaos::FTriangleMeshImplicitObject* Mesh,
        const FTransform& Transform) override
    {
        if (!Mesh) { Unsupported(TEXT("Selected triangle collision is unavailable.")); return; }
        const auto Append = [&](const auto& Indices)
        {
            const auto& Vertices = Mesh->Particles();
            for (int32 I = 0; I < Indices.Num(); ++I)
            {
                FVector A = Transform.TransformPosition(FVector(Vertices.GetX(Indices[I][0])));
                FVector B = Transform.TransformPosition(FVector(Vertices.GetX(Indices[I][1])));
                FVector C = Transform.TransformPosition(FVector(Vertices.GetX(Indices[I][2])));
                // Preserve the actual Chaos face orientation in UE coordinates.
                // Recast's exporter reverses this winding before its reflected
                // UE->Recast coordinate conversion. This collector performs no
                // such conversion. Only a mirrored component transform reverses
                // the world-space cross product relative to the physical normal.
                if (Transform.GetDeterminant() < 0) Swap(B, C);
                if (FVector::CrossProduct(B - A, C - A).Z <= 0)
                    Raw.Sources[SourceIndex].bComplexSingleSheet = false;
                Triangle(A, B, C);
            }
        };
        const auto& Indices = Mesh->Elements();
        if (Indices.RequiresLargeIndices()) Append(Indices.GetLargeIndexBuffer());
        else Append(Indices.GetSmallIndexBuffer());
    }

    virtual void ExportChaosConvexMesh(const FKConvexElem* Convex,
        const FTransform& Transform) override
    {
        if (!Convex || !Convex->GetChaosConvexMesh())
        { Unsupported(TEXT("Native convex collision is unavailable.")); return; }
        const auto& Native = Convex->GetChaosConvexMesh();
        if (Native->NumVertices() < 4)
        { Unsupported(TEXT("Native convex collision is degenerate.")); return; }
        FVector Scale = Transform.GetScale3D();
        for (int32 Axis = 0; Axis < 3; ++Axis)
            if (FMath::Abs(Scale[Axis]) < UE_KINDA_SMALL_NUMBER) Scale[Axis] = UE_KINDA_SMALL_NUMBER;
        // The cooked Chaos hull already contains the element transform.
        // Use its vertices with the same scaled wrapper as the native body.
        const FTransform NativePose(Transform.GetRotation(), Transform.GetTranslation(), Scale);
        ActiveSolid = &Raw.ConvexSolids.AddDefaulted_GetRef();
        ActiveSolid->SourceIndex = SourceIndex;
        FVector Centre = FVector::ZeroVector;
        for (int32 I = 0; I < Native->NumVertices(); ++I)
            Centre += NativePose.TransformPosition(FVector(Native->GetVertex(I)));
        Centre /= Native->NumVertices();
        for (int32 Face = 0; Face < Native->NumPlanes(); ++Face)
        {
            for (int32 I = 1; I + 1 < Native->NumPlaneVertices(Face); ++I)
            {
                FVector A = NativePose.TransformPosition(FVector(Native->GetVertex(Native->GetPlaneVertex(Face, 0))));
                FVector B = NativePose.TransformPosition(FVector(Native->GetVertex(Native->GetPlaneVertex(Face, I))));
                FVector C = NativePose.TransformPosition(FVector(Native->GetVertex(Native->GetPlaneVertex(Face, I + 1))));
                if (FVector::DotProduct(FVector::CrossProduct(B - A, C - A), Centre - A) > 0) Swap(B, C);
                Triangle(A, B, C);
            }
        }
        ActiveSolid = nullptr;
    }

    virtual void ExportChaosHeightField(const Chaos::FHeightField* Field,
        const FTransform& Transform) override
    {
        if (!Field) { Unsupported(TEXT("Selected Landscape heightfield is unavailable.")); return; }
        const int32 Rows = Field->GetNumRows(), Cols = Field->GetNumCols();
        const FBox LocalQuery = Raw.GatherBoundsCm.InverseTransformBy(Transform);
        const int32 MinX = FMath::Clamp(FMath::FloorToInt(LocalQuery.Min.X) - 1, 0, Cols - 1);
        const int32 MaxX = FMath::Clamp(FMath::CeilToInt(LocalQuery.Max.X) + 1, 0, Cols - 1);
        const int32 MinY = FMath::Clamp(FMath::FloorToInt(LocalQuery.Min.Y) - 1, 0, Rows - 1);
        const int32 MaxY = FMath::Clamp(FMath::CeilToInt(LocalQuery.Max.Y) + 1, 0, Rows - 1);
        // Decode only the selected native collision representation and crop.
        // Holes and the engine's simple/full selection remain authoritative.
        const int32 Pitch = MaxX - MinX + 1;
        TArray<double> Heights;
        Heights.SetNumUninitialized(Pitch * (MaxY - MinY + 1));
        for (int32 Y = MinY; Y <= MaxY; ++Y)
            for (int32 X = MinX; X <= MaxX; ++X)
                if (!LandscapeHeightSample(*Field, Y * Cols + X, Heights[(Y - MinY) * Pitch + X - MinX]))
                { Unsupported(TEXT("Landscape collision has no unique native integer height sample.")); return; }
        const auto Vertex = [&](int32 X, int32 Y)
        { return Transform.TransformPosition(FVector(X, Y, Heights[(Y - MinY) * Pitch + X - MinX])); };
        for (int32 Y = MinY; Y < MaxY; ++Y)
        {
            for (int32 X = MinX; X < MaxX; ++X)
            {
                if (Field->IsHole(X, Y)) continue;
                const FVector A = Vertex(X, Y), B = Vertex(X + 1, Y);
                const FVector C = Vertex(X + 1, Y + 1), D = Vertex(X, Y + 1);
                Triangle(A, C, B, true); Triangle(A, D, C, true);
            }
        }
    }

    virtual void ExportChaosHeightFieldSlice(const FNavHeightfieldSamples&, int32, int32,
        const FTransform&, const FBox&) override
    {
        // Full custom Landscape export selects simple/fallback consistently,
        // cached slices can use another resolution and are not mixed into MVP A.
        Unsupported(TEXT("Sliced heightfield export is not used by this capture policy."));
    }

    virtual void ExportRigidBodySetup(UBodySetup& Setup, const FTransform& Transform) override
    {
        // GetElementCount includes every aggregate kind in this engine version,
        // including level sets and skinned/ML geometry. Reject the entire simple
        // source before exporting any supported part of a mixed body.
        if (Setup.GetCollisionTraceFlag() != CTF_UseComplexAsSimple
            && Setup.AggGeom.GetElementCount() != Setup.AggGeom.BoxElems.Num() + Setup.AggGeom.ConvexElems.Num())
        {
            Unsupported(TEXT("Selected aggregate contains collision other than boxes/convex hulls. Source is Unsupported in MVP A."));
            return;
        }
        Setup.CreatePhysicsMeshes();
        if (Setup.GetCollisionTraceFlag() == CTF_UseComplexAsSimple)
        {
            Raw.Sources[SourceIndex].Representation = ERepresentation::ComplexAsSimple;
            Raw.Sources[SourceIndex].bComplexSingleSheet = !Setup.TriMeshGeometries.IsEmpty();
            for (const auto& Mesh : Setup.TriMeshGeometries) ExportChaosTriMesh(Mesh.GetReference(), Transform);
            return;
        }
        Raw.Sources[SourceIndex].Representation = ERepresentation::SimpleCollision;
        for (const FKBoxElem& Box : Setup.AggGeom.BoxElems)
        {
            if (Box.GetCollisionEnabled() == ECollisionEnabled::NoCollision) continue;
            // Match native nonuniform box scaling. Element*world FTransform
            // composition alone can lose shear and disagree with Chaos.
            const FKBoxElem Scaled = Box.GetFinalScaled(Transform.GetScale3D(), FTransform::Identity);
            const FTransform Rigid(Transform.GetRotation(), Transform.GetTranslation(), FVector::OneVector);
            const FTransform Pose = Scaled.GetTransform() * Rigid;
            const FVector Extent(FMath::Max<double>(Scaled.X * .5, UE_KINDA_SMALL_NUMBER),
                FMath::Max<double>(Scaled.Y * .5, UE_KINDA_SMALL_NUMBER),
                FMath::Max<double>(Scaled.Z * .5, UE_KINDA_SMALL_NUMBER));
            FVector Vertices[8]; int32 Index = 0;
            for (int32 Z : {-1, 1}) for (int32 Y : {-1, 1}) for (int32 X : {-1, 1})
                Vertices[Index++] = Pose.TransformPositionNoScale(FVector(X * Extent.X, Y * Extent.Y, Z * Extent.Z));
            constexpr int32 Faces[]{0,1,3,0,3,2,4,6,7,4,7,5,0,4,5,0,5,1,
                2,3,7,2,7,6,0,2,6,0,6,4,1,5,7,1,7,3};
            ActiveSolid = &Raw.ConvexSolids.AddDefaulted_GetRef();
            ActiveSolid->SourceIndex = SourceIndex;
            for (int32 I = 0; I < UE_ARRAY_COUNT(Faces); I += 3)
            {
                FVector A = Vertices[Faces[I]], B = Vertices[Faces[I + 1]], C = Vertices[Faces[I + 2]];
                if (FVector::DotProduct(FVector::CrossProduct(B - A, C - A), Pose.GetTranslation() - A) > 0)
                    Swap(B, C);
                Triangle(A, B, C);
            }
            ActiveSolid = nullptr;
        }
        for (const FKConvexElem& Convex : Setup.AggGeom.ConvexElems)
            if (Convex.GetCollisionEnabled() != ECollisionEnabled::NoCollision)
                ExportChaosConvexMesh(&Convex, Transform);
    }

    virtual void ExportCustomMesh(const FVector*, int32, const int32*, int32,
        const FTransform&) override
    { Unsupported(TEXT("Custom navigation geometry is not yet certified against physical collision.")); }
    virtual void AddNavModifiers(const FCompositeNavModifier&) override {}
    virtual void SetNavDataPerInstanceTransformDelegate(const FNavDataPerInstanceTransformDelegate&) override
    { Unsupported(TEXT("Instanced export is not yet enabled. Source remains explicitly Unsupported.")); }

private:
    FRawGeometry& Raw;
    int32 SourceIndex;
    FConvexSolid* ActiveSolid = nullptr;
};

FBox SourceBounds(UPrimitiveComponent& Component)
{
    FBox Bounds = Component.CalcBounds(Component.GetComponentTransform()).GetBox();
    if (FBodyInstance* Body = Component.GetBodyInstance(NAME_None, false); Body && Body->IsValidBodyInstance())
        Bounds += Body->GetBodyBounds();
    if (UBodySetup* Setup = Component.GetBodySetup())
        Bounds += Setup->AggGeom.CalcAABB(Component.GetComponentTransform());
    return Bounds;
}
}

bool GatherCollision(UWorld& World, const FGatherOptions& Options, FRawGeometry& Out,
    FString& OutError, TFunctionRef<bool()> ShouldCancel)
{
    check(IsInGameThread());
    OutError.Reset();
    if (!Options.BoundsCm.IsValid || !Finite(Options.BoundsCm.Min) || !Finite(Options.BoundsCm.Max)
        || !FMath::IsFinite(Options.FootprintMarginCm) || Options.FootprintMarginCm < 0
        || !FMath::IsFinite(Options.HeadroomMarginCm) || Options.HeadroomMarginCm < 0)
    { OutError = TEXT("Capture requires finite bounds and nonnegative margins."); return false; }
    FRawGeometry Candidate;
    Candidate.OriginCm = Options.BoundsCm.Min;
    Candidate.GatherBoundsCm = Options.BoundsCm.ExpandBy(FVector(
        Options.FootprintMarginCm, Options.FootprintMarginCm, Options.HeadroomMarginCm));
    if (!Finite(Candidate.GatherBoundsCm.Min) || !Finite(Candidate.GatherBoundsCm.Max))
    { OutError = TEXT("Expanded capture bounds exceed the finite coordinate range."); return false; }
    TSet<UPrimitiveComponent*> OctreeComponents;
    if (UNavigationSystemV1* Navigation = FNavigationSystem::GetCurrent<UNavigationSystemV1>(&World);
        Navigation && Navigation->GetNavOctree())
    {
        Navigation->ProcessPendingOctreeUpdates();
        FNavigationOctreeFilter Filter; Filter.bIncludeGeometry = true;
        TArray<FNavigationOctreeElement> Elements;
        Navigation->FindElementsInNavOctree(Candidate.GatherBoundsCm, Filter, Elements);
        Candidate.bUsedNavigationOctree = true;
        for (const FNavigationOctreeElement& Element : Elements)
            if (const UPrimitiveComponent* Component = Cast<UPrimitiveComponent>(Element.GetSourceElement()->GetWeakUObject().Get()))
                OctreeComponents.Add(const_cast<UPrimitiveComponent*>(Component));
        Candidate.OctreeCandidateCount = OctreeComponents.Num();
    }
    TSet<UPrimitiveComponent*> Components = OctreeComponents;
    // Navigation relevance and physical blocking differ (including PhysicsOnly
    // and CanEverAffectNavigation=false). This single census closes that hole.
    double LargestIgnoredArea = -1;
    for (TActorIterator<AActor> It(&World); It; ++It)
    {
        if (ShouldCancel()) { OutError = TEXT("Capture cancelled."); return false; }
        if (It->IsA<APawn>() || It->IsA<AFlowNavigationGoal>() || FActorEditorUtils::IsABuilderBrush(*It)) continue;
        TInlineComponentArray<UPrimitiveComponent*> ActorComponents(*It);
        for (UPrimitiveComponent* Component : ActorComponents)
        {
            if (!Component || !Component->IsRegistered() || !BlocksPawn(*Component)) continue;
            if (Component->GetMobility() != EComponentMobility::Static)
            {
                // Reuse the editor census. Prefer the broadest overlapping mesh as a
                // concrete example when a floor-shaped object was skipped.
                if (Component->IsA<UStaticMeshComponent>())
                {
                    const FBox Overlap = Component->Bounds.GetBox().Overlap(Options.BoundsCm);
                    const FVector Size = Overlap.GetSize();
                    const double Area = Size.X * Size.Y;
                    if (Overlap.IsValid && Area > LargestIgnoredArea)
                    {
                        LargestIgnoredArea = Area;
                        Candidate.NonStaticMesh = FString::Printf(TEXT("%s (%s)"),
                            *It->GetActorLabel(), *Component->GetName());
                    }
                }
                continue;
            }
            const FBox Bounds = SourceBounds(*Component);
            if (!Bounds.IsValid || !Finite(Bounds.Min) || !Finite(Bounds.Max))
            { OutError = TEXT("Cannot determine collision source bounds."); return false; }
            if (Bounds.Intersect(Candidate.GatherBoundsCm))
            { Components.Add(Component); ++Candidate.CensusCandidateCount; }
        }
    }
    TArray<UPrimitiveComponent*> Ordered = Components.Array();
    Ordered.Sort([](const UPrimitiveComponent& A, const UPrimitiveComponent& B)
        { return A.GetPathName() < B.GetPathName(); });
    for (UPrimitiveComponent* Component : Ordered)
    {
        if (ShouldCancel()) { OutError = TEXT("Capture cancelled."); return false; }
        if (!Component->IsRegistered() || Component->GetMobility() != EComponentMobility::Static || !BlocksPawn(*Component)
            || (Component->GetOwner() && Component->GetOwner()->IsA<AFlowNavigationGoal>())) continue;
        const FBox Bounds = SourceBounds(*Component);
        if (!Bounds.Intersect(Candidate.GatherBoundsCm)) continue;
        FSource Source;
        Source.Id = Component->GetPathName();
        Source.BoundsCm = FBox(Bounds.Min - Candidate.OriginCm, Bounds.Max - Candidate.OriginCm);
        Source.FirstTriangle = Candidate.Triangles.Num();
        Source.bFoundInOctree = OctreeComponents.Contains(Component);
        const int32 SourceIndex = Candidate.Sources.Add(MoveTemp(Source));
        FOwnedGeometryExport Export(Candidate, SourceIndex);
        if (auto* Landscape = Cast<ULandscapeHeightfieldCollisionComponent>(Component))
        {
            FSource& Record = Candidate.Sources[SourceIndex];
            Record.Representation = Landscape->HeightfieldRef && Landscape->HeightfieldRef->HeightfieldSimpleGeometry
                ? ERepresentation::LandscapeSimple : ERepresentation::LandscapeFull;
            Landscape->DoCustomNavigableGeometryExport(Export);
        }
        else if (Component->IsA<UInstancedStaticMeshComponent>())
            Export.Unsupported(TEXT("Instanced collision is not yet enabled. Source remains explicitly Unsupported."));
        else if (Component->IsA<UStaticMeshComponent>() || Component->IsA<UShapeComponent>())
        {
            if (UBodySetup* Setup = Component->GetBodySetup())
                Export.ExportRigidBodySetup(*Setup, Component->GetComponentTransform());
            else Export.Unsupported(TEXT("Selected physical BodySetup is unavailable."));
        }
        else
            Export.Unsupported(TEXT("Custom or multi-body collision is not yet certified. Source remains Unsupported."));
        FSource& Record = Candidate.Sources[SourceIndex];
        Record.TriangleCount = Candidate.Triangles.Num() - Record.FirstTriangle;
        if (Record.TriangleCount == 0 && Record.UnsupportedReason.IsEmpty())
            Export.Unsupported(TEXT("Selected physical collision exported no triangles."));
        if (!Record.UnsupportedReason.IsEmpty())
        {
            Candidate.Triangles.SetNum(Record.FirstTriangle);
            while (!Candidate.ConvexSolids.IsEmpty() && Candidate.ConvexSolids.Last().SourceIndex == SourceIndex)
                Candidate.ConvexSolids.Pop();
            Record.TriangleCount = 0;
            Record.Representation = ERepresentation::Unsupported;
            ++Candidate.UnsupportedCount;
        }
    }
    if (ShouldCancel()) { OutError = TEXT("Capture cancelled."); return false; }
    Out = MoveTemp(Candidate);
    return true;
}
}
