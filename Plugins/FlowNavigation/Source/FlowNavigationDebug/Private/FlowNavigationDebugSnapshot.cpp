#include "FlowNavigationDebugSnapshot.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationOverlayData.h"

namespace OverlayData = UE::FlowNavigation::OverlayData;

namespace
{
bool Finite(const FVector3f& P)
{ return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && FMath::IsFinite(P.Z); }
bool UnitUV(const FVector2f& P)
{ return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && P.X >= 0 && P.X <= 1 && P.Y >= 0 && P.Y <= 1; }
}

bool FFlowNavigationDebugSnapshot::Validate(FString& Error) const
{
    Error.Reset();
    if (IsEmpty())
    {
        if (Width == 0 && Height == 0 && AtlasWidth == 0 && AtlasHeight == 0 && !bHasField) return true;
        Error = TEXT("Empty overlay must have empty dimensions and no field.");
        return false;
    }
    const int64 Cells = int64(Width) * Height;
    if (Width <= 0 || Height <= 0 || Cells > FlowNavigationMaxDomainCells
        || AtlasWidth != FMath::Min<int64>(Cells, UE::FlowNavigation::OverlayAtlasRow)
        || AtlasHeight != (Cells + AtlasWidth - 1) / AtlasWidth
        || int64(AtlasWidth) * AtlasHeight != Texels.Num() || Meshes.Num() > Cells)
    { Error = TEXT("Overlay dimensions or packed texel count are invalid."); return false; }
    for (int32 I = 0; I < Texels.Num(); ++I)
    {
        const FLinearColor T = Texels[I].GetFloats();
        if (!FMath::IsFinite(T.R) || !FMath::IsFinite(T.G) || !FMath::IsFinite(T.B) || !FMath::IsFinite(T.A)
            || T.R < 0 || T.R > 1 || T.G < -1 || T.G > 1 || T.B < -1 || T.B > 1
            || T.A < 0 || T.A > OverlayData::MaximumFlags || T.A != FMath::FloorToFloat(T.A))
        { Error = TEXT("Overlay texel has nonfinite or invalid packed values."); return false; }
        const int32 Flags = int32(T.A);
        const auto DomainClass = OverlayData::DomainClass(Flags);
        const auto Status = OverlayData::FieldStatus(Flags);
        if (DomainClass > OverlayData::EDomainClass::Unsupported || !OverlayData::IsValidStatus(Status)
            || (I < Cells && ((!bHasField && Status != OverlayData::EFieldStatus::Absent)
                || (bHasField && !bPartialField && Status == OverlayData::EFieldStatus::Absent)))
            || (I < Cells && bHasField && Status != OverlayData::EFieldStatus::Absent
                && ((Status == OverlayData::EFieldStatus::Blocked) != (DomainClass != OverlayData::EDomainClass::Free)))
            || (I >= Cells && (Flags != OverlayData::NoFieldFlags || T.R != 0 || T.G != 0 || T.B != 0)))
        { Error = TEXT("Overlay texel status disagrees with its domain or padding."); return false; }
    }
    int64 Vertices = 0, Indices = 0;
    for (const FFlowNavigationDebugMesh& Mesh : Meshes)
    {
        Vertices += Mesh.Vertices.Num(); Indices += Mesh.Indices.Num();
        if (Mesh.Vertices.IsEmpty() || Mesh.Indices.IsEmpty() || Mesh.Indices.Num() % 3 != 0
            || Mesh.CellUVs.Num() != Mesh.Vertices.Num() || Mesh.DataUVs.Num() != Mesh.Vertices.Num()
            || Vertices > 4 * Cells || Indices > 6 * Cells)
        { Error = TEXT("Overlay mesh arrays or triangle counts are invalid."); return false; }
        for (int32 I = 0; I < Mesh.Vertices.Num(); ++I)
        {
            const auto& DataUV = Mesh.DataUVs[I];
            if (!Finite(Mesh.Vertices[I]) || !UnitUV(Mesh.CellUVs[I]) || !UnitUV(DataUV))
            { Error = TEXT("Overlay contains a nonfinite vertex or invalid UV."); return false; }
            const double X = double(DataUV.X) * AtlasWidth - .5;
            const double Y = double(DataUV.Y) * AtlasHeight - .5;
            const int32 Column = FMath::RoundToInt(X), Row = FMath::RoundToInt(Y);
            if (Column < 0 || Column >= AtlasWidth || Row < 0 || Row >= AtlasHeight
                || int64(Row) * AtlasWidth + Column >= Cells
                || FMath::Abs(X - Column) > .001 || FMath::Abs(Y - Row) > .001)
            { Error = TEXT("Overlay data UV must address a real cell's texel centre."); return false; }
        }
        for (uint32 Index : Mesh.Indices)
            if (Index >= uint32(Mesh.Vertices.Num()))
            { Error = TEXT("Overlay triangle references a missing vertex."); return false; }
    }
    return true;
}

FBox FFlowNavigationDebugSnapshot::CalculateLocalBounds() const
{
    FBox Bounds(ForceInit);
    for (const auto& Mesh : Meshes) for (const auto& Vertex : Mesh.Vertices) Bounds += FVector(Vertex);
    return Bounds;
}

bool UE::FlowNavigation::InitializeOverlayTexels(const FFlowNavigationPreparedDomain& Domain,
    FFlowNavigationDebugSnapshot& Out, FString& Error)
{
    if (!ValidateFlowNavigationDomain(Domain, Error)) return false;
    FFlowNavigationDebugSnapshot Candidate;
    Candidate.Width = Domain.Width; Candidate.Height = Domain.Height;
    const int32 Cells = Domain.Blocked.Num();
    Candidate.AtlasWidth = FMath::Min(Cells, OverlayAtlasRow);
    Candidate.AtlasHeight = int32((int64(Cells) + Candidate.AtlasWidth - 1) / Candidate.AtlasWidth);
    Candidate.Texels.Init(FFloat16Color(FLinearColor(0, 0, 0, float(OverlayData::NoFieldFlags))), Candidate.AtlasWidth * Candidate.AtlasHeight);
    for (int32 I = 0; I < Cells; ++I)
    {
        const auto Reason = EFlowNavigationCellReason(Domain.Reasons[I]);
        const auto Class = Reason == EFlowNavigationCellReason::Unsupported || Reason == EFlowNavigationCellReason::AmbiguousLayer
            ? OverlayData::EDomainClass::Unsupported : Domain.Blocked[I] ? OverlayData::EDomainClass::Blocked : OverlayData::EDomainClass::Free;
        Candidate.Texels[I] = FFloat16Color(FLinearColor(0, 0, 0,
            float(OverlayData::PackFlags(Class, OverlayData::EFieldStatus::Absent))));
    }
    Out = MoveTemp(Candidate);
    return true;
}
