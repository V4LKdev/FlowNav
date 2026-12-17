#include "FlowNavigationDomainDebug.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationWorldSubsystem.h"

bool UE::FlowNavigation::MakeDomainSnapshot(const FFlowNavigationDomainView& View,
    FFlowNavigationDebugSnapshot& Out, FString& Error)
{
    Error.Reset();
    if (!View.Domain) { Error = TEXT("No built terrain is available to display."); return false; }
    const auto& Domain = *View.Domain;
    FFlowNavigationDebugSnapshot Candidate;
    // Legacy captures with no surface evidence must not invent a floor.
    if (!Domain.Reasons.ContainsByPredicate([](uint8 R) { return R != uint8(EFlowNavigationCellReason::NoSupport); }))
    {
        if (!ValidateFlowNavigationDomain(Domain, Error)) return false;
        Out = MoveTemp(Candidate); return true;
    }
    if (!InitializeOverlayTexels(Domain, Candidate, Error)) return false;
    Candidate.bDomainCurrent = View.State == EFlowNavigationBuildState::Ready;
    constexpr int32 ChunkSide = UE::FlowNavigation::OverlayMeshSide;
    constexpr double OffsetCm = UE::FlowNavigation::OverlayTerrainOffsetCm;
    for (int32 ChunkY = 0; ChunkY < Domain.Height; ChunkY += ChunkSide)
        for (int32 ChunkX = 0; ChunkX < Domain.Width; ChunkX += ChunkSide)
        {
            auto& Mesh = Candidate.Meshes.AddDefaulted_GetRef();
            const int32 EndX = FMath::Min(ChunkX + ChunkSide, Domain.Width);
            const int32 EndY = FMath::Min(ChunkY + ChunkSide, Domain.Height);
            const int32 Cells = (EndX - ChunkX) * (EndY - ChunkY);
            Mesh.Vertices.Reserve(Cells * 4); Mesh.CellUVs.Reserve(Cells * 4);
            Mesh.DataUVs.Reserve(Cells * 4); Mesh.Indices.Reserve(Cells * 6);
            for (int32 Y = ChunkY; Y < EndY; ++Y) for (int32 X = ChunkX; X < EndX; ++X)
            {
                const int32 Cell = Y * Domain.Width + X;
                const uint32 First = uint32(Mesh.Vertices.Num());
                const double L = X * Domain.CellSizeCm, R = (X + 1) * Domain.CellSizeCm;
                const double B = Y * Domain.CellSizeCm, T = (Y + 1) * Domain.CellSizeCm;
                const double* H = Domain.CornerHeightsCm.GetData() + Cell * 4;
                Mesh.Vertices.Append({FVector3f(float(L), float(B), float(H[0] + OffsetCm)),
                    FVector3f(float(R), float(B), float(H[1] + OffsetCm)),
                    FVector3f(float(R), float(T), float(H[2] + OffsetCm)),
                    FVector3f(float(L), float(T), float(H[3] + OffsetCm))});
                Mesh.CellUVs.Append({FVector2f(0,0), FVector2f(1,0), FVector2f(1,1), FVector2f(0,1)});
                const FVector2f Texel((float(Cell % Candidate.AtlasWidth) + .5f) / Candidate.AtlasWidth,
                    (float(Cell / Candidate.AtlasWidth) + .5f) / Candidate.AtlasHeight);
                for (int32 Corner = 0; Corner < 4; ++Corner) Mesh.DataUVs.Add(Texel);
                Mesh.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
            }
        }
    if (!Candidate.Validate(Error)) return false;
    Out = MoveTemp(Candidate);
    return true;
}
