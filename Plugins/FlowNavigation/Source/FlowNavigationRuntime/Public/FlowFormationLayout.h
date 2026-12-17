#pragma once

#include "FlowFormationSubsystem.h"

namespace UE::FlowNavigation::Formation
{
inline int32 LayoutColumns(EFlowFormationShape Shape, int32 Count, int32 Frontage)
{
    if (Shape == EFlowFormationShape::Line) return Count;
    if (Shape == EFlowFormationShape::Column) return 1;
    return FMath::Clamp(Frontage > 0 ? Frontage : FMath::CeilToInt(FMath::Sqrt(double(Count))), 1, Count);
}

inline int32 RowCapacity(EFlowFormationShape Shape, int32 Row, int32 Columns)
{
    return Shape == EFlowFormationShape::Wedge ? FMath::Min(Columns, 2 * Row + 1) : Columns;
}

/** Row-major slot offsets from their centroid, in centimetres (X forward, Y right). */
inline int32 BuildLayout(EFlowFormationShape Shape, int32 Count, int32 Frontage, double Pitch, TArray<FVector2D>& Out)
{
    Out.Reset();
    if (Count <= 0 || !FMath::IsFinite(Pitch) || Pitch <= 0.) return 0;
    const int32 Columns = LayoutColumns(Shape, Count, Frontage);
    Out.Reserve(Count);
    FVector2D Sum = FVector2D::ZeroVector;
    for (int32 Row = 0; Out.Num() < Count; ++Row)
    {
        const int32 InRow = FMath::Min(RowCapacity(Shape, Row, Columns), Count - Out.Num());
        for (int32 Column = 0; Column < InRow; ++Column)
        {
            const FVector2D Offset(-Row * Pitch, (Column - .5 * (InRow - 1)) * Pitch);
            Out.Add(Offset);
            Sum += Offset;
        }
    }
    const FVector2D Center = Sum / Count;
    for (auto& Offset : Out) Offset -= Center;
    return Columns;
}

/** Thin editor markers in both axes while retaining the first and last files of each sampled rank. */
inline void VisitPreviewMembers(EFlowFormationShape Shape, int32 Count, int32 Frontage, int32 Budget,
    TFunctionRef<void(int32)> Visit)
{
    if (Budget < 1 || Count < 1) return;
    if (Count <= Budget)
    {
        for (int32 I = 0; I < Count; ++I) Visit(I);
        return;
    }

    const int32 Width = LayoutColumns(Shape, Count, Frontage);
    TArray<int32, TInlineAllocator<64>> Starts;
    for (int32 Start = 0; Start < Count;)
    {
        const int32 Row = Starts.Add(Start);
        Start += RowCapacity(Shape, Row, Width);
    }
    const int32 Rows = Starts.Num();
    const double Fraction = FMath::Sqrt(double(Budget) / Count);
    const int32 MinColumns = Width > 1 && Budget >= 4 ? 2 : 1;
    const int32 MinRows = Rows > 1 && Budget >= 4 ? 2 : 1;
    const int32 ColumnsToShow = FMath::Clamp(FMath::RoundToInt(Width * Fraction), MinColumns, Budget / MinRows);
    const int32 RowsToShow = FMath::Min(Rows, Budget / ColumnsToShow);
    const auto Spread = [](int32 I, int32 Samples, int32 Total)
    {
        return Samples == 1 ? Total / 2 : FMath::RoundToInt(double(I) * (Total - 1) / (Samples - 1));
    };
    for (int32 R = 0; R < RowsToShow; ++R)
    {
        const int32 Row = Spread(R, RowsToShow, Rows);
        const int32 InRow = FMath::Min(RowCapacity(Shape, Row, Width), Count - Starts[Row]);
        const int32 Samples = FMath::Min(InRow, ColumnsToShow);
        for (int32 C = 0; C < Samples; ++C) Visit(Starts[Row] + Spread(C, Samples, InRow));
    }
}
}
