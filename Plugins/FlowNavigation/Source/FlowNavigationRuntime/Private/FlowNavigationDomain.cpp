#include "FlowNavigationDomain.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

#include "Containers/StringConv.h"
#include "Core/FlowNavigationCoreAdapter.h"
#include <cmath>

namespace
{
constexpr uint32 DomainMagic = 0x574C4655; // UFLW, little endian.
constexpr int32 MaximumBytes = 64 * 1024 * 1024;
constexpr uint32 MaximumKeyBytes = 4096;

bool Finite(const FVector& P)
{
    return FMath::IsFinite(P.X) && FMath::IsFinite(P.Y) && FMath::IsFinite(P.Z);
}

class FWriter
{
public:
    TArray<uint8> Bytes;
    void U32(uint32 Value) { for (uint32 I = 0; I < 4; ++I) Bytes.Add(uint8(Value >> (8 * I))); }
    void Real(double Value)
    {
        if (Value == 0) Value = 0; // Canonical positive zero.
        uint64 Bits; FMemory::Memcpy(&Bits, &Value, sizeof(Bits));
        for (uint32 I = 0; I < 8; ++I) Bytes.Add(uint8(Bits >> (8 * I)));
    }
};

class FReader
{
public:
    explicit FReader(const TArray<uint8>& InBytes) : Bytes(InBytes) {}
    int32 Remaining() const { return Bytes.Num() - Offset; }
    bool U32(uint32& Value)
    {
        if (Remaining() < 4) return false;
        Value = 0; for (uint32 I = 0; I < 4; ++I) Value |= uint32(Bytes[Offset++]) << (8 * I);
        return true;
    }
    bool Real(double& Value)
    {
        if (Remaining() < 8) return false;
        uint64 Bits = 0; for (uint32 I = 0; I < 8; ++I) Bits |= uint64(Bytes[Offset++]) << (8 * I);
        FMemory::Memcpy(&Value, &Bits, sizeof(Bits)); return true;
    }
    bool Byte(uint8& Value)
    {
        if (!Remaining()) return false;
        Value = Bytes[Offset++]; return true;
    }
    bool String(uint32 Count, FString& Value)
    {
        if (Count > MaximumKeyBytes || Count > uint32(Remaining())) return false;
        const FUTF8ToTCHAR Converted(reinterpret_cast<const ANSICHAR*>(Bytes.GetData() + Offset), int32(Count));
        Value = FString(Converted.Length(), Converted.Get()); Offset += int32(Count); return true;
    }
private:
    const TArray<uint8>& Bytes;
    int32 Offset = 0;
};
}

int32 FFlowNavigationPreparedDomain::WalkableCount() const
{
    int32 Result = 0; for (uint8 Value : Blocked) Result += Value == 0 ? 1 : 0; return Result;
}

uint64 FFlowNavigationPreparedDomain::StoredBytes() const
{
    return uint64(Blocked.Num()) + uint64(Reasons.Num())
        + uint64(GroundHeightCm.Num() + int64(CornerHeightsCm.Num())) * sizeof(double)
        + uint64(BuildKey.Len()) * sizeof(TCHAR) + sizeof(*this);
}

bool ValidateFlowNavigationDomain(const FFlowNavigationPreparedDomain& D, FString& Error)
{ return ValidateFlowNavigationDomain(D, Error, FlowNavigationMaxDomainCells); }

bool ValidateFlowNavigationDomain(const FFlowNavigationPreparedDomain& D, FString& Error, const int32 MaximumCells)
{
    Error.Reset();
    const int64 Count = int64(D.Width) * D.Height;
    const auto& P = D.Profile;
    if (!Finite(D.OriginCm) || !D.BuildBoundsCm.IsValid || !Finite(D.BuildBoundsCm.Min) || !Finite(D.BuildBoundsCm.Max)
        || !D.OriginCm.Equals(D.BuildBoundsCm.Min, 0.0)
        || D.BuildBoundsCm.GetSize().X <= 0 || D.BuildBoundsCm.GetSize().Y <= 0 || D.BuildBoundsCm.GetSize().Z <= 0
        || MaximumCells <= 0 || MaximumCells > FlowNavigationMaxChunkedPreparationCells
        || D.Width <= 0 || D.Height <= 0 || Count > MaximumCells
        || !FMath::IsFinite(D.CellSizeCm) || D.CellSizeCm <= 0
        || double(D.Width) != FMath::FloorToDouble(D.BuildBoundsCm.GetSize().X / D.CellSizeCm)
        || double(D.Height) != FMath::FloorToDouble(D.BuildBoundsCm.GetSize().Y / D.CellSizeCm)
        || !FMath::IsFinite(P.RadiusCm) || P.RadiusCm <= 0
        || !FMath::IsFinite(P.HeightCm) || P.HeightCm < 2 * P.RadiusCm
        || !FMath::IsFinite(P.MaxSlopeDegrees) || P.MaxSlopeDegrees < 0 || P.MaxSlopeDegrees >= 90
        || D.UnsupportedSources < 0 || D.BuildKey.IsEmpty() || D.BuildKey.Len() > int32(MaximumKeyBytes))
    { Error = TEXT("Invalid domain dimensions, profile or build identity."); return false; }
    if (D.Blocked.Num() != Count || D.Reasons.Num() != Count || D.GroundHeightCm.Num() != Count
        || D.CornerHeightsCm.Num() != Count * 4)
    { Error = TEXT("Prepared domain array sizes do not match its grid."); return false; }
    for (int32 I = 0; I < Count; ++I)
    {
        if (D.Blocked[I] > 1 || D.Reasons[I] > uint8(EFlowNavigationCellReason::NavigationExclusion)
            || ((D.Blocked[I] == 0) != (D.Reasons[I] == uint8(EFlowNavigationCellReason::Free)))
            || !FMath::IsFinite(D.GroundHeightCm[I]))
        { Error = TEXT("Prepared cell occupancy, reason or height is invalid."); return false; }
        for (int32 Corner = 0; Corner < 4; ++Corner)
            if (!FMath::IsFinite(D.CornerHeightsCm[4 * I + Corner]))
            { Error = TEXT("Prepared cell corner height is nonfinite."); return false; }
    }
    const auto Grid = UE::FlowNavigation::Core::MakeIsotropicGrid(D, {1, 1});
    if (const auto Invalid = flow_navigation::validate_isotropic_grid(Grid))
    { Error = UTF8_TO_TCHAR(Invalid.message.c_str()); return false; }
    return true;
}

bool SerializeFlowNavigationDomain(const FFlowNavigationPreparedDomain& D, TArray<uint8>& Bytes, FString& Error)
{
    if (!ValidateFlowNavigationDomain(D, Error)) return false;
    if (D.Reasons.Contains(uint8(EFlowNavigationCellReason::NavigationExclusion)))
    { Error = TEXT("Runtime navigation exclusions cannot be saved as prepared terrain."); return false; }
    const FTCHARToUTF8 Key(*D.BuildKey);
    if (Key.Length() <= 0 || Key.Length() > int32(MaximumKeyBytes))
    { Error = TEXT("Prepared domain build identity is too large."); return false; }
    FWriter Writer;
    Writer.Bytes.Reserve(104 + Key.Length() + D.Blocked.Num() * 42);
    Writer.U32(DomainMagic); Writer.U32(FlowNavigationDomainVersion);
    Writer.U32(uint32(D.Width)); Writer.U32(uint32(D.Height));
    Writer.Real(D.OriginCm.X); Writer.Real(D.OriginCm.Y); Writer.Real(D.OriginCm.Z);
    Writer.Real(D.BuildBoundsCm.Max.X); Writer.Real(D.BuildBoundsCm.Max.Y); Writer.Real(D.BuildBoundsCm.Max.Z);
    Writer.Real(D.CellSizeCm); Writer.Real(D.Profile.RadiusCm); Writer.Real(D.Profile.HeightCm);
    Writer.Real(D.Profile.MaxSlopeDegrees); Writer.U32(uint32(D.UnsupportedSources));
    Writer.U32(uint32(Key.Length()));
    Writer.Bytes.Append(reinterpret_cast<const uint8*>(Key.Get()), Key.Length());
    for (int32 I = 0; I < D.Blocked.Num(); ++I)
    {
        Writer.Bytes.Add(D.Blocked[I]); Writer.Bytes.Add(D.Reasons[I]); Writer.Real(D.GroundHeightCm[I]);
        for (int32 Corner = 0; Corner < 4; ++Corner) Writer.Real(D.CornerHeightsCm[4 * I + Corner]);
    }
    Bytes = MoveTemp(Writer.Bytes);
    return true;
}

TSharedPtr<const FFlowNavigationPreparedDomain> DeserializeFlowNavigationDomain(const TArray<uint8>& Bytes, FString& Error)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2A_Deserialize);
    Error.Reset();
    if (Bytes.Num() < 104 || Bytes.Num() > MaximumBytes)
    { Error = TEXT("Prepared domain byte count is outside its supported bounds."); return nullptr; }
    FReader Reader(Bytes);
    uint32 Magic, Version, Width, Height, Unsupported, KeyBytes;
    if (!Reader.U32(Magic) || !Reader.U32(Version) || Magic != DomainMagic || Version != FlowNavigationDomainVersion)
    { Error = TEXT("Unsupported or corrupt prepared domain format."); return nullptr; }
    if (!Reader.U32(Width) || !Reader.U32(Height) || !Width || !Height
        || Width > uint32(MAX_int32) || Height > uint32(MAX_int32) || uint64(Width) * Height > FlowNavigationMaxDomainCells)
    { Error = TEXT("Prepared domain dimensions exceed their supported bounds."); return nullptr; }
    FFlowNavigationPreparedDomain D; D.Width = int32(Width); D.Height = int32(Height);
    if (!Reader.Real(D.OriginCm.X) || !Reader.Real(D.OriginCm.Y) || !Reader.Real(D.OriginCm.Z)
        || !Reader.Real(D.BuildBoundsCm.Max.X) || !Reader.Real(D.BuildBoundsCm.Max.Y) || !Reader.Real(D.BuildBoundsCm.Max.Z)
        || !Reader.Real(D.CellSizeCm) || !Reader.Real(D.Profile.RadiusCm) || !Reader.Real(D.Profile.HeightCm)
        || !Reader.Real(D.Profile.MaxSlopeDegrees) || !Reader.U32(Unsupported) || Unsupported > uint32(MAX_int32)
        || !Reader.U32(KeyBytes) || !Reader.String(KeyBytes, D.BuildKey))
    { Error = TEXT("Truncated prepared domain header."); return nullptr; }
    D.BuildBoundsCm.Min = D.OriginCm; D.BuildBoundsCm.IsValid = 1;
    D.UnsupportedSources = int32(Unsupported);
    const int32 Count = int32(uint64(Width) * Height);
    if (Reader.Remaining() != int64(Count) * 42)
    { Error = TEXT("Prepared domain cell bytes are truncated or have trailing data."); return nullptr; }
    D.Blocked.SetNumUninitialized(Count); D.Reasons.SetNumUninitialized(Count);
    D.GroundHeightCm.SetNumUninitialized(Count); D.CornerHeightsCm.SetNumUninitialized(4 * Count);
    for (int32 I = 0; I < Count; ++I)
    {
        Reader.Byte(D.Blocked[I]); Reader.Byte(D.Reasons[I]); Reader.Real(D.GroundHeightCm[I]);
        for (int32 Corner = 0; Corner < 4; ++Corner) Reader.Real(D.CornerHeightsCm[4 * I + Corner]);
    }
    if (!ValidateFlowNavigationDomain(D, Error)) return nullptr;
    // Reject noncanonical encodings, including invalid UTF-8 and signed zeros.
    TArray<uint8> Canonical;
    if (!SerializeFlowNavigationDomain(D, Canonical, Error) || Canonical != Bytes)
    { if (Error.IsEmpty()) Error = TEXT("Prepared domain is not canonically encoded."); return nullptr; }
    return MakeShared<const FFlowNavigationPreparedDomain>(MoveTemp(D));
}
