#pragma once
#include "CoreMinimal.h"
#include "Engine/Level.h"
#include "Engine/World.h"

// Explicit internal limits bound retained outer request records and synchronous
// canonicalization before request-specific admission. They never truncate input.
namespace UE::FlowNavigation::ChunkInputLimits
{
inline constexpr int32 MaximumRequestRecords = 256;
inline constexpr int32 MaximumGoalPositions = 64;
inline constexpr int32 MaximumAppliedInfluences = 128;
inline constexpr int32 MaximumIdentityStringCharacters = 1024;
inline constexpr uint64 RequestRecordAllowanceBytes = 8192;
inline constexpr uint64 InputScratchAllowanceBytes = 512ull * 1024ull;
inline constexpr uint64 GlobalMetadataAllowanceBytes =
    MaximumRequestRecords * RequestRecordAllowanceBytes + InputScratchAllowanceBytes;
}

namespace UE::FlowNavigation::ChunkInputLimits
{
inline bool IsActiveInfluenceLevel(const ULevel& Level)
{
    // UE5.8.3 EngineUtils.h TActorIterator default OnlyActiveLevels eligibility,
    // without allocating a class-wide actor inventory before input admission.
    const bool Visible=(Level.bIsVisible&&!Level.bIsBeingRemoved)
        ||Level.bIsAssociatingLevel||Level.bIsDisassociatingLevel;
    const FLevelCollection* Collection=Level.GetCachedLevelCollection();
    const FLevelCollection* Active=Level.OwningWorld?Level.OwningWorld->GetActiveLevelCollection():nullptr;
    return Visible&&(!Active||Collection==Active||!Collection||Collection->GetType()==ELevelCollectionType::StaticLevels);
}
}
