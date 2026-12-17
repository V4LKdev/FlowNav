#pragma once

#include "CoreTypes.h"

// Packed atlas contract, mirrored by FlowNavigationOverlay.ush. Keep literal
// encoding expectations in the packet/GPU tests independent of these helpers.
namespace UE::FlowNavigation::OverlayData
{
enum class EDomainClass : uint8 { Free, Blocked, Unsupported };
enum class EFieldStatus : uint8 { Guidance, Arrived, Blocked, Unreachable, Absent = 15 };

inline constexpr int32 DomainShift = 4;
inline constexpr int32 StatusMask = (1 << DomainShift) - 1;
constexpr int32 PackFlags(EDomainClass Domain, EFieldStatus Field)
{ return (int32(Domain) << DomainShift) | int32(Field); }
constexpr EDomainClass DomainClass(int32 Flags)
{ return EDomainClass(Flags >> DomainShift); }
constexpr EFieldStatus FieldStatus(int32 Flags)
{ return EFieldStatus(Flags & StatusMask); }
constexpr bool IsValidStatus(EFieldStatus Status)
{ return Status <= EFieldStatus::Unreachable || Status == EFieldStatus::Absent; }
inline constexpr int32 NoFieldFlags = PackFlags(EDomainClass::Free, EFieldStatus::Absent);
inline constexpr int32 MaximumFlags = PackFlags(EDomainClass::Unsupported, EFieldStatus::Absent);
}
