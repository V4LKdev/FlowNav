#pragma once

// Private development-test observation only. No callback is installed normally,
// events own plain copied values and cannot return or replace movement state.
#if WITH_DEV_AUTOMATION_TESTS
#include "CoreMinimal.h"
#include "FlowNavigationRequestTypes.h"
#include "Mass/EntityHandle.h"
class UWorld;
namespace UE::FlowNavigation::Mass::ExecutionObservation
{
enum class EKind : uint8 { Accepted, Rejected, FrameCommit };
struct FEvent
{
    EKind Kind = EKind::FrameCommit;
    FMassEntityHandle Entity;
    FGuid Group;
    FFlowNavigationRequestHandle Request;
    uint64 Frame = 0, Binding = 0;
    int64 GroupGeneration = 0, Stage = 0, Context = 0, Publication = 0;
    int32 Substep = -1;
    double SimulationSeconds = 0, DeltaSeconds = 0, LimitCm = 0, FrameAllowanceCm = 0, GroundOffsetCm = 0;
    FVector Before = FVector::ZeroVector, After = FVector::ZeroVector;
    FVector Transform = FVector::ZeroVector, Velocity = FVector::ZeroVector, Intent = FVector::ZeroVector;
    FFlowNavigationSample BeforeSample, AfterSample;
    EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
};
struct FObserver
{
    const UWorld* World = nullptr;
    void* User = nullptr;
    void (*Record)(void*, const FEvent&) = nullptr;
};
inline FObserver Observer;
inline bool Install(const FObserver& Value)
{
    check(IsInGameThread());
    if (Observer.Record || !Value.World || !Value.Record) return false;
    Observer = Value; return true;
}
inline void Remove(void* User)
{ check(IsInGameThread()); if (Observer.User == User) Observer = {}; }
inline const FObserver* Find(const UWorld* World)
{ return Observer.Record && Observer.World == World ? &Observer : nullptr; }
}
#endif
