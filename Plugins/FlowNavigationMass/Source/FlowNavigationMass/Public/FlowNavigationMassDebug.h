#pragma once

#include "CoreMinimal.h"
#include "FlowNavigationRequestTypes.h"

/** Planar speeds in cm/s, captured from one avoidance solve. */
struct FFlowNavigationMassAgentDebug
{
    FVector Position = FVector::ZeroVector;
    FVector2D FieldVelocity = FVector2D::ZeroVector;
    FVector2D PreferredVelocity = FVector2D::ZeroVector;
    FVector2D AppliedVelocity = FVector2D::ZeroVector;
    EFlowNavigationSampleStatus Status = EFlowNavigationSampleStatus::Unavailable;
    bool bWaitingForDoor = false;
    bool bGuardRejected = false;
};

/** A small, opt-in sample of the most recent completed solve for one group. */
struct FFlowNavigationMassMovementDebug
{
    static constexpr int32 MaxSamples = 24;
    uint64 Frame = MAX_uint64;
    int32 Agents = 0;
    int32 Moving = 0;
    int32 Arrived = 0;
    int32 WaitingForDoor = 0;
    int32 GuardRejected = 0;
    TArray<FFlowNavigationMassAgentDebug> Samples;
};
