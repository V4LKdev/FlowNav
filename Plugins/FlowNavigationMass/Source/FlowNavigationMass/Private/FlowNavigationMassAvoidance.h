#pragma once

#include "CoreMinimal.h"
#include "FlowNavigationRequestTypes.h"
#include "Mass/EntityHandle.h"
#include "Containers/ChunkedArray.h"
#include "FlowFormationCrowd.h"

namespace RVO { class RVOSimulator; }
struct FFlowNavigationChunkReadContext;
class FFlowNavigationFieldSnapshot;
class AFlowNavigationMassDoorway;
class AFlowNavigationMassGroup;
struct FMassExecutionContext;
struct FMassDesiredMovementFragment;
struct FMassVelocityFragment;
struct FFlowNavigationMassGroupFragment;
struct FFlowNavigationMassMovementFragment;

namespace UE::FlowNavigation::Mass
{
using namespace UE::FlowNavigation::Crowd;
inline uint64 MassBodyId(FMassEntityHandle Entity)
{
    return (uint64(uint32(Entity.Index)) << 32) | uint32(Entity.SerialNumber);
}

FOrcaAgent PrepareOrcaAgent(FMassEntityHandle Entity, const FVector& Position, const FVector& Velocity,
    const FFlowNavigationMassGroupFragment& Group, const FFlowNavigationMassMovementFragment& State,
    const FVector& Destination, AFlowNavigationMassDoorway* Doorway, bool bHasOrder, double ArrivalRadius, double Delta,
    const FFlowNavigationSample* ChunkSample, bool bFormation = false);

void AddSampleDemand(const FFlowNavigationSample& Sample, TSet<FFlowNavigationChunkDemand>& Demands);

// A game-thread frame owns the ORCA inputs and accepted outputs until Mass
// applies them. Its field pointers borrow the group's immutable frame pin.
class FOrcaFrame
{
public:
    FOrcaFrame(double InDelta, TMap<FGuid,TSharedPtr<RVO::RVOSimulator>>& InSolvers,
        TSharedPtr<FFormationSteering>& InFormationSteering)
        : Delta(InDelta), Solvers(InSolvers), FormationSteering(InFormationSteering) {}
    bool Gather(FMassExecutionContext& Chunk, const FFlowNavigationMassGroupFragment& Group,
        TSet<FFlowNavigationChunkDemand>* Demands = nullptr);
    void Solve(UWorld* World, TMap<FFlowNavigationRequestHandle,TSet<FFlowNavigationChunkDemand>>& Demands);
    bool Commit(FMassEntityHandle Entity, FTransform& Transform, FMassVelocityFragment& Velocity,
        FMassDesiredMovementFragment& Intent, FFlowNavigationMassMovementFragment& State) const;

private:
    void CaptureDebug(const FOrcaAgent& Agent, AFlowNavigationMassGroup& Owner) const;

    double Delta;
    TMap<FGuid,TSharedPtr<RVO::RVOSimulator>>& Solvers;
    TSharedPtr<FFormationSteering>& FormationSteering;
    TChunkedArray<FFormationBody> FormationBodies;
    TArray<TSharedPtr<const FFlowFormationOrder>> OrderPins;
    TMap<FGuid, TArray<FOrcaAgent>> Batches;
    TMap<uint64, const FOrcaAgent*> Steps;
    TMap<uint64, AFlowNavigationMassGroup*> DebugOwners;
    TMap<uint64, AFlowNavigationMassDoorway*> TrafficOwners;
};
}
