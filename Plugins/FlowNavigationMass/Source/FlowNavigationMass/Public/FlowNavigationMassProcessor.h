#pragma once

#include "MassProcessor.h"
#include "MassEntityQuery.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationMassProcessor.generated.h"

class AFlowNavigationGoal;
namespace UE::FlowNavigation::Crowd { class FFormationSteering; }
namespace RVO { class RVOSimulator; }

UCLASS()
class FLOWNAVIGATIONMASS_API UFlowNavigationMassProcessor : public UMassProcessor
{
    GENERATED_BODY()
public:
    UFlowNavigationMassProcessor();
protected:
    virtual void ConfigureQueries(const TSharedRef<FMassEntityManager>& EntityManager) override;
    virtual void Execute(FMassEntityManager& EntityManager, FMassExecutionContext& Context) override;
private:
    void SimulateStep(FMassExecutionContext& Context, double Delta);
    FMassEntityQuery Query;
    // Pure solver allocations may outlive a frame. Route pins and Mass fragments may not.
    TMap<FGuid,TSharedPtr<RVO::RVOSimulator>> AvoidanceSolvers;
    TMap<TWeakObjectPtr<AFlowNavigationGoal>,FVector> GoalPositions;
    TSet<FFlowNavigationRequestHandle> OccupiedRequests;
    TSharedPtr<UE::FlowNavigation::Crowd::FFormationSteering> FormationSteering;
};
