#pragma once

#include "FlowFormationCrowd.h"
#include "Engine/EngineBaseTypes.h"

class UFlowNavigationFollowerComponent;
struct FFlowNavigationProfileValues;

/** Gathers actual Actor roots into the same per-domain body batches as other movement adapters.
 * A frame holds all terrain and order pins until the sweeps and the caller's commit have finished. */
class FLOWNAVIGATIONRUNTIME_API FFlowFormationActorScene
{
public:
    using FBodyBatches = TMap<FGuid, TArray<UE::FlowNavigation::Crowd::FOrcaAgent>>;
    explicit FFlowFormationActorScene(UFlowFormationSubsystem& Owner);
    ~FFlowFormationActorScene();
    void Add(UFlowNavigationFollowerComponent& Follower, bool bEnrolled);
    void Remove(UFlowNavigationFollowerComponent& Follower);
    bool HasMembers() const;
    static bool FitsProfile(const AActor& Owner, const FFlowNavigationProfileValues& Profile);
    TSharedPtr<UE::FlowNavigation::Crowd::FFormationSteering> ShareSteering(
        TSharedPtr<UE::FlowNavigation::Crowd::FFormationSteering> Existing = nullptr);
    void Gather(FBodyBatches& Batches, double Delta);
    void Preflight(TArray<UE::FlowNavigation::Crowd::FOrcaAgent>& Bodies);
    void Commit(FBodyBatches& Batches, double Delta);
    void TickWorld(UWorld* World, ELevelTick TickType, float Delta);
private:
    struct FImpl;
    TUniquePtr<FImpl> Impl;
};
