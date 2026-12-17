#pragma once

#include "FlowNavigationMovingTraffic.h"
#include "Async/Future.h"
class FFlowNavigationChunkRequestManager;

namespace UE::FlowNavigation::HierarchicalRuntime::Traffic
{
struct FDenseGoalInput
{
    FFlowNavigationRequestHandle Request;
    FDenseField Baseline;
};
using FDensePublication = TFunctionRef<void(const FDenseGoalInput&,FDenseField)>;

/** One nonblocking advisory solve per active dense terrain. Worker inputs own portable arrays only. */
class FDenseTraffic
{
public:
    void Observe(FGuid Domain, const FGeometry& Geometry, double ProfileRadius, TConstArrayView<Crowd::FOrcaAgent> Bodies,
        double Delta, const std::shared_ptr<const fn::IsotropicGrid>& Grid, TArray<FDenseGoalInput> Goals,
        FFlowNavigationChunkRequestManager& Pool, FDensePublication Publish);
    void Tick(FDensePublication Publish);
    void Stop();
    bool HasWork() const { return !Domains.IsEmpty(); }
private:
    struct FDomain
    {
        std::stop_source Stop;
        TFuture<std::vector<FDenseField>> Future;
        TArray<FDenseGoalInput> Working, Published;
        TSharedPtr<C::FAccountedOwner> Scratch;
        uint64 Observed = 0;
        double UntilNext = 0.;
        bool bActive = false;
        void Clear(FDensePublication Publish);
    };
    TMap<FGuid,FDomain> Domains;
    uint64 Epoch = 0;
};
}
