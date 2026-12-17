#include "FlowNavigationDenseTraffic.h"
#include "FlowNavigationChunkRequestManager.h"
#include "Async/Async.h"

namespace UE::FlowNavigation::HierarchicalRuntime::Traffic
{
namespace
{
bool ConflictingDemand(const FGeometry& Grid,TConstArrayView<Crowd::FOrcaAgent> Bodies,double Delta)
{
    // Test only neighbours' physical footprints. Two remote move commands
    // cannot cause a dense world to keep rebuilding fields around an empty map.
    double BinSize=Grid.CellSize;
    for (const auto& A : Bodies) BinSize=FMath::Max(BinSize,2.*A.Radius);
    TMap<FIntPoint,TArray<const Crowd::FOrcaAgent*,TInlineAllocator<4>>> Bins;
    for (const auto& A : Bodies)
    {
        if (A.bUsingPassage || A.bTrafficControlled || !OccupiesTrafficSpace(A) || A.Preferred.IsNearlyZero()) continue;
        const auto Dir=A.Preferred.GetSafeNormal();
        if ((FVector2D(A.End-A.Start)|Dir) >= A.Preferred.Size()*Delta-.01) continue;
        const FVector2D Local=FVector2D(A.End-Grid.Origin)/BinSize;
        const FIntPoint P(FMath::FloorToInt(Local.X),FMath::FloorToInt(Local.Y));
        for (int32 DY=-1; DY<=1; ++DY) for (int32 DX=-1; DX<=1; ++DX)
        {
            const auto* Nearby=Bins.Find(P+FIntPoint(DX,DY));
            if (!Nearby) continue;
            for (const auto* B : *Nearby)
                if (A.GoalHandle!=B->GoalHandle && (A.Preferred|B->Preferred)<0. &&
                    FVector::DistSquaredXY(A.End,B->End)<=FMath::Square(A.Radius+B->Radius+Grid.CellSize)) return true;
        }
        Bins.FindOrAdd(P).Add(&A);
    }
    return false;
}
}
void FDenseTraffic::FDomain::Clear(FDensePublication Publish)
{
    for (const auto& Goal : Published) Publish(Goal,{});
    Published.Reset();
    bActive=false;
    Stop.request_stop();
}
void FDenseTraffic::Observe(FGuid Domain, const FGeometry& Geometry, double ProfileRadius,
    TConstArrayView<Crowd::FOrcaAgent> Bodies,double Delta,const std::shared_ptr<const fn::IsotropicGrid>& Grid,
    TArray<FDenseGoalInput> Goals,FFlowNavigationChunkRequestManager& Pool,FDensePublication Publish)
{
    auto* Existing=Domains.Find(Domain);
    if (Goals.Num()<2)
    {
        if (Existing) { Existing->Observed=Epoch; Existing->Clear(Publish); if (!Existing->Future.IsValid()) Domains.Remove(Domain); }
        return;
    }
    auto& D=Domains.FindOrAdd(Domain);
    D.Observed=Epoch;
    D.UntilNext-=Delta;
    if (D.UntilNext>0. || D.Future.IsValid()) return;
    D.UntilNext=.4;
    if (!D.bActive && !ConflictingDemand(Geometry,Bodies,Delta)) return;
    D.bActive=true;
    double Radius=ProfileRadius;
    for (const auto& A : Bodies) if (A.Radius>0.) Radius=FMath::Min(Radius,A.Radius);
    uint64 MaxBins=0;
    for (const auto& A : Bodies) if (OccupiesTrafficSpace(A))
    {
        const double Width=FMath::Max(1.,2.*(A.Radius+Radius)/Geometry.CellSize);
        if (Width<=128.) MaxBins+=FMath::Square(uint64(FMath::CeilToInt(Width)+1));
    }
    // A dense solve works one request at a time. Charge its bounded indexed
    // heap, copied grid and scratch, all output fields, and the sparse observation.
    const uint64 Bytes=Grid->blocked.size()*(192ull+64ull*Goals.Num())+
        MaxBins*(sizeof(FCellMotion)+224ull)+4096;
    auto Lease=Pool.ReserveTrafficBytes(Bytes,C::EMemoryCategory::InFlight);
    if (!Lease) { D.Clear(Publish); return; }
    auto Motion=Measure(Geometry,Radius,Bodies,Delta);
    if (Motion.empty()) { D.Clear(Publish); return; }
    std::vector<FDenseField> Fields;
    Fields.reserve(Goals.Num());
    for (const auto& G : Goals) Fields.push_back(G.Baseline);
    D.Working=MoveTemp(Goals);
    D.Scratch=MoveTemp(Lease);
    D.Stop=std::stop_source{};
    D.Future=Async(EAsyncExecution::ThreadPool,[Motion=std::move(Motion),Fields=std::move(Fields),Grid,Stop=D.Stop.get_token()]() mutable
    {
        try { return IntegrateDense(Motion,*Grid,Fields,Stop); }
        catch (...) { return std::vector<FDenseField>{}; }
    });
}
void FDenseTraffic::Tick(FDensePublication Publish)
{
    ++Epoch;
    for (auto It=Domains.CreateIterator(); It; ++It)
    {
        auto& D=It.Value();
        const bool bObserved=Epoch-D.Observed<=2;
        if (!bObserved) D.Clear(Publish);
        if (D.Future.IsValid() && D.Future.IsReady())
        {
            auto Result=D.Future.Get();
            D.Future={};
            D.Scratch.Reset();
            if (!D.Stop.stop_requested() && Result.size()==size_t(D.Working.Num()))
            {
                for (const auto& Old : D.Published)
                    if (!D.Working.ContainsByPredicate([&](const auto& G){return G.Request==Old.Request;})) Publish(Old,{});
                D.Published=D.Working;
                for (int32 I=0; I<D.Working.Num(); ++I) Publish(D.Working[I],std::move(Result[I]));
            }
            D.Working.Reset();
        }
        if (!D.Future.IsValid() && !bObserved) It.RemoveCurrent();
    }
}
void FDenseTraffic::Stop()
{
    for (auto& Pair : Domains) Pair.Value.Stop.request_stop();
    for (auto& Pair : Domains) if (Pair.Value.Future.IsValid()) Pair.Value.Future.Wait();
    Domains.Reset();
}
}
