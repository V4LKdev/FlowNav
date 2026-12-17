#pragma once

#include "FlowNavigationHierarchicalData.h"
#include "FlowFormationCrowd.h"

namespace UE::FlowNavigation::HierarchicalRuntime::Traffic
{
struct FCellMotion
{
    FVector2D Flux = FVector2D::ZeroVector;
    double Area = 0.;
    double Occupied = 0.;
    double Throughput = 0.;
    uint8 ConstrictedAxes = 0;
    bool Visited = false;
};
using FRaster = std::map<H::FTileKey, std::map<uint16, FCellMotion>>;
using FTrafficTerrain = std::map<H::FTileKey, std::shared_ptr<const FTerrain>>;
struct FInput
{
    std::shared_ptr<const FTerrain> Terrain;
    std::shared_ptr<const FPublication> Publication;
    std::shared_ptr<const fn::IsotropicField> BaseField;
    uint16 Component = H::NoCell;
    std::shared_ptr<const FPolicyData> Policy;
};
using FInputs = std::map<uint64, FInput>;
using FFields = std::map<uint64, std::shared_ptr<const FTrafficField>>;
using FDenseField = std::shared_ptr<const fn::IsotropicField>;
std::vector<FDenseField> IntegrateDense(FRaster& Motion, const fn::IsotropicGrid& Terrain,
    const std::vector<FDenseField>& Goals, std::stop_token Stop);
uint64 PassageScratchBytes(const FRaster& Motion);
void ClassifyClearance(FRaster& Motion, const FTrafficTerrain& Terrain, std::stop_token Stop);
bool OccupiesTrafficSpace(const Crowd::FOrcaAgent& Body);
FRaster Measure(const FGeometry& Geometry, double ObserverRadius, TConstArrayView<Crowd::FOrcaAgent> Bodies, double Delta);
FFields Integrate(const FRaster& Motion, const FInputs& Inputs, uint64 Revision, std::stop_token Stop,
    bool bPriceTraffic = true);
}
