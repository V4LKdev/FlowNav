#pragma once

#include "MassMovableVisualizationTrait.h"
#include "FlowNavigationMassTrait.generated.h"

struct FFlowNavigationMassBody
{
    double RadiusCm = 0;
    double HeightCm = 0;
    double GroundOffsetCm = 0;
};

// Reuses native movable ISM visualization. Flow's processor is the sole mover.
UCLASS(meta=(DisplayName="Flow Navigation Mass"))
class FLOWNAVIGATIONMASS_API UFlowNavigationMassTrait : public UMassMovableVisualizationTrait
{
    GENERATED_BODY()
public:
    UFlowNavigationMassTrait();
    // The upright disc and vertical interval enclosing the rigid ISM at every facing.
    bool MeasureBody(UStaticMesh& Mesh, const FVector& EntityScale, FFlowNavigationMassBody& Out) const;
#if WITH_EDITOR
    virtual void PreSave(FObjectPreSaveContext SaveContext) override;
#endif
    virtual void BuildTemplate(FMassEntityTemplateBuildContext& BuildContext, const UWorld& World) const override;
private:
    // Cook a small envelope with the config so GPU-only meshes need no vertex
    // readback, CPU-access flag or geometry scan when a group spawns.
    UPROPERTY() TObjectPtr<UStaticMesh> FootprintSource;
    UPROPERTY() FBox FootprintBounds = FBox(ForceInit);
    UPROPERTY() double FootprintRadiusCm = 0;
#if WITH_EDITORONLY_DATA
    UPROPERTY() FString FootprintDerivedDataKey;
#endif
};
