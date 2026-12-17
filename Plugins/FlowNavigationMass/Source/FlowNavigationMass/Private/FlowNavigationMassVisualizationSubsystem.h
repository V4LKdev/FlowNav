#pragma once

#include "Subsystems/WorldSubsystem.h"
#include "FlowNavigationMassVisualizationSubsystem.generated.h"

class UMassProcessor;
class UMassSimulationSubsystem;

// Own only the standard engine visualization processors that UE5.8 does not
// auto-register. No project settings or native class defaults are changed.
UCLASS()
class UFlowNavigationMassVisualizationSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()
public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;
    virtual bool DoesSupportWorldType(EWorldType::Type Type) const override;
private:
    UPROPERTY() TArray<TObjectPtr<UMassProcessor>> Processors;
    TWeakObjectPtr<UMassSimulationSubsystem> Simulation;
};
