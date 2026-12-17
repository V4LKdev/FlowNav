#include "FlowNavigationMassVisualizationSubsystem.h"
#include "Engine/World.h"
#include "MassLODCollectorProcessor.h"
#include "MassVisualizationLODProcessor.h"
#include "MassRepresentationProcessor.h"
#include "MassSimulationSubsystem.h"
#include "Subsystems/SubsystemCollection.h"

void UFlowNavigationMassVisualizationSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);
    Simulation=Collection.InitializeDependency<UMassSimulationSubsystem>();
    Processors.Add(NewObject<UMassLODCollectorProcessor>(this));
    Processors.Add(NewObject<UMassVisualizationLODProcessor>(this));
    Processors.Add(NewObject<UMassVisualizationProcessor>(this));
    for (UMassProcessor* Processor:Processors) Simulation->RegisterDynamicProcessor(*Processor);
}

void UFlowNavigationMassVisualizationSubsystem::Deinitialize()
{
    if (Simulation.IsValid()) for (UMassProcessor* Processor:Processors) Simulation->UnregisterDynamicProcessor(*Processor);
    Processors.Reset(); Simulation.Reset();
    Super::Deinitialize();
}

bool UFlowNavigationMassVisualizationSubsystem::DoesSupportWorldType(EWorldType::Type Type) const
{ return Type==EWorldType::Game || Type==EWorldType::PIE; }
