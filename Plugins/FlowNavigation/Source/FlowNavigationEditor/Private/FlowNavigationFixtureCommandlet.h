#pragma once
#include "Commandlets/Commandlet.h"
#include "FlowNavigationFixtureCommandlet.generated.h"

/** Explicit disposable automation authoring. Never alters an existing package. */
UCLASS()
class UFlowNavigationFixtureCommandlet final : public UCommandlet
{
    GENERATED_BODY()
public:
    UFlowNavigationFixtureCommandlet();
    virtual int32 Main(const FString& Parameters) override;
};
