#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FlowNavigationDomainData.generated.h"
UCLASS(NotPlaceable, NotBlueprintable, hidecategories=(Actor, Rendering, Collision, Input, Replication, Tick))
class FLOWNAVIGATIONRUNTIME_API AFlowNavigationDomainData : public AActor
{
    GENERATED_BODY()
public:
    AFlowNavigationDomainData();
    UPROPERTY() FGuid DomainGuid;
    UPROPERTY() TArray<uint8> BakedBytes;
    UPROPERTY() FString BuildKey;
    UPROPERTY() FString ProfilePath;
    UPROPERTY() uint64 Revision = 0;
    UPROPERTY() bool bCurrent = false;
    virtual void PostRegisterAllComponents() override;
    virtual void PostUnregisterAllComponents() override;
    virtual void Destroyed() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
#if WITH_EDITOR
    virtual bool IsListedInSceneOutliner() const override { return false; }
    virtual void PostEditUndo() override;
#endif
};
