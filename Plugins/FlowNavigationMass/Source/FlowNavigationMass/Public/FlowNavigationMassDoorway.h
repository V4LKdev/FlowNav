#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Mass/EntityHandle.h"
#include "FlowNavigationMassDoorway.generated.h"

namespace UE::FlowNavigation::Mass { class FOrcaFrame; }
namespace UE::FlowNavigation::Crowd { struct FOrcaAgent; }

/** Optional right-of-way for an authored doorway shared by dense ORCA groups. Local +X points through the door. */
UCLASS(BlueprintType)
class FLOWNAVIGATIONMASS_API AFlowNavigationMassDoorway : public AActor
{
    GENERATED_BODY()

public:
    AFlowNavigationMassDoorway();

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Doorway")
    bool bYieldingEnabled = true;

    /** Centre-based extent along the travel axis. Include the wall thickness and agent radius. */
    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1", Units="cm"))
    double ClearanceHalfLength = 220;

    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1", Units="cm"))
    double ClearanceHalfWidth = 180;

    /** Keep the exit approach open by clearing queued agents to the side. */
    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1", Units="cm"))
    double ApproachLength = 1000;

    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1", Units="cm"))
    double ApproachHalfWidth = 550;

    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1", Units="cm"))
    double WaitingOffset = 850;

    UPROPERTY(EditAnywhere, Category="Doorway", meta=(ClampMin="1"))
    int32 MaxAgentsPerTurn = 64;

    struct FStatus
    {
        int32 EntrySide = 0;
        int32 WaitingNegative = 0;
        int32 WaitingPositive = 0;
        int32 Admitted = 0;
        int32 Occupied = 0;
        bool bDraining = false;
        bool bConflictingBakes = false;
    };

    const FStatus& GetTrafficStatus() const { return Status; }
    void ResetTraffic();
    bool IsInClearance(const FVector& Position) const;
    void DrawTrafficDebug() const;

private:
    friend class UE::FlowNavigation::Mass::FOrcaFrame;
    void PrepareTraffic(TArrayView<UE::FlowNavigation::Crowd::FOrcaAgent*> Agents, double Delta);

    struct FAdmission
    {
        int32 EntrySide = 0;
        bool bCommitted = false;
    };

    TMap<uint64, FAdmission> Admissions;
    FStatus Status;
    int32 LastTurn = 0;
};
