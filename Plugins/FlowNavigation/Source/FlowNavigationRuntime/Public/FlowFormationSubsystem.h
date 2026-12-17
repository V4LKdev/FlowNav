#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowFormationSubsystem.generated.h"

class AFlowNavigationGoal;
namespace UE::FlowNavigation::Chunked { class FAccountedOwner; }
class UFlowFormationSubsystem;
struct FFlowNavigationChunkReadContext;
class FFlowNavigationFieldSnapshot;

UENUM(BlueprintType)
enum class EFlowFormationLanding : uint8
{
    AwaitingTerrain, Fits, Adjusted, InsufficientSpace
};
class FFlowFormationActorScene;
class UFlowNavigationFollowerComponent;

UENUM(BlueprintType)
enum class EFlowFormationShape : uint8
{
    Loose, Block, Line, Column, Wedge
};

USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowFormationPreviewSlot
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FVector Position = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") EFlowNavigationSampleStatus GroundStatus = EFlowNavigationSampleStatus::Unavailable;
};

UENUM(BlueprintType)
enum class EFlowFormationTravel : uint8
{
    WaitingForRoute, Marching, WaitingForTraffic, InPassage, Reforming, TakingPositions, Holding, Stopped,
    Yielding, TakingAlternateRoute UMETA(DisplayName="Taking alternate route")
};

/** Latest observation from the movement adapters. Passage bounds are in world XY. */
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowFormationTravelInfo
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") EFlowFormationTravel State = EFlowFormationTravel::WaitingForRoute;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") int32 Files = 0;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") bool bHasPassage = false;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FVector2D PassageLeft = FVector2D::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Flow Navigation") FVector2D PassageRight = FVector2D::ZeroVector;
};

/** A world-local squad identity. Destroyed handles are never reused. */
USTRUCT(BlueprintType)
struct FLOWNAVIGATIONRUNTIME_API FFlowFormationHandle
{
    GENERATED_BODY()
    UPROPERTY() FGuid Id;
    bool IsValid() const { return Id.IsValid(); }
    friend bool operator==(const FFlowFormationHandle&, const FFlowFormationHandle&) = default;
    friend uint32 GetTypeHash(const FFlowFormationHandle& H) { return GetTypeHash(H.Id); }
};

/** Game-thread order shared by all enrolled movement adapters. Facing zero follows the route. */
struct FLOWNAVIGATIONRUNTIME_API FFlowFormationOrder
{
    FFlowFormationHandle Handle;
    int64 Revision = 1;
    EFlowFormationShape Shape = EFlowFormationShape::Block;
    int32 Frontage = 0;
    float SpacingCm = 100;
    int32 TrafficGroup = 0;
    FVector2D Facing = FVector2D::ZeroVector;
    bool bStopped = false;

    FFlowNavigationRequestHandle GetRequest() const;
    TSharedPtr<UE::FlowNavigation::Chunked::FAccountedOwner> ReserveTrafficRoute(uint64 Bytes) const;
    FVector GetDestination() const;
    AFlowNavigationGoal* GetSourceGoal() const;
    void ObserveOccupiedTile(FFlowNavigationTileCoord Tile, FVector Position) const;
    void ObserveFootprint(FVector2D Center, double HalfWidth) const;
    void ObserveTravel(const FFlowFormationTravelInfo& Info) const;
    EFlowFormationLanding FitLanding(FVector2D Heading, TConstArrayView<FVector2D> Offsets, double BodyRadius,
        const FFlowNavigationChunkReadContext* Chunk, const FFlowNavigationFieldSnapshot* Dense, FVector2D& OutCenter,
        bool bApproaching = true) const;

private:
    friend class UFlowFormationSubsystem;
    TWeakObjectPtr<UFlowFormationSubsystem> Registry;
    TWeakObjectPtr<AFlowNavigationGoal> SharedGoal;
    FFlowNavigationRequestHandle OwnedRequest;
    FVector Destination = FVector::ZeroVector;
    bool bApplyingOrder = false;
    mutable TMap<FFlowNavigationTileCoord,FVector> OccupiedPositions;
    mutable uint64 OccupancyFrame = 0;
    mutable FVector2D ObservedCenter = FVector2D::ZeroVector;
    mutable double ObservedHalfWidth = 0.;
    mutable FFlowFormationTravelInfo Travel;
    mutable int64 TravelRevision = 0;
    mutable FVector TravelDestination = FVector::ZeroVector;
};

/** Owns command identities and independent requests. Movement adapters own physical bodies. */
UCLASS(BlueprintType, meta=(DisplayName="Flow Formation Subsystem"))
class FLOWNAVIGATIONRUNTIME_API UFlowFormationSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()
public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;

    /** Initially follows SharedGoal. An explicit Move Formation Order gives this squad its own destination. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation", meta=(CPP_Default_Shape="Block", CPP_Default_SpacingCm="100.0", AdvancedDisplay="Frontage,SpacingCm,TrafficGroup"))
    FFlowFormationHandle CreateFormation(AFlowNavigationGoal* SharedGoal, EFlowFormationShape Shape,
        int32 Frontage, float SpacingCm, FString& Error, int32 TrafficGroup = 0);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool MoveFormationOrder(FFlowFormationHandle Handle, FVector Destination, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation", meta=(CPP_Default_Shape="Block", CPP_Default_SpacingCm="100.0", AdvancedDisplay="Frontage,SpacingCm,Facing"))
    bool SetFormationLayout(FFlowFormationHandle Handle, EFlowFormationShape Shape, int32 Frontage,
        float SpacingCm, FVector2D Facing, FString& Error);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool StopFormationOrder(FFlowFormationHandle Handle);
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation")
    bool ReleaseFormation(FFlowFormationHandle Handle);
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    bool IsFormationValid(FFlowFormationHandle Handle) const { return Find(Handle) != nullptr; }
    /** Returns the accepted center of this formation's destination footprint once terrain is available. */
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    bool GetFormationLanding(FFlowFormationHandle Handle, EFlowFormationLanding& Status, FVector& Center) const;
    UFUNCTION(BlueprintPure, Category="Flow Navigation|Formation")
    bool GetFormationTravel(FFlowFormationHandle Handle, FFlowFormationTravelInfo& Travel) const;
    /** Project ideal slots onto already available terrain. Works in editor and play without spawning bodies, claiming slots or starting a field. */
    UFUNCTION(BlueprintCallable, Category="Flow Navigation|Formation", meta=(CPP_Default_Shape="Block", CPP_Default_SpacingCm="100.0", AdvancedDisplay="Frontage,SpacingCm"))
    bool PreviewFormation(AFlowNavigationGoal* Goal, FVector Center, FVector2D Facing, int32 Count, EFlowFormationShape Shape,
        int32 Frontage, float SpacingCm, TArray<FFlowFormationPreviewSlot>& Slots) const;
    bool BuildFormationPreview(AFlowNavigationGoal* Goal, FVector Center, FVector2D Facing, int32 Count, EFlowFormationShape Shape,
        int32 Frontage, float SpacingCm, int32 MaxSamples, TArray<FFlowFormationPreviewSlot>& Slots) const;
    const FFlowFormationOrder* Find(FFlowFormationHandle Handle) const;
    TSharedPtr<const FFlowFormationOrder> Pin(FFlowFormationHandle Handle) const;
    FFlowFormationActorScene* GetActorScene() const { return ActorScene.Get(); }

    // Standalone Actors join the physical solve only while their terrain domain has enrolled formations.
    bool HasFormationTraffic(FFlowNavigationRequestHandle Request);
    bool RegisterLooseTraffic(UFlowNavigationFollowerComponent& Follower);

    // Actor-created formations live until their last bound adapter leaves.
    void SetReleaseOnLastMember(FFlowFormationHandle Handle);
    bool Attach(FFlowFormationHandle Handle, UObject* Member, FSimpleDelegate Released = {});
    void Detach(FFlowFormationHandle Handle, UObject* Member);

private:
    friend struct FFlowFormationOrder;
    struct FLanding
    {
        FFlowNavigationRequestHandle Request;
        FGuid Domain;
        FVector Requested = FVector::ZeroVector;
        FVector2D Center = FVector2D::ZeroVector;
        FVector2D Facing = FVector2D::ZeroVector;
        FBox2D Bounds = FBox2D(ForceInit);
        TArray<FVector2D> CentersByX;
        double Radius = 0.;
        int32 Count = 0;
        int64 Revision = 0;
        uint64 Publication = 0, Neighbors = 0;
        EFlowFormationLanding Status = EFlowFormationLanding::AwaitingTerrain;
        bool IsReserved() const { return CentersByX.Num() > 0; }
        bool bSearchRegion = false;
    };
    void ClearLanding(FFlowFormationHandle Handle);
    uint64 NextLandingConsumer = uint64(1) << 32;
    uint64 LandingChanges = 1;
    struct FEntry
    {
        TSharedRef<FFlowFormationOrder> Order = MakeShared<FFlowFormationOrder>();
        TMap<TWeakObjectPtr<UObject>, FSimpleDelegate> Members;
        bool bReleaseOnLastMember = false;
        uint64 LandingConsumer = 0;
        FLanding Landing;
    };
    TMap<FGuid,FEntry> Entries;
    TSet<FGuid> TrafficDomains;
    uint64 TrafficDomainFrame = MAX_uint64;
    TSharedPtr<FFlowFormationActorScene> ActorScene;
};
