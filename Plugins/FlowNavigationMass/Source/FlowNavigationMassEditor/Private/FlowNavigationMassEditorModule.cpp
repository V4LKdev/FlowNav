#include "Components/BoxComponent.h"
#include "Debug/DebugDrawService.h"
#include "FlowFormationViewport.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "Engine/World.h"
#include "FlowNavigationMassGroup.h"
#include "FlowNavigationMassFragments.h"
#include "MassEntitySubsystem.h"
#include "IDetailCustomization.h"
#include "IDetailPropertyRow.h"
#include "Modules/ModuleManager.h"
#include "PropertyEditorModule.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "FlowNavigationMassEditor"

namespace
{
// Owned by one Details row. Evaluating its text is the only source of reads.
struct FGroupRouteStatus
{
    double NextReadTime = 0.;
    FText CachedStatus;

    FText Get(const AFlowNavigationMassGroup& Group)
    {
        const auto Entities = Group.GetEntities();
        const UWorld* World = Group.GetWorld();
        if (Entities.IsEmpty() || !World || World->bIsTearingDown || Group.IsActorBeingDestroyed())
            return FText::FromString(Group.GetStatus());

        const double Now = FPlatformTime::Seconds();
        if (Now < NextReadTime) return CachedStatus;
        NextReadTime = Now + .5;
        CachedStatus = FText::FromString(Group.GetStatus());

        const auto* Subsystem = World->GetSubsystem<UMassEntitySubsystem>();
        if (!Subsystem) return CachedStatus;
        const FMassEntityManager& Manager = Subsystem->GetEntityManager();
        if (Manager.IsProcessing()) return CachedStatus;

        int32 BlockedCount = 0;
        int32 Parked = 0;
        int32 Active = 0;
        for (const FMassEntityHandle Entity : Entities)
        {
            if (!Manager.IsEntityActive(Entity)) continue;
            ++Active;
            const auto* State = Manager.GetFragmentDataPtr<FFlowNavigationMassMovementFragment>(Entity);
            if (State && State->bFormationParked) ++Parked;
            if (State && (State->Status == EFlowNavigationSampleStatus::Blocked
                || State->Status == EFlowNavigationSampleStatus::Unreachable))
                ++BlockedCount;
        }
        if (Active == 0) return CachedStatus = LOCTEXT("NoActiveUnits", "No active units.");
        const auto* Order = Group.GetFormationOrder();
        if (Order)
        {
            EFlowFormationLanding Landing;
            FVector Center;
            const auto* Registry = World->GetSubsystem<UFlowFormationSubsystem>();
            if (Order->bStopped) return CachedStatus = LOCTEXT("FormationStopped", "Formation stopped");
            FFlowFormationTravelInfo Travel;
            if (Registry && Registry->GetFormationTravel(Order->Handle, Travel))
            {
                if (Travel.State == EFlowFormationTravel::Yielding)
                    return CachedStatus = LOCTEXT("FormationYielding", "Making room.");
                if (Travel.State == EFlowFormationTravel::TakingAlternateRoute)
                    return CachedStatus = LOCTEXT("FormationAlternate", "Taking an alternate route.");
                if (Travel.State == EFlowFormationTravel::WaitingForTraffic)
                    return CachedStatus = LOCTEXT("FormationWaiting", "Waiting for traffic.");
                if (Travel.State == EFlowFormationTravel::InPassage)
                    return CachedStatus = FText::Format(LOCTEXT("FormationFiles", "Taking the passage in {0} {0}|plural(one=file,other=files)."), Travel.Files);
                if (Travel.State == EFlowFormationTravel::Reforming)
                    return CachedStatus = LOCTEXT("FormationReforming", "Returning to formation.");
            }
            if (Registry && Registry->GetFormationLanding(Order->Handle, Landing, Center))
            {
                if (Landing == EFlowFormationLanding::InsufficientSpace)
                    return CachedStatus = LOCTEXT("FootprintTooLarge", "The formation needs more space at this destination.");
                if (Parked || Landing == EFlowFormationLanding::Adjusted)
                    CachedStatus = FText::Format(LOCTEXT("FormationParked", "{0} of {1} in position"), Parked, Active);
                if (Landing == EFlowFormationLanding::Adjusted)
                    CachedStatus = FText::Format(LOCTEXT("FormationAdjusted", "{0}. Destination shifted to fit."), CachedStatus);
            }
        }
        if (BlockedCount)
            CachedStatus = FText::Format(LOCTEXT("BlockedRoute", "{0}\n{1} {1}|plural(one=agent has,other=agents have) blocked or unreachable terrain. Check the goal heatmap and applied exclusions."),
                CachedStatus, BlockedCount);
        return CachedStatus;
    }
};

class FGroupDetails final : public IDetailCustomization
{
public:
    static TSharedRef<IDetailCustomization> MakeInstance() { return MakeShared<FGroupDetails>(); }

    void CustomizeDetails(IDetailLayoutBuilder& Builder) override
    {
        TArray<TWeakObjectPtr<UObject>> Objects;
        Builder.GetObjectsBeingCustomized(Objects);
        auto& Category = Builder.EditCategory(TEXT("Flow Navigation"));
        Builder.SortCategories([](const TMap<FName, IDetailCategoryBuilder*>& Categories)
        {
            if (auto* const* Navigation = Categories.Find(TEXT("Flow Navigation"))) (*Navigation)->SetSortOrder(-1);
        });
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, Goal)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, EntityConfig)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, Count)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, FormationShape)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, FormationFrontage)), EPropertyLocation::Advanced);
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, SpacingCm)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, TrafficGroup)), EPropertyLocation::Advanced);
        TArray<UObject*> Boxes;
        for (const auto& Object : Objects)
            if (const auto* Group = Cast<AFlowNavigationMassGroup>(Object.Get()); Group && !Group->IsTemplate() && Group->GetSpawnBounds())
                Boxes.Add(Group->GetSpawnBounds());
        if (Boxes.Num() && Boxes.Num() == Objects.Num())
            if (auto* Row = Category.AddExternalObjectProperty(Boxes, TEXT("BoxExtent")))
                Row->DisplayName(LOCTEXT("SpawnExtent", "Spawn Half Extent"))
                    .ToolTip(LOCTEXT("SpawnExtentTip", "Distance from the group centre to each side of its spawn box before actor scaling. Include walkable ground for all requested agents."));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, SpeedCmPerSecond)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, bUseOrcaAvoidance)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, FacingTurnRate)), EPropertyLocation::Advanced);
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, OrcaArrivalRadiusCm)), EPropertyLocation::Advanced);
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationMassGroup, MeshScale)), EPropertyLocation::Advanced);
        Builder.HideProperty(TEXT("SpawnBounds"));
        Builder.HideProperty(TEXT("Status"));
        if (Objects.Num() != 1) return;
        const TWeakObjectPtr<AFlowNavigationMassGroup> Group(Cast<AFlowNavigationMassGroup>(Objects[0].Get()));
        Category.AddCustomRow(LOCTEXT("Status", "Spawn Status")).WholeRowContent()
        [ SNew(STextBlock).AutoWrapText(true)
            .Visibility_Lambda([Group]
            {
                return Group.IsValid() && !Group->IsTemplate() && Group->GetWorld()
                    ? EVisibility::Visible : EVisibility::Collapsed;
            })
            .Text_Lambda([Group, RouteStatus = MakeShared<FGroupRouteStatus>()]
            {
                if (!Group.IsValid()) return FText::GetEmpty();
                if (Group->GetWorld() && Group->GetWorld()->IsGameWorld()) return RouteStatus->Get(*Group);
                if (!Group->Goal) return LOCTEXT("NeedsGoal", "Choose the goal this group should move toward.");
                if (Group->EntityConfig.IsNull()) return LOCTEXT("NeedsConfig", "Assign a Mass Entity Config with the Flow Navigation Mass trait.");
                return LOCTEXT("PreviewSpawn", "To check spawning, start Simulate and select this group in the Play In Editor Outliner.");
            }) ];
    }
};
}

class FFlowNavigationMassEditorModule final : public IModuleInterface
{
    FDelegateHandle DrawHandle;
public:
    virtual void StartupModule() override
    {
        auto& Properties = FModuleManager::LoadModuleChecked<FPropertyEditorModule>("PropertyEditor");
        Properties.RegisterCustomClassLayout(AFlowNavigationMassGroup::StaticClass()->GetFName(),
            FOnGetDetailCustomizationInstance::CreateStatic(&FGroupDetails::MakeInstance));
        Properties.NotifyCustomizationModuleChanged();
        DrawHandle = UDebugDrawService::Register(TEXT("FlowNavigationFormation"),
            FDebugDrawDelegate::CreateStatic(&DrawFlowFormationViewport));
    }
    virtual void ShutdownModule() override
    {
        UDebugDrawService::Unregister(DrawHandle);
        if (auto* Properties = FModuleManager::GetModulePtr<FPropertyEditorModule>("PropertyEditor"))
        {
            Properties->UnregisterCustomClassLayout(AFlowNavigationMassGroup::StaticClass()->GetFName());
            Properties->NotifyCustomizationModuleChanged();
        }
    }
};

IMPLEMENT_MODULE(FFlowNavigationMassEditorModule, FlowNavigationMassEditor)
#undef LOCTEXT_NAMESPACE
