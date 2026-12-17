#include "FlowNavigationGoalEditorTools.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationViewportMenu.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "Engine/World.h"
#include "IDetailCustomization.h"
#include "IPlacementModeModule.h"
#include "Modules/ModuleManager.h"
#include "PropertyEditorModule.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "FlowNavigationGoalEditorTools"

namespace UE::FlowNavigation
{
namespace
{
bool CanGenerate(const AFlowNavigationGoal* Goal)
{
    if (!IsValid(Goal) || Goal->IsTemplate() || Goal->IsActorBeingDestroyed() || Goal->IsEditingGoal()
        || UE::GetIsEditorLoadingPackage()) return false;
    const UWorld* World = Goal->GetWorld();
    return World && World->IsInitialized() && (World->WorldType == EWorldType::Editor
        || World->WorldType == EWorldType::PIE || World->WorldType == EWorldType::Game);
}

class FGoalDetails final : public IDetailCustomization
{
public:
    static TSharedRef<IDetailCustomization> MakeInstance() { return MakeShared<FGoalDetails>(); }
    virtual void CustomizeDetails(IDetailLayoutBuilder& Builder) override
    {
        IDetailCategoryBuilder& Category = Builder.EditCategory(TEXT("Flow Navigation"));
        Category.InitiallyCollapsed(false);
        TArray<TWeakObjectPtr<UObject>> Objects;
        Builder.GetObjectsBeingCustomized(Objects);
        Category.AddCustomRow(LOCTEXT("Actions", "Generate Cancel")).WholeRowContent()
        [
            SNew(SHorizontalBox)
            + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0)
            [
                SNew(SButton).Text(LOCTEXT("Generate", "Generate"))
                .ToolTipText(LOCTEXT("GenerateTip", "Generate a field using the ready bounds containing this goal."))
                .IsEnabled_Lambda([Objects]
                { for (const auto& Object : Objects) if (CanGenerate(Cast<AFlowNavigationGoal>(Object.Get()))) return true; return false; })
                .OnClicked_Lambda([Objects]
                { for (const auto& Object : Objects) if (auto* Goal = Cast<AFlowNavigationGoal>(Object.Get()); CanGenerate(Goal)) Goal->GenerateField(); return FReply::Handled(); })
            ]
            + SHorizontalBox::Slot().AutoWidth()
            [
                SNew(SButton).Text(LOCTEXT("Cancel", "Cancel"))
                .ToolTipText(LOCTEXT("CancelTip", "Cancel this goal's request until Generate or a completed goal edit."))
                .IsEnabled_Lambda([Objects]
                { for (const auto& Object : Objects) if (const auto* Goal = Cast<AFlowNavigationGoal>(Object.Get()); CanGenerate(Goal) && !Goal->IsRequestSuppressed()) return true; return false; })
                .OnClicked_Lambda([Objects]
                { for (const auto& Object : Objects) if (auto* Goal = Cast<AFlowNavigationGoal>(Object.Get()); CanGenerate(Goal)) Goal->CancelField(); return FReply::Handled(); })
            ]
        ];
        if (Objects.Num() == 1)
        {
            const TWeakObjectPtr<AFlowNavigationGoal> Goal(Cast<AFlowNavigationGoal>(Objects[0].Get()));
            const auto PreviewButton = [Goal](EFlowNavigationDebugMode Mode, FText ShowText, FText HideText, FText Tooltip)
            {
                return SNew(SButton)
                    .Text_Lambda([Goal, Mode, ShowText, HideText] { return IsGoalPreviewVisible(Goal.Get(), Mode) ? HideText : ShowText; })
                    .ToolTipText(Tooltip)
                    .IsEnabled_Lambda([Goal] { return CanPreviewGoal(Goal.Get()); })
                    .OnClicked_Lambda([Goal, Mode] { ToggleGoalPreview(Goal.Get(), Mode); return FReply::Handled(); });
            };
            Category.AddCustomRow(LOCTEXT("PreviewSearch", "Preview Goal Heatmap Directions")).WholeRowContent()
            [
                SNew(SHorizontalBox)
                + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0)
                [ PreviewButton(EFlowNavigationDebugMode::Integration, LOCTEXT("ShowHeatmap", "Show Heatmap"),
                    LOCTEXT("HideHeatmap", "Hide Heatmap"), LOCTEXT("PreviewTip", "Toggle the travel-time heatmap in the active level viewport. Warm colours are closer to this goal.")) ]
                + SHorizontalBox::Slot().AutoWidth()
                [ PreviewButton(EFlowNavigationDebugMode::Directions, LOCTEXT("ShowDirections", "Show Directions"),
                    LOCTEXT("HideDirections", "Hide Directions"), LOCTEXT("PreviewDirectionsTip", "Show the field directions toward this goal before local avoidance. The Arrows layer is available in the viewport Show menu under Flow Navigation.")) ]
            ];
        }
        Category.AddCustomRow(LOCTEXT("Status", "Status")).WholeRowContent()
        [
            SNew(STextBlock).AutoWrapText(true).Text_Lambda([Objects]
            {
                for (const auto& Object : Objects)
                    if (const auto* Goal = Cast<AFlowNavigationGoal>(Object.Get())) return FText::FromString(Goal->GetRequestStatus());
                return FText::GetEmpty();
            })
        ];
        Builder.SortCategories([](const TMap<FName, IDetailCategoryBuilder*>& Categories)
        { if (auto* const* CategoryPtr = Categories.Find(TEXT("Flow Navigation"))) (*CategoryPtr)->SetSortOrder(-1); });
    }
};

TOptional<FPlacementModeID> GoalPlacement;
bool bRegistered = false;
}

void RegisterGoalEditorTools()
{
    if (bRegistered) return;
    auto& PropertyEditor = FModuleManager::LoadModuleChecked<FPropertyEditorModule>(TEXT("PropertyEditor"));
    PropertyEditor.RegisterCustomClassLayout(AFlowNavigationGoal::StaticClass()->GetFName(),
        FOnGetDetailCustomizationInstance::CreateStatic(&FGoalDetails::MakeInstance));
    PropertyEditor.NotifyCustomizationModuleChanged();
    if (!IsRunningCommandlet())
        GoalPlacement = IPlacementModeModule::Get().RegisterPlaceableItem(FBuiltInPlacementCategories::Basic(),
            MakeShared<FPlaceableItem>(static_cast<UActorFactory*>(nullptr), FAssetData(AFlowNavigationGoal::StaticClass())));
    bRegistered = true;
}

void UnregisterGoalEditorTools()
{
    if (!bRegistered) return;
    if (GoalPlacement.IsSet() && FModuleManager::Get().IsModuleLoaded(TEXT("PlacementMode")))
        IPlacementModeModule::Get().UnregisterPlaceableItem(*GoalPlacement);
    GoalPlacement.Reset();
    if (auto* PropertyEditor = FModuleManager::GetModulePtr<FPropertyEditorModule>(TEXT("PropertyEditor")))
    {
        PropertyEditor->UnregisterCustomClassLayout(AFlowNavigationGoal::StaticClass()->GetFName());
        PropertyEditor->NotifyCustomizationModuleChanged();
    }
    bRegistered = false;
}
}

#undef LOCTEXT_NAMESPACE
