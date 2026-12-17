#include "FlowNavigationViewportMenu.h"

#include "FlowNavigationDebug.h"
#include "FlowNavigationDebugWorldSubsystem.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationFollowerComponent.h"
#include "Debug/DebugDrawService.h"
#include "Engine/Canvas.h"
#include "SceneInterface.h"
#include "SceneView.h"
#include "FlowNavigationInfluence.h"
#include "Components/BoxComponent.h"
#include "Editor.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/Selection.h"
#include "Engine/World.h"
#include "Framework/Commands/UIAction.h"
#include "LevelEditorMenuContext.h"
#include "SLevelViewport.h"
#include "LevelEditorViewport.h"
#include "ToolMenus.h"

#define LOCTEXT_NAMESPACE "FlowNavigationViewportMenu"

namespace UE::FlowNavigation
{
namespace
{
const FName MenuOwner(TEXT("FlowNavigationViewportMenu"));
FDelegateHandle StartupHandle;
FDelegateHandle ActorSlotsHandle;
FDelegateHandle SelectionHandle;
FDelegateHandle SelectNoneHandle, StampMoving, StampMoved, StampProperty, StampUndo;
bool bStarted = false;
FDelegateHandle ViewportsChangedHandle, MapOpenedHandle, MapChangedHandle, PIEStartedHandle, PIEEndedHandle, PIESwitchedHandle, ViewportCreatedHandle;
TMap<TWeakObjectPtr<UGameViewportClient>, FDelegateHandle> GameDrawHandles;

void DrawActorSlots(UCanvas* Canvas, APlayerController*)
{
    if (!GEditor || !Canvas || !Canvas->SceneView || !Canvas->SceneView->Family) return;
    const auto& Family = *Canvas->SceneView->Family;
    if (!Family.Scene || !IsShown(Family.EngineShowFlags)) return;
    const UWorld* World = Family.Scene->GetWorld();
    if (!World || !World->IsGameWorld() || World->bIsTearingDown) return;
    const auto Selected = GEditor->GetSelectedActors();
    if (!Selected) return;
    TSet<FFlowFormationHandle> Marked;
    const auto* Formations = World->GetSubsystem<UFlowFormationSubsystem>();
    for (FSelectionIterator It(*Selected); It; ++It)
    {
        AActor* Owner = Cast<AActor>(*It);
        if (Owner && Owner->GetWorld() != World) Owner = EditorUtilities::GetSimWorldCounterpartActor(Owner);
        if (!IsValid(Owner) || Owner->GetWorld() != World) continue;
        const auto* Follower = Owner->FindComponentByClass<UFlowNavigationFollowerComponent>();
        FVector Slot;
        int32 Rank;
        if (!Follower) continue;
        const auto Formation = Follower->GetFormationHandle();
        if (Formations && Formation.IsValid() && !Marked.Contains(Formation))
        {
            Marked.Add(Formation);
            DrawFormationOrderMarker(*Canvas, *Formations, Formation, Owner->GetActorLocation());
        }
        if (!Follower->GetFormationSlot(Slot, Rank)) continue;
        const FVector P = Canvas->Project(Owner->GetActorLocation()), Q = Canvas->Project(Slot);
        if (P.Z <= 0. || Q.Z <= 0.) continue;
        const FVector2D Target(Q);
        Canvas->K2_DrawLine(FVector2D(P), Target, 1.f, FLinearColor(.24f,.61f,.93f));
        Canvas->K2_DrawLine(Target - FVector2D(3,0), Target + FVector2D(3,0), 1.5f, FLinearColor(.22f,1.f,.62f));
        Canvas->K2_DrawLine(Target - FVector2D(0,3), Target + FVector2D(0,3), 1.5f, FLinearColor(.22f,1.f,.62f));
    }
}

void RefreshInspectionInterest()
{
    if (!GEditor || !GEngine) return;
    struct FInterest { bool Overlay = false; bool LargeWorld = false; };
    TMap<UWorld*, FInterest> Interests;
    auto Observe = [&Interests](UWorld* World, const FEngineShowFlags& Flags)
    {
        if (!World || World->bIsTearingDown) return;
        auto& Interest = Interests.FindOrAdd(World);
        Interest.Overlay |= IsShown(Flags);
        Interest.LargeWorld |= IsShown(Flags) && AreRoutesShown(Flags);
    };
    for (const auto* Client : GEditor->GetLevelViewportClients())
        if (Client) Observe(Client->GetWorld(), Client->EngineShowFlags);
    for (const auto& Context : GEngine->GetWorldContexts())
        if (Context.World() && Context.World()->WorldType == EWorldType::PIE && Context.GameViewport)
            Observe(Context.World(), Context.GameViewport->EngineShowFlags);
    for (const auto& Context : GEngine->GetWorldContexts())
        if (UWorld* World = Context.World(); World && !World->bIsTearingDown
            && (World->WorldType == EWorldType::Editor || World->WorldType == EWorldType::PIE))
            if (auto* Debug = World->GetSubsystem<UFlowNavigationDebugWorldSubsystem>())
            {
                const auto Interest = Interests.FindRef(World);
                Debug->SetInspectionInterest(Interest.Overlay, Interest.LargeWorld);
            }
}

void BindGameViewports()
{
    if (!GEngine) return;
    for (auto It = GameDrawHandles.CreateIterator(); It; ++It)
        if (!It.Key().IsValid()) It.RemoveCurrent();
    for (const auto& Context : GEngine->GetWorldContexts())
        if (UGameViewportClient* Client = Context.GameViewport; Client && !GameDrawHandles.Contains(Client))
            // Observes visibility only. SetInspectionInterest does no work
            // unless aggregate interest changes. Packets use request events.
            GameDrawHandles.Add(Client, Client->OnBeginDraw().AddStatic(&RefreshInspectionInterest));
}

void RefreshSelectedGoal();

void OnPIEStarted(bool)
{
    BindGameViewports();
    // Preserve the active editor inspection mode in the new PIE viewport.
    if (GEditor && GEngine && GCurrentLevelEditingViewportClient)
        for (const auto& Context : GEngine->GetWorldContexts())
            if (Context.World() && Context.World()->WorldType == EWorldType::PIE && Context.GameViewport)
            {
                const auto& Source = GCurrentLevelEditingViewportClient->EngineShowFlags;
                auto& Target = Context.GameViewport->EngineShowFlags;
                SetShown(Target, IsShown(Source)); SetMode(Target, GetMode(Source));
                SetGridShown(Target, IsGridShown(Source)); SetArrowsShown(Target, AreArrowsShown(Source));
                SetTilesShown(Target, AreTilesShown(Source));
                SetRoutesShown(Target, AreRoutesShown(Source));
                SetFormationShown(Target, IsFormationShown(Source));
            }
    RefreshSelectedGoal();
    RefreshInspectionInterest();
}

void RefreshSelectedGoal()
{
    if (!GEditor || !GEngine) return;
    const USelection* Actors = GEditor->GetSelectedActors();
    auto* Stamp = Actors && Actors->Num() == 1 ? Cast<AFlowNavigationInfluence>(Actors->GetSelectedObject(0)) : nullptr;
    TMap<UWorld*, AFlowNavigationGoal*> Goals;
    TSet<UWorld*> Multiple;
    const auto AddGoal = [&](AFlowNavigationGoal* Goal)
    {
        if (!IsValid(Goal) || Goal->IsActorBeingDestroyed()) return;
        UWorld* World = Goal->GetWorld();
        if (AFlowNavigationGoal** Existing = Goals.Find(World))
        {
            if (*Existing != Goal) Multiple.Add(World);
        }
        else Goals.Add(World, Goal);
    };
    if (USelection* Selection = GEditor->GetSelectedActors())
        for (FSelectionIterator It(*Selection); It; ++It)
            if (auto* Goal = Cast<AFlowNavigationGoal>(*It); IsValid(Goal) && !Goal->IsActorBeingDestroyed())
            {
                AddGoal(Goal);
                if (Goal->GetWorld() && Goal->GetWorld()->WorldType == EWorldType::Editor && GEditor->PlayWorld)
                    AddGoal(Cast<AFlowNavigationGoal>(EditorUtilities::GetSimWorldCounterpartActor(Goal)));
            }
    for (const FWorldContext& Context : GEngine->GetWorldContexts())
        if (UWorld* World = Context.World(); World && !World->bIsTearingDown
            && (World->WorldType == EWorldType::Editor || World->WorldType == EWorldType::PIE || World->WorldType == EWorldType::Game))
            if (auto* Debug = World->GetSubsystem<UFlowNavigationDebugWorldSubsystem>())
            {
                Debug->SetSelectedGoal(Multiple.Contains(World) ? nullptr : Goals.FindRef(World));
                Debug->SetSelectedStamp(Stamp && Stamp->GetWorld() == World ? Stamp : nullptr);
            }
}

void RefreshEditedStamp(AActor* Actor)
{
    if (const auto* Stamp = Cast<AFlowNavigationInfluence>(Actor); Stamp && Stamp->IsSelected() && Stamp->GetWorld())
        if (auto* Debug = Stamp->GetWorld()->GetSubsystem<UFlowNavigationDebugWorldSubsystem>()) Debug->RefreshStampDraft();
}

void PopulateViewsMenu(UToolMenu* Menu)
{
    RefreshSelectedGoal();
    RefreshInspectionInterest();
    const TWeakPtr<SLevelViewport> Viewport = ULevelViewportContext::GetLevelViewport(Menu);
    Menu->FindOrAddSection(TEXT("FlowNavigationVisibility")).AddMenuEntry(
        TEXT("ShowFlowNavigation"), LOCTEXT("Show", "Show"),
        LOCTEXT("ShowTip", "Show or hide the flow navigation overlay in this viewport."), FSlateIcon(),
        FUIAction(
            FExecuteAction::CreateLambda([Viewport]
            {
                if (const TSharedPtr<SLevelViewport> Pinned = Viewport.Pin())
                {
                    FLevelEditorViewportClient& Client = Pinned->GetLevelViewportClient();
                    const bool bShow = !IsShown(Client.EngineShowFlags);
                    SetShown(Client.EngineShowFlags, bShow);
                    RefreshInspectionInterest();
                    Client.Invalidate();
                }
            }),
            FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
            FIsActionChecked::CreateLambda([Viewport]
            {
                const TSharedPtr<SLevelViewport> Pinned = Viewport.Pin();
                return Pinned && IsShown(Pinned->GetLevelViewportClient().EngineShowFlags);
            })),
        EUserInterfaceActionType::ToggleButton);
    FToolMenuSection& Modes = Menu->AddSection(TEXT("FlowNavigationModes"));
    auto AddMode = [&](FName Name, FText Label, EFlowNavigationDebugMode Mode, FText Tooltip = FText::GetEmpty())
    {
        Modes.AddMenuEntry(Name, Label, Tooltip, FSlateIcon(), FUIAction(
            FExecuteAction::CreateLambda([Viewport, Mode]
            {
                if (auto Pinned = Viewport.Pin())
                {
                    auto& Client = Pinned->GetLevelViewportClient();
                    SetMode(Client.EngineShowFlags, Mode);
                    if (Mode == EFlowNavigationDebugMode::Directions) SetArrowsShown(Client.EngineShowFlags, true);
                    SetShown(Client.EngineShowFlags, true);
                    RefreshInspectionInterest();
                    Client.Invalidate();
                }
            }), FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
            FIsActionChecked::CreateLambda([Viewport, Mode]
            { auto Pinned = Viewport.Pin(); return Pinned && IsShown(Pinned->GetLevelViewportClient().EngineShowFlags)
                    && GetMode(Pinned->GetLevelViewportClient().EngineShowFlags) == Mode; })),
            EUserInterfaceActionType::RadioButton);
    };
    AddMode(TEXT("FlowDomain"), LOCTEXT("Domain", "Domain"), EFlowNavigationDebugMode::Domain,
        LOCTEXT("DomainTip", "Inspect walkable terrain and blocked cells. Partitioned previews show resident tiles for the inspected goal."));
    AddMode(TEXT("FlowIntegration"), LOCTEXT("GoalHeatmap", "Goal Heatmap"), EFlowNavigationDebugMode::Integration,
        LOCTEXT("GoalHeatmapTip", "Show remaining travel time to the inspected goal. Warmer cells have shorter travel times. Compare colors within the same field."));
    AddMode(TEXT("FlowDirections"), LOCTEXT("Directions", "Directions"), EFlowNavigationDebugMode::Directions,
        LOCTEXT("DirectionsTip", "Inspect the shared field toward the goal. Arrows show intended travel before local avoidance."));
    FToolMenuSection& Layers = Menu->AddSection(TEXT("FlowNavigationLayers"));
    auto AddLayer = [&](FName Name, FText Label, FText Tooltip, bool bArrows)
    {
        Layers.AddMenuEntry(Name, Label, Tooltip, FSlateIcon(), FUIAction(
            FExecuteAction::CreateLambda([Viewport, bArrows]
            {
                if (auto Pinned = Viewport.Pin())
                {
                    auto& Client = Pinned->GetLevelViewportClient();
                    auto& Flags = Client.EngineShowFlags;
                    const bool bEnable = !IsLayerShown(Flags, bArrows ? EFlowNavigationDebugLayer::Arrows : EFlowNavigationDebugLayer::Grid);
                    if (bArrows)
                    {
                        if (bEnable) SetMode(Flags, EFlowNavigationDebugMode::Directions);
                        SetArrowsShown(Flags, bEnable);
                    }
                    else SetGridShown(Flags, bEnable);
                    if (bEnable) SetShown(Flags, true);
                    RefreshInspectionInterest();
                    Client.Invalidate();
                }
            }), FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
            FIsActionChecked::CreateLambda([Viewport, bArrows]
            { auto Pinned = Viewport.Pin(); return Pinned && IsLayerShown(Pinned->GetLevelViewportClient().EngineShowFlags,
                bArrows ? EFlowNavigationDebugLayer::Arrows : EFlowNavigationDebugLayer::Grid); })),
            EUserInterfaceActionType::ToggleButton);
    };
    AddLayer(TEXT("FlowGrid"), LOCTEXT("Grid", "Grid"), LOCTEXT("GridTip", "Draw the navigation cells over this viewport."), false);
    AddLayer(TEXT("FlowArrows"), LOCTEXT("Arrows", "Arrows"), LOCTEXT("ArrowsTip", "Show field arrows in Directions, or hide the arrows."), true);
    Layers.AddMenuEntry(TEXT("FlowTiles"), LOCTEXT("TileBorders", "Tile Borders"),
        LOCTEXT("TileBordersTip", "Draw the edges of inspected terrain tiles along the ground."),
        FSlateIcon(), FUIAction(
            FExecuteAction::CreateLambda([Viewport]
            {
                if (auto Pinned = Viewport.Pin())
                {
                    auto& Client = Pinned->GetLevelViewportClient();
                    const bool bEnabled = !IsLayerShown(Client.EngineShowFlags, EFlowNavigationDebugLayer::Tiles);
                    SetTilesShown(Client.EngineShowFlags, bEnabled);
                    if (bEnabled) SetShown(Client.EngineShowFlags, true);
                    RefreshInspectionInterest();
                    Client.Invalidate();
                }
            }), FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
            FIsActionChecked::CreateLambda([Viewport]
            { auto Pinned = Viewport.Pin(); return Pinned && IsLayerShown(Pinned->GetLevelViewportClient().EngineShowFlags, EFlowNavigationDebugLayer::Tiles); })),
        EUserInterfaceActionType::ToggleButton);
    Layers.AddMenuEntry(TEXT("FlowFormation"), LOCTEXT("Formation", "Formation"),
            LOCTEXT("FormationTip", "Inspect the selected squad’s slots and facing in this viewport."),
            FSlateIcon(), FUIAction(
                FExecuteAction::CreateLambda([Viewport]
                {
                    if (auto View = Viewport.Pin())
                    {
                        auto& Client = View->GetLevelViewportClient();
                        auto& Flags = Client.EngineShowFlags;
                        const bool bEnable = !IsShown(Flags) || !IsFormationShown(Flags);
                        SetFormationShown(Flags, bEnable);
                        if (bEnable) SetShown(Flags, true);
                        RefreshInspectionInterest();
                        Client.Invalidate();
                    }
                }), FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
                FIsActionChecked::CreateLambda([Viewport]
                {
                    auto View = Viewport.Pin();
                    return View && IsShown(View->GetLevelViewportClient().EngineShowFlags)
                        && IsFormationShown(View->GetLevelViewportClient().EngineShowFlags);
                })), EUserInterfaceActionType::ToggleButton);
    Layers.AddMenuEntry(TEXT("FlowRoutes"), LOCTEXT("Routes", "Route Diagnostics"),
        LOCTEXT("RoutesTip", "Inspect cached tile readiness, crossing windows and routing links."),
        FSlateIcon(), FUIAction(
            FExecuteAction::CreateLambda([Viewport]
            {
                if (auto Pinned = Viewport.Pin())
                {
                    auto& Client = Pinned->GetLevelViewportClient();
                    const bool bEnabled = !IsShown(Client.EngineShowFlags) || !AreRoutesShown(Client.EngineShowFlags);
                    SetRoutesShown(Client.EngineShowFlags, bEnabled);
                    if (bEnabled) SetShown(Client.EngineShowFlags, true);
                    RefreshInspectionInterest();
                    Client.Invalidate();
                }
            }), FCanExecuteAction::CreateLambda([Viewport] { return Viewport.IsValid(); }),
            FIsActionChecked::CreateLambda([Viewport]
            { auto Pinned = Viewport.Pin(); return Pinned && IsShown(Pinned->GetLevelViewportClient().EngineShowFlags)
                && AreRoutesShown(Pinned->GetLevelViewportClient().EngineShowFlags); })),
        EUserInterfaceActionType::ToggleButton);
}

void RegisterMenusWhenReady()
{
    if (!UToolMenus::IsToolMenuUIEnabled() || !UToolMenus::TryGet()) return;
    FToolMenuOwnerScoped Owner(MenuOwner);
    // UE 5.8's viewport toolbar inherits these level-specific menus. Both
    // entry points edit the same native flags on the invoking viewport.
    const auto AddInspectionMenu = [](FName Parent, FName Section) -> FToolMenuEntry&
    {
        return UToolMenus::Get()->ExtendMenu(Parent)->FindOrAddSection(Section).AddSubMenu(
            TEXT("FlowNavigationView"), LOCTEXT("View", "Flow Navigation"),
            LOCTEXT("ViewTip", "Inspect terrain, the selected goal's heatmap, directions and tile borders in this viewport."),
            FNewToolMenuDelegate::CreateStatic(&PopulateViewsMenu));
    };
    auto& ViewMode = AddInspectionMenu(TEXT("LevelEditor.LevelViewportToolbar.View"), TEXT("ViewMode"));
    ViewMode.InsertPosition = FToolMenuInsert(TEXT("UnlitMode"), EToolMenuInsertType::After);
    AddInspectionMenu(TEXT("LevelEditor.LevelViewportToolbar.Show"), TEXT("FlowNavigationVisibility"));
}
}

namespace
{
FEngineShowFlags* GetGoalViewportFlags(const AFlowNavigationGoal* Goal)
{
    if (!IsValid(Goal) || Goal->IsTemplate() || Goal->IsActorBeingDestroyed()) return nullptr;
    UWorld* World = Goal->GetWorld();
    if (!World || World->bIsTearingDown) return nullptr;
    if (GCurrentLevelEditingViewportClient && GCurrentLevelEditingViewportClient->GetWorld() == World)
        return &GCurrentLevelEditingViewportClient->EngineShowFlags;
    if (World->WorldType == EWorldType::PIE)
        if (auto* Game = World->GetGameViewport()) return &Game->EngineShowFlags;
    return nullptr;
}
}

bool CanPreviewGoal(const AFlowNavigationGoal* Goal)
{
    return GetGoalViewportFlags(Goal) != nullptr;
}

bool IsGoalPreviewVisible(const AFlowNavigationGoal* Goal, EFlowNavigationDebugMode Mode)
{
    const auto* Flags = GetGoalViewportFlags(Goal);
    if (!Flags || !IsShown(*Flags) || GetMode(*Flags) != Mode
        || (Mode == EFlowNavigationDebugMode::Directions && !AreArrowsShown(*Flags))) return false;
    const auto* Debug = Goal->GetWorld()->GetSubsystem<UFlowNavigationDebugWorldSubsystem>();
    return Debug && Debug->IsSelectedGoal(Goal);
}

void ToggleGoalPreview(AFlowNavigationGoal* Goal, EFlowNavigationDebugMode Mode)
{
    auto* Flags = GetGoalViewportFlags(Goal);
    if (!Flags) return;
    const bool Show = !IsGoalPreviewVisible(Goal, Mode);
    if (Show)
    {
        SetMode(*Flags, Mode);
        if (Mode == EFlowNavigationDebugMode::Directions) SetArrowsShown(*Flags, true);
        // A locked Details panel may display another goal than the Outliner selection.
        if (auto* Debug = Goal->GetWorld()->GetSubsystem<UFlowNavigationDebugWorldSubsystem>()) Debug->SetSelectedGoal(Goal);
    }
    SetShown(*Flags, Show);
    RefreshInspectionInterest();
    if (GCurrentLevelEditingViewportClient && &GCurrentLevelEditingViewportClient->EngineShowFlags == Flags)
        GCurrentLevelEditingViewportClient->Invalidate();
    else if (auto* Game = Goal->GetWorld()->GetGameViewport(); Game && Game->Viewport)
        Game->Viewport->Invalidate();
}

void RegisterViewportMenu()
{
    if (bStarted) return;
    bStarted = true;
    if (!IsRunningCommandlet())
    {
        SelectionHandle = USelection::SelectionChangedEvent.AddLambda([](UObject*) { RefreshSelectedGoal(); });
        SelectNoneHandle = USelection::SelectNoneEvent.AddStatic(&RefreshSelectedGoal);
        if (GEngine)
        {
            StampMoving = GEngine->OnActorMoving().AddStatic(&RefreshEditedStamp);
            StampMoved = GEngine->OnActorMoved().AddStatic(&RefreshEditedStamp);
        }
        StampProperty = FCoreUObjectDelegates::OnObjectPropertyChanged.AddLambda([](UObject* Object, FPropertyChangedEvent&)
        {
            if (auto* Box = Cast<UBoxComponent>(Object)) RefreshEditedStamp(Box->GetOwner());
            else if (auto* Stamp = Cast<AFlowNavigationInfluence>(Object)) RefreshEditedStamp(Stamp);
        });
        StampUndo = FEditorDelegates::PostUndoRedo.AddLambda([]
        {
            if (GEditor && GEditor->GetSelectedActors()->Num() == 1)
                RefreshEditedStamp(Cast<AActor>(GEditor->GetSelectedActors()->GetSelectedObject(0)));
        });
        if (GEditor) ViewportsChangedHandle = GEditor->OnLevelViewportClientListChanged().AddStatic(&RefreshInspectionInterest);
        MapOpenedHandle = FEditorDelegates::OnMapOpened.AddLambda([](const FString&, bool) { RefreshInspectionInterest(); });
        MapChangedHandle = FEditorDelegates::MapChange.AddLambda([](uint32) { RefreshInspectionInterest(); });
        PIEStartedHandle = FEditorDelegates::PostPIEStarted.AddStatic(&OnPIEStarted);
        PIEEndedHandle = FEditorDelegates::EndPIE.AddLambda([](bool) { RefreshInspectionInterest(); });
        PIESwitchedHandle = FEditorDelegates::OnSwitchBeginPIEAndSIE.AddLambda([](bool) { RefreshInspectionInterest(); });
        ViewportCreatedHandle = UGameViewportClient::OnViewportCreated().AddStatic(&BindGameViewports);
        BindGameViewports();
        RefreshInspectionInterest();
    }
    StartupHandle = UToolMenus::RegisterStartupCallback(
        FSimpleMulticastDelegate::FDelegate::CreateStatic(&RegisterMenusWhenReady));
    ActorSlotsHandle = UDebugDrawService::Register(TEXT("FlowNavigationFormation"), FDebugDrawDelegate::CreateStatic(&DrawActorSlots));
}

void UnregisterViewportMenu()
{
    if (!bStarted) return;
    UDebugDrawService::Unregister(ActorSlotsHandle);
    USelection::SelectionChangedEvent.Remove(SelectionHandle);
    USelection::SelectNoneEvent.Remove(SelectNoneHandle);
    if (GEngine)
    {
        GEngine->OnActorMoving().Remove(StampMoving);
        GEngine->OnActorMoved().Remove(StampMoved);
    }
    FCoreUObjectDelegates::OnObjectPropertyChanged.Remove(StampProperty);
    FEditorDelegates::PostUndoRedo.Remove(StampUndo);
    if (GEditor) GEditor->OnLevelViewportClientListChanged().Remove(ViewportsChangedHandle);
    FEditorDelegates::OnMapOpened.Remove(MapOpenedHandle);
    FEditorDelegates::MapChange.Remove(MapChangedHandle);
    FEditorDelegates::PostPIEStarted.Remove(PIEStartedHandle);
    FEditorDelegates::EndPIE.Remove(PIEEndedHandle);
    FEditorDelegates::OnSwitchBeginPIEAndSIE.Remove(PIESwitchedHandle);
    UGameViewportClient::OnViewportCreated().Remove(ViewportCreatedHandle);
    for (const auto& Pair : GameDrawHandles)
        if (auto* Client = Pair.Key.Get()) Client->OnBeginDraw().Remove(Pair.Value);
    GameDrawHandles.Reset();
    SelectionHandle.Reset();
    SelectNoneHandle.Reset();
    UToolMenus::UnRegisterStartupCallback(StartupHandle);
    StartupHandle.Reset();
    UToolMenus::UnregisterOwner(MenuOwner);
    bStarted = false;
}
}

#undef LOCTEXT_NAMESPACE
