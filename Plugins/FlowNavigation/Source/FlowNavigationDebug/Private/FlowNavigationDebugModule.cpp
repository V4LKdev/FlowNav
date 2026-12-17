#include "FlowNavigationDebug.h"

#include "Modules/ModuleManager.h"
#include "ShowFlags.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/Paths.h"
#include "ShaderCore.h"
#include "FlowNavigationTileDebug.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationDebugWorldSubsystem.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"

namespace
{
// Passive adapter belongs to Debug so Development games have the same layer.
// Runtime bounds the returned arrays before allocating the copy.
bool CopyResidentTileDiagnostics(const UWorld& World, FFlowNavigationTileDiagnosticsSnapshot& Out)
{
    const auto* Requests = World.GetSubsystem<UFlowNavigationRequestSubsystem>();
    if (!Requests) return false;
    const auto Source = Requests->GetChunkDiagnostics();
    Out.Revision = Source.Revision;
    Out.IntegrationMinSeconds = Source.IntegrationMinSeconds;
    Out.IntegrationMaxSeconds = Source.IntegrationMaxSeconds;
    Out.AccountedBytes = Source.AccountedBytes; Out.BudgetBytes = Source.BudgetBytes;
    Out.OmittedTiles = Source.OmittedTiles;
    Out.Tiles.Reserve(Source.Tiles.Num());
    for (const auto& In : Source.Tiles)
    {
        auto& Tile = Out.Tiles.AddDefaulted_GetRef();
        Tile.DomainGuid = In.DomainGuid; Tile.TileX = In.TileX; Tile.TileY = In.TileY;
        Tile.WorldBounds = In.WorldBounds; Tile.StageId = In.StageId;
        Tile.FieldPublication = In.FieldPublication; Tile.TerrainRevision = In.TerrainRevision;
        Tile.bTerrainResident = In.bTerrainResident; Tile.bFieldResident = In.bFieldResident;
        Tile.ObjectiveId = In.ObjectiveId; Tile.PolicyId = In.PolicyId; Tile.InfluenceId = In.InfluenceId;
        Tile.bInfluenceDirty = In.bInfluenceDirty; Tile.bWaitingForBudget = In.bWaitingForBudget;
        Tile.bHasPolicyNode = In.bHasPolicyNode; Tile.PolicyNode = In.PolicyNode;
        Tile.PolicyPotentialSeconds = In.PolicyPotentialSeconds; Tile.MergedAnchorCount = In.MergedAnchorCount;
        Tile.CertifiedExitWorldPositions = In.CertifiedExitWorldPositions;
        Tile.CrossingWindows = In.CrossingWindows; Tile.PolicyEdges = In.PolicyEdges;
        switch (In.State)
        {
        case EFlowNavigationRequestState::Ready: Tile.State = EFlowNavigationTileReadiness::Ready; break;
        case EFlowNavigationRequestState::Failed: Tile.State = EFlowNavigationTileReadiness::Failed; break;
        case EFlowNavigationRequestState::StaleDomain:
        case EFlowNavigationRequestState::StaleRequest: Tile.State = EFlowNavigationTileReadiness::Stale; break;
        default: Tile.State = In.bTerrainResident ? EFlowNavigationTileReadiness::Loading : EFlowNavigationTileReadiness::Waiting; break;
        }
    }
    return true;
}
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> ShowFlowNavigation(
    TEXT("FlowNavigation"), false, SFG_Hidden,
    NSLOCTEXT("FlowNavigationDebug", "ShowFlowNavigation", "Flow Navigation"));
// The native ToolMenu is the single UI for these per-viewport flags.
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Integration(TEXT("FlowNavigationIntegration"), false, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Directions(TEXT("FlowNavigationDirections"), false, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Grid(TEXT("FlowNavigationGrid"), false, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Arrows(TEXT("FlowNavigationArrows"), true, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Tiles(TEXT("FlowNavigationTiles"), false, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Formation(TEXT("FlowNavigationFormation"), false, SFG_Hidden);
TCustomShowFlag<EShowFlagShippingValue::ForceDisabled> Routes(TEXT("FlowNavigationRoutes"), false, SFG_Hidden);
}

namespace UE::FlowNavigation
{
bool IsShown(const FEngineShowFlags& ShowFlags)
{
    return ShowFlowNavigation.IsEnabled(ShowFlags);
}

bool SetShown(FEngineShowFlags& ShowFlags, bool bShown)
{
    return ShowFlowNavigation.SetEnabled(ShowFlags, bShown);
}

EFlowNavigationDebugMode GetMode(const FEngineShowFlags& Flags)
{
    if (Directions.IsEnabled(Flags)) return EFlowNavigationDebugMode::Directions;
    return Integration.IsEnabled(Flags) ? EFlowNavigationDebugMode::Integration : EFlowNavigationDebugMode::Domain;
}
void SetMode(FEngineShowFlags& Flags, EFlowNavigationDebugMode Mode)
{
    Integration.SetEnabled(Flags, Mode == EFlowNavigationDebugMode::Integration);
    Directions.SetEnabled(Flags, Mode == EFlowNavigationDebugMode::Directions);
}
bool IsGridShown(const FEngineShowFlags& Flags) { return Grid.IsEnabled(Flags); }
void SetGridShown(FEngineShowFlags& Flags, bool bShown) { Grid.SetEnabled(Flags, bShown); }
bool AreArrowsShown(const FEngineShowFlags& Flags) { return Arrows.IsEnabled(Flags); }
void SetArrowsShown(FEngineShowFlags& Flags, bool bShown) { Arrows.SetEnabled(Flags, bShown); }
bool AreTilesShown(const FEngineShowFlags& Flags) { return Tiles.IsEnabled(Flags); }
void SetTilesShown(FEngineShowFlags& Flags, bool bShown) { Tiles.SetEnabled(Flags, bShown); }
bool IsFormationShown(const FEngineShowFlags& Flags) { return Formation.IsEnabled(Flags); }
void SetFormationShown(FEngineShowFlags& Flags, bool bShown) { Formation.SetEnabled(Flags, bShown); }
bool AreRoutesShown(const FEngineShowFlags& Flags) { return Routes.IsEnabled(Flags); }
void SetRoutesShown(FEngineShowFlags& Flags, bool bShown) { Routes.SetEnabled(Flags, bShown); }
bool IsLayerShown(const FEngineShowFlags& Flags, EFlowNavigationDebugLayer Layer)
{
    if (!IsShown(Flags)) return false;
    switch (Layer)
    {
    case EFlowNavigationDebugLayer::Domain: return GetMode(Flags) == EFlowNavigationDebugMode::Domain;
    case EFlowNavigationDebugLayer::Field: return GetMode(Flags) != EFlowNavigationDebugMode::Domain;
    case EFlowNavigationDebugLayer::Grid: return IsGridShown(Flags);
    case EFlowNavigationDebugLayer::Arrows: return GetMode(Flags) == EFlowNavigationDebugMode::Directions && AreArrowsShown(Flags);
    case EFlowNavigationDebugLayer::Tiles: return AreTilesShown(Flags);
    }
    return false;
}
const TCHAR* GetShowFlagName()
{
    return TEXT("FlowNavigation");
}
}

class FFlowNavigationDebugModule final : public IModuleInterface
{
public:
    virtual void StartupModule() override
    {
        GetFlowNavigationTileDiagnosticsProvider().BindStatic(&CopyResidentTileDiagnostics);
        ViewportCreated = UGameViewportClient::OnViewportCreated().AddRaw(this, &FFlowNavigationDebugModule::BindGameViewports);
        BindGameViewports();
        const auto Plugin = IPluginManager::Get().FindPlugin(TEXT("FlowNavigation"));
        if (Plugin.IsValid())
            AddShaderSourceDirectoryMapping(TEXT("/Plugin/FlowNavigation"), FPaths::Combine(Plugin->GetBaseDir(), TEXT("Shaders")));
    }
    virtual void ShutdownModule() override
    {
        GetFlowNavigationTileDiagnosticsProvider().Unbind();
        UGameViewportClient::OnViewportCreated().Remove(ViewportCreated);
        for (const auto& Pair : ViewportDraw)
            if (auto* Viewport = Pair.Key.Get()) Viewport->OnBeginDraw().Remove(Pair.Value);
        ViewportDraw.Reset();
    }
    virtual bool SupportsDynamicReloading() override { return false; }
private:
    FDelegateHandle ViewportCreated;
    TMap<TWeakObjectPtr<UGameViewportClient>, FDelegateHandle> ViewportDraw;
    void BindGameViewports()
    {
        if (!GEngine) return;
        for (auto It = ViewportDraw.CreateIterator(); It; ++It)
            if (!It.Key().IsValid()) It.RemoveCurrent();
        for (const auto& Context : GEngine->GetWorldContexts())
            if (UGameViewportClient* Viewport = Context.GameViewport; Viewport && !ViewportDraw.Contains(Viewport))
            {
                const TWeakObjectPtr<UGameViewportClient> Weak(Viewport);
                ViewportDraw.Add(Weak, Viewport->OnBeginDraw().AddLambda([Weak]
                {
                    const auto* Client = Weak.Get();
                    UWorld* World = Client ? Client->GetWorld() : nullptr;
                    // Editor aggregates all Editor/PIE views. This observer only
                    // handles standalone games and console show-flag changes.
                    if (!World || World->WorldType != EWorldType::Game || World->bIsTearingDown) return;
                    if (auto* Debug = World->GetSubsystem<UFlowNavigationDebugWorldSubsystem>())
                        Debug->SetInspectionInterest(UE::FlowNavigation::IsShown(Client->EngineShowFlags),
                            UE::FlowNavigation::IsShown(Client->EngineShowFlags) && UE::FlowNavigation::AreRoutesShown(Client->EngineShowFlags));
                }));
            }
    }
};
IMPLEMENT_MODULE(FFlowNavigationDebugModule, FlowNavigationDebug)
