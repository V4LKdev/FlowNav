#include "FlowNavigationEditorTools.h"
#include "FlowNavigationEditorLibrary.h"
#include <exception>
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationInfluence.h"
#include "FlowNavigationDomainData.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationHierarchy.h"
#include "FlowNavigationProfile.h"
#include "FlowNavigationWorldSubsystem.h"
#include "FlowNavigationEditorBridge.h"
#include "AssetRegistry/AssetRegistryModule.h"
#include "Geometry/FlowNavigationGeometry.h"
#include "Geometry/FlowNavigationPreparation.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "Editor.h"
#include "ActorEditorUtils.h"
#include "Engine/Level.h"
#include "Engine/Selection.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "IDetailCustomization.h"
#include "IDetailPropertyRow.h"
#include "PropertyHandle.h"
#include "IPlacementModeModule.h"
#include "LandscapeSubsystem.h"
#include "LandscapeProxy.h"
#include "Misc/ScopedSlowTask.h"
#include "Misc/ScopeExit.h"
#include "Modules/ModuleManager.h"
#include "PhysicsEngine/BodySetup.h"
#include "PropertyEditorModule.h"
#include "ScopedTransaction.h"
#include "ToolMenus.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include "HAL/PlatformTime.h"
#include "HAL/FileManager.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "Misc/SecureHash.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Serialization/BufferArchive.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"
#include "UObject/StrongObjectPtr.h"

DEFINE_LOG_CATEGORY_STATIC(LogFlowNavigationBuild, Log, All);

#define LOCTEXT_NAMESPACE "FlowNavigationEditorTools"
bool UFlowNavigationEditorLibrary::BuildFlowNavigationTerrain(AFlowNavigationBoundsVolume* Bounds, FString& Error)
{
    if (!IsValid(Bounds) || Bounds->IsTemplate() || Bounds->IsActorBeingDestroyed()
        || !Bounds->GetWorld() || Bounds->GetWorld()->WorldType != EWorldType::Editor)
    {
        Error = TEXT("Choose a placed Flow Navigation Bounds Volume in the editor level.");
        return false;
    }

    FScopedTransaction Transaction(LOCTEXT("BuildTransaction", "Build Flow Navigation"));
    FScopedSlowTask Progress(1, LOCTEXT("Building", "Building Flow Navigation terrain"));
    Progress.MakeDialog(true);
    const bool bBuilt = UE::FlowNavigation::BuildTerrain(*Bounds, Error, [&]
    {
        Progress.EnterProgressFrame(0);
        return Progress.ShouldCancel();
    });
    Progress.EnterProgressFrame(1);
    if (GEditor) GEditor->RedrawLevelEditingViewports();
    return bBuilt;
}

namespace UE::FlowNavigation
{
namespace
{
bool bBuilding = false;
bool bCheckingSources = false;

int32 PreparationCapacity(const AFlowNavigationBoundsVolume& Volume)
{
    return Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental
        ? FlowNavigationMaxChunkedPreparationCells : FlowNavigationMaxDomainCells;
}

bool CanEditBounds(const AFlowNavigationBoundsVolume* Volume)
{
    return !bBuilding && IsValid(Volume) && !Volume->IsTemplate() && Volume->GetWorld()
        && Volume->GetWorld()->WorldType == EWorldType::Editor;
}

bool HasEditableBounds(const TArray<TWeakObjectPtr<UObject>>& Objects)
{
    for (const auto& Object : Objects)
        if (CanEditBounds(Cast<AFlowNavigationBoundsVolume>(Object.Get()))) return true;
    return false;
}

UnrealFlow::Geometry::FGatherOptions OptionsFor(const AFlowNavigationBoundsVolume& Volume)
{
    UnrealFlow::Geometry::FGatherOptions O;
    O.BoundsCm = Volume.GetCoverageBounds();
    if (Volume.Profile)
    {
        O.FootprintMarginCm = Volume.Profile->Agent.RadiusCm;
        O.HeadroomMarginCm = Volume.Profile->Agent.HeightCm + 2;
    }
    return O;
}
bool HasCapturedTerrain(const UnrealFlow::Geometry::FRawGeometry& Raw, FString& Error)
{
    if (!Raw.Sources.IsEmpty()) return true;
    Error = Raw.NonStaticMesh.IsEmpty()
        ? TEXT("No static ground found. Include a Landscape or a Static mesh with collision that blocks Pawn inside Coverage Half Extent.")
        : FString::Printf(TEXT("No static ground found. %s overlaps the bounds and blocks Pawn. Set its Mobility to Static if it is fixed ground, then build again."), *Raw.NonStaticMesh);
    return false;
}
bool CaptureKey(const AFlowNavigationBoundsVolume& Volume, FString& Key, FString& Error,
    TFunctionRef<bool()> Cancel, bool bHierarchyKey)
{
    if (!Volume.Profile || !Volume.GetWorld()) { Error = TEXT("Assign a profile."); return false; }
    UnrealFlow::Geometry::FRawGeometry Raw;
    const auto Options = OptionsFor(Volume);
    FIntPoint Dimensions;
    if (!UnrealFlow::Geometry::PreparationDimensions(Options.BoundsCm,Volume.CellSizeCm,Dimensions,Error,
        PreparationCapacity(Volume))) return false;
    if (!UnrealFlow::Geometry::GatherCollision(*Volume.GetWorld(), Options, Raw, Error, Cancel) || !HasCapturedTerrain(Raw, Error)) return false;
    Key = bHierarchyKey
        ? UnrealFlow::Geometry::ComputeHierarchyGeometryBuildKey(Raw, Options, Volume.Profile->Agent,
            Volume.CellSizeCm, Volume.Profile->GetPathName())
        : UnrealFlow::Geometry::ComputeGeometryBuildKey(Raw, Options, Volume.Profile->Agent,
            Volume.CellSizeCm, Volume.Profile->GetPathName());
    return !Key.IsEmpty();
}
void BuildInteractive(AFlowNavigationBoundsVolume& Volume)
{
    FString Error;
    UFlowNavigationEditorLibrary::BuildFlowNavigationTerrain(&Volume, Error);
}
class FBoundsDetails final : public IDetailCustomization
{
public:
    static TSharedRef<IDetailCustomization> MakeInstance() { return MakeShared<FBoundsDetails>(); }
    virtual void CustomizeDetails(IDetailLayoutBuilder& Builder) override
    {
        auto& Category = Builder.EditCategory(TEXT("Flow Navigation"));
        Category.InitiallyCollapsed(false);
        const auto Profile = Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationBoundsVolume, Profile));
        Category.AddProperty(Profile);
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationBoundsVolume, CellSizeCm)));
        Category.AddProperty(
            Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationBoundsVolume, StorageMode)));
        Builder.HideProperty(TEXT("Bounds"));
        TArray<TWeakObjectPtr<UObject>> Objects; Builder.GetObjectsBeingCustomized(Objects);
        TArray<UObject*> Shapes;
        for (const auto& Object : Objects)
            if (auto* Volume = Cast<AFlowNavigationBoundsVolume>(Object.Get()); CanEditBounds(Volume))
                Shapes.Add(Volume->GetBoundsComponent());
        if (Shapes.Num() && Shapes.Num() == Objects.Num())
        {
            if (auto* Row = Category.AddExternalObjectProperty(Shapes, TEXT("BoxExtent")))
                Row->DisplayName(LOCTEXT("Coverage", "Coverage Half Extent"))
                    .ToolTip(LOCTEXT("CoverageTip", "Distance in centimetres from the centre to each side before actor scaling. Include the ground, spawn area and destination."));
        }
        if (Objects.Num() == 1 && Shapes.Num() == 1)
        {
            const TWeakObjectPtr<UObject> Selected = Objects[0];
            Category.AddCustomRow(LOCTEXT("WalkingProfileSearch", "Walking Profile"))
                .Visibility(TAttribute<EVisibility>::CreateLambda([Selected]
                {
                    const auto* V = Cast<AFlowNavigationBoundsVolume>(Selected.Get());
                    return V && !V->Profile ? EVisibility::Visible : EVisibility::Collapsed;
                }))
                .ValueContent()[SNew(SButton).Text(LOCTEXT("WalkingProfile", "Use Walking Profile"))
                .OnClicked_Lambda([Profile]
                {
                    if (auto* Walking = LoadObject<UFlowNavigationProfile>(nullptr, TEXT("/FlowNavigation/Profiles/DA_WalkingAgent.DA_WalkingAgent")))
                        Profile->SetValue(static_cast<UObject*>(Walking));
                    return FReply::Handled();
                })];
        }
        Category.AddCustomRow(LOCTEXT("Actions", "Build Clear")) .WholeRowContent()
        [ SNew(SHorizontalBox)
            + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0)
            [ SNew(SButton).Text(LOCTEXT("Build", "Build Flow Navigation"))
              .IsEnabled_Lambda([Objects] { return HasEditableBounds(Objects); })
              .OnClicked_Lambda([Objects]
              {
                  for (const auto& Object : Objects)
                      if (auto* Volume = Cast<AFlowNavigationBoundsVolume>(Object.Get()); CanEditBounds(Volume)) BuildInteractive(*Volume);
                  return FReply::Handled();
              }) ]
            + SHorizontalBox::Slot().AutoWidth()
            [ SNew(SButton).Text(LOCTEXT("Clear", "Clear"))
              .IsEnabled_Lambda([Objects] { return HasEditableBounds(Objects); })
              .OnClicked_Lambda([Objects] { FScopedTransaction T(LOCTEXT("ClearTransaction", "Clear Flow Navigation"));
                for (const auto& O : Objects) if (auto* V = Cast<AFlowNavigationBoundsVolume>(O.Get()); CanEditBounds(V))
                    if (auto* W = V->GetWorld()) if (auto* S = W->GetSubsystem<UFlowNavigationWorldSubsystem>()) S->ClearVolume(*V);
                if (GEditor) GEditor->RedrawLevelEditingViewports(); return FReply::Handled(); }) ] ];
        Category.AddCustomRow(LOCTEXT("Status", "Status")) .WholeRowContent()
        [ SNew(STextBlock).AutoWrapText(true).Text_Lambda([Objects]
          {
              for (const auto& O : Objects)
              {
                  const auto* V = Cast<AFlowNavigationBoundsVolume>(O.Get());
                  if (!V) continue;
                  if (V->GetBuildState() == EFlowNavigationBuildState::Ready && V->GetChunkManifest())
                      return LOCTEXT("PartitionReady", "Ready");
                  return FText::FromString(V->GetBuildStatus());
              }
              return FText::GetEmpty();
          }) ];
        Category.AddCustomRow(LOCTEXT("Dimensions", "Prepared Dimensions")) .WholeRowContent()
        [ SNew(STextBlock).AutoWrapText(false).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text_Lambda([Objects]
          { for (const auto& O : Objects) if (const auto* V = Cast<AFlowNavigationBoundsVolume>(O.Get()))
            { const auto* W = V->GetWorld();
              const auto* S = W ? W->GetSubsystem<UFlowNavigationWorldSubsystem>() : nullptr;
              if (V->StorageMode == EFlowNavigationStorageMode::ChunkedExperimental)
              {
                  const auto* M = V->GetChunkManifest();
                  return M ? FText::Format(LOCTEXT("TileSummary", "{0} × {1} cells   ·   {2} navigation tiles"),
                      FText::AsNumber(M->CellCountX), FText::AsNumber(M->CellCountY), FText::AsNumber(M->Chunks.Num())) : FText::GetEmpty();
              }
              const auto D = S ? S->GetDomain(V->GetDomainGuid(), true) : nullptr;
              if (D)
              {
                  if (D->UnsupportedSources)
                      return FText::Format(LOCTEXT("DenseUnsupported", "{0} × {1} cells   ·   {2} unsupported {2}|plural(one=source,other=sources)"),
                          FText::AsNumber(D->Width), FText::AsNumber(D->Height), D->UnsupportedSources);
                  return FText::Format(LOCTEXT("DenseSummary", "{0} × {1} cells"), FText::AsNumber(D->Width), FText::AsNumber(D->Height));
              }
              return FText::GetEmpty();
            }
            return FText::GetEmpty(); }) ];
        Builder.SortCategories([](const TMap<FName, IDetailCategoryBuilder*>& Categories)
        { if (auto* const* C = Categories.Find(TEXT("Flow Navigation"))) (*C)->SetSortOrder(-1); });
    }
};
class FStampDetails final : public IDetailCustomization
{
public:
    static TSharedRef<IDetailCustomization> MakeInstance() { return MakeShared<FStampDetails>(); }
    void CustomizeDetails(IDetailLayoutBuilder& Builder) override
    {
        TArray<TWeakObjectPtr<UObject>> Objects;
        Builder.GetObjectsBeingCustomized(Objects);
        auto& Category = Builder.EditCategory(TEXT("Flow Navigation"));
        Category.InitiallyCollapsed(false);
        Builder.SortCategories([](const TMap<FName, IDetailCategoryBuilder*>& Categories)
        { if (auto* const* C = Categories.Find(TEXT("Flow Navigation"))) (*C)->SetSortOrder(-1); });
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationInfluence, Domain)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationInfluence, Mode)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationInfluence, Cost)));
        Category.AddProperty(Builder.GetProperty(GET_MEMBER_NAME_CHECKED(AFlowNavigationInfluence, bEnabled)));
        Builder.HideProperty(TEXT("Footprint"));
        TArray<UObject*> Shapes;
        for (const auto& Object : Objects)
            if (const auto* Influence = Cast<AFlowNavigationInfluence>(Object.Get()); Influence && !Influence->IsTemplate() && Influence->GetFootprint())
                Shapes.Add(Influence->GetFootprint());
        if (Shapes.Num() && Shapes.Num() == Objects.Num())
            if (auto* Row = Category.AddExternalObjectProperty(Shapes, TEXT("BoxExtent")))
                Row->DisplayName(LOCTEXT("StampExtent", "Footprint Half Extent"))
                    .ToolTip(LOCTEXT("StampExtentTip", "X and Y set the distance from the centre to each edge before actor scaling. Z sizes the editor box. Apply to update navigation."));
        if (Objects.Num() != 1) return;
        const TWeakObjectPtr<AFlowNavigationInfluence> Stamp(Cast<AFlowNavigationInfluence>(Objects[0].Get()));
        Category.AddCustomRow(LOCTEXT("StampPreview", "Stamp footprint changes")).WholeRowContent()
        [ SNew(STextBlock).AutoWrapText(true).Text_Lambda([Stamp]
          {
              if (!Stamp.IsValid()) return FText::GetEmpty();
              if (!Stamp->Domain && Stamp->bEnabled) return LOCTEXT("AssignDomain", "Choose the bounds volume this stamp affects.");
              if (!Stamp->GetLastApplyError().IsEmpty())
                  return FText::Format(LOCTEXT("ApplyFailed", "Last apply failed. {0}"), FText::FromString(Stamp->GetLastApplyError()));
              if (!Stamp->bEnabled && Stamp->GetApplied() && Stamp->GetApplied()->bEnabled)
                  return LOCTEXT("DisablePending", "Apply to remove the active footprint.");
              if (!Stamp->bEnabled)
                  return Stamp->GetApplied() && Stamp->HasUnappliedChanges()
                      ? LOCTEXT("DisabledDraft", "Stamp is disabled. Apply to save the edited footprint.")
                      : LOCTEXT("InactiveStamp", "Stamp is disabled.");
              if (!Stamp->GetApplied()) return LOCTEXT("DraftOnly", "Draft footprint. Use Viewport Show > Flow Navigation > Domain to preview it, then apply.");
              if (Stamp->HasUnappliedChanges()) return LOCTEXT("PendingStamp", "Unapplied changes. The overlay shows the draft dashed and the applied footprint solid.");
              return Stamp->Mode == EFlowNavigationInfluenceMode::NavigationExclusion
                  ? LOCTEXT("AppliedExclusion", "Exclusion applied. The solid red footprint blocks navigation.")
                  : LOCTEXT("AppliedCost", "Cost applied. The solid amber footprint changes travel cost.");
          }) ];
    }
};
class FEditorTools
{
public:
    void Start()
    {
        auto& P = FModuleManager::LoadModuleChecked<FPropertyEditorModule>(TEXT("PropertyEditor"));
        P.RegisterCustomClassLayout(AFlowNavigationBoundsVolume::StaticClass()->GetFName(), FOnGetDetailCustomizationInstance::CreateStatic(&FBoundsDetails::MakeInstance));
        P.RegisterCustomClassLayout(AFlowNavigationInfluence::StaticClass()->GetFName(), FOnGetDetailCustomizationInstance::CreateStatic(&FStampDetails::MakeInstance));
        P.NotifyCustomizationModuleChanged();
        FFlowNavigationEditorBridge::Build().BindStatic(&BuildTerrain);
        FFlowNavigationEditorBridge::Validate().BindStatic(&ValidateTerrainSource);
        MenuHandle = UToolMenus::RegisterStartupCallback(FSimpleMulticastDelegate::FDelegate::CreateRaw(this, &FEditorTools::Menus));
        Property = FCoreUObjectDelegates::OnObjectPropertyChanged.AddRaw(this, &FEditorTools::ObjectChanged);
        Modified = FCoreUObjectDelegates::OnObjectModified.AddRaw(this, &FEditorTools::ObjectModified);
        Undo = FEditorDelegates::PostUndoRedo.AddRaw(this, &FEditorTools::UndoRedo);
        Map = FEditorDelegates::OnMapOpened.AddLambda([this](const FString&, bool) { Seed(); });
        World = FWorldDelegates::OnPostWorldInitialization.AddRaw(this, &FEditorTools::WorldInitialized);
        LevelAdded = FWorldDelegates::LevelAddedToWorld.AddRaw(this, &FEditorTools::SourceLevelAdded);
        LevelRemoved = FWorldDelegates::PreLevelRemovedFromWorld.AddRaw(this, &FEditorTools::SourceLevelRemoved);
        if (GEngine)
        {
            Added = GEngine->OnLevelActorAdded().AddRaw(this, &FEditorTools::ActorChanged);
            Deleted = GEngine->OnLevelActorDeleted().AddRaw(this, &FEditorTools::ActorDeleted);
            Moved = GEngine->OnActorMoved().AddRaw(this, &FEditorTools::ActorChanged);
        }
        if (!IsRunningCommandlet()) Placement = IPlacementModeModule::Get().RegisterPlaceableItem(
            FBuiltInPlacementCategories::Volumes(), MakeShared<FPlaceableItem>(static_cast<UActorFactory*>(nullptr), FAssetData(AFlowNavigationBoundsVolume::StaticClass())));
        Seed();
    }
    void Stop()
    {
        FFlowNavigationEditorBridge::Build().Unbind(); FFlowNavigationEditorBridge::Validate().Unbind();
        UToolMenus::UnRegisterStartupCallback(MenuHandle); UToolMenus::UnregisterOwner(this);
        FCoreUObjectDelegates::OnObjectPropertyChanged.Remove(Property); FCoreUObjectDelegates::OnObjectModified.Remove(Modified);
        FEditorDelegates::PostUndoRedo.Remove(Undo); FEditorDelegates::OnMapOpened.Remove(Map);
        FWorldDelegates::OnPostWorldInitialization.Remove(World);
        FWorldDelegates::LevelAddedToWorld.Remove(LevelAdded);
        FWorldDelegates::PreLevelRemovedFromWorld.Remove(LevelRemoved);
        if (GEngine) { GEngine->OnLevelActorAdded().Remove(Added); GEngine->OnLevelActorDeleted().Remove(Deleted); GEngine->OnActorMoved().Remove(Moved); }
        for (const auto& Pair : Landscapes) if (Pair.Key.IsValid()) Pair.Key->OnLandscapeProxyComponentDataChanged().Remove(Pair.Value);
        if (Placement.IsSet() && FModuleManager::Get().IsModuleLoaded(TEXT("PlacementMode"))) IPlacementModeModule::Get().UnregisterPlaceableItem(*Placement);
        if (auto* P = FModuleManager::GetModulePtr<FPropertyEditorModule>(TEXT("PropertyEditor"))) { P->UnregisterCustomClassLayout(AFlowNavigationInfluence::StaticClass()->GetFName()); P->UnregisterCustomClassLayout(AFlowNavigationBoundsVolume::StaticClass()->GetFName()); P->NotifyCustomizationModuleChanged(); }
    }
private:
    // Initialization constructs native helper actors before their final collision
    // settings exist. Full source-key validation follows component registration.
    static bool EditorWorld(UWorld* W) { return W && W->WorldType == EWorldType::Editor && W->IsInitialized(); }
    static bool SourceActor(AActor* A)
    {
        return A && !A->IsA<AFlowNavigationBoundsVolume>() && !A->IsA<AFlowNavigationDomainData>() && !A->IsA<AFlowNavigationGoal>()
            && !A->IsA<APawn>() && !FActorEditorUtils::IsABuilderBrush(A);
    }
    static FBox BoundsOf(AActor& A)
    {
        FBox B(ForceInit); TInlineComponentArray<UPrimitiveComponent*> Components(&A);
        // Match physical capture: editor-only/default volumes and nonblocking
        // helper components must not invalidate an unchanged saved bake.
        for (auto* C : Components) if (C && C->IsRegistered() && C->GetMobility() == EComponentMobility::Static
            && C->GetCollisionResponseToChannel(ECC_Pawn) == ECR_Block
            && (CollisionEnabledHasQuery(C->GetCollisionEnabled()) || CollisionEnabledHasPhysics(C->GetCollisionEnabled())))
        { B += C->CalcBounds(C->GetComponentTransform()).GetBox(); if (auto* S = C->GetBodySetup()) B += S->AggGeom.CalcAABB(C->GetComponentTransform()); }
        return B;
    }
    void Dirty(UWorld& W, const FBox& Changed, const ULevel* ExcludedLevel = nullptr)
    {
        if (auto* S = W.GetSubsystem<UFlowNavigationWorldSubsystem>())
            for (TActorIterator<AFlowNavigationBoundsVolume> It(&W); It; ++It)
            { if (ExcludedLevel && It->GetLevel() == ExcludedLevel) continue;
              const double Margin = It->Profile ? It->Profile->Agent.HeightCm + It->Profile->Agent.RadiusCm + 2 : 0;
              if (!Changed.IsValid || It->GetCoverageBounds().ExpandBy(Margin).Intersect(Changed)) S->MarkStale(**It); }
    }
    bool CanTrackSourceLevel(ULevel* Level, UWorld* W) const
    {
        return Level && EditorWorld(W) && !W->bIsTearingDown && SeededWorlds.Contains(W)
            && !bBuilding && !bCheckingSources && !UE::GetIsEditorLoadingPackage();
    }
    void SourceLevelAdded(ULevel* Level, UWorld* W)
    {
        if (!CanTrackSourceLevel(Level, W)) return;
        FBox Changed(ForceInit);
        for (AActor* Actor : Level->Actors)
        {
            if (!IsValid(Actor) || !SourceActor(Actor)) continue;
            const FBox Now = BoundsOf(*Actor);
            const FBox* Old = Previous.Find(Actor);
            if (!Old || !Old->Equals(Now, 0.0))
            {
                Changed += Now;
                if (Old) Changed += *Old;
            }
            Previous.Add(Actor, Now);
        }
        // The owning level's domain validates itself when registered. Only
        // other domains whose source coverage changed need invalidation here.
        if (Changed.IsValid) Dirty(*W, Changed, Level);
    }
    void SourceLevelRemoved(ULevel* Level, UWorld* W)
    {
        if (!CanTrackSourceLevel(Level, W)) return;
        FBox Changed(ForceInit);
        for (AActor* Actor : Level->Actors)
        {
            if (!IsValid(Actor) || !SourceActor(Actor)) continue;
            // Removal may already have unregistered components. Prefer the
            // last observed footprint while the level still owns its actors.
            if (const FBox* Old = Previous.Find(Actor)) Changed += *Old;
            else Changed += BoundsOf(*Actor);
            Previous.Remove(Actor);
        }
        if (Changed.IsValid) Dirty(*W, Changed, Level);
    }
    void ActorChanged(AActor* A)
    {
        if (GIsTransacting || bBuilding || bCheckingSources || UE::GetIsEditorLoadingPackage() || !A || !EditorWorld(A->GetWorld()) || !SourceActor(A)) return;
        FBox B = BoundsOf(*A); const FBox Now = B;
        if (const FBox* Old = Previous.Find(A)) B += *Old;
        Previous.Add(A, Now);
        if (B.IsValid) Dirty(*A->GetWorld(), B);
    }
    void ActorDeleted(AActor* Actor)
    {
        ActorChanged(Actor); // Dirty the previous footprint before dropping it.
        Previous.Remove(Actor);
    }
    void ObjectModified(UObject* O)
    {
        // Native Undo reconstructs components through synthetic edit callbacks.
        // Invalidate only after the complete transaction has been restored,
        // UndoRedo performs source/settings validation for every editor world.
        if (GIsTransacting || bBuilding || bCheckingSources || UE::GetIsEditorLoadingPackage()) return;
        if (auto* A = Cast<AActor>(O)) ActorChanged(A);
        else if (auto* C = Cast<UPrimitiveComponent>(O))
        { if (auto* V = Cast<AFlowNavigationBoundsVolume>(C->GetOwner())) { if (EditorWorld(V->GetWorld())) if (auto* S = V->GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>()) S->MarkStale(*V); }
          else ActorChanged(C->GetOwner()); }
    }
    void ObjectChanged(UObject* O, FPropertyChangedEvent&)
    {
        ObjectModified(O); if (GIsTransacting || bBuilding || bCheckingSources || UE::GetIsEditorLoadingPackage() || !GEngine) return;
        auto* Profile = Cast<UFlowNavigationProfile>(O); auto* Setup = Cast<UBodySetup>(O); auto* Mesh = Cast<UStaticMesh>(O);
        if (!Profile && !Setup && !Mesh) return;
        for (const auto& Context : GEngine->GetWorldContexts()) if (UWorld* W = Context.World(); EditorWorld(W))
        {
            if (Profile) { if (auto* S = W->GetSubsystem<UFlowNavigationWorldSubsystem>()) for (TActorIterator<AFlowNavigationBoundsVolume> It(W); It; ++It) if (It->Profile == Profile) S->MarkStale(**It); }
            else for (TActorIterator<AActor> It(W); It; ++It)
            { TInlineComponentArray<UPrimitiveComponent*> Components(*It);
              for (auto* C : Components) if (C && ((Setup && C->GetBodySetup() == Setup) || (Mesh && C->GetBodySetup() == Mesh->GetBodySetup()))) { ActorChanged(*It); break; } }
        }
    }
    void RegisterLandscape(UWorld* W)
    {
        if (!EditorWorld(W)) return;
        if (auto* L = W->GetSubsystem<ULandscapeSubsystem>(); L && !Landscapes.Contains(L))
            Landscapes.Add(L, L->OnLandscapeProxyComponentDataChanged().AddRaw(this, &FEditorTools::LandscapeChanged));
    }
    void LandscapeChanged(ALandscapeProxy* L, const FLandscapeProxyComponentDataChangedParams&) { ActorChanged(L); }
    void WorldInitialized(UWorld* W, const UWorld::InitializationValues) { RegisterLandscape(W); }
    void Seed()
    {
        if (!GEngine) return;
        for (auto It = Previous.CreateIterator(); It; ++It) if (!It.Key().IsValid()) It.RemoveCurrent();
        for (auto It = Landscapes.CreateIterator(); It; ++It) if (!It.Key().IsValid()) It.RemoveCurrent();
        for (auto It = SeededWorlds.CreateIterator(); It; ++It) if (!It->IsValid()) It.RemoveCurrent();
        for (const auto& Context : GEngine->GetWorldContexts()) if (UWorld* W = Context.World(); EditorWorld(W))
        {
            RegisterLandscape(W);
            for (TActorIterator<AActor> It(W); It; ++It) if (SourceActor(*It)) Previous.Add(*It, BoundsOf(**It));
            // Startup level notifications precede this complete source snapshot.
            SeededWorlds.Add(W);
        }
    }
    void UndoRedo()
    {
        if (!GEngine || bBuilding) return;
        for (const auto& C : GEngine->GetWorldContexts()) if (EditorWorld(C.World())) if (auto* S = C.World()->GetSubsystem<UFlowNavigationWorldSubsystem>()) S->RefreshAll();
        Seed();
    }
    void BuildDirty()
    {
        UWorld* W = GEditor ? GEditor->GetEditorWorldContext().World() : nullptr; if (!W) return;
        for (TActorIterator<AFlowNavigationBoundsVolume> It(W); It; ++It) if (It->GetBuildState() != EFlowNavigationBuildState::Ready) BuildInteractive(**It);
    }
    void Menus()
    {
        if (!UToolMenus::IsToolMenuUIEnabled()) return;
        FToolMenuOwnerScoped Owner(this);
        UToolMenus::Get()->ExtendMenu(TEXT("LevelEditor.MainMenu.Build"))->FindOrAddSection(TEXT("LevelEditorNavigation")).AddMenuEntry(
            TEXT("BuildFlowNavigation"), LOCTEXT("BuildMenu", "Build Flow Navigation"), LOCTEXT("BuildTip", "Build unbuilt or stale Flow Navigation bounds in the current world."), FSlateIcon(), FUIAction(FExecuteAction::CreateRaw(this, &FEditorTools::BuildDirty)));
    }
    FDelegateHandle MenuHandle, Property, Modified, Undo, Map, World, Added, Deleted, Moved, LevelAdded, LevelRemoved;
    TOptional<FPlacementModeID> Placement;
    TMap<TWeakObjectPtr<AActor>, FBox> Previous;
    TSet<TWeakObjectPtr<UWorld>> SeededWorlds;
    TMap<TWeakObjectPtr<ULandscapeSubsystem>, FDelegateHandle> Landscapes;
};
TUniquePtr<FEditorTools> Tools;
}

bool ValidateTerrainSource(const AFlowNavigationBoundsVolume& Volume, FString& Error)
{
    if (!Volume.GetWorld() || (Volume.GetWorld()->WorldType != EWorldType::Editor
        && Volume.GetWorld()->WorldType != EWorldType::Inactive)) return true;
    TGuardValue<bool> Checking(bCheckingSources, true);
    if (Volume.GetWorld()->WorldType == EWorldType::Inactive)
        Volume.GetWorld()->UpdateWorldComponents(true, false);
    const FString SavedKey = Volume.StorageMode == EFlowNavigationStorageMode::Dense
        ? (Volume.GetDomainData() ? Volume.GetDomainData()->BuildKey : FString())
        : (Volume.GetChunkManifest() ? Volume.GetChunkManifest()->BuildKey : FString());
    const bool bHierarchyKey = Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental
        && SavedKey.StartsWith(UnrealFlow::Geometry::HierarchySourceKeyPrefix, ESearchCase::CaseSensitive);
    FString Key;
    if (!CaptureKey(Volume, Key, Error, [] { return false; }, bHierarchyKey)) return false;
    if (SavedKey.IsEmpty() || Key != SavedKey)
    { Error = TEXT("Source collision, profile, or build settings changed."); return false; }
    return true;
}

namespace
{
FString Sha(const TArray<uint8>& Bytes)
{
    FSHAHash Hash{};
    FSHA1::HashBuffer(Bytes.GetData(), Bytes.Num(), Hash.Hash);
    return Hash.ToString();
}

FString CoordinateName(const int64 Value)
{
    const uint64 Magnitude = Value < 0 ? uint64(-(Value + 1)) + 1 : uint64(Value);
    return Value < 0
        ? FString::Printf(TEXT("N%llu"), static_cast<unsigned long long>(Magnitude))
        : FString::Printf(TEXT("P%llu"), static_cast<unsigned long long>(Magnitude));
}

bool PreparedCell(const FFlowNavigationPreparedDomain& Domain, const int64 MinGlobalX,
    const int64 MinGlobalY, const int64 GlobalX, const int64 GlobalY, int32& OutCell)
{
    const int64 X = GlobalX - MinGlobalX, Y = GlobalY - MinGlobalY;
    if (X < 0 || Y < 0 || X >= Domain.Width || Y >= Domain.Height) return false;
    OutCell = int32(Y * Domain.Width + X);
    return true;
}

void SerializeBorderCell(FBufferArchive& Ar, const FFlowNavigationPreparedDomain& Domain,
    const int64 MinGlobalX, const int64 MinGlobalY, const int64 X, const int64 Y)
{
    int32 Cell = INDEX_NONE;
    const bool bValid = PreparedCell(Domain, MinGlobalX, MinGlobalY, X, Y, Cell);
    uint8 Valid = bValid ? 1 : 0;
    Ar << Valid;
    if (!bValid) return;
    uint8 Blocked = Domain.Blocked[Cell], Reason = Domain.Reasons[Cell];
    double Height = Domain.GroundHeightCm[Cell];
    Ar << Blocked << Reason << Height;
    for (int32 Corner = 0; Corner < 4; ++Corner)
    {
        double H = Domain.CornerHeightsCm[Cell * 4 + Corner];
        Ar << H;
    }
}

FString VerticalBorder(const FFlowNavigationPreparedDomain& Domain, const int64 MinGlobalX,
    const int64 MinGlobalY, const int64 BoundaryX, const int64 TileY)
{
    FBufferArchive Bytes;
    for (int64 Y = TileY * FlowNavigationTileCells; Y < (TileY + 1) * FlowNavigationTileCells; ++Y)
    {
        SerializeBorderCell(Bytes, Domain, MinGlobalX, MinGlobalY, BoundaryX - 1, Y);
        SerializeBorderCell(Bytes, Domain, MinGlobalX, MinGlobalY, BoundaryX, Y);
    }
    return Sha(Bytes);
}

FString HorizontalBorder(const FFlowNavigationPreparedDomain& Domain, const int64 MinGlobalX,
    const int64 MinGlobalY, const int64 BoundaryY, const int64 TileX)
{
    FBufferArchive Bytes;
    for (int64 X = TileX * FlowNavigationTileCells; X < (TileX + 1) * FlowNavigationTileCells; ++X)
    {
        SerializeBorderCell(Bytes, Domain, MinGlobalX, MinGlobalY, X, BoundaryY - 1);
        SerializeBorderCell(Bytes, Domain, MinGlobalX, MinGlobalY, X, BoundaryY);
    }
    return Sha(Bytes);
}

bool SaveGeneratedPackage(UObject& Asset, const FString& PackageName, FString& Error)
{
    const FString Filename = FPackageName::LongPackageNameToFilename(PackageName,
        FPackageName::GetAssetPackageExtension());
    if (!IFileManager::Get().MakeDirectory(*FPaths::GetPath(Filename), true))
    { Error = TEXT("Could not create the generated navigation package directory."); return false; }
    UPackage* Package = Asset.GetOutermost();
    Package->MarkPackageDirty();
    FSavePackageArgs Args;
    Args.TopLevelFlags = RF_Public | RF_Standalone;
    Args.SaveFlags = SAVE_NoError;
    if (!UPackage::SavePackage(Package, &Asset, *Filename, Args))
    { Error = FString::Printf(TEXT("Could not save generated navigation package %s."), *PackageName); return false; }
    FAssetRegistryModule::AssetCreated(&Asset);
    return true;
}

bool PartitionAndPublishChunks(AFlowNavigationBoundsVolume& Volume,
    const FFlowNavigationPreparedDomain& Domain, UFlowNavigationWorldSubsystem& Service, FString& Error,
    TFunctionRef<bool()> ShouldCancel, bool& bSourceChanged) try
{
    bSourceChanged = false;
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_PartitionAndPersist);
    const double PartitionStarted=FPlatformTime::Seconds();
    double TopologySeconds=0, SaveSeconds=0;
    const auto SaveCandidate=[&](UObject& Asset,const FString& Name)
    {
        const double Started=FPlatformTime::Seconds();
        const bool Result=SaveGeneratedPackage(Asset,Name,Error);
        SaveSeconds+=FPlatformTime::Seconds()-Started; return Result;
    };
    const AFlowNavigationChunkManifest* OldManifest = Volume.GetChunkManifest();
    const FGuid DomainGuid = Volume.GetDomainGuid();
    const FString ProfilePath = Volume.Profile->GetPathName();
    UWorld* const BuildWorld = Volume.GetWorld();
    ULevel* const BuildLevel = Volume.GetLevel();
    const FGuid PreviousSource = IsValid(OldManifest) ? OldManifest->SourceGeneration : FGuid{};
    const uint64 PreviousRevision = IsValid(OldManifest) ? OldManifest->Revision : 0;
    const auto CandidateStillCurrent = [&]
    {
        if (!IsValid(&Volume))
        { bSourceChanged = true; Error = TEXT("Source changed during chunk generation - rebuild."); return false; }
        const FBox CurrentBounds = Volume.GetCoverageBounds();
        if (Volume.GetWorld() != BuildWorld || Volume.GetLevel() != BuildLevel
            || Volume.GetDomainGuid() != DomainGuid || Volume.GetChunkManifest() != OldManifest
            || Volume.StorageMode != EFlowNavigationStorageMode::ChunkedExperimental
            || !IsValid(Volume.Profile) || Volume.Profile->GetPathName() != ProfilePath
            || Volume.CellSizeCm != Domain.CellSizeCm
            || Volume.Profile->Agent.RadiusCm != Domain.Profile.RadiusCm
            || Volume.Profile->Agent.HeightCm != Domain.Profile.HeightCm
            || Volume.Profile->Agent.MaxSlopeDegrees != Domain.Profile.MaxSlopeDegrees
            || CurrentBounds.Min != Domain.BuildBoundsCm.Min || CurrentBounds.Max != Domain.BuildBoundsCm.Max
            || (PreviousRevision && (!IsValid(OldManifest) || OldManifest->SourceGeneration != PreviousSource
                || OldManifest->Revision != PreviousRevision)))
        { bSourceChanged = true; Error = TEXT("Source changed during chunk generation - rebuild."); return false; }
        return true;
    };
    const bool bCompatibleGrid = IsValid(OldManifest) && OldManifest->GetOwner() == &Volume
        && OldManifest->DomainGuid == Volume.GetDomainGuid() && OldManifest->GridGeneration.IsValid()
        && !OldManifest->GridOriginCm.ContainsNaN()
        && (OldManifest->SchemaVersion == FlowNavigationChunkSchemaVersion
            || (OldManifest->HasPackedTiles() && OldManifest->HierarchyVersion == FlowNavigationHierarchySchemaVersion))
        && OldManifest->PreparationVersion == FlowNavigationPreparationVersion
        && (OldManifest->HierarchyVersion == 1 || OldManifest->HierarchyVersion == FlowNavigationHierarchySchemaVersion)
        && OldManifest->CellSizeCm == Domain.CellSizeCm
        && OldManifest->ProfilePath == Volume.Profile->GetPathName()
        && OldManifest->ProfileSnapshot.RadiusCm == Domain.Profile.RadiusCm
        && OldManifest->ProfileSnapshot.HeightCm == Domain.Profile.HeightCm
        && OldManifest->ProfileSnapshot.MaxSlopeDegrees == Domain.Profile.MaxSlopeDegrees;
    // Bounds edits change coverage, not addresses on an established grid. Keep
    // its XY anchor even while stale. A changed vertical preparation frame gets
    // a new grid generation below. No designer tile/origin controls are needed.
    // On the first bake choose the cell corner nearest the actor pivot.
    // This also accepts bounds drawn with arbitrary sizes or rotation.
    const auto InitialAnchor = [&](double Pivot, double First)
    {
        return First + FMath::RoundToDouble((Pivot - First) / Domain.CellSizeCm) * Domain.CellSizeCm;
    };
    const FVector Pivot = Volume.GetActorLocation();
    const FVector Anchor = bCompatibleGrid ? OldManifest->GridOriginCm :
        FVector(InitialAnchor(Pivot.X, Domain.OriginCm.X), InitialAnchor(Pivot.Y, Domain.OriginCm.Y), 0);
    const FVector GridOrigin(Anchor.X, Anchor.Y, Domain.OriginCm.Z);
    const double GX = (Domain.OriginCm.X - GridOrigin.X) / Domain.CellSizeCm;
    const double GY = (Domain.OriginCm.Y - GridOrigin.Y) / Domain.CellSizeCm;
    const double RoundedX = FMath::RoundToDouble(GX), RoundedY = FMath::RoundToDouble(GY);
    if (FMath::Abs(GX - RoundedX) > 1.e-6 || FMath::Abs(GY - RoundedY) > 1.e-6
        || RoundedX < -9223372036854775808.0 || RoundedX >= 9223372036854775808.0
        || RoundedY < -9223372036854775808.0 || RoundedY >= 9223372036854775808.0)
    {
        Error = FString::Printf(TEXT("Align the minimum XY corner to the existing %.1f cm grid. Move the volume by X %.2f cm, Y %.2f cm, then rebuild."),
            Domain.CellSizeCm, (RoundedX - GX) * Domain.CellSizeCm, (RoundedY - GY) * Domain.CellSizeCm);
        return false;
    }
    const int64 MinGlobalX = int64(RoundedX), MinGlobalY = int64(RoundedY);
    if (MinGlobalX > MAX_int64 - Domain.Width || MinGlobalY > MAX_int64 - Domain.Height)
    { Error = TEXT("Experimental chunked grid extent overflows signed global-cell coordinates."); return false; }
    const int64 MaxGlobalX = MinGlobalX + Domain.Width, MaxGlobalY = MinGlobalY + Domain.Height;
    const int64 MinTileX = FlowNavigationFloorDiv(MinGlobalX, FlowNavigationTileCells);
    const int64 MinTileY = FlowNavigationFloorDiv(MinGlobalY, FlowNavigationTileCells);
    const int64 MaxTileX = FlowNavigationFloorDiv(MaxGlobalX - 1, FlowNavigationTileCells);
    const int64 MaxTileY = FlowNavigationFloorDiv(MaxGlobalY - 1, FlowNavigationTileCells);
    // Border fingerprints inspect the cell immediately outside each tile. Keep
    // those one-cell probes and the half-open tile end representable as int64.
    if (MinTileX <= MIN_int64 / FlowNavigationTileCells || MinTileY <= MIN_int64 / FlowNavigationTileCells
        || MaxTileX >= MAX_int64 / FlowNavigationTileCells || MaxTileY >= MAX_int64 / FlowNavigationTileCells)
    { Error = TEXT("Experimental chunked border coordinates exceed signed global-cell limits."); return false; }
    const int64 TileCountX = MaxTileX - MinTileX + 1, TileCountY = MaxTileY - MinTileY + 1;
    const auto Limits = Hierarchy::FLimits{};
    if (TileCountX > Limits.MaximumTiles || TileCountY > Limits.MaximumTiles
        || TileCountX * TileCountY > Limits.MaximumTiles)
    { Error = TEXT("Prepared navigation exceeds the hierarchy tile limit."); return false; }
    const FGuid SourceGeneration = FGuid::NewGuid();
    if (IsValid(OldManifest) && OldManifest->Revision == MAX_uint64)
    { Error = TEXT("Chunk manifest revision exhausted."); return false; }
    // A format rebuild keeps the established XY addresses but advances the
    // grid identity, so no prior-format binding can survive the replacement.
    const bool bSameGrid = bCompatibleGrid && OldManifest->HierarchyVersion == FlowNavigationHierarchySchemaVersion
        && OldManifest->GridOriginCm.Equals(GridOrigin, 0);
    const FGuid GridGeneration = bSameGrid ? OldManifest->GridGeneration : FGuid::NewGuid();
    const FString MapName = FPackageName::GetShortName(Volume.GetOutermost()->GetName());
    const FString Root = FString::Printf(TEXT("/Game/__FlowNavigationGenerated/%s/%s/G_%s"),
        *MapName, *Volume.GetDomainGuid().ToString(EGuidFormats::Digits),
        *SourceGeneration.ToString(EGuidFormats::Digits));
    TArray<FFlowNavigationChunkReference> References;
    // Generated implementation assets are Public for save/cook, but deliberately
    // not Standalone (that would permanently retain them in Editor/PIE GC).
    // Own every candidate explicitly across native save/GC until atomic publish.
    TArray<TStrongObjectPtr<UObject>> CandidateAssets;
    AFlowNavigationChunkManifest* Manifest = nullptr;
    bool bPublished = false;
    const auto DiscardUnpublishedGeneration = [&]
    {
        if (Manifest)
        {
            Manifest->Modify(); Manifest->bCurrent = false; Manifest->Destroy();
        }
        for (const auto& Weak : CandidateAssets)
            if (UObject* Asset = Weak.Get())
            {
                FAssetRegistryModule::AssetDeleted(Asset);
                Asset->ClearFlags(RF_Public | RF_Standalone);
                Asset->MarkAsGarbage();
            }
        // Never recursively delete a computed package path during an editor
        // transaction. Unpublished files remain unreferenced for an explicit
        // ownership-checked maintenance pass. In-memory candidates are released.
    };
    ON_SCOPE_EXIT { if (!bPublished) DiscardUnpublishedGeneration(); };
    References.Reserve(int32(TileCountX * TileCountY));
    std::vector<Hierarchy::FTileSummary> Summaries;
    Summaries.reserve(size_t(TileCountX * TileCountY));
    // Both phases partition the same captured immutable candidate. Keep only
    // one tile's plain terrain scratch, not a second whole-domain copy.
    const auto MakePart = [&](const int64 TileX, const int64 TileY)
    {
        const int64 TileCellX = TileX * FlowNavigationTileCells, TileCellY = TileY * FlowNavigationTileCells;
        const int64 FirstX = FMath::Max<int64>(MinGlobalX, TileCellX);
        const int64 FirstY = FMath::Max<int64>(MinGlobalY, TileCellY);
        const int64 LastX = FMath::Min<int64>(MaxGlobalX, TileCellX + FlowNavigationTileCells);
        const int64 LastY = FMath::Min<int64>(MaxGlobalY, TileCellY + FlowNavigationTileCells);
        const int32 Width = int32(LastX - FirstX), Height = int32(LastY - FirstY);
        FFlowNavigationPreparedDomain Part;
        Part.OriginCm = Domain.OriginCm + FVector((FirstX - MinGlobalX) * Domain.CellSizeCm,
            (FirstY - MinGlobalY) * Domain.CellSizeCm, 0);
        Part.BuildBoundsCm = FBox(Part.OriginCm,
            FVector(Part.OriginCm.X + Width * Domain.CellSizeCm,
                Part.OriginCm.Y + Height * Domain.CellSizeCm, Domain.BuildBoundsCm.Max.Z));
        Part.Width = Width; Part.Height = Height; Part.CellSizeCm = Domain.CellSizeCm;
        Part.Profile = Domain.Profile;
        Part.BuildKey = FString::Printf(TEXT("%s|tile:%lld,%lld|generation:%s"), *Domain.BuildKey,
            static_cast<long long>(TileX), static_cast<long long>(TileY),
            *SourceGeneration.ToString(EGuidFormats::Digits));
        Part.Blocked.Reserve(Width * Height); Part.Reasons.Reserve(Width * Height);
        Part.GroundHeightCm.Reserve(Width * Height); Part.CornerHeightsCm.Reserve(Width * Height * 4);
        for (int64 Y = FirstY; Y < LastY; ++Y)
            for (int64 X = FirstX; X < LastX; ++X)
            {
                int32 Cell = INDEX_NONE;
                check(PreparedCell(Domain, MinGlobalX, MinGlobalY, X, Y, Cell));
                Part.Blocked.Add(Domain.Blocked[Cell]); Part.Reasons.Add(Domain.Reasons[Cell]);
                Part.GroundHeightCm.Add(Domain.GroundHeightCm[Cell]);
                for (int32 Corner = 0; Corner < 4; ++Corner) Part.CornerHeightsCm.Add(Domain.CornerHeightsCm[Cell * 4 + Corner]);
            }
        Part.UnsupportedSources = 0;
        for (uint8 Reason : Part.Reasons)
            if (EFlowNavigationCellReason(Reason) == EFlowNavigationCellReason::Unsupported) ++Part.UnsupportedSources;
        return Part;
    };
    for (int64 TileY = MinTileY; TileY <= MaxTileY; ++TileY)
        for (int64 TileX = MinTileX; TileX <= MaxTileX; ++TileX)
        {
            if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
            const auto Part = MakePart(TileX, TileY);
            Hierarchy::FTileTopology Facts;
            const double Started = FPlatformTime::Seconds();
            const auto Status = Hierarchy::PrepareTile(Part, {TileX, TileY},
                uint16(FMath::Max<int64>(MinGlobalX, TileX * FlowNavigationTileCells) - TileX * FlowNavigationTileCells),
                uint16(FMath::Max<int64>(MinGlobalY, TileY * FlowNavigationTileCells) - TileY * FlowNavigationTileCells), Facts);
            TopologySeconds += FPlatformTime::Seconds() - Started;
            if (!Status) { Error = UTF8_TO_TCHAR(Status.Error.c_str()); return false; }
            Summaries.push_back(MoveTemp(Facts.Summary));
        }
    if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
    std::vector<Hierarchy::FTileAnchorSet> AnchorSets;
    const double AnchorsStarted = FPlatformTime::Seconds();
    const auto AnchorsStatus = Hierarchy::PrepareAnchorSets(Summaries, AnchorSets, Limits);
    TopologySeconds += FPlatformTime::Seconds() - AnchorsStarted;
    if (!AnchorsStatus) { Error = UTF8_TO_TCHAR(AnchorsStatus.Error.c_str()); return false; }
    if (AnchorSets.size() != Summaries.size())
    { Error = TEXT("Paired anchor preparation omitted a tile."); return false; }
    size_t SummaryIndex = 0;
    for (int64 TileY = MinTileY; TileY <= MaxTileY; ++TileY)
        for (int64 TileX = MinTileX; TileX <= MaxTileX; ++TileX)
        {
            if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
            const int64 TileCellX = TileX * FlowNavigationTileCells, TileCellY = TileY * FlowNavigationTileCells;
            const int64 FirstX = FMath::Max<int64>(MinGlobalX, TileCellX);
            const int64 FirstY = FMath::Max<int64>(MinGlobalY, TileCellY);
            const int64 LastX = FMath::Min<int64>(MaxGlobalX, TileCellX + FlowNavigationTileCells);
            const int64 LastY = FMath::Min<int64>(MaxGlobalY, TileCellY + FlowNavigationTileCells);
            const int32 Width = int32(LastX - FirstX), Height = int32(LastY - FirstY);
            const auto Part = MakePart(TileX, TileY);
            TArray<uint8> Bytes;
            if (!SerializeFlowNavigationDomain(Part, Bytes, Error)) return false;
            Hierarchy::FTileTopology TileTopology;
            const double TopologyStarted=FPlatformTime::Seconds();
            const auto& Anchors = AnchorSets[SummaryIndex];
            if (!(Anchors.Tile == Hierarchy::FTileKey{TileX, TileY}))
            { Error = TEXT("Paired anchor tile order is not canonical."); return false; }
            const auto TileStatus = Hierarchy::PrepareAnchoredTile(Part, {TileX, TileY},
                uint16(FirstX - TileCellX), uint16(FirstY - TileCellY), Anchors.Anchors, TileTopology, Limits);
            TopologySeconds+=FPlatformTime::Seconds()-TopologyStarted;
            if (!TileStatus) { Error = UTF8_TO_TCHAR(TileStatus.Error.c_str()); return false; }
            TArray<uint8> TopologyBytes;
            if (!Hierarchy::SerializeTileTopology(TileTopology, TopologyBytes, Error)) return false;
            Summaries[SummaryIndex++] = MoveTemp(TileTopology.Summary);
            const FString ObjectName = FString::Printf(TEXT("T_%s_%s"), *CoordinateName(TileX), *CoordinateName(TileY));
            const FString PackageName = Root + TEXT("/") + ObjectName;
            UPackage* Package = CreatePackage(*PackageName);
            UFlowNavigationTerrainChunk* Chunk = NewObject<UFlowNavigationTerrainChunk>(Package, *ObjectName,
                RF_Public | RF_Transactional);
            // Track ownership before any validation/save can fail, so rollback
            // releases the current candidate as well as earlier saved chunks.
            CandidateAssets.Emplace(Chunk);
            Chunk->DomainGuid = DomainGuid; Chunk->GridGeneration = GridGeneration;
            Chunk->SourceGeneration = SourceGeneration; Chunk->SchemaVersion = FlowNavigationChunkSchemaVersion;
            Chunk->PreparationVersion = FlowNavigationPreparationVersion;
            Chunk->HierarchyVersion = FlowNavigationHierarchySchemaVersion;
            Chunk->BuildKey = Domain.BuildKey; Chunk->ProfilePath = ProfilePath;
            Chunk->ProfileSnapshot = Domain.Profile; Chunk->CellSizeCm = Domain.CellSizeCm;
            Chunk->GridOriginCm = GridOrigin; Chunk->FirstGlobalCellX = FirstX; Chunk->FirstGlobalCellY = FirstY;
            Chunk->Tile.X = TileX; Chunk->Tile.Y = TileY;
            Chunk->LocalMinX = int32(FirstX - TileCellX); Chunk->LocalMinY = int32(FirstY - TileCellY);
            Chunk->ValidWidth = Width; Chunk->ValidHeight = Height;
            Chunk->ValidCellRows.Init(0, FlowNavigationTileCells);
            const uint64 WidthMask = Width == 64 ? MAX_uint64 : ((uint64(1) << Width) - 1);
            for (int32 Y = Chunk->LocalMinY; Y < Chunk->LocalMinY + Height; ++Y)
                Chunk->ValidCellRows[Y] = WidthMask << Chunk->LocalMinX;
            Chunk->TerrainBytes = MoveTemp(Bytes); Chunk->TerrainRevision = 1; Chunk->ContentHash = Sha(Chunk->TerrainBytes);
            Chunk->TopologyBytes = MoveTemp(TopologyBytes); Chunk->TopologyHash = Sha(Chunk->TopologyBytes);
            Chunk->BorderWest = VerticalBorder(Domain, MinGlobalX, MinGlobalY, TileCellX, TileY);
            Chunk->BorderEast = VerticalBorder(Domain, MinGlobalX, MinGlobalY, TileCellX + FlowNavigationTileCells, TileY);
            Chunk->BorderSouth = HorizontalBorder(Domain, MinGlobalX, MinGlobalY, TileCellY, TileX);
            Chunk->BorderNorth = HorizontalBorder(Domain, MinGlobalX, MinGlobalY, TileCellY + FlowNavigationTileCells, TileX);
            if (!ValidateFlowNavigationChunk(*Chunk, Error)) return false;
            FFlowNavigationChunkReference& Reference = References.AddDefaulted_GetRef();
            Reference.Tile = Chunk->Tile; Reference.LocalMinX = Chunk->LocalMinX; Reference.LocalMinY = Chunk->LocalMinY;
            Reference.ValidWidth = Width; Reference.ValidHeight = Height; Reference.TerrainRevision = Chunk->TerrainRevision;
            Reference.ContentHash = Chunk->ContentHash; Reference.BorderWest = Chunk->BorderWest; Reference.BorderEast = Chunk->BorderEast;
            Reference.BorderSouth = Chunk->BorderSouth; Reference.BorderNorth = Chunk->BorderNorth; Reference.Chunk = Chunk;
            Reference.TerrainPayloadBytes = Chunk->TerrainBytes.Num(); Reference.TopologyPayloadBytes = Chunk->TopologyBytes.Num();
            Reference.TopologyHash = Chunk->TopologyHash;
        }
    if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
    Hierarchy::FGraph Graph;
    const double GraphStarted=FPlatformTime::Seconds();
    const auto GraphStatus = Hierarchy::PrepareGraph(Summaries, Graph, Limits);
    TopologySeconds+=FPlatformTime::Seconds()-GraphStarted;
    if (!GraphStatus) { Error = UTF8_TO_TCHAR(GraphStatus.Error.c_str()); return false; }
    Summaries.clear(); AnchorSets.clear();
    const FString TopologyPackageName = Root + TEXT("/CoarseTopology");
    UPackage* TopologyPackage = CreatePackage(*TopologyPackageName);
    auto* CoarseTopology = NewObject<UFlowNavigationCoarseTopologyData>(TopologyPackage, TEXT("CoarseTopology"),
        RF_Public | RF_Transactional);
    CandidateAssets.Emplace(CoarseTopology);
    CoarseTopology->DomainGuid = DomainGuid; CoarseTopology->GridGeneration = GridGeneration;
    CoarseTopology->SourceGeneration = SourceGeneration; CoarseTopology->HierarchyVersion = FlowNavigationHierarchySchemaVersion;
    CoarseTopology->ProfilePath = ProfilePath; CoarseTopology->ProfileSnapshot = Domain.Profile;
    CoarseTopology->CellSizeCm = Domain.CellSizeCm; CoarseTopology->GridOriginCm = GridOrigin;
    if (!Hierarchy::SerializeCoarseTopology(Graph, CoarseTopology->TopologyBytes, Error)) return false;
    CoarseTopology->ContentHash = Sha(CoarseTopology->TopologyBytes);
    // No package is saved until both preparation phases and complete graph
    // validation succeed. Save only this unique immutable candidate generation.
    for (const auto& Reference : References)
    {
        if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
        if (!CandidateStillCurrent()) return false;
        auto* Chunk = Reference.Chunk.Get();
        if (!Chunk) { Error = TEXT("Generated chunk candidate lost its owned package."); return false; }
        if (!SaveCandidate(*Chunk, Chunk->GetOutermost()->GetName())) return false;
    }
    if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
    if (!CandidateStillCurrent()) return false;
    if (!SaveCandidate(*CoarseTopology, TopologyPackageName)) return false;
    if (ShouldCancel()) { Error = TEXT("Build cancelled."); return false; }
    if (!CandidateStillCurrent()) return false;
    FActorSpawnParameters Spawn; Spawn.OverrideLevel = Volume.GetLevel(); Spawn.ObjectFlags |= RF_Transactional;
    Manifest = Volume.GetWorld()->SpawnActor<AFlowNavigationChunkManifest>(Spawn);
    if (!Manifest) { Error = TEXT("Could not create the generated chunk manifest candidate."); return false; }
    Manifest->SetOwner(&Volume); Manifest->SetActorHiddenInGame(true); Manifest->Modify();
    Manifest->DomainGuid = DomainGuid; Manifest->GridGeneration = GridGeneration;
    Manifest->SourceGeneration = SourceGeneration; Manifest->SchemaVersion = FlowNavigationChunkSchemaVersion;
    Manifest->PreparationVersion = FlowNavigationPreparationVersion; Manifest->BuildKey = Domain.BuildKey;
    Manifest->ProfilePath = ProfilePath; Manifest->ProfileSnapshot = Domain.Profile;
    Manifest->CellSizeCm = Domain.CellSizeCm; Manifest->GridOriginCm = GridOrigin;
    Manifest->MinGlobalCellX = MinGlobalX; Manifest->MinGlobalCellY = MinGlobalY;
    Manifest->CellCountX = Domain.Width; Manifest->CellCountY = Domain.Height;
    Manifest->Revision = IsValid(OldManifest) ? OldManifest->Revision + 1 : 1;
    Manifest->bCurrent = true; Manifest->Chunks = MoveTemp(References);
    Manifest->HierarchyVersion = FlowNavigationHierarchySchemaVersion; Manifest->PreparedBoundsCm = Domain.BuildBoundsCm;
    Manifest->CoarseTopology = CoarseTopology; Manifest->TopologyHash = CoarseTopology->ContentHash;
    Manifest->TopologyPayloadBytes = CoarseTopology->TopologyBytes.Num();
    // Saves and cancellation callbacks can reenter editor source changes while
    // ordinary invalidation is suppressed by bBuilding. Seal the actual collision
    // source again at the publication boundary, after those callbacks. Do not
    // invoke a caller callback inside this final synchronous commit check.
    if (!CandidateStillCurrent()) return false;
    FString FinalSourceKey;
    if (!CaptureKey(Volume, FinalSourceKey, Error, [] { return false; }, true))
    { bSourceChanged = true; return false; }
    if (FinalSourceKey != Domain.BuildKey)
    { bSourceChanged = true; Error = TEXT("Source changed during chunk generation - rebuild."); return false; }
    if (!CandidateStillCurrent()) return false;
    if (!Manifest->BuildPackedTiles(Error)) return false;
    if (!Service.PublishChunkManifest(Volume, *Manifest, Error))
        return false;
    bPublished = true;
    UE_LOG(LogFlowNavigationBuild,Display,TEXT("U2C partition: %d chunks, topology %.3f ms, asset saves %.3f ms, partition/validation/publication %.3f ms, total %.3f ms"),
        Manifest->Chunks.Num(),1000*TopologySeconds,1000*SaveSeconds,
        1000*(FPlatformTime::Seconds()-PartitionStarted-TopologySeconds-SaveSeconds),
        1000*(FPlatformTime::Seconds()-PartitionStarted));
    return true;
}
catch (const std::exception& Exception)
{
    // The candidate scope has already released unpublished objects. Returning
    // through the normal late-failure path preserves the previous generation.
    Error = FString::Printf(TEXT("Chunk generation failed: %s"), UTF8_TO_TCHAR(Exception.what()));
    return false;
}
}

bool BuildTerrain(AFlowNavigationBoundsVolume& Volume, FString& Error, TFunctionRef<bool()> ShouldCancel) try
{
    TRACE_CPUPROFILER_EVENT_SCOPE(FlowNavigation_TerrainBuild);
    check(IsInGameThread()); Error.Reset();
    if (bBuilding || !Volume.GetWorld() || Volume.GetWorld()->WorldType != EWorldType::Editor)
    { Error = TEXT("Terrain builds require an idle editor world."); return false; }
    auto* Service = Volume.GetWorld()->GetSubsystem<UFlowNavigationWorldSubsystem>();
    if (!Service) { Error = TEXT("Terrain service is unavailable."); return false; }
    TGuardValue<bool> Guard(bBuilding, true);
    const auto OldState = Volume.GetBuildState(); const FString OldStatus = Volume.GetBuildStatus();
    Volume.Modify(); Volume.SetBuildState(EFlowNavigationBuildState::Building, TEXT("Building")); Service->OnDomainsChanged.Broadcast();
    bool bCancelled = false;
    const auto Cancel = [&] { bCancelled = bCancelled || ShouldCancel(); return bCancelled; };
    const auto Fail = [&]
    {
        if (bCancelled)
        {
            FString CurrentError;
            if (OldState != EFlowNavigationBuildState::Ready || ValidateTerrainSource(Volume, CurrentError)) Volume.SetBuildState(OldState, OldStatus);
            else Service->MarkStale(Volume);
        }
        else { Service->MarkStale(Volume); Volume.SetBuildState(EFlowNavigationBuildState::Failed, TEXT("Failed: ") + Error); }
        Service->OnDomainsChanged.Broadcast(); return false;
    };
    if (!Volume.Profile) { Error = TEXT("Assign a profile."); return Fail(); }
    const auto Options = OptionsFor(Volume); UnrealFlow::Geometry::FRawGeometry Raw;
    FIntPoint Dimensions;
    if (!UnrealFlow::Geometry::PreparationDimensions(Options.BoundsCm,Volume.CellSizeCm,Dimensions,Error,
        PreparationCapacity(Volume))) return Fail();
    const double Start=FPlatformTime::Seconds();
    if (!UnrealFlow::Geometry::GatherCollision(*Volume.GetWorld(), Options, Raw, Error, Cancel) || !HasCapturedTerrain(Raw, Error)) return Fail();
    const bool bHierarchyKey = Volume.StorageMode == EFlowNavigationStorageMode::ChunkedExperimental;
    const FString Key = bHierarchyKey
        ? UnrealFlow::Geometry::ComputeHierarchyGeometryBuildKey(Raw, Options, Volume.Profile->Agent, Volume.CellSizeCm, Volume.Profile->GetPathName())
        : UnrealFlow::Geometry::ComputeGeometryBuildKey(Raw, Options, Volume.Profile->Agent, Volume.CellSizeCm, Volume.Profile->GetPathName());
    const double Captured=FPlatformTime::Seconds();
    TSharedPtr<const FFlowNavigationPreparedDomain> Prepared;
    if (!UnrealFlow::Geometry::PrepareDomain(Raw, Options, Volume.Profile->Agent, Volume.CellSizeCm, Key, Prepared, Error,
        Cancel, PreparationCapacity(Volume))) return Fail();
    const double PreparedAt=FPlatformTime::Seconds();
    FString CurrentKey;
    if (!CaptureKey(Volume, CurrentKey, Error, Cancel, bHierarchyKey) || CurrentKey != Key)
    { if (Error.IsEmpty()) Error = TEXT("Source changed during build - rebuild."); return Fail(); }
    if (Cancel()) { Error = TEXT("Build cancelled."); return Fail(); }
    const double Rechecked=FPlatformTime::Seconds();
    bool bChunkSourceChanged = false;
    if (Volume.StorageMode == EFlowNavigationStorageMode::Dense)
    {
        if (!Service->PublishDomain(Volume, Prepared, Error)) return Fail();
    }
    else if (!PartitionAndPublishChunks(Volume, *Prepared, *Service, Error, Cancel, bChunkSourceChanged))
    {
        // Candidate generation packages are immutable and may remain for Undo-safe
        // bounded cleanup later. An ordinary candidate failure retains the prior
        // live generation. An observed source edit must mark its data stale.
        if (OldState == EFlowNavigationBuildState::Ready && !bChunkSourceChanged
            && IsValid(Volume.GetChunkManifest())
            && Volume.GetChunkManifest()->bCurrent)
        {
            Volume.SetBuildState(OldState, OldStatus); Service->OnDomainsChanged.Broadcast(); return false;
        }
        return Fail();
    }
    UE_LOG(LogFlowNavigationBuild,Display,TEXT("Terrain %dx%d, %d triangles: capture %.1f ms, prepare %.1f ms, recheck %.1f ms, publish %.1f ms"),
        Dimensions.X,Dimensions.Y,Raw.Triangles.Num(),1000*(Captured-Start),1000*(PreparedAt-Captured),
        1000*(Rechecked-PreparedAt),1000*(FPlatformTime::Seconds()-Rechecked));
    if (GEditor) GEditor->RedrawLevelEditingViewports();
    return true;
}
catch (const std::exception& Exception)
{
    Error = FString::Printf(TEXT("Terrain preparation failed: %s"), UTF8_TO_TCHAR(Exception.what()));
    if (auto* W = Volume.GetWorld()) if (auto* Service = W->GetSubsystem<UFlowNavigationWorldSubsystem>())
    {
        Service->MarkStale(Volume);
        Volume.SetBuildState(EFlowNavigationBuildState::Failed, TEXT("Failed: ") + Error);
        Service->OnDomainsChanged.Broadcast();
    }
    return false;
}
void RegisterEditorTools() { Tools = MakeUnique<FEditorTools>(); Tools->Start(); }
void UnregisterEditorTools() { if (Tools) Tools->Stop(); Tools.Reset(); }
}
#undef LOCTEXT_NAMESPACE
