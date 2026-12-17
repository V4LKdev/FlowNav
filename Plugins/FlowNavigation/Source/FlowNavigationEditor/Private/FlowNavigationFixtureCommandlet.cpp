#include "FlowNavigationFixtureCommandlet.h"
#include "FlowNavigationEditorTools.h"
#include "FlowNavigationBoundsVolume.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationProfile.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/PackageName.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"
#include "UObject/StrongObjectPtr.h"

DEFINE_LOG_CATEGORY_STATIC(LogFlowNavigationFixture,Log,All);

UFlowNavigationFixtureCommandlet::UFlowNavigationFixtureCommandlet()
{ IsClient=false; IsServer=false; IsEditor=true; LogToConsole=true; ShowErrorCount=true; }

int32 UFlowNavigationFixtureCommandlet::Main(const FString& Parameters)
{
    int32 Cells=160;
    FParse::Value(*Parameters,TEXT("Cells="),Cells);
    if (Cells!=160 && Cells!=2000)
    { UE_LOG(LogFlowNavigationFixture,Error,TEXT("Supported disposable fixtures are Cells=160 or Cells=2000.")); return 1; }
    const FString Id=FGuid::NewGuid().ToString(EGuidFormats::Digits);
    const FString ShortName=TEXT("U2C_")+FString::FromInt(Cells)+TEXT("_")+Id;
    const FString PackageName=TEXT("/Game/__FlowNavigationAutomation/")+ShortName;
    const FString Filename=FPackageName::LongPackageNameToFilename(PackageName,FPackageName::GetMapPackageExtension());
    if (IFileManager::Get().FileExists(*Filename)) return 2; // Never overwrite user or prior fixture data.
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Filename),true);
    UPackage* Package=CreatePackage(*PackageName);
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreateNavigation(false)
        .CreateAISystem(false).ShouldSimulatePhysics(false).EnableTraceCollision(true).CreateFXSystem(false);
    TStrongObjectPtr<UWorld> World(UWorld::CreateWorld(EWorldType::Editor,false,FName(*ShortName),Package,
        false,ERHIFeatureLevel::Num,&Init));
    if (!World) return 3;
    GEngine->CreateNewWorldContext(EWorldType::Editor).SetCurrentWorld(World.Get());
    ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World.Get()); };
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
    if (!Cube) return 4;
    const double Shift=Cells==160 ? 1600. : 0.;
    const auto AddBox=[&](FName Name,FVector Position,FVector Scale)
    {
        auto* Actor=World->SpawnActor<AActor>();
        auto* Mesh=NewObject<UStaticMeshComponent>(Actor,Name);
        Actor->SetRootComponent(Mesh); Actor->AddInstanceComponent(Mesh);
        Mesh->SetStaticMesh(Cube); Mesh->SetMobility(EComponentMobility::Static);
        Mesh->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
        Mesh->SetCollisionResponseToAllChannels(ECR_Block); Mesh->SetCanEverAffectNavigation(false);
        Mesh->SetWorldTransform(FTransform(FQuat::Identity,Position,Scale)); Mesh->RegisterComponent();
    };
    AddBox(TEXT("DisposableFloor"),FVector(Shift,Shift,-10),FVector(Cells+8,Cells+8,.2));
    if (Cells==160)
        AddBox(TEXT("BlockedDiagonalCorner"),FVector(-50,50,100),FVector(.9,.9,2));
    auto* Bounds=World->SpawnActor<AFlowNavigationBoundsVolume>();
    Bounds->Profile=NewObject<UFlowNavigationProfile>(Package,TEXT("FixtureProfile"),RF_Public|RF_Standalone);
    Bounds->Profile->Agent.RadiusCm=25; Bounds->Profile->Agent.HeightCm=100;
    Bounds->CellSizeCm=100; Bounds->StorageMode=EFlowNavigationStorageMode::ChunkedExperimental;
    Bounds->SetActorLocation(FVector(0,0,100));
    FString Error;
    if (Cells==160)
    {
        // Establish the native domain lattice, then change coverage through the
        // normal bounds workflow. Rebuild must retain existing tile addresses.
        Bounds->GetBoundsComponent()->SetBoxExtent(FVector(6400,6400,200));
        if (!UE::FlowNavigation::BuildTerrain(*Bounds,Error,[] { return false; })) return 9;
        Bounds->SetActorLocation(FVector(Shift,Shift,100));
    }
    Bounds->GetBoundsComponent()->SetBoxExtent(FVector(Cells*50.,Cells*50.,200));
    const double Started=FPlatformTime::Seconds();
    if (!UE::FlowNavigation::BuildTerrain(*Bounds,Error,[] { return false; }))
    { UE_LOG(LogFlowNavigationFixture,Error,TEXT("Fixture build failed: %s"),*Error); return 5; }
    const double Built=FPlatformTime::Seconds();
    const auto* Manifest=Bounds->GetChunkManifest();
    const int32 Expected=Cells==160 ? 9 : 1024;
    if (!Manifest || Manifest->Chunks.Num()!=Expected)
    { UE_LOG(LogFlowNavigationFixture,Error,TEXT("Fixture tile layout differs from its literal expectation.")); return 6; }
    Package->ThisContainsMap(); World->SetFlags(RF_Public|RF_Standalone);
    FSavePackageArgs Save; Save.TopLevelFlags=RF_Public|RF_Standalone; Save.SaveFlags=SAVE_NoError;
    if (!UPackage::SavePackage(Package,World.Get(),*Filename,Save)) return 7;
    const double Saved=FPlatformTime::Seconds();
    const FString Receipt=FString::Printf(TEXT("{\"map\":\"%s\",\"cells\":%d,\"tiles\":%d,\"build_ms\":%.6f,\"map_save_ms\":%.6f,\"domain\":\"%s\",\"grid\":\"%s\",\"source\":\"%s\"}\n"),
        *PackageName,Cells,Expected,1000*(Built-Started),1000*(Saved-Built),
        *Manifest->DomainGuid.ToString(),*Manifest->GridGeneration.ToString(),*Manifest->SourceGeneration.ToString());
    const FString ReceiptDir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("Automation/U2CFixtures"));
    IFileManager::Get().MakeDirectory(*ReceiptDir,true);
    const FString ReceiptPath=FPaths::Combine(ReceiptDir,ShortName+TEXT(".json"));
    if (!FFileHelper::SaveStringToFile(Receipt,*ReceiptPath)) return 8;
    UE_LOG(LogFlowNavigationFixture,Display,TEXT("Fixture receipt: %s\n%s"),*ReceiptPath,*Receipt);
    return 0;
}
