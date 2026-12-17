#include "FlowNavigationMassGroup.h"
#include "FlowNavigationMassSpawnLayout.h"
#include "EngineUtils.h"
#include "FlowNavigationMassFragments.h"
#include "FlowNavigationMassSurface.h"
#include "FlowNavigationMassTrait.h"
#include "FlowNavigationFieldSnapshot.h"
#include "FlowNavigationChunkData.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "FlowNavigationWorldSubsystem.h"
#include "Components/BoxComponent.h"
#include "CoreGlobals.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "MassCommandBuffer.h"
#include "MassCommonFragments.h"
#include "MassEntityQuery.h"
#include "MassExecutionContext.h"
#include "MassEntityConfigAsset.h"
#include "MassEntityTemplateRegistry.h"
#include "MassSpawnLocationProcessor.h"
#include "MassSpawnerSubsystem.h"
#include "MassSpawnerTypes.h"

namespace Surface = UE::FlowNavigation::Mass;

namespace
{
// Snapshot current Mass transforms once when a group is ready to spawn. A group
// can have walked into this box from anywhere, even under a different goal.
class FSpawnOccupancy
{
public:
    FSpawnOccupancy(FMassEntityManager& Manager, const FGuid& Domain, const FBox& Box, double NewRadius)
        : Origin(Box.Min), BucketSize(1.)
    {
        FMassEntityQuery Query(Manager.AsShared());
        Query.AddRequirement<FTransformFragment>(EMassFragmentAccess::ReadOnly);
        Query.AddSharedRequirement<FFlowNavigationMassGroupFragment>(EMassFragmentAccess::ReadOnly);
        FMassExecutionContext Context(Manager, 0.f, false);
        Query.ForEachEntityChunk(Context, [&](FMassExecutionContext& Chunk)
        {
            const auto& Group = Chunk.GetSharedFragment<FFlowNavigationMassGroupFragment>();
            if (Group.AvoidanceDomainGuid != Domain || !Group.Owner.IsValid()) return;
            const double Clearance = NewRadius + Group.AgentRadiusCm;
            const auto Transforms = Chunk.GetFragmentView<FTransformFragment>();
            for (auto It = Chunk.CreateEntityIterator(); It; ++It)
            {
                const FVector P = Transforms[It].GetTransform().GetLocation();
                if (P.X < Box.Min.X - Clearance || P.X > Box.Max.X + Clearance
                    || P.Y < Box.Min.Y - Clearance || P.Y > Box.Max.Y + Clearance) continue;
                Bodies.Add({FVector2D(P), FMath::Square(Clearance), INDEX_NONE});
                BucketSize = FMath::Max(BucketSize, Clearance);
            }
        });
        for (int32 I = 0; I < Bodies.Num(); ++I)
        {
            int32& Head = Heads.FindOrAdd(Cell(Bodies[I].Center), INDEX_NONE);
            Bodies[I].Next = Head;
            Head = I;
        }
    }

    bool Overlaps(const FVector& Position) const
    {
        if (Bodies.IsEmpty()) return false;
        const FVector2D XY(Position);
        const FInt64Point Center = Cell(XY);
        for (int32 Y = -1; Y <= 1; ++Y)
            for (int32 X = -1; X <= 1; ++X)
                if (const int32* Head = Heads.Find(Center + FInt64Point(X,Y)))
                    for (int32 I = *Head; I != INDEX_NONE; I = Bodies[I].Next)
                        if (FVector2D::DistSquared(XY, Bodies[I].Center) < Bodies[I].ClearanceSquared) return true;
        return false;
    }

private:
    FInt64Point Cell(const FVector2D& Position) const
    {
        const FVector2D P = (Position - Origin) / BucketSize;
        return FInt64Point(FMath::FloorToInt64(P.X), FMath::FloorToInt64(P.Y));
    }

    struct FBody { FVector2D Center; double ClearanceSquared; int32 Next; };
    FVector2D Origin;
    double BucketSize;
    TArray<FBody> Bodies;
    TMap<FInt64Point, int32> Heads;
};
}

AFlowNavigationMassGroup::AFlowNavigationMassGroup()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    SpawnBounds = CreateDefaultSubobject<UBoxComponent>(TEXT("SpawnBounds"));
    SpawnBounds->InitBoxExtent(FVector(1600,1600,250));
    SpawnBounds->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SpawnBounds->SetCanEverAffectNavigation(false);
    SpawnBounds->SetHiddenInGame(true);
    RootComponent = SpawnBounds;
}

#if WITH_EDITOR
void AFlowNavigationMassGroup::PostActorCreated()
{
    Super::PostActorCreated();
    if (IsTemplate() || !GetWorld() || GetWorld()->WorldType != EWorldType::Editor) return;
    // Placement defaults live on the new native instance. Existing levels, templates
    // and Blueprint subclasses retain their authored counts, bounds and avoidance.
    if (GetClass() == StaticClass() && GetArchetype() == GetClass()->GetDefaultObject() && HasAnyFlags(RF_Transactional))
    {
        Count = 64;
        bUseOrcaAvoidance = true;
        SpawnBounds->SetBoxExtent(FVector(450, 450, 250));
    }
    if (Goal) return;
    AFlowNavigationGoal* Candidate = nullptr;
    for (TActorIterator<AFlowNavigationGoal> It(GetWorld()); It; ++It)
    {
        if (It->GetLevel() != GetLevel()) continue;
        if (Candidate) return;
        Candidate = *It;
    }
    Goal = Candidate;
}
#endif

void AFlowNavigationMassGroup::BeginPlay()
{
    Super::BeginPlay();
    TrySpawn();
}

void AFlowNavigationMassGroup::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    TrySpawn();
}

void AFlowNavigationMassGroup::SetMovementDebugEnabled(bool bEnabled)
{
    if (bCaptureMovementDebug == bEnabled) return;
    bCaptureMovementDebug = bEnabled;
    MovementDebug = {};
}

const FFlowNavigationMassMovementDebug* AFlowNavigationMassGroup::GetMovementDebug() const
{
    return bCaptureMovementDebug && UsesFlowAvoidance() && MovementDebug.Frame != MAX_uint64
        && GFrameCounter - MovementDebug.Frame <= 1 ? &MovementDebug : nullptr;
}

void AFlowNavigationMassGroup::TrySpawn()
{
    if (!Entities.IsEmpty()) { SetActorTickEnabled(false); return; }
    UWorld* World = GetWorld();
    if (!World || !World->IsGameWorld()) return;
    const auto Fail = [&](const TCHAR* Message) { ReleaseSpawnDemand(); Status = Message; SetActorTickEnabled(false); };
    if (!IsValid(Goal) || Goal->GetWorld() != World) { Fail(TEXT("Assign a goal in this world")); return; }
    if (FormationShape != EFlowFormationShape::Loose && !FormationHandle.IsValid())
    {
        FString Error;
        if (!EnsureFormation(Error)) { Fail(*Error); return; }
    }
    if (Count < 1 || Count > 2000 || !FMath::IsFinite(SpacingCm) || SpacingCm <= 0
        || !FMath::IsFinite(SpeedCmPerSecond) || SpeedCmPerSecond <= 0 || SpeedCmPerSecond > 1000
        || MeshScale.ContainsNaN() || MeshScale.GetMin() <= 0)
    { Fail(TEXT("Invalid group settings")); return; }
    auto* Requests = World->GetSubsystem<UFlowNavigationRequestSubsystem>();
    auto* Domains = World->GetSubsystem<UFlowNavigationWorldSubsystem>();
    auto* Spawner = World->GetSubsystem<UMassSpawnerSubsystem>();
    if (!Requests || !Domains || !Spawner || Spawner->GetEntityManagerChecked().IsProcessing())
    { Status = TEXT("Waiting for Mass"); return; }
    const FBox Box = SpawnBounds->CalcBounds(SpawnBounds->GetComponentTransform()).GetBox();
    if (!Box.IsValid || Box.Min.ContainsNaN() || Box.Max.ContainsNaN()) { Fail(TEXT("Invalid spawn bounds")); return; }
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
    const FGuid DomainGuid = Requests->GetRequestDomainGuid(Goal->GetRequestHandle());
    const bool bChunked = Requests->IsChunkedRequest(Goal->GetRequestHandle());
    TArray<TSharedPtr<const FFlowNavigationPreparedDomain>> ChunkTerrains;
    TSharedPtr<const FFlowNavigationFieldSnapshot> DenseField;
    if (!bChunked)
    {
        // Use the same published occupancy as the follower, including active stamps.
        DenseField = Requests->PinField(Goal->GetRequestHandle());
        if (DenseField) Domain = DenseField->GetDomain();
    }
    if (bChunked)
    {
        if (!(SpawnRequest==Goal->GetRequestHandle()))
        { ReleaseSpawnDemand(); SpawnRequest=Goal->GetRequestHandle(); }
        if (const auto* Manifest = Domains->GetChunkManifest(DomainGuid))
        {
            const FBox& Coverage = Manifest->PreparedBoundsCm;
            if (Coverage.IsValid && (Box.Max.X <= Coverage.Min.X || Box.Min.X >= Coverage.Max.X
                || Box.Max.Y <= Coverage.Min.Y || Box.Min.Y >= Coverage.Max.Y))
            { Fail(TEXT("Spawn area is outside terrain")); return; }
        }
        Requests->SubmitChunkRegion(SpawnRequest,Box,GetUniqueID());
        ChunkTerrains=Requests->PinChunkSpawnTerrains(SpawnRequest,Box,GetUniqueID());
        // A hierarchical region is returned only when its complete intersecting
        // terrain is resident. Partial loading must not shrink the spawn area.
        if (!ChunkTerrains.IsEmpty()) Domain=ChunkTerrains[0];
    }
    if (!Domain)
    {
        Status = bChunked ? TEXT("Loading spawn tiles") : Goal->GetRequestStatus();
        return;
    }
    auto* SourceConfig = EntityConfig.LoadSynchronous();
    if (!SourceConfig) { Fail(TEXT("Assign a Mass Entity Config")); return; }
    const auto* Trait = Cast<UFlowNavigationMassTrait>(SourceConfig->FindTrait(UFlowNavigationMassTrait::StaticClass()));
    if (!Trait || Trait->StaticMeshInstanceDesc.Meshes.Num()!=1 || !Trait->StaticMeshInstanceDesc.Meshes[0].Mesh)
    { Fail(TEXT("Config needs Flow Navigation Mass and one mesh")); return; }
    UStaticMesh* VisualMesh = Mesh ? Mesh.Get() : Trait->StaticMeshInstanceDesc.Meshes[0].Mesh.Get();
    FFlowNavigationMassBody Body;
    if (!Trait->MeasureBody(*VisualMesh, MeshScale, Body))
    { Fail(TEXT("Cannot measure the Mass mesh. Check the mesh, its transform offsets and scale.")); return; }
    const double Radius = Body.RadiusCm;
    if (Radius > Domain->Profile.RadiusCm + .001 || Body.HeightCm > Domain->Profile.HeightCm + .001)
    {
        Fail(*FString::Printf(TEXT("Mesh needs radius %.2f cm and height %.2f cm. Terrain profile allows %.2f cm and %.2f cm. Adjust the mesh scale or rebuild with a larger profile."),
            Radius, Body.HeightCm, Domain->Profile.RadiusCm, Domain->Profile.HeightCm));
        return;
    }
    const double Offset = Body.GroundOffsetCm;
    if (ChunkTerrains.IsEmpty() && (Box.Max.X<Domain->OriginCm.X || Box.Max.Y<Domain->OriginCm.Y
        || Box.Min.X>=Domain->OriginCm.X+Domain->Width*Domain->CellSizeCm
        || Box.Min.Y>=Domain->OriginCm.Y+Domain->Height*Domain->CellSizeCm))
    { Fail(TEXT("Spawn area is outside terrain")); return; }
    // Clamp in floating point before converting editor-authored coordinates to
    // indices, including distant bounds and very large spacing values.
    const double RequestedStride=FMath::CeilToDouble(FMath::Max<double>(SpacingCm,2*Domain->Profile.RadiusCm)/Domain->CellSizeCm);
    const int32 Stride=int32(FMath::Clamp(RequestedStride,1.,double(FMath::Max(Domain->Width,Domain->Height))));
    const int32 MinX=FMath::CeilToInt(FMath::Clamp((Box.Min.X-Domain->OriginCm.X)/Domain->CellSizeCm-.5,0.,double(Domain->Width-1)));
    const int32 MinY=FMath::CeilToInt(FMath::Clamp((Box.Min.Y-Domain->OriginCm.Y)/Domain->CellSizeCm-.5,0.,double(Domain->Height-1)));
    const int32 MaxX=FMath::FloorToInt(FMath::Clamp((Box.Max.X-Domain->OriginCm.X)/Domain->CellSizeCm-.5,0.,double(Domain->Width-1)));
    const int32 MaxY=FMath::FloorToInt(FMath::Clamp((Box.Max.Y-Domain->OriginCm.Y)/Domain->CellSizeCm-.5,0.,double(Domain->Height-1)));
    const FSpawnOccupancy Occupancy(Spawner->GetEntityManagerChecked(), DomainGuid, Box, Radius);
    bool bOccupiedSites = false;
    bool bExcludedSites = false;
    const auto IsFree = [&](const FVector& P)
    {
        if (!Occupancy.Overlaps(P)) return true;
        bOccupiedSites = true;
        return false;
    };
    FMassTransformsSpawnData Spawn;
    Spawn.bRandomize = false;
    const auto InSpawnBox = [&](const FVector& P)
    {
        if (!Box.IsInsideOrOn(P)) return false;
        const FVector Local = SpawnBounds->GetComponentTransform().InverseTransformPosition(P);
        const FVector E = SpawnBounds->GetUnscaledBoxExtent();
        return FMath::Abs(Local.X) <= E.X && FMath::Abs(Local.Y) <= E.Y && FMath::Abs(Local.Z) <= E.Z;
    };
    bool bPlacedFormation = false;
    if (const auto* Order = GetFormationOrder(); Order && Order->Shape != EFlowFormationShape::Loose)
    {
        // The sparse region pins the complete, current stamped terrain. Dense
        // layouts consult the same published field occupancy that steers bodies.
        const FFlowNavigationPreparedDomain* Tile = Domain.Get();
        const auto Project = [&](FVector& P)
        {
            if (P.X < Box.Min.X || P.X > Box.Max.X || P.Y < Box.Min.Y || P.Y > Box.Max.Y) return false;
            int32 Cell = Surface::CellAt(*Tile, P);
            if (Cell == INDEX_NONE)
                for (const auto& T : ChunkTerrains)
                    if ((Cell = Surface::CellAt(*T, P)) != INDEX_NONE) { Tile = T.Get(); break; }
            if (Cell == INDEX_NONE) return false;
            if (DenseField ? DenseField->IsCellBlocked(Cell) : Tile->Blocked[Cell]) return false;
            P.Z = Surface::HeightAt(*Tile, P, Cell);
            if (!InSpawnBox(P) || !IsFree(P)) return false;
            P.Z += Offset;
            return true;
        };
        bPlacedFormation = UE::FlowNavigation::Mass::TryFormationSpawn(*Order, Count, Radius, Domain->CellSizeCm, Box, MeshScale, Project, Spawn.Transforms);
    }
    int32 Attempts = 0;
    if (!bPlacedFormation && ChunkTerrains.IsEmpty())
    for (int32 Y=MinY;Y<=MaxY && Spawn.Transforms.Num()<Count && Attempts<100000;Y+=Stride)
        for (int32 X=MinX;X<=MaxX && Spawn.Transforms.Num()<Count && Attempts<100000;X+=Stride)
        {
            ++Attempts;
            const int32 Cell = Y*Domain->Width+X;
            if (DenseField->IsCellBlocked(Cell))
            {
                bExcludedSites |= !Domain->Blocked[Cell];
                continue;
            }
            FVector P = Surface::CellCenter(*Domain,Cell);
            P.Z = Surface::HeightAt(*Domain,P,Cell);
            if (!InSpawnBox(P) || !IsFree(P)) continue;
            P.Z += Offset;
            Spawn.Transforms.Emplace(FQuat::Identity,P,MeshScale);
        }
    else if (!bPlacedFormation)
    {
        TArray<FVector> Candidates;
        // One lattice spans all chunks, including partial/negative tiles. A
        // per-chunk lattice would make spacing discontinuous at a tile seam.
        const double Step=FMath::Max(1.,RequestedStride);
        if (Step>double(MAX_int32)) { Fail(TEXT("Spawn spacing exceeds coverage")); return; }
        const int64 ChunkStride=int64(Step);
        FVector LatticeOrigin = Domain->OriginCm;
        for (const auto& Terrain : ChunkTerrains)
            LatticeOrigin = LatticeOrigin.ComponentMin(Terrain->OriginCm);
        // Anchor the lattice at the first cell centre inside the spawn box,
        // exactly as the dense path does. A one-cell box can start on any cell.
        const auto FirstInside = [](double Position, double Origin, double Cell)
        { return FMath::CeilToInt64(FMath::Max(0., (Position - Origin) / Cell - .5)); };
        const int64 AnchorX = FirstInside(Box.Min.X, LatticeOrigin.X, Domain->CellSizeCm);
        const int64 AnchorY = FirstInside(Box.Min.Y, LatticeOrigin.Y, Domain->CellSizeCm);
        struct FLatticePart
        {
            const FFlowNavigationPreparedDomain* Domain;
            int64 FirstX, FirstY, Columns, Rows, Begin;
        };
        TArray<FLatticePart> Parts;
        int64 Total=0;
        for (const auto& Terrain : ChunkTerrains)
        {
            const auto& D=*Terrain;
            const int64 BaseX=FMath::RoundToInt64((D.OriginCm.X-LatticeOrigin.X)/D.CellSizeCm);
            const int64 BaseY=FMath::RoundToInt64((D.OriginCm.Y-LatticeOrigin.Y)/D.CellSizeCm);
            const auto First = [ChunkStride](int64 Base, int64 Anchor)
            {
                if (Anchor >= Base) return Anchor - Base;
                const int64 Offset = (Base - Anchor) % ChunkStride;
                return Offset == 0 ? int64(0) : ChunkStride - Offset;
            };
            const auto Last = [&](double Max, double Origin, int32 Cells)
            { return FMath::FloorToInt64(FMath::Clamp((Max - Origin) / D.CellSizeCm - .5, -1., double(Cells-1))); };
            const int64 X = First(BaseX, AnchorX), Y = First(BaseY, AnchorY);
            const int64 LastX = Last(Box.Max.X, D.OriginCm.X, D.Width);
            const int64 LastY = Last(Box.Max.Y, D.OriginCm.Y, D.Height);
            const int64 Columns = X <= LastX ? (LastX-X)/ChunkStride+1 : 0;
            const int64 Rows = Y <= LastY ? (LastY-Y)/ChunkStride+1 : 0;
            if (Columns && Rows) { Parts.Add({&D,X,Y,Columns,Rows,Total}); Total+=Columns*Rows; }
        }
        // Bound setup work while sampling the entire global candidate sequence.
        // A sequential attempt cap would silently exclude the final tiles.
        const int64 Probes=FMath::Min<int64>(Total,100000);
        int32 PartIndex=0;
        for (int64 Probe=0;Probe<Probes;++Probe)
        {
            const int64 Index=Probe*Total/Probes;
            while (PartIndex+1<Parts.Num() && Parts[PartIndex+1].Begin<=Index) ++PartIndex;
            const auto& Part=Parts[PartIndex]; const auto& D=*Part.Domain;
            const int64 Within=Index-Part.Begin;
            const int64 X=Part.FirstX+(Within%Part.Columns)*ChunkStride;
            const int64 Y=Part.FirstY+(Within/Part.Columns)*ChunkStride;
            const int32 Cell=int32(Y*D.Width+X);
            if (D.Blocked[Cell])
            {
                bExcludedSites |= D.Reasons[Cell] == uint8(EFlowNavigationCellReason::NavigationExclusion);
                continue;
            }
            FVector P=Surface::CellCenter(D,Cell); P.Z=Surface::HeightAt(D,P,Cell);
            if (!InSpawnBox(P) || !IsFree(P)) continue;
            P.Z+=Offset; Candidates.Add(P);
        }
        if (Candidates.Num()<Count && Total>Probes)
        { Fail(TEXT("Spawn sampling limit. Reduce spawn bounds")); return; }
        // Spread the requested population over the complete available region,
        // rather than filling the first loaded tile before later tiles.
        const int32 Actual=FMath::Min(Count,Candidates.Num());
        for (int32 I=0;I<Actual;++I)
            Spawn.Transforms.Emplace(FQuat::Identity,Candidates[int64(I)*Candidates.Num()/Actual],MeshScale);
    }
    if (Spawn.Transforms.Num() < Count)
    {
        Status = FString::Printf(TEXT("Spawn area fits %d of %d. "), Spawn.Transforms.Num(), Count);
        if (bOccupiedSites) Status += TEXT("Some spawn sites are occupied by other agents. ");
        if (bExcludedSites) Status += TEXT("Check applied exclusions in the spawn area. ");
        Status += TEXT("Enlarge the walkable spawn area or reduce Count.");
        ReleaseSpawnDemand();
        SetActorTickEnabled(false);
        return;
    }

    // Consume the authored native config unchanged. Only old explicitly saved
    // actor mesh overrides need a private compatibility copy.
    RuntimeConfig = SourceConfig;
    if (Mesh)
    {
        RuntimeConfig = DuplicateObject<UMassEntityConfigAsset>(SourceConfig,this);
        RuntimeConfig->SetFlags(RF_Transient);
        for (auto* ConfigTrait : RuntimeConfig->GetConfig().GetTraits())
            if (auto* FlowTrait = Cast<UFlowNavigationMassTrait>(ConfigTrait))
                FlowTrait->StaticMeshInstanceDesc.Meshes[0].Mesh = Mesh;
    }
    const FMassEntityTemplate& Base = RuntimeConfig->GetOrCreateEntityTemplate(*World);
    FMassEntityTemplateData Data(Base);
    FFlowNavigationMassGroupFragment Binding;
    Binding.GroupId = FGuid::NewGuid(); Binding.Owner = this; Binding.Goal = Goal;
    Binding.SpeedCmPerSecond = SpeedCmPerSecond; Binding.GroundOffsetCm = Offset;
    Binding.AgentRadiusCm = Radius;
    Binding.TrafficGroup = TrafficGroup;
    Binding.AvoidanceDomainGuid = DomainGuid;
    Binding.InitialGoalPosition = Goal->GetActorLocation();
    SharedBinding = Spawner->GetEntityManagerChecked().GetOrCreateSharedFragment(Binding);
    Data.AddSharedFragment(SharedBinding);
    Data.Sort();
    TemplateId = FMassEntityTemplateIDFactory::Make(Binding.GroupId);
    Spawner->GetMutableTemplateRegistryInstance().FindOrAddTemplate(TemplateId,MoveTemp(Data));
    auto Creation = Spawner->SpawnEntities(TemplateId,Count,FConstStructView::Make(Spawn),UMassSpawnLocationProcessor::StaticClass(),Entities);
    Creation.Reset();
    Status = FString::Printf(TEXT("Ready %d"),Entities.Num());
    ReleaseSpawnDemand();
    SetActorTickEnabled(false);
}

void AFlowNavigationMassGroup::ReleaseSpawnDemand()
{
    if (SpawnRequest.IsValid())
        if (auto* Requests=GetWorld() ? GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>() : nullptr)
            Requests->ReleaseChunkRegion(SpawnRequest,GetUniqueID());
    SpawnRequest={};
}

void AFlowNavigationMassGroup::EndPlay(const EEndPlayReason::Type Reason)
{
    LeaveFormation();
    ReleaseSpawnDemand();
    if (SharedBinding.IsValid())
    {
        auto& Binding = SharedBinding.Get<FFlowNavigationMassGroupFragment>();
        Binding.Field.Reset(); Binding.ChunkReadContext.Reset(); Binding.ChunkDemands.Reset();
        Binding.Handle = {}; Binding.Owner.Reset();
    }
    if (auto* Spawner = GetWorld() ? GetWorld()->GetSubsystem<UMassSpawnerSubsystem>() : nullptr)
    {
        auto& Manager = Spawner->GetEntityManagerChecked();
        if (!Entities.IsEmpty())
        {
            if (Manager.IsProcessing()) Manager.Defer().DestroyEntities(Entities);
            else Spawner->DestroyEntities(Entities);
        }
        if (TemplateId.IsValid()) Spawner->GetMutableTemplateRegistryInstance().DestroyTemplate(TemplateId);
    }
    Entities.Reset(); SharedBinding.Reset(); RuntimeConfig = nullptr;
    // The goal owns the request. Despawning this group must not cancel other consumers.
    Super::EndPlay(Reason);
}
