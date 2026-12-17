// Inputs are immutable for the duration of a solve. A local publication names
// each downstream proof used to assemble its boundary conditions.
std::shared_ptr<R::FPublication> MakeLocalPublication(const R::FPolicyData& Policy, uint32 Index,
    uint64 Identity, uint64 ObjectiveIdentity, const FString& CompleteTerrainKey,
    TFunctionRef<std::shared_ptr<const R::FPublication>(uint32)> Downstream)
{
    auto Publication = std::make_shared<R::FPublication>();
    Publication->Identity = Identity;
    Publication->PolicyIdentity = ObjectiveIdentity;
    Publication->Context = Index;
    Publication->CompleteTerrainKey = CompleteTerrainKey;

    const auto& Context = Policy.Policy.Contexts[Index];
    std::map<uint16, FOfferedAction> Best;
    for (const auto& Exit : Context.Exits)
    {
        const auto Destination = Downstream(Exit.DestinationContext);
        if (!Destination) return Publication; // No complete seed set until every dependency is available.
        if (std::find(Publication->Dependencies.begin(), Publication->Dependencies.end(), Destination) == Publication->Dependencies.end())
            Publication->Dependencies.push_back(Destination);
        const auto& Window = Policy.Graph->Windows[Exit.Window];
        for (const auto& Cross : Window.Crossings)
        {
            const auto* Value = Destination->Border(Cross.DestinationCell);
            if (!Value || !std::isfinite(Value->Value) || Value->State != fn::CellState::reachable) continue;
            const FOfferedAction Action{{Exit.Window, Exit.DestinationContext, Cross.SourceCell, Cross.DestinationCell,
                Destination->Identity}, Cross.PhysicalCost + Value->Value};
            const auto [It, Inserted] = Best.try_emplace(Cross.SourceCell, Action);
            if (!Inserted && BetterAction(Action, It->second)) It->second = Action;
        }
    }

    for (uint16 Cell : Context.TerminalCells) Best.erase(Cell);
    Publication->Actions.reserve(Best.size());
    Publication->Seeds.reserve(Best.size() + Context.TerminalCells.size());
    uint64 ActionId = 1;
    // Action IDs are their one-based indices. The seed retains the exact offered
    // sum. The immutable graph and downstream publication retain its two inputs.
    for (const auto& [Cell, Offer] : Best)
    {
        Publication->Actions.push_back(Offer.Action);
        Publication->Seeds.push_back({Cell, Offer.Cost, ActionId++, fn::BoundaryKind::continuation});
    }
    for (uint16 Cell : Context.TerminalCells)
        Publication->Seeds.push_back({Cell, 0., ActionId++, fn::BoundaryKind::terminal});
    std::sort(Publication->Seeds.begin(), Publication->Seeds.end(), [](const auto& A, const auto& B) { return A.cell < B.cell; });
    return Publication;
}

bool CopyBorderSubset(std::span<const R::FBorderValue> Source, std::span<const uint16> Cells,
    std::vector<R::FBorderValue>& Result)
{
    auto Border = Source.begin();
    for (const uint16 Cell : Cells)
    {
        while (Border != Source.end() && Border->Cell < Cell) ++Border;
        if (Border == Source.end() || Border->Cell != Cell) return false;
        Result.push_back(*Border);
    }
    return true;
}

FLocalResult SolveLocal(const R::FTerrain& Terrain, const std::shared_ptr<R::FPublication>& Publication,
    uint16 Component, const std::vector<uint16>& Incoming, bool NeedsInterior,
    std::shared_ptr<const fn::IsotropicField> Field, const std::vector<R::FBorderValue>* ReusedBorders,
    std::optional<std::array<uint8, 20>> Hash, std::stop_token Stop)
{
    const double StartedAt = FPlatformTime::Seconds();
    FLocalResult Out;
    if (Stop.stop_requested()) { Out.Cancelled = true; return Out; }
    auto Complete = std::make_shared<R::FPublication>(*Publication);
    Complete->Incoming.clear();
    Complete->Incoming.reserve(Incoming.size());
    if (Field)
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ReuseLocalField);
        Out.Field = std::move(Field);
    }
    else if (ReusedBorders)
    {
        TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_ReuseBoundary);
        if (!CopyBorderSubset(*ReusedBorders, Incoming, Complete->Incoming))
        {
            Out.Error = TEXT("Retained publication is missing a required border value");
            return Out;
        }
    }
    else
    {
        auto Grid = Terrain.Grid;
        for (size_t I = 0; I < Grid.blocked.size(); ++I)
            Grid.blocked[I] |= Terrain.Topology.ComponentByCell[I] != Component;
        fn::IsotropicFieldDefinition Definition{{Publication->Identity, 1}, Publication->Seeds};
        if (NeedsInterior)
        {
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_LocalFieldSolve);
            const auto Built = fn::build_isotropic_field(Grid, Definition, Stop);
            if (!Built.ok())
            {
                Out.Cancelled = Built.status == fn::FieldBuildStatus::cancelled;
                Out.Error = UTF8_TO_TCHAR(Built.error.message.c_str());
                return Out;
            }
            Out.Field = Built.field;
            Hash = FieldHash(*Out.Field);
        }
        else
        {
            TRACE_CPUPROFILER_EVENT_SCOPE(FlowU2C_SolveBoundary);
            const std::vector<fn::CellIndex> Cells(Incoming.begin(), Incoming.end());
            const auto Built = fn::solve_isotropic_boundary_values(Grid, Definition, Cells, Stop);
            if (!Built.ok())
            {
                Out.Cancelled = Built.status == fn::FieldBuildStatus::cancelled;
                Out.Error = UTF8_TO_TCHAR(Built.error.message.c_str());
                return Out;
            }
            for (size_t I = 0; I < Incoming.size(); ++I)
                Complete->Incoming.push_back({Incoming[I], Built.values[I].state, Built.values[I].value});
        }
    }
    if (Out.Field)
        for (const auto Cell : Incoming)
            Complete->Incoming.push_back({Cell, Out.Field->cell_states()[Cell], Out.Field->values()[Cell]});
    Out.Publication = std::move(Complete);
    Out.Hash = Hash;
    Out.Ok = true;
    Out.WorkerSeconds = FPlatformTime::Seconds() - StartedAt;
    return Out;
}
