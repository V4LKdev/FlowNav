#include "Core/FlowNavigationChunkFieldBuilder.h"

namespace UE::FlowNavigation::Chunked
{
FRouteSuffixBuild BuildRouteSuffix(std::span<const FStageSolveInput> Inputs, std::stop_token Stop)
{
    FRouteSuffixBuild Result;
    if (Inputs.empty()) { Result.Error=TEXT("Route suffix is empty"); return Result; }
    Result.Fields.resize(Inputs.size());
    for (size_t Reverse=Inputs.size(); Reverse-- > 0;)
    {
        if (!Inputs[Reverse].Grid) { Result.Error=TEXT("Route stage has no grid"); return Result; }
        flow_navigation::IsotropicFieldDefinition Definition{Inputs[Reverse].FieldIdentity,{}};
        if (Reverse+1==Inputs.size()) Definition.boundaries=Inputs[Reverse].TerminalBoundaries;
        else
        {
            std::vector<FContinuationAction> Actions=Inputs[Reverse].Stage.Exits;
            const auto& Downstream=*Result.Fields[Reverse+1];
            for (auto& Action : Actions)
            {
                if (Action.DestinationTile!=Inputs[Reverse+1].Stage.Tile || Action.DestinationCell<0 ||
                    size_t(Action.DestinationCell)>=Downstream.values().size())
                { Result.Error=TEXT("Continuation does not target the next route stage"); return Result; }
                Action.DownstreamValueSeconds=Downstream.values()[Action.DestinationCell];
                Action.DownstreamPublication={Inputs[Reverse+1].FieldIdentity.id,Inputs[Reverse+1].FieldIdentity.revision};
            }
            Actions.erase(std::remove_if(Actions.begin(), Actions.end(), [](const FContinuationAction& Action)
            {
                return !std::isfinite(Action.DownstreamValueSeconds);
            }), Actions.end());
            if (Actions.empty()) { Result.Error=TEXT("No reachable continuation into the downstream stage"); return Result; }
            std::vector<FContinuationOffer> Offers;
            const auto Valid=CanonicalizeOffers(Actions,Offers);
            if (Valid!=EOfferValidation::Valid) { Result.Error=TEXT("Invalid or conflicting continuation offer"); return Result; }
            for (const auto& Offer:Offers) Definition.boundaries.push_back({size_t(Offer.SourceCell),Offer.ValueSeconds,
                Offer.ActionId,flow_navigation::BoundaryKind::continuation});
        }
        auto Built=flow_navigation::build_isotropic_field(*Inputs[Reverse].Grid,Definition,Stop);
        Result.Status=Built.status;
        if (!Built.ok() || !Built.field)
        {
            Result.Error=Built.error.message.empty()
                ? TEXT("Portable solver completed without publishing a field")
                : UTF8_TO_TCHAR(Built.error.message.c_str());
            // Cancellation is a lifecycle outcome, not malformed numerical
            // input. Preserve it so owners can silently retire obsolete work.
            Result.Status=Built.status;
            return Result;
        }
        Result.Fields[Reverse]=std::move(Built.field);
    }
    Result.Status=flow_navigation::FieldBuildStatus::complete;
    return Result;
}
}
