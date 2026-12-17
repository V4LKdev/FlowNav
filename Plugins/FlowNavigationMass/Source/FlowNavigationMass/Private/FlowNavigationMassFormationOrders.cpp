#include "FlowNavigationMassGroup.h"
#include "FlowNavigationGoal.h"
#include "FlowNavigationRequestSubsystem.h"
#include "Engine/World.h"

const FFlowFormationOrder* AFlowNavigationMassGroup::GetFormationOrder() const
{
    if (!FormationHandle.IsValid()) return nullptr;
    auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    return Registry ? Registry->Find(FormationHandle) : nullptr;
}

FVector AFlowNavigationMassGroup::GetFormationDestination() const
{
    if (const auto* Order = GetFormationOrder()) return Order->GetDestination();
    return IsValid(Goal) ? Goal->GetActorLocation() : GetActorLocation();
}

FFlowNavigationRequestHandle AFlowNavigationMassGroup::GetMovementRequestHandle() const
{
    if (FormationHandle.IsValid())
    {
        const auto* Order = GetFormationOrder();
        return Order ? Order->GetRequest() : FFlowNavigationRequestHandle{};
    }
    return IsValid(Goal) ? Goal->GetRequestHandle() : FFlowNavigationRequestHandle{};
}

bool AFlowNavigationMassGroup::EnsureFormation(FString& Error)
{
    Error.Reset();
    if (GetFormationOrder()) return true;
    if (FormationShape == EFlowFormationShape::Loose) { Error = TEXT("Choose a formation first"); return false; }
    auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    if (!Registry) { Error = TEXT("Formation service is unavailable"); return false; }
    const auto H = Registry->CreateFormation(Goal, FormationShape, FormationFrontage, SpacingCm, Error, TrafficGroup);
    if (!H.IsValid()) return false;
    Registry->SetReleaseOnLastMember(H);
    if (!Registry->Attach(H, this, FSimpleDelegate::CreateUObject(this, &AFlowNavigationMassGroup::OnFormationReleased, H)))
    {
        Registry->ReleaseFormation(H);
        Error = TEXT("Group could not join the formation");
        return false;
    }
    FormationHandle = H;
    return true;
}

void AFlowNavigationMassGroup::LeaveFormation()
{
    const auto H = FormationHandle;
    FormationHandle = {};
    if (H.IsValid() && GetWorld())
        if (auto* Registry = GetWorld()->GetSubsystem<UFlowFormationSubsystem>()) Registry->Detach(H, this);
}

void AFlowNavigationMassGroup::OnFormationReleased(FFlowFormationHandle Released)
{
    if (FormationHandle != Released) return;
    FormationHandle = {};
    FormationShape = EFlowFormationShape::Loose;
    FormationFrontage = 0;
}

bool AFlowNavigationMassGroup::JoinFormation(FFlowFormationHandle H, FString& Error)
{
    Error.Reset();
    auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    const auto* Order = Registry ? Registry->Find(H) : nullptr;
    if (!Order) { Error = TEXT("Formation is unavailable in this world"); return false; }
    if (FormationHandle == H) return true;
    if (!Entities.IsEmpty())
    {
        auto* Requests = GetWorld()->GetSubsystem<UFlowNavigationRequestSubsystem>();
        if (!Requests || Requests->GetRequestDomainGuid(GetMovementRequestHandle()) != Requests->GetRequestDomainGuid(Order->GetRequest()))
        { Error = TEXT("Choose a formation on the group's terrain"); return false; }
    }
    if (!Registry->Attach(H, this, FSimpleDelegate::CreateUObject(this, &AFlowNavigationMassGroup::OnFormationReleased, H)))
    { Error = TEXT("Group could not join the formation"); return false; }
    LeaveFormation();
    Order = Registry->Find(H);
    if (!Order) { Error = TEXT("Formation was released during transfer"); return false; }
    FormationHandle = H;
    FormationShape = Order->Shape;
    FormationFrontage = Order->Frontage;
    if (Entities.IsEmpty()) Goal = Order->GetSourceGoal();
    return true;
}

bool AFlowNavigationMassGroup::MoveFormation(FVector Destination, FString& Error)
{
    if (!EnsureFormation(Error)) return false;
    return GetWorld()->GetSubsystem<UFlowFormationSubsystem>()->MoveFormationOrder(FormationHandle, Destination, Error);
}

bool AFlowNavigationMassGroup::StopFormation()
{
    auto* Registry = GetWorld() ? GetWorld()->GetSubsystem<UFlowFormationSubsystem>() : nullptr;
    return Registry && Registry->StopFormationOrder(FormationHandle);
}

bool AFlowNavigationMassGroup::SetFormation(EFlowFormationShape Shape, int32 Frontage, FVector2D Facing, FString& Error)
{
    Error.Reset();
    if (Shape == EFlowFormationShape::Loose)
    {
        LeaveFormation();
        FormationShape = Shape;
        FormationFrontage = 0;
        return true;
    }
    if (Frontage < 0 || Frontage > 2000 || Facing.ContainsNaN())
    { Error = TEXT("Invalid formation frontage or facing"); return false; }
    if (!FormationHandle.IsValid())
    {
        const auto OldShape = FormationShape;
        const int32 OldFrontage = FormationFrontage;
        FormationShape = Shape;
        FormationFrontage = Frontage;
        if (!EnsureFormation(Error))
        {
            FormationShape = OldShape;
            FormationFrontage = OldFrontage;
            return false;
        }
    }
    auto* Registry = GetWorld()->GetSubsystem<UFlowFormationSubsystem>();
    if (!Registry->SetFormationLayout(FormationHandle, Shape, Frontage, SpacingCm, Facing, Error)) return false;
    FormationShape = Shape;
    FormationFrontage = Frontage;
    return true;
}
