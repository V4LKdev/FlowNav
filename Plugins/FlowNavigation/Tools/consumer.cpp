#include <flow_navigation/isotropic_field.hpp>

#include <cmath>
#include <iostream>

int main()
{
    namespace fn = flow_navigation;
    fn::IsotropicGrid grid;
    grid.geometry = {3, 1, 0.5, {0, 0}};
    grid.identity = {91, 2};
    grid.blocked = {0, 0, 0};
    grid.slowness = {1, 1, 1};
    const fn::IsotropicFieldDefinition definition{{92, 3}, {{2, 0, 1, fn::BoundaryKind::terminal}}};
    const auto built = fn::build_isotropic_field(grid, definition);
    if (!built.ok() || built.field->values().size() != 3 || built.field->values()[0] != 1.0)
        return 1;
    fn::FieldRequestSlot<fn::IsotropicField> slot;
    const auto ticket = slot.begin({93, 4}, grid.identity, definition.identity);
    if (!ticket || slot.publish(*ticket, built.field) != fn::PublicationStatus::published)
        return 2;
    const auto pin = slot.pin();
    if (!pin || pin->sample({0.25, 0.25}, *ticket).status != fn::FieldSampleStatus::guidance
        || pin->sample({1.25, 0.25}, *ticket).status != fn::FieldSampleStatus::arrived)
        return 3;
    auto stale = *ticket;
    ++stale.domain.revision;
    if (pin->sample({0.25, 0.25}, stale).status != fn::FieldSampleStatus::stale_domain)
        return 4;
    std::cout << "PASS: current isotropic field, immutable publication, goal and stale-domain checks\n";
    return 0;
}
