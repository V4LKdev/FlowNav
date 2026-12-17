#pragma once

#include "FlowFormationCrowd.h"

namespace UE::FlowNavigation::Crowd
{
/** Both moving members must be interchangeable under their assigned role and movement profile. */
bool CanExchangeRecoverySlots(const FOrcaAgent& A, const FOrcaAgent& B);

/** Exchange compatible ranks on proven terrain when their combined correction and longest walk decrease. */
int32 ReassignRecoveryRanks(TArrayView<const FOrcaAgent*> ByRank, FMovingFormation& Pose, double LandingReach = 0.);
}
