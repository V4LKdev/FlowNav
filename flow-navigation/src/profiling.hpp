#pragma once

// Private instrumentation only. The ordinary core neither includes Tracy nor
// evaluates profiling arguments. Names must have static lifetime. Instrument
// meaningful stages, never cells/agents in the hot inner loop.
#if defined(FLOW_PROFILE_TRACY)
#include <tracy/Tracy.hpp>
#define FLOW_PROFILE_JOIN_IMPL(a, b) a##b
#define FLOW_PROFILE_JOIN(a, b) FLOW_PROFILE_JOIN_IMPL(a, b)
#define FLOW_PROFILE_SCOPE(name) \
    ZoneNamedN(FLOW_PROFILE_JOIN(flow_profile_zone_, __LINE__), name, true)
#define FLOW_PROFILE_FRAME(name) FrameMarkNamed(name)
#define FLOW_PROFILE_PLOT(name, value) TracyPlot(name, value)
#define FLOW_PROFILE_THREAD(name) tracy::SetThreadName(name)
#else
#define FLOW_PROFILE_SCOPE(name) ((void)0)
#define FLOW_PROFILE_FRAME(name) ((void)0)
#define FLOW_PROFILE_PLOT(name, value) ((void)0)
#define FLOW_PROFILE_THREAD(name) ((void)0)
#endif
