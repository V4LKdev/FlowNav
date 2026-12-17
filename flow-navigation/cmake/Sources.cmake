add_library(flow_navigation STATIC
    src/grid.cpp
    src/dijkstra.cpp
    src/isotropic_grid.cpp
    src/fast_marching.cpp
    src/eikonal_guidance.cpp
    src/stamps.cpp
    src/motion.cpp
    src/directional_costs.cpp)
target_sources(flow_navigation PRIVATE src/runtime.cpp src/isotropic_field.cpp src/prepared.cpp src/traversal.cpp src/formations.cpp src/influences.cpp src/continuum.cpp src/serialization.cpp src/layered_routing.cpp src/bottleneck.cpp src/tile_cache.cpp src/continuum_field.cpp)
target_sources(flow_navigation PRIVATE src/crowd_runtime.cpp src/continuum_world.cpp)
target_sources(flow_navigation PRIVATE src/hierarchy.cpp src/hierarchical_layered.cpp src/formation_navigation.cpp)
