# FlowNavigation

Shared flow fields, local avoidance and squad formations for Unreal Engine 5.8.3 on Linux x64.

Copy both plugins into your C++ project's `Plugins` folder. Put `flow-navigation` beside the project folder. Enable FlowNavigation, FlowNavigationMass and MassGameplay in your `.uproject`.

Set `UE_ROOT` to your Unreal installation. From the folder containing the `.uproject`, run this with Python 3.11 or newer, CMake and Make installed.

```sh
python3 Plugins/FlowNavigation/Tools/build_core.py --run --replace
```

Build your project's Editor target and open the project.

Local avoidance adapts [RVO2](Plugins/FlowNavigation/Source/FlowNavigationRuntime/Private/RVO2/README.md) under the [Apache 2.0 licence](Plugins/FlowNavigation/Source/FlowNavigationRuntime/Private/RVO2/LICENSE).
