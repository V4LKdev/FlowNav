#include "Modules/ModuleManager.h"

class FFlowNavigationRuntimeModule final : public IModuleInterface
{
public:
    // Background numerical work must be drained before this module can unload.
    virtual bool SupportsDynamicReloading() override { return false; }
};

IMPLEMENT_MODULE(FFlowNavigationRuntimeModule, FlowNavigationRuntime)
