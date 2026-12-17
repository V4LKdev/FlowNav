#include "Modules/ModuleManager.h"
#include "FlowNavigationViewportMenu.h"
#include "FlowNavigationEditorTools.h"
#include "FlowNavigationGoalEditorTools.h"
#include "FlowNavigationOverlayCook.h"
class FFlowNavigationEditorModule final : public IModuleInterface
{
public:
    virtual void StartupModule() override { UE::FlowNavigation::RegisterOverlayCook(); UE::FlowNavigation::RegisterViewportMenu(); UE::FlowNavigation::RegisterEditorTools(); UE::FlowNavigation::RegisterGoalEditorTools(); }
    virtual void ShutdownModule() override { UE::FlowNavigation::UnregisterOverlayCook(); UE::FlowNavigation::UnregisterGoalEditorTools(); UE::FlowNavigation::UnregisterEditorTools(); UE::FlowNavigation::UnregisterViewportMenu(); }
};

IMPLEMENT_MODULE(FFlowNavigationEditorModule, FlowNavigationEditor)
