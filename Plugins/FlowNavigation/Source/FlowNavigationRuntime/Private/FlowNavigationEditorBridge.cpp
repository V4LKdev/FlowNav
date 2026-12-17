#include "FlowNavigationEditorBridge.h"

#if WITH_EDITOR
FFlowNavigationBuildDomainDelegate& FFlowNavigationEditorBridge::Build()
{
    static FFlowNavigationBuildDomainDelegate Delegate; return Delegate;
}
FFlowNavigationValidateDomainDelegate& FFlowNavigationEditorBridge::Validate()
{
    static FFlowNavigationValidateDomainDelegate Delegate; return Delegate;
}
#endif
