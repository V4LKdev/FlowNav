#include "FlowNavigationOverlayCook.h"
#include "UObject/ICookInfo.h"

namespace UE::FlowNavigation
{
namespace
{
FDelegateHandle ModifyCookHandle;
void AddOverlayPackage(UE::Cook::ICookInfo&, TArray<UE::Cook::FPackageCookRule>& Rules)
{
    UE::Cook::FPackageCookRule& Rule = Rules.AddDefaulted_GetRef();
    Rule.PackageName = TEXT("/FlowNavigation/Debug/M_FlowNavigationOverlay");
    Rule.InstigatorName = TEXT("FlowNavigationOverlay");
    Rule.CookRule = UE::Cook::EPackageCookRule::AddToCook;
    // Both masks are hard defaults of the material's TextureObject parameters.
    // No project map/profile or authoring asset is used as a cook root.
}
}
void RegisterOverlayCook()
{
    if (!ModifyCookHandle.IsValid()) ModifyCookHandle = UE::Cook::FDelegates::ModifyCook.AddStatic(&AddOverlayPackage);
}
void UnregisterOverlayCook()
{
    UE::Cook::FDelegates::ModifyCook.Remove(ModifyCookHandle);
    ModifyCookHandle.Reset();
}
}
