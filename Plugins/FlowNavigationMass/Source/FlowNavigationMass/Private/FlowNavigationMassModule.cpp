#include "Modules/ModuleManager.h"
#if WITH_EDITOR
#include "UObject/ICookInfo.h"
#endif

class FFlowNavigationMassModule final : public IModuleInterface
{
public:
    virtual bool SupportsDynamicReloading() override { return false; }
#if WITH_EDITOR
    virtual void StartupModule() override
    {
        CookHandle = UE::Cook::FDelegates::ModifyCook.AddLambda([](UE::Cook::ICookInfo&,TArray<UE::Cook::FPackageCookRule>& Rules)
        {
            for (const TCHAR* Package : {TEXT("/FlowNavigationMass/Examples/DA_FlowNavigationCylinder"),
                TEXT("/FlowNavigationMass/Examples/BP_FlowNavigationMassGroup")})
            {
                auto& Rule = Rules.AddDefaulted_GetRef();
                Rule.PackageName = Package;
                Rule.InstigatorName = TEXT("FlowNavigationMassExamples");
                Rule.CookRule = UE::Cook::EPackageCookRule::AddToCook;
            }
        });
    }
    virtual void ShutdownModule() override { UE::Cook::FDelegates::ModifyCook.Remove(CookHandle); }
private:
    FDelegateHandle CookHandle;
#endif
};
IMPLEMENT_MODULE(FFlowNavigationMassModule,FlowNavigationMass)
