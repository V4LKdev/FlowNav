#include "FlowNavigationOverlayMaterial.h"
#include "MaterialDomain.h"
#include "Engine/Texture2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "UObject/WeakObjectPtrTemplates.h"

DEFINE_LOG_CATEGORY_STATIC(LogFlowNavigationOverlay, Log, All);

UMaterialInterface* LoadFlowNavigationOverlayMaterial()
{
    check(IsInGameThread());
    static TWeakObjectPtr<UMaterialInterface> Cached;
    static bool bReported = false;
    if (Cached.IsValid()) return Cached.Get();
    const auto Report = []()
    {
        if (!bReported)
        {
            UE_LOG(LogFlowNavigationOverlay, Warning, TEXT("Flow Navigation overlay material is missing or incompatible."));
            bReported = true;
        }
    };
    UMaterialInterface* Material = LoadObject<UMaterialInterface>(nullptr,
        TEXT("/FlowNavigation/Debug/M_FlowNavigationOverlay.M_FlowNavigationOverlay"), nullptr, LOAD_NoWarn | LOAD_Quiet);
    const UMaterial* Base = Material ? Material->GetMaterial() : nullptr;
    // Substrate can represent a legacy Unlit graph differently after conversion,
    // validate its surface/blend contract without imposing a legacy model enum.
    if (!Base || Base->MaterialDomain != MD_Surface || Material->GetBlendMode() != BLEND_Translucent)
    { Report(); return nullptr; }
    const auto HasNames = [](UMaterialInterface& M, const TCHAR* const* Names, int32 Count, EMaterialParameterType Type)
    {
        TArray<FMaterialParameterInfo> Infos; TArray<FGuid> Ids;
        if (Type == EMaterialParameterType::Scalar) M.GetAllScalarParameterInfo(Infos, Ids);
        else if (Type == EMaterialParameterType::Vector) M.GetAllVectorParameterInfo(Infos, Ids);
        else M.GetAllTextureParameterInfo(Infos, Ids);
        for (int32 I = 0; I < Count; ++I)
            if (!Infos.ContainsByPredicate([Name = FName(Names[I])](const auto& Info) { return Info.Name == Name; })) return false;
        return true;
    };
    const TCHAR* Scalars[] = {TEXT("FN_FieldReady"), TEXT("FN_DomainCurrent")};
    const TCHAR* Vectors[] = {TEXT("FN_Domain"), TEXT("FN_View"), TEXT("FN_Style"), TEXT("FN_Lod")};
    const TCHAR* Textures[] = {TEXT("FN_OverlayData"), TEXT("FN_ArrowMask"), TEXT("FN_RimMask")};
    if (!HasNames(*Material, Scalars, UE_ARRAY_COUNT(Scalars), EMaterialParameterType::Scalar)
        || !HasNames(*Material, Vectors, UE_ARRAY_COUNT(Vectors), EMaterialParameterType::Vector)
        || !HasNames(*Material, Textures, UE_ARRAY_COUNT(Textures), EMaterialParameterType::Texture))
    { Report(); return nullptr; }
    for (const TCHAR* Name : Textures)
    {
        UTexture* Texture = nullptr;
        if (!Material->GetTextureParameterValue(FHashedMaterialParameterInfo(FName(Name)), Texture) || !IsValid(Cast<UTexture2D>(Texture)))
        { Report(); return nullptr; }
    }
    Cached = Material; bReported = false;
    return Material;
}
