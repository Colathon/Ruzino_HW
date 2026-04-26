// #define __GNUC__

#include "material.h"

#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

#include "RHI/internal/map.h"
#include "pxr/imaging/hd/sceneDelegate.h"
#include "pxr/imaging/hio/image.h"
#include "pxr/usd/sdr/shaderNode.h"
#include "pxr/usd/usd/tokens.h"
#include "pxr/usdImaging/usdImaging/tokens.h"
#include "renderParam.h"
#include "texture.h"
#include "utils/sampling.hpp"

RUZINO_NAMESPACE_OPEN_SCOPE
using namespace pxr;

// Here for the cource purpose, we support a very limited set of forms of the
// material. Specifically, we support only UsdPreviewSurface, and each input can
// be either value, or a texture connected to a primvar reader.

HdMaterialNode2 Hd_RUZINO_Material::get_input_connection(
    HdMaterialNetwork2 surfaceNetwork,
    std::map<TfToken, std::vector<HdMaterialConnection2>>::value_type&
        input_connection)
{
    HdMaterialNode2 upstream;
    assert(input_connection.second.size() == 1);
    upstream = surfaceNetwork.nodes[input_connection.second[0].upstreamNode];
    return upstream;
}

Hd_RUZINO_Material::MaterialRecord Hd_RUZINO_Material::SampleMaterialRecord(
    GfVec2f texcoord)
{
    MaterialRecord ret;
    if (diffuseColor.image) {
        auto val4 = diffuseColor.image->Evaluate(texcoord);
        ret.diffuseColor = { val4[0], val4[1], val4[2] };
    }
    else {
        ret.diffuseColor = diffuseColor.value.Get<GfVec3f>();
    }

    if (roughness.image) {
        auto val4 = roughness.image->Evaluate(texcoord);
        ret.roughness = val4[1];
    }
    else {
        ret.roughness = roughness.value.Get<float>();
    }

    if (ior.image) {
        auto val4 = ior.image->Evaluate(texcoord);
        ret.ior = val4[0];
    }
    else {
        ret.ior = ior.value.Get<float>();
    }

    if (metallic.image) {
        auto val4 = metallic.image->Evaluate(texcoord);
        ret.metallic = val4[2];
    }
    else {
        ret.metallic = metallic.value.Get<float>();
    }

    return ret;
}

void Hd_RUZINO_Material::TryLoadTexture(
    const char* name,
    InputDescriptor& descriptor,
    HdMaterialNode2& usd_preview_surface)
{
    for (auto&& input_connection : usd_preview_surface.inputConnections) {
        if (input_connection.first == TfToken(name)) {
            spdlog::info(
                "Loading texture: " + input_connection.first.GetString());
            auto texture_node =
                get_input_connection(surfaceNetwork, input_connection);
            assert(texture_node.nodeTypeId == UsdImagingTokens->UsdUVTexture);

            auto assetPath =
                texture_node.parameters[TfToken("file")].Get<SdfAssetPath>();

            HioImage::SourceColorSpace colorSpace;

            if (texture_node.parameters[TfToken("sourceColorSpace")] ==
                TfToken("sRGB")) {
                colorSpace = HioImage::SRGB;
            }
            else {
                colorSpace = HioImage::Raw;
            }

            descriptor.image =
                std::make_unique<Texture2D>(assetPath, colorSpace);
            if (!descriptor.image->isValid()) {
                descriptor.image = nullptr;
            }
            descriptor.wrapS =
                texture_node.parameters[TfToken("wrapS")].Get<TfToken>();
            descriptor.wrapT =
                texture_node.parameters[TfToken("wrapT")].Get<TfToken>();

            HdMaterialNode2 st_read_node;
            for (auto&& st_read_connection : texture_node.inputConnections) {
                st_read_node =
                    get_input_connection(surfaceNetwork, st_read_connection);
            }

            assert(
                st_read_node.nodeTypeId ==
                UsdImagingTokens->UsdPrimvarReader_float2);
            descriptor.uv_primvar_name =
                st_read_node.parameters[TfToken("varname")].Get<TfToken>();
            if (descriptor.uv_primvar_name.empty()) {
                descriptor.uv_primvar_name =
                    st_read_node.parameters[TfToken("varname")]
                        .Get<std::string>();
            }
        }
    }
}

void Hd_RUZINO_Material::TryLoadParameter(
    const char* name,
    InputDescriptor& descriptor,
    HdMaterialNode2& usd_preview_surface)
{
    for (auto&& parameter : usd_preview_surface.parameters) {
        if (parameter.first == name) {
            descriptor.value = parameter.second;
            spdlog::info("Loading parameter: " + parameter.first.GetString());
        }
    }
}

#define INPUT_LIST                                                            \
    diffuseColor, specularColor, emissiveColor, displacement, opacity,        \
        opacityThreshold, roughness, metallic, clearcoat, clearcoatRoughness, \
        occlusion, normal, ior

#define TRY_LOAD(INPUT)                                 \
    TryLoadTexture(#INPUT, INPUT, usd_preview_surface); \
    TryLoadParameter(#INPUT, INPUT, usd_preview_surface);

#define NAME_IT(INPUT) INPUT.input_name = TfToken(#INPUT);

Hd_RUZINO_Material::Hd_RUZINO_Material(const SdfPath& id) : HdMaterial(id)
{
    spdlog::info("Creating material " + id.GetString());
    diffuseColor.value = VtValue(GfVec3f(0.8f));
    roughness.value = VtValue(0.8f);

    metallic.value = VtValue(0.0f);
    normal.value = VtValue(GfVec3f(0.5, 0.5, 1.0));
    ior.value = VtValue(1.5f);

    MACRO_MAP(NAME_IT, INPUT_LIST);
}

void Hd_RUZINO_Material::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    static_cast<Hd_RUZINO_RenderParam*>(renderParam)->AcquireSceneForEdit();

    VtValue vtMat = sceneDelegate->GetMaterialResource(GetId());
    if (vtMat.IsHolding<HdMaterialNetworkMap>()) {
        const HdMaterialNetworkMap& hdNetworkMap =
            vtMat.UncheckedGet<HdMaterialNetworkMap>();
        if (!hdNetworkMap.terminals.empty() && !hdNetworkMap.map.empty()) {
            spdlog::info("Loaded a material");

            surfaceNetwork = HdConvertToHdMaterialNetwork2(hdNetworkMap);

            // Here we only support single output material.
            assert(surfaceNetwork.terminals.size() == 1);

            auto terminal =
                surfaceNetwork.terminals[HdMaterialTerminalTokens->surface];

            auto usd_preview_surface =
                surfaceNetwork.nodes[terminal.upstreamNode];
            assert(
                usd_preview_surface.nodeTypeId ==
                UsdImagingTokens->UsdPreviewSurface);

            MACRO_MAP(TRY_LOAD, INPUT_LIST)
        }
    }
    else {
        spdlog::info("Not loaded a material");
    }
    *dirtyBits = Clean;
}

HdDirtyBits Hd_RUZINO_Material::GetInitialDirtyBitsMask() const
{
    return AllDirty;
}

#define requireTexCoord(INPUT)            \
    if (!INPUT.uv_primvar_name.empty()) { \
        return INPUT.uv_primvar_name;     \
    }

std::string Hd_RUZINO_Material::requireTexcoordName()
{
    MACRO_MAP(requireTexCoord, INPUT_LIST)
    return {};
}

void Hd_RUZINO_Material::Finalize(HdRenderParam* renderParam)
{
    static_cast<Hd_RUZINO_RenderParam*>(renderParam)->AcquireSceneForEdit();

    HdMaterial::Finalize(renderParam);
}

// --- GGX (Cook-Torrance) BRDF helpers ---

static float DistributionGGX(float NdotH, float alpha2)
{
    float denom = NdotH * NdotH * (alpha2 - 1.0f) + 1.0f;
    return alpha2 / (float(M_PI) * denom * denom);
}

static float GeometrySmithG1(float NdotV, float alpha2)
{
    if (NdotV <= 0.0f) return 0.0f;
    return 2.0f * NdotV / (NdotV + sqrtf(alpha2 + (1.0f - alpha2) * NdotV * NdotV));
}

static GfVec3f FresnelSchlick(float cosTheta, const GfVec3f& F0)
{
    float t = powf(1.0f - std::max(cosTheta, 0.0f), 5.0f);
    return F0 + (GfVec3f(1.0f) - F0) * t;
}

// PDF of sampling direction wi given wo, using mixture of cosine-diffuse + GGX-specular.
// All directions in tangent space (N = (0,0,1)).
static float MixedBrdfPdf(float NdotH, float VdotH, float NdotL, float alpha2, float p_spec)
{
    float D = DistributionGGX(NdotH, alpha2);
    float pdf_spec = (VdotH > 1e-6f) ? D * NdotH / (4.0f * VdotH) : 0.0f;
    float pdf_diff = NdotL / float(M_PI);
    return p_spec * pdf_spec + (1.0f - p_spec) * pdf_diff;
}

Color Hd_RUZINO_Material::Eval(GfVec3f wi, GfVec3f wo, GfVec2f texcoord)
{
    auto record = SampleMaterialRecord(texcoord);

    float NdotL = wi[2];  // cos(theta_i) in tangent space
    float NdotV = wo[2];  // cos(theta_o)
    if (NdotL <= 0.0f || NdotV <= 0.0f) return { 0, 0, 0 };

    GfVec3f h = (wi + wo).GetNormalized();
    float NdotH = std::max(h[2], 0.0f);
    float VdotH = std::max(GfDot(wo, h), 0.0f);

    float alpha  = std::max(record.roughness * record.roughness, 0.001f);
    float alpha2 = alpha * alpha;

    GfVec3f F0 = GfVec3f(0.04f) * (1.0f - record.metallic) +
                 record.diffuseColor * record.metallic;
    GfVec3f F = FresnelSchlick(VdotH, F0);
    float   D = DistributionGGX(NdotH, alpha2);
    float   G = GeometrySmithG1(NdotV, alpha2) * GeometrySmithG1(NdotL, alpha2);

    GfVec3f specular = F * (D * G / (4.0f * NdotV * NdotL + 1e-7f));
    GfVec3f kd       = (GfVec3f(1.0f) - F) * (1.0f - record.metallic);
    GfVec3f diffuse  = GfCompMult(kd, record.diffuseColor) / float(M_PI);

    return diffuse + specular;
}

Color Hd_RUZINO_Material::Sample(
    const GfVec3f& wo,
    GfVec3f& wi,
    float& pdf,
    GfVec2f texcoord,
    const std::function<float()>& uniform_float)
{
    auto record = SampleMaterialRecord(texcoord);

    float alpha  = std::max(record.roughness * record.roughness, 0.001f);
    float alpha2 = alpha * alpha;
    GfVec3f F0   = GfVec3f(0.04f) * (1.0f - record.metallic) +
                   record.diffuseColor * record.metallic;
    float F0_avg = (F0[0] + F0[1] + F0[2]) / 3.0f;
    // Probability of specular sampling: higher for metals and low roughness
    float p_spec = std::clamp(F0_avg + (1.0f - F0_avg) * record.metallic, 0.1f, 0.9f);

    if (uniform_float() < p_spec) {
        // Sample half-vector from GGX NDF, then reflect
        float xi1 = uniform_float(), xi2 = uniform_float();
        float phi      = 2.0f * float(M_PI) * xi1;
        float cosTheta = sqrtf((1.0f - xi2) / (1.0f + (alpha2 - 1.0f) * xi2));
        float sinTheta = sqrtf(std::max(0.0f, 1.0f - cosTheta * cosTheta));
        GfVec3f h(sinTheta * cosf(phi), sinTheta * sinf(phi), cosTheta);

        float VdotH = GfDot(wo, h);
        if (VdotH <= 0.0f) { pdf = 0.0f; return { 0, 0, 0 }; }
        wi = (2.0f * VdotH * h - wo).GetNormalized();
        if (wi[2] <= 0.0f) { pdf = 0.0f; return { 0, 0, 0 }; }

        float NdotH = h[2];
        pdf = MixedBrdfPdf(NdotH, VdotH, wi[2], alpha2, p_spec);
    } else {
        // Cosine-weighted diffuse sample
        float diff_pdf;
        wi = CosineWeightedDirection({ uniform_float(), uniform_float() }, diff_pdf);
        if (wi[2] <= 0.0f) { pdf = 0.0f; return { 0, 0, 0 }; }

        GfVec3f h   = (wi + wo).GetNormalized();
        float NdotH = std::max(h[2], 0.0f);
        float VdotH = std::max(GfDot(wo, h), 1e-6f);
        pdf = MixedBrdfPdf(NdotH, VdotH, wi[2], alpha2, p_spec);
    }

    if (pdf < 1e-7f) return { 0, 0, 0 };
    return Eval(wi, wo, texcoord);
}

float Hd_RUZINO_Material::Pdf(GfVec3f wi, GfVec3f wo, GfVec2f texcoord)
{
    auto record = SampleMaterialRecord(texcoord);
    if (wi[2] <= 0.0f || wo[2] <= 0.0f) return 0.0f;

    float alpha  = std::max(record.roughness * record.roughness, 0.001f);
    float alpha2 = alpha * alpha;
    GfVec3f F0   = GfVec3f(0.04f) * (1.0f - record.metallic) +
                   record.diffuseColor * record.metallic;
    float F0_avg = (F0[0] + F0[1] + F0[2]) / 3.0f;
    float p_spec = std::clamp(F0_avg + (1.0f - F0_avg) * record.metallic, 0.1f, 0.9f);

    GfVec3f h   = (wi + wo).GetNormalized();
    float NdotH = std::max(h[2], 0.0f);
    float VdotH = std::max(GfDot(wo, h), 1e-6f);
    return MixedBrdfPdf(NdotH, VdotH, wi[2], alpha2, p_spec);
}

RUZINO_NAMESPACE_CLOSE_SCOPE
