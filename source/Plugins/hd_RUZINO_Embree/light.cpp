#include "light.h"

#include <algorithm>
#include <cmath>
#include <spdlog/spdlog.h>

#include "pxr/base/gf/plane.h"
#include "pxr/base/gf/ray.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/imaging/glf/simpleLight.h"
#include "pxr/imaging/hd/changeTracker.h"
#include "pxr/imaging/hd/rprimCollection.h"
#include "pxr/imaging/hd/sceneDelegate.h"
#include "pxr/imaging/hio/image.h"
#include "renderParam.h"
#include "texture.h"
#include "utils/math.hpp"
#include "utils/sampling.hpp"

RUZINO_NAMESPACE_OPEN_SCOPE
using namespace pxr;
void Hd_RUZINO_Light::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    static_cast<Hd_RUZINO_RenderParam*>(renderParam)->AcquireSceneForEdit();

    TRACE_FUNCTION();
    HF_MALLOC_TAG_FUNCTION();

    TF_UNUSED(renderParam);

    if (!TF_VERIFY(sceneDelegate != nullptr)) {
        return;
    }

    const SdfPath& id = GetId();

    // Change tracking
    HdDirtyBits bits = *dirtyBits;

    // Transform
    if (bits & DirtyTransform) {
        _params[HdTokens->transform] = VtValue(sceneDelegate->GetTransform(id));
    }

    // Lighting Params
    if (bits & DirtyParams) {
        HdChangeTracker& changeTracker =
            sceneDelegate->GetRenderIndex().GetChangeTracker();

        // Remove old dependencies
        VtValue val = Get(HdTokens->filters);
        if (val.IsHolding<SdfPathVector>()) {
            auto lightFilterPaths = val.UncheckedGet<SdfPathVector>();
            for (const SdfPath& filterPath : lightFilterPaths) {
                changeTracker.RemoveSprimSprimDependency(filterPath, id);
            }
        }

        if (_lightType == HdPrimTypeTokens->simpleLight) {
            _params[HdLightTokens->params] =
                sceneDelegate->Get(id, HdLightTokens->params);
        }

        // Add new dependencies
        val = Get(HdTokens->filters);
        if (val.IsHolding<SdfPathVector>()) {
            auto lightFilterPaths = val.UncheckedGet<SdfPathVector>();
            for (const SdfPath& filterPath : lightFilterPaths) {
                changeTracker.AddSprimSprimDependency(filterPath, id);
            }
        }
    }

    *dirtyBits = Clean;
}

HdDirtyBits Hd_RUZINO_Light::GetInitialDirtyBitsMask() const
{
    if (_lightType == HdPrimTypeTokens->simpleLight ||
        _lightType == HdPrimTypeTokens->distantLight) {
        return AllDirty;
    }
    else {
        return (DirtyParams | DirtyTransform);
    }
}

bool Hd_RUZINO_Light::IsDomeLight()
{
    return _lightType == HdPrimTypeTokens->domeLight;
}

void Hd_RUZINO_Light::Finalize(HdRenderParam* renderParam)
{
    static_cast<Hd_RUZINO_RenderParam*>(renderParam)->AcquireSceneForEdit();

    HdLight::Finalize(renderParam);
}

VtValue Hd_RUZINO_Light::Get(const TfToken& token) const
{
    VtValue val;
    TfMapLookup(_params, token, &val);
    return val;
}

Color Hd_RUZINO_Sphere_Light::Sample(
    const GfVec3f& pos,
    GfVec3f& dir,
    GfVec3f& sampled_light_pos,

    float& sample_light_pdf,
    const std::function<float()>& uniform_float)
{
    auto distanceVec = position - pos;

    auto basis = constructONB(-distanceVec.GetNormalized());

    auto distance = distanceVec.GetLength();

    // A sphere light is treated as all points on the surface spreads energy
    // uniformly:
    float sample_pos_pdf;
    // First we sample a point on the hemi sphere:
    auto sampledDir = CosineWeightedDirection(
        GfVec2f(uniform_float(), uniform_float()), sample_pos_pdf);
    auto worldSampledDir = basis * sampledDir;

    auto sampledPosOnSurface = worldSampledDir * radius + position;
    sampled_light_pos = sampledPosOnSurface;

    // Then we can decide the direction.
    dir = (sampledPosOnSurface - pos).GetNormalized();

    // and the pdf (with the measure of solid angle):
    float cosVal = GfDot(-dir, worldSampledDir.GetNormalized());

    sample_light_pdf =
        sample_pos_pdf / radius / radius / cosVal * distance * distance;

    // Finally we calculate the radiance
    if (cosVal < 0) {
        return Color{ 0 };
    }
    return irradiance / M_PI;
}

float Hd_RUZINO_Sphere_Light::Pdf(
    const GfVec3f& pos,
    const GfVec3f& dir,
    const GfVec3f& hit_pos)
{
    // Verify hit_pos is on this sphere
    if (std::abs((hit_pos - position).GetLength() - radius) > 0.05f * radius)
        return 0.f;

    GfVec3f worldSampledDir = (hit_pos - position).GetNormalized();
    GfVec3f dirFromLightToPos = (pos - position).GetNormalized();
    float cosTerm = GfDot(worldSampledDir, dirFromLightToPos);
    if (cosTerm <= 0.f) return 0.f;

    float sample_pos_pdf = cosTerm / float(M_PI);
    GfVec3f dirN = dir.GetNormalized();
    float cosVal = GfDot(-dirN, worldSampledDir);
    if (cosVal <= 0.f) return 0.f;

    float dist = (hit_pos - pos).GetLength();
    return sample_pos_pdf / (radius * radius) / cosVal * (dist * dist);
}

Color Hd_RUZINO_Sphere_Light::Intersect(const GfRay& ray, float& depth)
{
    double distance;
    if (ray.Intersect(
            GfRange3d{ position - GfVec3d{ radius },
                       position + GfVec3d{ radius } })) {
        if (ray.Intersect(position, radius, &distance)) {
            depth = distance;

            return irradiance / M_PI;
        }
    }
    depth = std::numeric_limits<float>::infinity();
    return { 0, 0, 0 };
}

void Hd_RUZINO_Sphere_Light::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    Hd_RUZINO_Light::Sync(sceneDelegate, renderParam, dirtyBits);
    auto id = GetId();

    radius = sceneDelegate->GetLightParamValue(id, HdLightTokens->radius)
                 .Get<float>();

    auto diffuse = sceneDelegate->GetLightParamValue(id, HdLightTokens->diffuse)
                       .Get<float>();

    auto intensity =
        sceneDelegate->GetLightParamValue(id, HdLightTokens->intensity)
            .GetWithDefault<float>();
    power = sceneDelegate->GetLightParamValue(id, HdLightTokens->color)
                .Get<GfVec3f>() *
            diffuse * intensity;

    auto transform = Get(HdTokens->transform).GetWithDefault<GfMatrix4d>();

    GfVec3d p = transform.ExtractTranslation();
    position = GfVec3f(p[0], p[1], p[2]);

    area = 4 * M_PI * radius * radius;

    irradiance = power / area;
}

Color Hd_RUZINO_Dome_Light::Sample(
    const GfVec3f& pos,
    GfVec3f& dir,
    GfVec3f& sampled_light_pos,
    float& sample_light_pdf,
    const std::function<float()>& uniform_float)
{
    dir = UniformSampleSphere(
        GfVec2f{ uniform_float(), uniform_float() }, sample_light_pdf);
    sampled_light_pos = dir * std::numeric_limits<float>::max() / 100.f;

    return Le(dir);
}

float Hd_RUZINO_Dome_Light::Pdf(
    const GfVec3f& /*pos*/,
    const GfVec3f& /*dir*/,
    const GfVec3f& /*hit_pos*/)
{
    return 1.0f / (4.0f * float(M_PI));
}

Color Hd_RUZINO_Dome_Light::Intersect(const GfRay& ray, float& depth)
{
    depth = 10000000.f;
    return Le(GfVec3f(ray.GetDirection()).GetNormalized());
}

void Hd_RUZINO_Dome_Light::_PrepareDomeLight(
    SdfPath const& id,
    HdSceneDelegate* sceneDelegate)
{
    const VtValue v =
        sceneDelegate->GetLightParamValue(id, HdLightTokens->textureFile);
    if (!v.IsEmpty()) {
        if (v.IsHolding<SdfAssetPath>()) {
            textureFileName = v.UncheckedGet<SdfAssetPath>();
            texture = std::make_unique<Texture2D>(textureFileName);
            if (!texture->isValid()) {
                texture = nullptr;
            }

            spdlog::info(
                ("Attempting to load file " + textureFileName.GetAssetPath())
                    .c_str());
        }
        else {
            texture = nullptr;
        }
    }
    auto diffuse = sceneDelegate->GetLightParamValue(id, HdLightTokens->diffuse)
                       .Get<float>();
    radiance = sceneDelegate->GetLightParamValue(id, HdLightTokens->color)
                   .Get<GfVec3f>() *
               diffuse;
}

void Hd_RUZINO_Dome_Light::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    Hd_RUZINO_Light::Sync(sceneDelegate, renderParam, dirtyBits);

    auto id = GetId();
    _PrepareDomeLight(id, sceneDelegate);
}

Color Hd_RUZINO_Dome_Light::Le(const GfVec3f& dir)
{
    if (texture != nullptr) {
        auto uv = GfVec2f(
            (M_PI + std::atan2(dir[1], dir[0])) / 2.0 / M_PI,
            0.5 - dir[2] * 0.5);

        auto value = texture->Evaluate(uv);

        if (texture->component_conut() >= 3) {
            return GfCompMult(Color{ value[0], value[1], value[2] }, radiance);
        }
    }
    return radiance;
}

void Hd_RUZINO_Dome_Light::Finalize(HdRenderParam* renderParam)
{
    texture = nullptr;
    Hd_RUZINO_Light::Finalize(renderParam);
}

// HW7_TODO: write the following, you should refer to the sphere light.

void Hd_RUZINO_Distant_Light::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    Hd_RUZINO_Light::Sync(sceneDelegate, renderParam, dirtyBits);
    auto id = GetId();
    angle = sceneDelegate->GetLightParamValue(id, HdLightTokens->angle)
                .Get<float>();
    angle = std::clamp(angle, 0.03f, 89.9f) * M_PI / 180.0f;

    auto diffuse = sceneDelegate->GetLightParamValue(id, HdLightTokens->diffuse)
                       .Get<float>();
    radiance = sceneDelegate->GetLightParamValue(id, HdLightTokens->color)
                   .Get<GfVec3f>() *
               diffuse / (1 - cos(angle)) / 2.0 / M_PI;

    auto transform = Get(HdTokens->transform).GetWithDefault<GfMatrix4d>();

    direction =
        GfVec3f(transform.TransformDir(GfVec3f(0, 0, -1)).GetNormalized());
}

float Hd_RUZINO_Distant_Light::Pdf(
    const GfVec3f& /*pos*/,
    const GfVec3f& dir,
    const GfVec3f& /*hit_pos*/)
{
    GfVec3f dirN = dir.GetNormalized();
    float cosAngle = GfDot(dirN, direction);
    if (cosAngle <= std::cos((double)angle)) return 0.f;
    float sinTheta = sqrtf(std::max(0.0f, 1.0f - cosAngle * cosAngle));
    if (sinTheta < 1e-6f) return 1.0f / (2.0f * float(M_PI) * angle * angle);
    return 1.0f / (sinTheta * 2.0f * float(M_PI) * angle);
}

Color Hd_RUZINO_Distant_Light::Sample(
    const GfVec3f& pos,
    GfVec3f& dir,
    GfVec3f& sampled_light_pos,
    float& sample_light_pdf,
    const std::function<float()>& uniform_float)
{
    float theta = uniform_float() * angle;
    float phi = uniform_float() * 2 * M_PI;

    auto sampled_dir =
        GfVec3f(sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta));

    auto basis = constructONB(-direction);

    dir = basis * sampled_dir;
    sampled_light_pos = pos + dir * 10000000.f;

    sample_light_pdf = 1.0f / sin(theta) / (2.0f * M_PI * angle);

    return radiance;
}

Color Hd_RUZINO_Distant_Light::Intersect(const GfRay& ray, float& depth)
{
    depth = 10000000.f;

    if (GfDot(ray.GetDirection().GetNormalized(), -direction) > cos(angle)) {
        return radiance;
    }
    return Color(0);
}

Color Hd_RUZINO_Rect_Light::Sample(
    const GfVec3f& pos,
    GfVec3f& dir,
    GfVec3f& sampled_light_pos,
    float& sample_light_pdf,
    const std::function<float()>& uniform_float)
{
    float u = uniform_float();
    float v = uniform_float();
    sampled_light_pos = corner0 + u * (corner2 - corner0) + v * (corner1 - corner0);
    dir = (sampled_light_pos - pos).GetNormalized();
    float distSq = (sampled_light_pos - pos).GetLengthSq();

    GfVec3f normal = GfCross(corner2 - corner0, corner1 - corner0).GetNormalized();
    float cosThetaL = GfDot(normal, -dir);

    if (cosThetaL <= 1e-6) {
        sample_light_pdf = 0;
        return { 0, 0, 0 };
    }

    sample_light_pdf = distSq / (area * cosThetaL);
    return irradiance / M_PI;
}

float Hd_RUZINO_Rect_Light::Pdf(
    const GfVec3f& pos,
    const GfVec3f& dir,
    const GfVec3f& hit_pos)
{
    GfVec3f normal = GfCross(corner2 - corner0, corner1 - corner0).GetNormalized();
    GfVec3f dirN   = dir.GetNormalized();
    float cosThetaL = GfDot(normal, -dirN);
    if (cosThetaL <= 1e-6f) return 0.f;

    // Check hit_pos is inside the rectangle
    GfVec3f vp = hit_pos - corner0;
    GfVec3f v0 = corner2 - corner0;
    GfVec3f v1 = corner1 - corner0;
    float u = GfDot(v0, vp) / GfDot(v0, v0);
    float v = GfDot(v1, vp) / GfDot(v1, v1);
    if (u < -0.01f || u > 1.01f || v < -0.01f || v > 1.01f) return 0.f;

    float distSq = (hit_pos - pos).GetLengthSq();
    return distSq / (area * cosThetaL);
}

// HW7_TODO: implement the intersect function for rectangle light, you can refer to the sphere light, but you need to consider the fact that rectangle light is not a point light source.
Color Hd_RUZINO_Rect_Light::Intersect(const GfRay& ray, float& depth)
{
    GfVec3f normal = GfCross(corner2 - corner0, corner1 - corner0).GetNormalized();
    float denom = GfDot(normal, GfVec3f(ray.GetDirection()));
    if (denom >= -1e-6) return { 0, 0, 0 };

    float d = GfDot(normal, corner0);
    float t = (d - GfDot(normal, GfVec3f(ray.GetStartPoint()))) / denom;
    if (t < 0) return { 0, 0, 0 };

    GfVec3f p = GfVec3f(ray.GetPoint(t));

    // Check if inside rectangle using coordinate mapping
    GfVec3f v0 = corner2 - corner0;
    GfVec3f v1 = corner1 - corner0;
    GfVec3f vp = p - corner0;

    float d00 = GfDot(v0, v0);
    float d11 = GfDot(v1, v1);
    float d0p = GfDot(v0, vp);
    float d1p = GfDot(v1, vp);

    float u = d0p / d00;
    float v = d1p / d11;

    if (u >= 0 && u <= 1 && v >= 0 && v <= 1) {
        depth = t;
        return irradiance / M_PI;
    }

    return { 0, 0, 0 };
}

void Hd_RUZINO_Rect_Light::Sync(
    HdSceneDelegate* sceneDelegate,
    HdRenderParam* renderParam,
    HdDirtyBits* dirtyBits)
{
    Hd_RUZINO_Light::Sync(sceneDelegate, renderParam, dirtyBits);

    auto transform = Get(HdTokens->transform).GetWithDefault<GfMatrix4d>();

    auto id = GetId();
    width = sceneDelegate->GetLightParamValue(id, HdLightTokens->width)
                .Get<float>();
    height = sceneDelegate->GetLightParamValue(id, HdLightTokens->height)
                 .Get<float>();

    corner0 = GfVec3f(
        transform.TransformAffine(GfVec3f(-0.5 * width, -0.5 * height, 0)));
    corner1 = GfVec3f(
        transform.TransformAffine(GfVec3f(-0.5 * width, 0.5 * height, 0)));
    corner2 = GfVec3f(
        transform.TransformAffine(GfVec3f(0.5 * width, -0.5 * height, 0)));
    corner3 = GfVec3f(
        transform.TransformAffine(GfVec3f(0.5 * width, 0.5 * height, 0)));

    auto diffuse = sceneDelegate->GetLightParamValue(id, HdLightTokens->diffuse)
                       .Get<float>();
    auto intensity = sceneDelegate->GetLightParamValue(id, HdLightTokens->intensity)
                       .GetWithDefault<float>(1.0f);
    power = sceneDelegate->GetLightParamValue(id, HdLightTokens->color)
                .Get<GfVec3f>() *
            diffuse * intensity;

    // HW7_TODO: calculate irradiance
    area = width * height;
    irradiance = power / area;
}

RUZINO_NAMESPACE_CLOSE_SCOPE
