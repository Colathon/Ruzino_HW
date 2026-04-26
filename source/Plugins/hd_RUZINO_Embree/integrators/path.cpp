#include "path.h"

#include <random>

#include "../surfaceInteraction.h"
RUZINO_NAMESPACE_OPEN_SCOPE
using namespace pxr;

VtValue PathIntegrator::Li(const GfRay& ray, std::default_random_engine& random)
{
    std::uniform_real_distribution<float> uniform_dist(
        0.0f, 1.0f - std::numeric_limits<float>::epsilon());
    std::function<float()> uniform_float = std::bind(uniform_dist, random);

    auto color = EstimateOutGoingRadiance(ray, uniform_float, 0);

    return VtValue(GfVec3f(color[0], color[1], color[2]));
}

GfVec3f PathIntegrator::EstimateOutGoingRadiance(
    const GfRay& ray,
    const std::function<float()>& uniform_float,
    int recursion_depth)
{
    if (recursion_depth >= 50) {
        return {};
    }

    SurfaceInteraction si;
    bool hitGeom = Intersect(ray, si);

    GfVec3f intersectPos;
    GfVec3f lightColor = IntersectLights(ray, intersectPos);
    float lightDepth = (lightColor != GfVec3f(0)) ? (intersectPos - GfVec3f(ray.GetStartPoint())).GetLength() : std::numeric_limits<float>::infinity();
    float geomDepth = hitGeom ? (si.position - GfVec3f(ray.GetStartPoint())).GetLength() : std::numeric_limits<float>::infinity();

    if (lightDepth < geomDepth) {
        if (recursion_depth == 0) {
            return lightColor;
        }
        return GfVec3f{ 0, 0, 0 };
    }

    if (!hitGeom) {
        if (recursion_depth == 0) {
            return IntersectDomeLight(ray);
        }

        return GfVec3f{ 0, 0, 0 };
    }

    // Flip the normal if opposite
    if (GfDot(si.shadingNormal, ray.GetDirection()) > 0) {
        si.flipNormal();
        si.PrepareTransforms();
    }

    GfVec3f directLight = EstimateDirectLight(si, uniform_float);

    // HW7_TODO: Estimate global lighting here.
    GfVec3f globalLight = GfVec3f{ 0.f };

    float rr_prob = 0.8f;
    if (recursion_depth >= 3) {
        if (uniform_float() > rr_prob) {
            return directLight;
        }
    }

    GfVec3f wi;
    float pdf;
    GfVec3f f = si.Sample(wi, pdf, uniform_float);
    if (pdf > 1e-5f) {
        float cosTheta = std::abs(GfDot(wi, si.shadingNormal));
        GfRay next_ray(si.position + wi * 0.001f, wi);
        GfVec3f li = EstimateOutGoingRadiance(next_ray, uniform_float, recursion_depth + 1);
        globalLight = GfCompMult(f, li) * cosTheta / pdf;
        if (recursion_depth >= 3) {
            globalLight /= rr_prob;
        }
    }

    return directLight + globalLight;
}

RUZINO_NAMESPACE_CLOSE_SCOPE
