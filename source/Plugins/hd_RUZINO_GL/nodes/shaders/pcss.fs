#version 430 core

struct Light {
    mat4 light_projection;
    mat4 light_view;
    vec3 position;
    float radius;
    vec3 color;
    int shadow_map_id;
};

layout(binding = 0) buffer lightsBuffer {
    Light lights[4];
};

uniform vec2 iResolution;
uniform sampler2D diffuseColorSampler;
uniform sampler2D normalMapSampler;
uniform sampler2D metallicRoughnessSampler;
uniform sampler2DArray shadow_maps;
uniform sampler2D position;

uniform vec3 camPos;
uniform int light_count;

layout(location = 0) out vec4 Color;

// Poisson disk samples for blocker search and PCF
const vec2 poissonDisk[16] = vec2[16](
    vec2(-0.94201624, -0.39906216),
    vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870),
    vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432),
    vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845),
    vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554),
    vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023),
    vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507),
    vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367),
    vec2( 0.14383161, -0.14100790)
);

#define BLOCKER_SEARCH_SAMPLES 16
#define PCF_SAMPLES 16

float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

mat2 randomRotation(vec2 seed) {
    float angle = hash(seed) * 6.28318530718;
    float c = cos(angle), s = sin(angle);
    return mat2(c, -s, s, c);
}

// Step 1: Find average blocker depth in a search region around projCoords.
// searchRadius is in UV space. Returns -1 if no blockers found (fully lit).
float FindAvgBlockerDepth(vec3 projCoords, float searchRadius, float bias, int lightId) {
    float blockerSum = 0.0;
    int numBlockers = 0;
    mat2 rot = randomRotation(projCoords.xy * 1000.0);

    for (int i = 0; i < BLOCKER_SEARCH_SAMPLES; i++) {
        vec2 offset = rot * poissonDisk[i] * searchRadius;
        float shadowDepth = texture(shadow_maps, vec3(projCoords.xy + offset, float(lightId))).r;
        if (projCoords.z - bias > shadowDepth) {
            blockerSum += shadowDepth;
            numBlockers++;
        }
    }

    if (numBlockers == 0) return -1.0;
    return blockerSum / float(numBlockers);
}

// Step 3: PCF with a variable filter radius (in UV space).
float PCF_Filter(vec3 projCoords, float filterRadius, float bias, int lightId) {
    float shadowSum = 0.0;
    mat2 rot = randomRotation(projCoords.xy * 1000.0 + vec2(31.41, 27.18));
    for (int i = 0; i < PCF_SAMPLES; i++) {
        vec2 offset = rot * poissonDisk[i] * filterRadius;
        float closestDepth = texture(shadow_maps, vec3(projCoords.xy + offset, float(lightId))).r;
        shadowSum += (projCoords.z - bias > closestDepth) ? 0.0 : 1.0;
    }
    return shadowSum / float(PCF_SAMPLES);
}

// Full PCSS: blocker search -> penumbra width -> variable PCF.
// lightRadius is the light's physical radius in world space.
float PCSS(vec3 projCoords, float bias, float lightRadius, int lightId) {
    float dReceiver = projCoords.z;

    // Light radius in UV space depends on depth and projection FOV.
    // With FOV=120 (tan(60°)=1.732), at depth d: UV size = worldSize / (d * 1.732).
    // Scale by 0.5 to account for NDC->UV mapping.
    float lightSizeUV = lightRadius / (dReceiver * 1.732) * 0.5;
    lightSizeUV = clamp(lightSizeUV, 0.001, 0.05);

    // Step 1: Blocker search within lightSizeUV radius
    float avgBlockerDepth = FindAvgBlockerDepth(projCoords, lightSizeUV, bias, lightId);

    // No blockers -> fully lit
    if (avgBlockerDepth < 0.0) return 1.0;

    // Step 2: Penumbra width estimate
    // w_penumbra = (d_receiver - d_blocker) / d_blocker * w_light
    float penumbraWidth = (dReceiver - avgBlockerDepth) / avgBlockerDepth * lightSizeUV;
    penumbraWidth = clamp(penumbraWidth, 0.0005, 0.08);

    // Step 3: PCF with penumbra-sized kernel
    return PCF_Filter(projCoords, penumbraWidth, bias, lightId);
}

void main() {
    vec2 uv = gl_FragCoord.xy / iResolution;

    vec3 worldPos = texture(position, uv).xyz;
    vec3 n = normalize(texture(normalMapSampler, uv).xyz);
    vec3 albedo = texture(diffuseColorSampler, uv).xyz;

    if (length(worldPos) < 1e-7 && length(n) < 1e-7) {
        discard;
    }

    vec4 metalnessRoughness = texture(metallicRoughnessSampler, uv);
    float roughness = clamp(metalnessRoughness.y, 0.05, 1.0);

    vec3 viewDir = normalize(camPos - worldPos);

    vec3 ambient = 0.1 * albedo;
    vec3 finalColor = ambient;

    for (int i = 0; i < light_count; i++) {
        Light light = lights[i];

        vec3 lightVec = light.position - worldPos;
        float dist = length(lightVec);
        vec3 lightDir = normalize(lightVec);
        vec3 halfDir = normalize(lightDir + viewDir);

        float diff = max(abs(dot(n, lightDir)), 0.0);
        float shininess = exp2(10.0 * (1.0 - roughness));
        float spec = pow(max(dot(n, halfDir), 0.0), shininess);

        float attenuation = 1.0 / (1.0 + 0.1 * dist + 0.01 * dist * dist);
        vec3 radiance = light.color * attenuation;

        // Transform fragment to light clip space
        vec4 lightSpacePos = light.light_projection * light.light_view * vec4(worldPos, 1.0);
        vec3 projCoords = lightSpacePos.xyz / lightSpacePos.w;
        projCoords = projCoords * 0.5 + 0.5;

        float shadow = 1.0;
        if (projCoords.z >= 0.0 && projCoords.z <= 1.0 &&
            projCoords.x >= 0.0 && projCoords.x <= 1.0 &&
            projCoords.y >= 0.0 && projCoords.y <= 1.0) {
            float bias = max(0.005 * (1.0 - dot(n, lightDir)), 0.0005);
            shadow = PCSS(projCoords, bias, light.radius, light.shadow_map_id);
        }

        finalColor += shadow * (diff * albedo + spec * vec3(0.5)) * radiance;
    }

    finalColor = pow(finalColor, vec3(1.0 / 2.2));
    Color = vec4(finalColor, 1.0);
}
