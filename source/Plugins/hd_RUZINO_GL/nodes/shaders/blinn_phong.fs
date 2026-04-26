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

void main() {
    vec2 uv = gl_FragCoord.xy / iResolution;

    // 获取 G-Buffer 数据
    vec3 worldPos = texture(position, uv).xyz;
    vec3 n = normalize(texture(normalMapSampler, uv).xyz);
    vec3 albedo = texture(diffuseColorSampler, uv).xyz;
    
    // 如果位置和法线都为0，通常是背景
    if (length(worldPos) < 1e-7 && length(n) < 1e-7) {
        discard;
    }

    vec4 metalnessRoughness = texture(metallicRoughnessSampler, uv);
    float roughness = clamp(metalnessRoughness.y, 0.05, 1.0);

    vec3 viewDir = normalize(camPos - worldPos);
    
    // 1. 基础环境光 (解决死黑问题)
    vec3 ambient = 0.1 * albedo;
    vec3 finalColor = ambient;

    for(int i = 0; i < light_count; i ++) {
        Light light = lights[i];
        
        vec3 lightVec = light.position - worldPos;
        float dist = length(lightVec);
        vec3 lightDir = normalize(lightVec);
        vec3 halfDir = normalize(lightDir + viewDir);

        // 2. 漫反射 (Diffuse)
        float diff = max(dot(n, lightDir), 0.0);
        
        // 3. 高光 (Specular) - 改进指数计算
        float shininess = exp2(10.0 * (1.0 - roughness)); 
        float spec = pow(max(dot(n, halfDir), 0.0), shininess);
        
        // 简单的距离衰减
        float attenuation = 1.0 / (1.0 + 0.1 * dist + 0.01 * dist * dist);
        vec3 radiance = light.color * attenuation;

        // 4. 阴影映射 (Shadow Mapping)
        vec4 lightSpacePos = light.light_projection * light.light_view * vec4(worldPos, 1.0);
        vec3 projCoords = lightSpacePos.xyz / lightSpacePos.w;
        projCoords = projCoords * 0.5 + 0.5;

        float shadow = 1.0;
        if (projCoords.z >= 0.0 && projCoords.z <= 1.0 &&
            projCoords.x >= 0.0 && projCoords.x <= 1.0 &&
            projCoords.y >= 0.0 && projCoords.y <= 1.0) {
            float currentDepth = projCoords.z;
            float bias = max(0.005 * (1.0 - dot(n, lightDir)), 0.0005);
            // PCF: 3x3 kernel soft shadows
            vec2 texelSize = 1.0 / vec2(textureSize(shadow_maps, 0).xy);
            float shadowSum = 0.0;
            for (int dx = -1; dx <= 1; dx++) {
                for (int dy = -1; dy <= 1; dy++) {
                    float closestDepth = texture(shadow_maps,
                        vec3(projCoords.xy + vec2(dx, dy) * texelSize,
                             light.shadow_map_id)).r;
                    shadowSum += (currentDepth - bias > closestDepth) ? 0.0 : 1.0;
                }
            }
            shadow = shadowSum / 9.0;
        }

        finalColor += shadow * (diff * albedo + spec * vec3(0.5)) * radiance;
    }

    // 伽马校正
    finalColor = pow(finalColor, vec3(1.0/2.2));
    Color = vec4(finalColor, 1.0);
}
