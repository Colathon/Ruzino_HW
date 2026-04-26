#version 430 core

uniform sampler2D colorSampler;
uniform sampler2D positionSampler;
uniform sampler2D normalSampler;
uniform mat4 view;
uniform mat4 projection;
uniform vec2 iResolution;

layout(location = 0) out vec4 Color;

#define PI 3.14159265359
#define NUM_SAMPLES 32

// Simple hash for pseudo-random numbers
float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

void main() {
    vec2 uv = gl_FragCoord.xy / iResolution;

    vec4 litColor = texture(colorSampler, uv);
    vec3 worldPos = texture(positionSampler, uv).xyz;
    vec3 worldNormal = texture(normalSampler, uv).xyz;

    // Skip background pixels
    if (length(worldPos) < 1e-6 && length(worldNormal) < 1e-6) {
        Color = litColor;
        return;
    }

    vec3 n = normalize(worldNormal);

    // SSAO parameters
    const float radius = 0.5;  // sampling radius in world units
    const float bias = 0.025;  // depth bias to avoid self-occlusion

    // Build orthonormal basis aligned with the surface normal (TBN in world space)
    vec3 up = abs(n.z) < 0.999 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
    vec3 tangent   = normalize(cross(up, n));
    vec3 bitangent = cross(n, tangent);

    // Fragment view-space Z for range check
    float fragViewZ = (view * vec4(worldPos, 1.0)).z;

    float occlusion = 0.0;
    int validSamples = 0;

    for (int i = 0; i < NUM_SAMPLES; i++) {
        // Generate unique seeds per sample per pixel
        vec2 seed1 = gl_FragCoord.xy * 0.017 + float(i) * vec2(0.1873, 0.3141);
        vec2 seed2 = gl_FragCoord.xy * 0.031 + float(i) * vec2(0.5678, 0.7854);

        float u = hash(seed1);
        float v = hash(seed2);

        // Cosine-weighted hemisphere direction (z >= 0 by construction)
        float phi      = 2.0 * PI * u;
        float cosTheta = sqrt(1.0 - v);
        float sinTheta = sqrt(v);
        vec3 sampleDir = vec3(sinTheta * cos(phi), sinTheta * sin(phi), cosTheta);

        // Concentrate samples closer to the surface for better contact shadows
        float scale = float(i + 1) / float(NUM_SAMPLES);
        scale = mix(0.1, 1.0, scale * scale);

        // Rotate into world space along the surface normal
        vec3 sampleOffset =
            (tangent   * sampleDir.x +
             bitangent * sampleDir.y +
             n         * sampleDir.z) * radius * scale;

        vec3 sampleWorldPos = worldPos + sampleOffset;

        // Project sample to clip space then to screen UV
        vec4 sampleClip = projection * view * vec4(sampleWorldPos, 1.0);
        sampleClip.xyz /= sampleClip.w;

        // Discard samples outside the view frustum
        if (sampleClip.z < -1.0 || sampleClip.z > 1.0) continue;
        vec2 sampleUV = sampleClip.xy * 0.5 + 0.5;
        if (sampleUV.x < 0.0 || sampleUV.x > 1.0 ||
            sampleUV.y < 0.0 || sampleUV.y > 1.0) continue;

        // Look up the actual scene position at the projected screen location
        vec3 actualWorldPos = texture(positionSampler, sampleUV).xyz;

        // Skip background samples
        if (length(actualWorldPos) < 1e-5) continue;

        // Compare view-space depths.
        // In OpenGL view space the camera looks along -Z, so closer = less negative Z.
        // If actual geometry is closer to camera than our sample, it occludes the sample.
        float actualViewZ = (view * vec4(actualWorldPos, 1.0)).z;
        float sampleViewZ = (view * vec4(sampleWorldPos, 1.0)).z;

        // Range check: ignore occluders that are much farther than the sampling radius
        float rangeCheck = smoothstep(0.0, 1.0, radius / abs(fragViewZ - actualViewZ));

        occlusion += (actualViewZ >= sampleViewZ + bias) ? rangeCheck : 0.0;
        validSamples++;
    }

    float ao = 1.0;
    if (validSamples > 0) {
        ao = 1.0 - (occlusion / float(validSamples));
        // Increase contrast
        ao = pow(ao, 2.0);
    }

    Color = vec4(litColor.rgb * ao, litColor.a);
}
