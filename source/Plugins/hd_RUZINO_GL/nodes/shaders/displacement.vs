#version 430 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(std430, binding = 0) buffer buffer0 {
    vec2 data[];
} aTexcoord;

out vec3 vertexPosition;
out vec3 vertexNormal;
out vec2 vTexcoord;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform sampler2D normalMapSampler;

// Tune this per-scene: higher = more visible bumps
const float displacementScale = 0.3;

void main() {
    vTexcoord = aTexcoord.data[gl_VertexID];
    vTexcoord.y = 1.0 - vTexcoord.y;

    // Sample grayscale displacement: center at 0.5 so values > 0.5 push out,
    // values < 0.5 push in.
    float d = texture(normalMapSampler, vTexcoord).r;
    vec3 displacedPos = aPos + aNormal * (d - 0.5) * displacementScale;

    gl_Position = projection * view * model * vec4(displacedPos, 1.0);
    vec4 vPosition = model * vec4(displacedPos, 1.0);
    vertexPosition = vPosition.xyz / vPosition.w;
    vertexNormal = normalize(inverse(transpose(mat3(model))) * aNormal);
}
