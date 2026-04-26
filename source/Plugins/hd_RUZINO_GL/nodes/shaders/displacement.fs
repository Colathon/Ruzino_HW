#version 430

layout(location = 0) out vec3 position;
layout(location = 1) out float depth;
layout(location = 2) out vec2 texcoords;
layout(location = 3) out vec3 diffuseColor;
layout(location = 4) out vec2 metallicRoughness;
layout(location = 5) out vec3 normal;

in vec3 vertexPosition;
in vec3 vertexNormal;
in vec2 vTexcoord;

uniform mat4 projection;
uniform mat4 view;
uniform sampler2D diffuseColorSampler;
uniform sampler2D metallicRoughnessSampler;
uniform sampler2D normalMapSampler;

void main() {
    position = vertexPosition;
    vec4 clipPos = projection * view * vec4(position, 1.0);
    depth = clipPos.z / clipPos.w;
    texcoords = vTexcoord;

    diffuseColor = texture(diffuseColorSampler, vTexcoord).xyz;

    metallicRoughness = texture(metallicRoughnessSampler, vTexcoord).zy;
    normal = normalize(vertexNormal);
}
