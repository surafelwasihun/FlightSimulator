#version 330 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aTexCoord;
layout(location = 3) in vec3 aColor;

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProjection;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vTexCoord;
out vec3 vBiomeColor;

void main() {
    vec4 worldPosition = uModel * vec4(aPos, 1.0);
    vWorldPos   = worldPosition.xyz;
    vNormal     = mat3(uModel) * aNormal;
    vTexCoord   = aTexCoord;
    vBiomeColor = pow(max(aColor, vec3(0.0)), vec3(2.2));

    gl_Position = uProjection * uView * worldPosition;
}
