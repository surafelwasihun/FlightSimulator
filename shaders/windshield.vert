#version 330 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in vec3 aNormal;
layout(location = 3) in float aPane; // 0 = left front, 1 = right front, 2 = left side, 3 = right side

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProjection;

out vec2 vUV;
out vec3 vLocalPos;
out vec3 vNormal;
out float vPane;

void main() {
    vUV = aUV;
    vLocalPos = aPos;
    vNormal = aNormal;
    vPane = aPane;
    gl_Position = uProjection * uView * uModel * vec4(aPos, 1.0);
}
