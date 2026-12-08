#version 330 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in vec4 aColor;
layout(location = 3) in float aType; // 0=smoke, 1=fire, 2=spark, 3=debris

uniform mat4 uView;
uniform mat4 uProjection;

out vec2 vUV;
out vec4 vColor;
out float vType;

void main() {
    vUV = aUV;
    vColor = aColor;
    vType = aType;
    gl_Position = uProjection * uView * vec4(aPos, 1.0);
}
