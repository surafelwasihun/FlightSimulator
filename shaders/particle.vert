#version 330 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in float aAlpha;
layout(location = 3) in float aIsSnow;

uniform mat4 uView;
uniform mat4 uProjection;
uniform vec3 uLightColor;

out vec2 vUV;
out float vAlpha;
out float vIsSnow;
out vec3 vLightLin;

void main() {
    vUV     = aUV;
    vAlpha  = aAlpha;
    vIsSnow = aIsSnow;
    vLightLin = pow(clamp(uLightColor, vec3(0.0), vec3(1.25)), vec3(2.2));
    gl_Position = uProjection * uView * vec4(aPos, 1.0);
}
