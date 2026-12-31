#version 330 core

layout(location = 0) in vec2 aCorner;
layout(location = 1) in vec3 aPos;    // camera-relative world position
layout(location = 2) in float aSizeX;
layout(location = 3) in vec3 aColor;
layout(location = 4) in float aSizeY;
layout(location = 5) in float aAlpha;
layout(location = 6) in float aRot;
layout(location = 7) in float aKind;
layout(location = 8) in float aSeed;
layout(location = 9) in float aFog;

uniform mat4 uView;
uniform mat4 uProjection;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform vec3 uLightColor;
uniform vec3 uAmbientColor;
uniform float uNight;
uniform float uFogStart;
uniform float uFogEnd;

out vec2 vUV;
out vec3 vColor;
out float vAlpha;
out float vKind;
out float vSeed;
out float vFog;

void main() {
    vUV = aCorner;
    float c = cos(aRot);
    float s = sin(aRot);
    vec3 off = uCamRight * (aCorner.x * c - aCorner.y * s) * aSizeX +
               uCamUp    * (aCorner.x * s + aCorner.y * c) * aSizeY;
    vec3 rel = aPos + off;
    gl_Position = uProjection * uView * vec4(rel, 1.0);

    vec3 base = mix(uAmbientColor, uLightColor, 0.90);
    vColor = aColor * base;
    vAlpha = aAlpha;
    vKind = aKind;
    vSeed = aSeed;
    vFog = clamp(aFog, 0.0, 1.0);
}
