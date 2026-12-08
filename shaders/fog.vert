#version 330 core

layout(location = 0) in vec3 aPos;

uniform mat4 uView;
uniform mat4 uProjection;
uniform vec3 uCameraPos;
uniform vec2 uMistOffset;
uniform float uMistRadius;
uniform float uMistAltitude;

out vec3 vWorldPos;
out vec2 vFlowCoord;

void main() {
    // Center the atmospheric mist ring horizontally around the camera-relative XZ origin
    vec3 worldPos = vec3(aPos.x * uMistRadius + uCameraPos.x,
                         uMistAltitude,
                         aPos.z * uMistRadius + uCameraPos.z);
    vWorldPos = worldPos;
    vFlowCoord = (worldPos.xz + uMistOffset) * 0.0014;
    gl_Position = uProjection * uView * vec4(worldPos, 1.0);
}
