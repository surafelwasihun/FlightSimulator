#version 330 core

layout(location = 0) in vec2 aPos;   // unit quad corner in [-1, 1]

uniform mat4 uMVP;

out vec2 vUv;

void main() {
    vUv = aPos * 0.5 + 0.5;
    // The quad is laid flat on the hangar floor by the model matrix (y = 0 plane).
    gl_Position = uMVP * vec4(aPos.x, 0.0, aPos.y, 1.0);
}
