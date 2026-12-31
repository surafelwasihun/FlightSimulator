#version 330 core

in vec2 vUv;

uniform float uShadowAlpha;

out vec4 FragColor;

// Soft contact shadow for the hangar preview floor: an elliptical gradient that
// is dense under the airframe and fades smoothly to nothing at the rim.
void main() {
    vec2 p = vUv * 2.0 - 1.0;
    float d = length(p);
    float core = 1.0 - smoothstep(0.0, 1.0, d);
    float alpha = pow(core, 1.6) * uShadowAlpha;
    if (alpha < 0.002) discard;
    FragColor = vec4(0.0, 0.0, 0.0, alpha);
}
