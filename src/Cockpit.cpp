#include "Cockpit.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>
#include <stb_truetype.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>

namespace {

void appendTri(std::vector<AircraftVertex>& v,
               std::vector<uint32_t>& idx,
               const glm::vec3& a,
               const glm::vec3& b,
               const glm::vec3& c,
               const glm::vec2& uva = glm::vec2(0.25f),
               const glm::vec2& uvb = glm::vec2(0.25f),
               const glm::vec2& uvc = glm::vec2(0.25f)) {
    glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);
    const uint32_t base = static_cast<uint32_t>(v.size());
    v.push_back({ a, n, uva });
    v.push_back({ b, n, uvb });
    v.push_back({ c, n, uvc });
    idx.push_back(base + 0);
    idx.push_back(base + 1);
    idx.push_back(base + 2);
}

void appendQuad(std::vector<AircraftVertex>& v,
                std::vector<uint32_t>& idx,
                const glm::vec3& a,
                const glm::vec3& b,
                const glm::vec3& c,
                const glm::vec3& d,
                const glm::vec2& uv0 = glm::vec2(0.25f),
                const glm::vec2& uv1 = glm::vec2(0.25f),
                const glm::vec2& uv2 = glm::vec2(0.25f),
                const glm::vec2& uv3 = glm::vec2(0.25f)) {
    appendTri(v, idx, a, b, c, uv0, uv1, uv2);
    appendTri(v, idx, a, c, d, uv0, uv2, uv3);
}

void appendTransformedBox(std::vector<AircraftVertex>& v,
                          std::vector<uint32_t>& idx,
                          const glm::mat4& xform,
                          const glm::vec3& halfExtents) {
    const glm::vec3 hx(halfExtents.x, halfExtents.y, halfExtents.z);
    const auto pt = [&](float x, float y, float z) {
        return glm::vec3(xform * glm::vec4(x * hx.x, y * hx.y, z * hx.z, 1.0f));
    };
    const glm::vec3 p000 = pt(-1.0f, -1.0f, -1.0f);
    const glm::vec3 p100 = pt(+1.0f, -1.0f, -1.0f);
    const glm::vec3 p110 = pt(+1.0f, +1.0f, -1.0f);
    const glm::vec3 p010 = pt(-1.0f, +1.0f, -1.0f);
    const glm::vec3 p001 = pt(-1.0f, -1.0f, +1.0f);
    const glm::vec3 p101 = pt(+1.0f, -1.0f, +1.0f);
    const glm::vec3 p111 = pt(+1.0f, +1.0f, +1.0f);
    const glm::vec3 p011 = pt(-1.0f, +1.0f, +1.0f);

    appendQuad(v, idx, p010, p110, p111, p011); // +Y
    appendQuad(v, idx, p000, p001, p101, p100); // -Y
    appendQuad(v, idx, p000, p100, p110, p010); // -Z
    appendQuad(v, idx, p101, p001, p011, p111); // +Z
    appendQuad(v, idx, p001, p000, p010, p011); // -X
    appendQuad(v, idx, p100, p101, p111, p110); // +X
}

void appendOctaCylinderY(std::vector<AircraftVertex>& v,
                         std::vector<uint32_t>& idx,
                         const glm::mat4& xform,
                         float radius,
                         float halfHeight,
                         int segs = 12) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec3 b0 = glm::vec3(xform * glm::vec4(std::cos(a0) * radius, -halfHeight, std::sin(a0) * radius, 1.0f));
        const glm::vec3 b1 = glm::vec3(xform * glm::vec4(std::cos(a1) * radius, -halfHeight, std::sin(a1) * radius, 1.0f));
        const glm::vec3 t1 = glm::vec3(xform * glm::vec4(std::cos(a1) * radius, +halfHeight, std::sin(a1) * radius, 1.0f));
        const glm::vec3 t0 = glm::vec3(xform * glm::vec4(std::cos(a0) * radius, +halfHeight, std::sin(a0) * radius, 1.0f));
        const glm::vec3 topC = glm::vec3(xform * glm::vec4(0.0f, +halfHeight, 0.0f, 1.0f));
        const glm::vec3 botC = glm::vec3(xform * glm::vec4(0.0f, -halfHeight, 0.0f, 1.0f));
        appendQuad(v, idx, b0, b1, t1, t0);
        appendTri(v, idx, topC, t0, t1);
        appendTri(v, idx, botC, b1, b0);
    }
}

void appendOctaWheelX(std::vector<AircraftVertex>& v,
                      std::vector<uint32_t>& idx,
                      const glm::vec3& center,
                      float radiusYZ,
                      float halfThickX,
                      int segs = 14) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec3 l0 = center + glm::vec3(-halfThickX, std::cos(a0) * radiusYZ, std::sin(a0) * radiusYZ);
        const glm::vec3 l1 = center + glm::vec3(-halfThickX, std::cos(a1) * radiusYZ, std::sin(a1) * radiusYZ);
        const glm::vec3 r1 = center + glm::vec3(+halfThickX, std::cos(a1) * radiusYZ, std::sin(a1) * radiusYZ);
        const glm::vec3 r0 = center + glm::vec3(+halfThickX, std::cos(a0) * radiusYZ, std::sin(a0) * radiusYZ);
        appendQuad(v, idx, l0, l1, r1, r0);
        appendTri(v, idx, center + glm::vec3(-halfThickX, 0.0f, 0.0f), l1, l0);
        appendTri(v, idx, center + glm::vec3(+halfThickX, 0.0f, 0.0f), r0, r1);
    }
}

void appendStrutBetween(std::vector<AircraftVertex>& v,
                        std::vector<uint32_t>& idx,
                        const glm::vec3& a,
                        const glm::vec3& b,
                        float halfThickX,
                        float halfThickZ) {
    const glm::vec3 dir = b - a;
    const float len = glm::length(dir);
    if (len < 1e-4f) return;
    const glm::vec3 yAxis = dir / len;
    const glm::vec3 ref = (std::abs(yAxis.x) < 0.8f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 zAxis = glm::normalize(glm::cross(ref, yAxis));
    const glm::vec3 xAxis = glm::normalize(glm::cross(yAxis, zAxis));
    glm::mat4 rot(1.0f);
    rot[0] = glm::vec4(xAxis, 0.0f);
    rot[1] = glm::vec4(yAxis, 0.0f);
    rot[2] = glm::vec4(zAxis, 0.0f);
    const glm::mat4 m = glm::translate(glm::mat4(1.0f), (a + b) * 0.5f) * rot;
    appendTransformedBox(v, idx, m, glm::vec3(halfThickX, len * 0.5f, halfThickZ));
}

void appendBezelRing(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& idx,
                     const glm::mat4& panelXform,
                     const glm::vec2& centerXY,
                     float innerR,
                     float outerR,
                     float depthZ,
                     int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);

        const auto p = [&](float r, float c, float sn, float z) {
            return glm::vec3(panelXform * glm::vec4(centerXY.x + r * c, centerXY.y + r * sn, z, 1.0f));
        };
        const glm::vec3 fi0 = p(innerR, c0, s0, depthZ);
        const glm::vec3 fi1 = p(innerR, c1, s1, depthZ);
        const glm::vec3 fo0 = p(outerR, c0, s0, depthZ);
        const glm::vec3 fo1 = p(outerR, c1, s1, depthZ);
        const glm::vec3 bi0 = p(innerR, c0, s0, 0.0f);
        const glm::vec3 bi1 = p(innerR, c1, s1, 0.0f);
        const glm::vec3 bo0 = p(outerR, c0, s0, 0.0f);
        const glm::vec3 bo1 = p(outerR, c1, s1, 0.0f);

        appendQuad(v, idx, fi0, fo0, fo1, fi1);
        appendQuad(v, idx, bo0, bo1, fo1, fo0);
        appendQuad(v, idx, bi0, fi0, fi1, bi1);
    }
}

void uploadPartMesh(const std::vector<AircraftVertex>& verts,
                    const std::vector<uint32_t>& inds,
                    GLuint& vao,
                    GLuint& vbo,
                    GLuint& ebo,
                    uint32_t& indexCount) {
    if (verts.empty() || inds.empty()) return;
    indexCount = static_cast<uint32_t>(inds.size());
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(AircraftVertex)),
                 verts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(inds.size() * sizeof(uint32_t)),
                 inds.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, texCoord)));
    glBindVertexArray(0);
}

// Clockwise angle (0 deg = straight UP / 12 o'clock) to unit 2D vector in Y-down screen coordinates
glm::vec2 cwDir(float cwDeg) {
    const float rad = glm::radians(cwDeg);
    return { std::sin(rad), -std::cos(rad) };
}


constexpr float kBaseEyeY = 1.00f;
constexpr float kBaseEyeZ = -2.55f;

// Layout of the physical controls, panel transforms and pedals for each flight-deck style.
// Positions are in cockpit-local space where the reference eye sits at (0, kBaseEyeY, kBaseEyeZ).
struct StyleLayout {
    glm::mat4 panel{ 1.0f };
    glm::mat4 ann{ 1.0f };
    float backHalfW = 0.52f, backHalfH = 0.175f;
    float annHalfW = 0.125f, annHalfH = 0.024f;
    bool showYoke = true;
    bool showSideStick = false;
    bool showCenterStick = false;
    bool dualSideSticks = false;        // mirrored second side-stick (Airbus dual-crew flight deck)
    glm::vec3 yokeColBase{ 0.0f, 0.25f, -3.12f };
    glm::vec3 yokeWheel{ 0.0f, 0.55f, -2.96f };
    float pedalX = 0.0f;
    float pedalZ = -3.38f;
    glm::vec3 stickPos{ 0.0f, 0.60f, -2.94f };
    glm::vec3 throttle{ -0.36f, 0.565f, -2.86f };
    glm::vec3 flap{ -0.27f, 0.565f, -2.86f };
    glm::vec3 gear{ 0.47f, -0.05f, 0.015f };
    bool gearOnPanel = true;
    glm::vec3 dimmer{ +0.36f, 0.575f, -2.92f };
    glm::vec3 parkBrake{ -0.44f, 0.562f, -2.62f };
    glm::vec3 engSw[2]{ { +0.36f, 0.575f, -2.84f }, { +0.36f, 0.575f, -2.76f } };
    float mcpX0 = -0.395f, mcpY = 0.175f, mcpStep = 0.046f;
    float pedalY = 0.30f;               // pedal pivot height (cockpit-local)
    bool dualControls = false;          // mirrored second yoke + pedal set (dual-crew flight decks)
    bool hasSpeedBrakeLever = false;    // Boeing 737 speed brake lever on the pedestal
    glm::vec3 speedBrake{ 0.0f, 0.565f, -2.70f };
    glm::mat4 mcpMat{ 1.0f };           // transform for the MCP pushbuttons / optional readout quad
    float mcpQuadCx = 0.0f, mcpQuadCy = 0.0f, mcpQuadHalfW = 0.3f, mcpQuadHalfH = 0.03f;
    int overheadLightCount = 0;         // clickable overhead panel light switches
    glm::vec3 overheadLights[6]{};
    int overheadEngCount = 0;           // clickable engine start levers on the overhead panel
    glm::vec3 overheadEngSw[2]{};
    glm::    vec3 wiperSwitch{ 0.0f };      // clickable 3-position wiper switch (737 overhead panel)
    float yoke2X = 0.0f;           // x of the second (copilot) yoke column
    float pedal2X = 0.0f;          // x of the second (copilot) rudder pedal pair
    bool explicitSecondCrew = false; // true when yoke2X / pedal2X are set explicitly
    bool showGearLever = true;     // false on fixed-gear airframes
};

StyleLayout layoutFor(CockpitStyle style) {
    StyleLayout l;
    if (style == CockpitStyle::BusinessJet) {
        // Dual-crew glass flight deck: five portrait displays, glareshield annunciators,
        // panel-mounted MCP strip, centre pedestal with throttle/flap, overhead light panel.
        l.panel = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.86f, -3.35f));
        l.panel = glm::rotate(l.panel, glm::radians(-10.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.ann = l.panel * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.155f, 0.004f));
        l.backHalfW = 0.50f; l.backHalfH = 0.18f;
        l.annHalfW = 0.115f; l.annHalfH = 0.016f;
        l.showYoke = true;
        l.dualControls = true;
        l.yokeColBase = { -0.37f, 0.25f, -3.10f };
        l.yokeWheel = { -0.37f, 0.565f, -3.02f };
        l.pedalX = -0.37f;
        l.pedalZ = -3.36f;
        l.pedalY = 0.30f;
        l.throttle = { -0.045f, 0.605f, -2.88f };
        l.flap = { +0.070f, 0.605f, -2.86f };
        l.gear = { +0.425f, -0.148f, 0.015f };
        l.gearOnPanel = true;
        l.dimmer = { +0.60f, 0.625f, -2.72f };
        l.parkBrake = { -0.105f, 0.605f, -2.70f };
        l.engSw[0] = { -0.045f, 0.607f, -2.56f };
        l.engSw[1] = { +0.015f, 0.607f, -2.56f };
        l.mcpX0 = -0.115f; l.mcpY = -0.152f; l.mcpStep = 0.046f;
        l.overheadLightCount = 6;
        l.overheadLights[0] = { -0.16f, 1.252f, -2.95f };
        l.overheadLights[1] = {  0.00f, 1.252f, -2.95f };
        l.overheadLights[2] = { +0.16f, 1.252f, -2.95f };
        l.overheadLights[3] = { -0.16f, 1.252f, -2.79f };
        l.overheadLights[4] = {  0.00f, 1.252f, -2.79f };
        l.overheadLights[5] = { +0.16f, 1.252f, -2.79f };
        l.mcpMat = l.panel;
        return l;
    }
    if (style == CockpitStyle::Boeing) {
        // 737 NG flight deck: six flat-panel DUs with standby cluster, gear lever on the panel,
        // dual yokes, glareshield MCP, centre pedestal with twin thrust levers / speed brake /
        // flaps, and an overhead panel with clickable exterior-light and engine-start switches.
        // Glareshield, annunciator and MCP sit low (about 0.18 m below the eye line) so the
        // runway, horizon and traffic are clearly visible over the panel.
        l.panel = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.625f, -3.30f));
        l.panel = glm::rotate(l.panel, glm::radians(-14.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.ann = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.835f, -3.42f));
        l.ann = glm::rotate(l.ann, glm::radians(-40.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.backHalfW = 1.05f; l.backHalfH = 0.21f;
        l.annHalfW = 0.60f; l.annHalfH = 0.024f;
        l.showYoke = true;
        l.dualControls = true;
        l.yokeColBase = { -0.55f, 0.36f, -3.06f };
        l.yokeWheel = { -0.55f, 0.66f, -2.94f };
        l.wiperSwitch = { 0.50f, 1.448f, -2.30f };
        l.pedalX = -0.55f;
        l.pedalZ = -3.36f;
        l.pedalY = 0.28f;
        l.throttle = { 0.0f, 0.565f, -2.78f };
        l.flap = { 0.165f, 0.565f, -2.70f };
        l.gear = { 0.41f, -0.03f, 0.022f };
        l.gearOnPanel = true;
        l.dimmer = { 0.86f, 0.605f, -2.70f };
        l.parkBrake = { -0.20f, 0.562f, -2.52f };
        l.speedBrake = { -0.085f, 0.565f, -2.70f };
        l.hasSpeedBrakeLever = true;
        l.engSw[0] = { 0.06f, 0.585f, -2.50f }; // decorative start plate on the pedestal
        l.engSw[1] = { 0.12f, 0.585f, -2.50f };
        l.overheadEngCount = 2;
        l.overheadEngSw[0] = { -0.14f, 1.452f, -2.48f };
        l.overheadEngSw[1] = { +0.14f, 1.452f, -2.48f };
        // MCP readouts + button row mounted on top of the glareshield, clearly visible forward
        l.mcpMat = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.826f, -3.34f));
        l.mcpMat = glm::rotate(l.mcpMat, glm::radians(-36.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.mcpQuadCx = 0.0f; l.mcpQuadCy = 0.046f; l.mcpQuadHalfW = 0.40f; l.mcpQuadHalfH = 0.040f;
        l.mcpX0 = -0.30f; l.mcpY = -0.020f; l.mcpStep = 0.12f;
        l.overheadLightCount = 6;
        l.overheadLights[0] = { -0.30f, 1.452f, -2.225f };
        l.overheadLights[1] = {  0.00f, 1.452f, -2.225f };
        l.overheadLights[2] = { +0.30f, 1.452f, -2.225f };
        l.overheadLights[3] = { -0.30f, 1.452f, -2.125f };
        l.overheadLights[4] = {  0.00f, 1.452f, -2.125f };
        l.overheadLights[5] = { +0.30f, 1.452f, -2.125f };
        return l;
    } else if (style == CockpitStyle::Airbus) {
        // A320 family flight deck: side-sticks instead of a control column, six large displays
        // with the FCU strip on the glareshield, gear lever on the instrument panel, thrust
        // levers with speed-brake and flap levers on the centre pedestal, overhead panel.
        l.panel = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.705f, -3.24f));
        l.panel = glm::rotate(l.panel, glm::radians(-12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.ann = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.885f, -3.33f));
        l.ann = glm::rotate(l.ann, glm::radians(-24.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.backHalfW = 1.08f; l.backHalfH = 0.21f;
        l.annHalfW = 0.52f; l.annHalfH = 0.016f;
        l.showYoke = false;
        l.showSideStick = true;
        l.dualSideSticks = true;
        l.stickPos = { -0.86f, 0.612f, -3.00f };
        l.pedalX = -0.55f;
        l.pedalZ = -3.36f;
        l.pedalY = 0.28f;
        l.dualControls = true;
        l.throttle = { 0.0f, 0.565f, -2.82f };
        l.flap = { 0.17f, 0.565f, -2.80f };
        l.speedBrake = { -0.115f, 0.565f, -2.80f };
        l.hasSpeedBrakeLever = true;
        l.gear = { 0.255f, -0.135f, 0.018f };
        l.gearOnPanel = true;
        l.dimmer = { 0.86f, 0.605f, -2.70f };
        l.parkBrake = { -0.165f, 0.562f, -2.58f };
        // Overhead panel: clickable engine master switches and six exterior-light switches
        l.overheadEngCount = 2;
        l.overheadEngSw[0] = { -0.14f, 1.440f, -2.44f };
        l.overheadEngSw[1] = { +0.14f, 1.440f, -2.44f };
        l.overheadLightCount = 6;
        l.overheadLights[0] = { -0.34f, 1.440f, -2.92f };
        l.overheadLights[1] = {  0.00f, 1.440f, -2.92f };
        l.overheadLights[2] = { +0.34f, 1.440f, -2.92f };
        l.overheadLights[3] = { -0.34f, 1.440f, -2.82f };
        l.overheadLights[4] = {  0.00f, 1.440f, -2.82f };
        l.overheadLights[5] = { +0.34f, 1.440f, -2.82f };
        // FCU strip on the centreline of the glareshield, just below the windshield. Realistic
        // Airbus panel size (0.39 m x 0.11 m): every value window and mode key is inside the
        // 58 deg cockpit view field of view from BOTH crew seats (eye x = +-0.55 m, 0.82 m
        // back from the panel), so no camera offset is needed.
        l.mcpMat = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.975f, -3.37f));
        l.mcpMat = glm::rotate(l.mcpMat, glm::radians(-28.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.mcpQuadCx = 0.0f; l.mcpQuadCy = 0.0f; l.mcpQuadHalfW = 0.195f; l.mcpQuadHalfH = 0.055f;
        l.mcpX0 = -0.30f; l.mcpY = -0.080f; l.mcpStep = 0.10f; // pushbutton cubes not used on the Airbus FCU
        return l;
    } else if (style == CockpitStyle::Fighter) {
        l.panel = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.70f, -3.30f));
        l.panel = glm::rotate(l.panel, glm::radians(-10.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.ann = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.925f, -3.22f));
        l.ann = glm::rotate(l.ann, glm::radians(-14.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.backHalfW = 0.37f; l.backHalfH = 0.20f;
        l.annHalfW = 0.17f; l.annHalfH = 0.022f;
        l.showYoke = false;
        l.showCenterStick = true;
        l.stickPos = { 0.0f, 0.46f, -2.94f };
        l.throttle = { -0.34f, 0.60f, -2.86f };
        l.flap = { -0.34f, 0.60f, -2.68f };
        l.gear = { 0.28f, -0.09f, 0.015f };
        l.gearOnPanel = true;
        l.dimmer = { 0.30f, 0.59f, -2.80f };
        l.parkBrake = { -0.30f, 0.59f, -2.52f };
        l.engSw[0] = { 0.16f, 0.60f, -2.70f };
        l.engSw[1] = { 0.16f, 0.60f, -2.70f };
        l.mcpX0 = -0.15f; l.mcpY = 0.18f; l.mcpStep = 0.06f;
    }
    if (style == CockpitStyle::Cessna) {
        // Cessna 172 high-wing cabin. Cockpit-local origin is the pilot's left-seat eye
        // (0, 1.00, -2.55); the cabin centreline sits at x = +0.33 (aircraft x = 0).
        l.panel = glm::translate(glm::mat4(1.0f), glm::vec3(0.33f, 0.63f, -3.08f));
        l.panel = glm::rotate(l.panel, glm::radians(-10.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        l.backHalfW = 0.50f; l.backHalfH = 0.25f;
        l.ann = l.panel;
        l.showYoke = true;
        l.dualControls = true;
        l.explicitSecondCrew = true;
        l.yokeColBase = { 0.0f, 0.32f, -3.02f };  // pilot control column
        l.yokeWheel = { 0.0f, 0.66f, -2.88f };    // pilot control wheel
        l.yoke2X = 0.66f;                          // copilot column
        l.pedalX = 0.0f;
        l.pedal2X = 0.66f;
        l.pedalZ = -3.16f;
        l.pedalY = 0.12f;
        l.throttle = { 0.14f, 0.335f, -2.985f };
        l.flap = { 0.01f, 0.345f, -2.975f };
        l.gear = { 0.0f, 0.0f, 0.0f };
        l.gearOnPanel = false;
        l.showGearLever = false;
        l.dimmer = { 0.46f, 0.34f, -2.99f };
        l.parkBrake = { 0.56f, 0.34f, -2.985f };
        l.engSw[0] = { 0.213f, 0.49f, -3.03f };  // master switch on the panel switch row
        l.engSw[1] = { 0.213f, 0.49f, -3.03f };
        l.mcpX0 = 0.0f; l.mcpY = -10.0f; l.mcpStep = 0.10f; // no autopilot on the C172
        l.mcpMat = l.panel;
        return l;
    }
    if (!l.explicitSecondCrew) { l.yoke2X = -l.yokeColBase.x; l.pedal2X = -l.pedalX; }
    l.mcpMat = l.panel;
    return l;
}

} // namespace

Cockpit::~Cockpit() {
    releaseGL();
}

void Cockpit::releaseGL() {
    const auto freePart = [](auto& m) {
        if (m.ebo != 0) { glDeleteBuffers(1, &m.ebo); m.ebo = 0; }
        if (m.vbo != 0) { glDeleteBuffers(1, &m.vbo); m.vbo = 0; }
        if (m.vao != 0) { glDeleteVertexArrays(1, &m.vao); m.vao = 0; }
        m.indexCount = 0;
    };
    for (auto& p : m_staticParts) freePart(p);
    m_staticParts.clear();
    freePart(m_yokeColumnMesh);
    freePart(m_yokeWheelMesh);
    freePart(m_pedalMesh);
    freePart(m_throttleKnobMesh);
    freePart(m_flapKnobMesh);
    freePart(m_gearKnobMesh);
    freePart(m_dimmerKnobMesh);
    freePart(m_parkingBrakeMesh);
    freePart(m_speedBrakeMesh);
    freePart(m_engineSwitchMesh);
    freePart(m_mcpButtonMesh);
    freePart(m_switchEmissiveMesh);
    freePart(m_sidestickMesh);
    freePart(m_wiperArmMesh);
    freePart(m_wiperBladeMesh);
    freePart(m_wiperSwitchMesh);
    if (m_hudEbo != 0) { glDeleteBuffers(1, &m_hudEbo); m_hudEbo = 0; }
    if (m_hudVbo != 0) { glDeleteBuffers(1, &m_hudVbo); m_hudVbo = 0; }
    if (m_hudVao != 0) { glDeleteVertexArrays(1, &m_hudVao); m_hudVao = 0; }
    m_hudIndexCount = 0;
    m_initialized = false;

    if (m_screenEbo != 0) { glDeleteBuffers(1, &m_screenEbo); m_screenEbo = 0; }
    if (m_screenVbo != 0) { glDeleteBuffers(1, &m_screenVbo); m_screenVbo = 0; }
    if (m_screenVao != 0) { glDeleteVertexArrays(1, &m_screenVao); m_screenVao = 0; }
    m_screenIndexCount = 0;

    glDeleteBuffers(2, m_display2DVbo);
    glDeleteVertexArrays(2, m_display2DVao);
    m_display2DVbo[0] = m_display2DVbo[1] = 0;
    m_display2DVao[0] = m_display2DVao[1] = 0;
    m_display2DVboBytes[0] = m_display2DVboBytes[1] = 0;
    if (m_displayTex != 0) { glDeleteTextures(1, &m_displayTex); m_displayTex = 0; }
    if (m_displayFbo != 0) { glDeleteFramebuffers(1, &m_displayFbo); m_displayFbo = 0; }
    if (m_fontTex != 0) { glDeleteTextures(1, &m_fontTex); m_fontTex = 0; }
    if (m_gpsMapTex != 0) { glDeleteTextures(1, &m_gpsMapTex); m_gpsMapTex = 0; }

    m_totalVertexCount = 0;
    m_totalTriangleCount = 0;
}

void Cockpit::addStaticPart(const std::vector<AircraftVertex>& verts,
                            const std::vector<uint32_t>& inds,
                            const glm::vec3& diffuse,
                            const glm::vec3& specular,
                            float shininess,
                            const glm::vec3& emissive,
                            int matKind,
                            bool cabinOnly) {
    CockpitPartMesh part;
    part.diffuse = diffuse;
    part.specular = specular;
    part.shininess = shininess;
    part.emissive = emissive;
    part.matKind = matKind;
    part.cabinOnly = cabinOnly;
    uploadPartMesh(verts, inds, part.vao, part.vbo, part.ebo, part.indexCount);
    m_totalVertexCount += verts.size();
    m_totalTriangleCount += inds.size() / 3;
    m_staticParts.push_back(part);
}

bool Cockpit::initializeAvionicsFBO(const std::string& fontPath) {
    if (!m_display2DShader.loadFromFiles("shaders/hud.vert", "shaders/hud.frag")) {
        std::cerr << "[Cockpit Error] Failed to load avionics 2D shader.\n";
        return false;
    }
    if (!m_panel3DShader.loadFromFiles("shaders/cockpit_display.vert", "shaders/cockpit_display.frag")) {
        std::cerr << "[Cockpit Error] Failed to load cockpit display shader.\n";
        return false;
    }

    std::string resolved = AssetPath::resolve(fontPath);
    if (!std::filesystem::exists(resolved)) {
        const std::string fallback = "C:/Windows/Fonts/consola.ttf";
        if (std::filesystem::exists(fallback)) resolved = fallback;
    }
    std::ifstream file(resolved, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        std::cerr << "[Cockpit Error] Unable to open font file: " << resolved << "\n";
        return false;
    }
    const std::streamsize size = file.tellg();
    if (size <= 0) return false;
    file.seekg(0, std::ios::beg);
    std::vector<unsigned char> ttfBuf(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(ttfBuf.data()), size)) return false;

    std::vector<unsigned char> alphaBmp(static_cast<size_t>(kFontAtlasSize) * kFontAtlasSize);
    std::array<stbtt_bakedchar, kFontCharCount> baked{};
    m_fontPixelHeight = 20.0f;
    if (stbtt_BakeFontBitmap(ttfBuf.data(), 0, m_fontPixelHeight, alphaBmp.data(),
                             kFontAtlasSize, kFontAtlasSize, kFontFirstChar, kFontCharCount, baked.data()) <= 0) {
        std::cerr << "[Cockpit Error] stbtt_BakeFontBitmap failed.\n";
        return false;
    }
    for (int i = 0; i < kFontCharCount; ++i) {
        m_fontGlyphs[static_cast<size_t>(i)] = {
            baked[static_cast<size_t>(i)].x0,
            baked[static_cast<size_t>(i)].y0,
            baked[static_cast<size_t>(i)].x1,
            baked[static_cast<size_t>(i)].y1,
            baked[static_cast<size_t>(i)].xoff,
            baked[static_cast<size_t>(i)].yoff,
            baked[static_cast<size_t>(i)].xadvance
        };
    }

    glGenTextures(1, &m_fontTex);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, kFontAtlasSize, kFontAtlasSize, 0, GL_RED, GL_UNSIGNED_BYTE, alphaBmp.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // 1024x512 RGBA8 FBO for all 6 dials + Engine MFD + Glareshield Annunciators
    glGenTextures(1, &m_displayTex);
    glBindTexture(GL_TEXTURE_2D, m_displayTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kDisplayWidth, kDisplayHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // 160x160 dynamic RGBA moving map texture for GPS Navigation MFD page
    glGenTextures(1, &m_gpsMapTex);
    glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 160, 160, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    glGenFramebuffers(1, &m_displayFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_displayFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_displayTex, 0);
    const GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "[Cockpit Error] Avionics FBO incomplete.\n";
        return false;
    }

    glGenVertexArrays(2, m_display2DVao);
    glGenBuffers(2, m_display2DVbo);
    const size_t initCap = 12288 * sizeof(Cockpit2DVertex);
    m_2dVertices.reserve(12288);

    for (int b = 0; b < 2; ++b) {
        m_display2DVboBytes[b] = initCap;
        glBindVertexArray(m_display2DVao[b]);
        glBindBuffer(GL_ARRAY_BUFFER, m_display2DVbo[b]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(initCap), nullptr, GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, uv)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, color)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, useTexture)));
    }
    glBindVertexArray(0);
    return true;
}

void Cockpit::buildInteriorGeometry() {
    switch (m_style) {
        case CockpitStyle::Boeing:  buildBoeing737Interior();    break;
        case CockpitStyle::Airbus:  buildAirbusA320Interior();  break;
        case CockpitStyle::Fighter: buildFighterInterior();      break;
        case CockpitStyle::Cessna:  buildCessna172Interior();    break;
        case CockpitStyle::BusinessJet:
        default:                    buildBusinessJetInterior();   break;
    }
}

void Cockpit::buildBusinessJetInterior() {
    // Cockpit-local frame: eye point at (0, 1.00, -2.55). Roof at y=1.34, floor at y=0.22.
    const StyleLayout lay = layoutFor(CockpitStyle::BusinessJet);
    const glm::mat4 pan = lay.panel;
    const auto T = [](float x, float y, float z) { return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z)); };
    const auto R = [](glm::mat4 m, float deg, const glm::vec3& axis) { return glm::rotate(m, glm::radians(deg), axis); };

    // 1. Charcoal carpeted tub, sidewalls, bulkheads, side consoles and centre pedestal
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 0.22f, -2.56f), glm::vec3(0.73f, 0.03f, 1.09f));   // floor
        appendTransformedBox(v, i, T(0.0f, 0.78f, -1.56f), glm::vec3(0.73f, 0.53f, 0.03f));   // rear bulkhead
        appendTransformedBox(v, i, T(0.0f, 0.47f, -3.66f), glm::vec3(0.71f, 0.27f, 0.03f));   // forward bulkhead kick panel
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 0.72f, 0.505f, -2.56f), glm::vec3(0.032f, 0.255f, 1.04f)); // sidewall
            // slanted side console base + top plate
            glm::mat4 cm = R(T(sx * 0.595f, 0.44f, -2.76f), -sx * 8.0f, glm::vec3(0.0f, 0.0f, 1.0f));
            appendTransformedBox(v, i, cm, glm::vec3(0.085f, 0.16f, 0.42f));
            glm::mat4 tm = R(T(sx * 0.605f, 0.605f, -2.76f), -sx * 8.0f, glm::vec3(0.0f, 0.0f, 1.0f));
            appendTransformedBox(v, i, tm, glm::vec3(0.092f, 0.010f, 0.43f));
        }
        // Centre pedestal between the crew seats
        appendTransformedBox(v, i, T(0.0f, 0.425f, -2.78f), glm::vec3(0.155f, 0.175f, 0.30f));
        appendTransformedBox(v, i, T(0.0f, 0.60f, -2.78f), glm::vec3(0.165f, 0.010f, 0.31f));
        appendTransformedBox(v, i, T(0.168f, 0.575f, -2.70f), glm::vec3(0.018f, 0.055f, 0.085f)); // trim wheel housing
        addStaticPart(v, i, glm::vec3(0.125f, 0.135f, 0.16f), glm::vec3(0.16f, 0.16f, 0.19f), 22.0f, glm::vec3(0.0f), 8);
    }

    // 2. Saddle leather headliner, door trim and window sills
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.325f, -2.42f), glm::vec3(0.54f, 0.020f, 0.86f));  // headliner
        appendTransformedBox(v, i, T(0.0f, 1.075f, -1.526f), glm::vec3(0.66f, 0.11f, 0.016f)); // rear bulkhead insert
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 0.688f, 0.655f, -2.56f), glm::vec3(0.014f, 0.095f, 0.98f)); // door trim card
            appendTransformedBox(v, i, T(sx * 0.638f, 0.800f, -2.56f), glm::vec3(0.026f, 0.020f, 1.00f)); // window sill seal
        }
        addStaticPart(v, i, glm::vec3(0.49f, 0.40f, 0.295f), glm::vec3(0.20f, 0.18f, 0.16f), 26.0f, glm::vec3(0.0f), 8);
    }

    // 3. Instrument panel backing, glareshield cowl, annunciator housing and MCP strip housing
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, pan * T(0.0f, 0.0f, -0.02f), glm::vec3(lay.backHalfW, lay.backHalfH, 0.02f));
        appendTransformedBox(v, i, pan * T(0.0f, -lay.backHalfH - 0.012f, -0.02f), glm::vec3(lay.backHalfW - 0.02f, 0.018f, 0.034f));
        glm::mat4 gs = R(T(0.0f, 0.99f, -3.26f), 4.0f, glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, gs, glm::vec3(0.545f, 0.016f, 0.125f));
        glm::mat4 gsl = R(T(0.0f, 1.00f, -3.388f), -30.0f, glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, gsl, glm::vec3(0.545f, 0.011f, 0.032f));
        appendTransformedBox(v, i, lay.ann * T(0.0f, 0.0f, -0.010f), glm::vec3(lay.annHalfW + 0.010f, lay.annHalfH + 0.006f, 0.010f));
        const float mcpCx = lay.mcpX0 + 2.5f * lay.mcpStep;
        appendTransformedBox(v, i, pan * T(mcpCx, lay.mcpY, 0.008f), glm::vec3(3.2f * lay.mcpStep + 0.010f, 0.020f, 0.013f));
        appendTransformedBox(v, i, pan * T(-0.267f, 0.030f, 0.006f), glm::vec3(0.008f, 0.112f, 0.008f)); // PFD/ND divider
        appendTransformedBox(v, i, pan * T(+0.267f, 0.030f, 0.006f), glm::vec3(0.008f, 0.112f, 0.008f));
        appendTransformedBox(v, i, pan * T(0.0f, 0.136f, 0.006f), glm::vec3(0.44f, 0.004f, 0.008f));  // map light strip
        // Panel-mounted gear lever bay right of the MCP strip
        appendTransformedBox(v, i, pan * T(lay.gear.x, lay.gear.y, 0.004f), glm::vec3(0.036f, 0.026f, 0.010f));
        addStaticPart(v, i, glm::vec3(0.135f, 0.14f, 0.165f), glm::vec3(0.12f, 0.12f, 0.14f), 16.0f, glm::vec3(0.0f), 8);
    }

    // 4. Brushed alloy display bezels, lever gate plates and console panels
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const auto addFrame = [&](float cx, float cy, float hw, float hh) {
            appendTransformedBox(v, i, pan * T(cx, cy + hh + 0.006f, 0.007f), glm::vec3(hw + 0.009f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx, cy - hh - 0.006f, 0.007f), glm::vec3(hw + 0.009f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx - hw - 0.006f, cy, 0.007f), glm::vec3(0.006f, hh, 0.011f));
            appendTransformedBox(v, i, pan * T(cx + hw + 0.006f, cy, 0.007f), glm::vec3(0.006f, hh, 0.011f));
        };
        addFrame(-0.345f, 0.030f, 0.074f, 0.098f); // captain PFD
        addFrame(-0.190f, 0.030f, 0.074f, 0.098f); // captain ND
        addFrame( 0.000f, 0.026f, 0.092f, 0.104f); // centre MFD
        addFrame(+0.190f, 0.030f, 0.074f, 0.098f); // first-officer ND
        addFrame(+0.345f, 0.030f, 0.074f, 0.098f); // first-officer PFD
        // Control quadrant gate plates on the centre pedestal
        appendTransformedBox(v, i, T(-0.045f, 0.608f, -2.88f), glm::vec3(0.046f, 0.007f, 0.110f)); // throttle track
        appendTransformedBox(v, i, T(+0.070f, 0.608f, -2.86f), glm::vec3(0.030f, 0.007f, 0.105f)); // flap track
        appendTransformedBox(v, i, T(-0.105f, 0.606f, -2.70f), glm::vec3(0.036f, 0.009f, 0.05f));  // parking brake gate
        appendTransformedBox(v, i, T(-0.015f, 0.609f, -2.555f), glm::vec3(0.060f, 0.007f, 0.038f)); // engine start plate
        appendTransformedBox(v, i, T(+0.605f, 0.616f, -2.72f), glm::vec3(0.070f, 0.008f, 0.130f)); // right console dimmer panel
        appendTransformedBox(v, i, T(-0.605f, 0.612f, -2.78f), glm::vec3(0.070f, 0.008f, 0.320f)); // left console FMS panel
        addStaticPart(v, i, glm::vec3(0.19f, 0.205f, 0.235f), glm::vec3(0.42f, 0.44f, 0.48f), 48.0f, glm::vec3(0.0f), 8);
    }

    // 5. Pilot and copilot seats: sculpted saddle leather with bolsters, headrests, armrests, harness and tracks
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        for (float sx : { -0.37f, +0.37f }) {
            appendTransformedBox(v, i, T(sx, 0.52f, -2.40f), glm::vec3(0.205f, 0.058f, 0.235f)); // seat pan
            appendTransformedBox(v, i, T(sx, 0.47f, -2.40f), glm::vec3(0.165f, 0.040f, 0.20f));
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.55f, -2.40f), glm::vec3(0.045f, 0.075f, 0.215f)); // seat bolsters
            }
            const glm::mat4 back = R(T(sx, 0.82f, -2.16f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f));
            appendTransformedBox(v, i, back, glm::vec3(0.185f, 0.27f, 0.055f));                 // backrest
            appendTransformedBox(v, i, back * T(0.0f, -0.085f, -0.058f), glm::vec3(0.145f, 0.075f, 0.028f)); // lumbar bolster
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, back * T(bx, 0.0f, -0.012f), glm::vec3(0.045f, 0.25f, 0.070f)); // backrest side bolsters
            }
            // Headrest with side wings
            appendTransformedBox(v, i, T(sx, 1.115f, -2.035f), glm::vec3(0.118f, 0.085f, 0.050f));
            for (float bx : { -0.126f, +0.126f }) {
                appendTransformedBox(v, i, T(sx + bx, 1.115f, -2.025f), glm::vec3(0.026f, 0.075f, 0.055f));
            }
            // Folding armrests with supports
            for (float bx : { -0.250f, +0.250f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.68f, -2.42f), glm::vec3(0.032f, 0.030f, 0.195f));
                appendStrutBetween(v, i, glm::vec3(sx + bx, 0.47f, -2.28f), glm::vec3(sx + bx, 0.665f, -2.30f), 0.018f, 0.022f);
            }
            // Seat pedestal, base frame, floor rails and fore/aft adjust lever
            appendTransformedBox(v, i, T(sx, 0.37f, -2.38f), glm::vec3(0.12f, 0.13f, 0.16f));
            appendTransformedBox(v, i, T(sx, 0.265f, -2.38f), glm::vec3(0.21f, 0.018f, 0.34f));
            appendTransformedBox(v, i, T(sx + 0.225f, 0.43f, -2.36f), glm::vec3(0.016f, 0.012f, 0.055f));
            // 4-point harness straps on the backrest front + lap belts
            for (float bx : { -0.085f, +0.085f }) {
                appendTransformedBox(v, i, back * T(bx, 0.045f, -0.064f), glm::vec3(0.020f, 0.200f, 0.008f));
            }
            for (float bx : { -0.110f, +0.110f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.615f, -2.31f), glm::vec3(0.022f, 0.014f, 0.100f));
            }
        }
        addStaticPart(v, i, glm::vec3(0.44f, 0.35f, 0.255f), glm::vec3(0.22f, 0.20f, 0.18f), 22.0f, glm::vec3(0.0f), 8);
    }

    // 6. Panoramic windshield structure: thin A-pillars, header bow, side window rails and dividers, sun visors
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        // Thin A-pillars and header bow form one wide panoramic windshield (no centre post)
        appendStrutBetween(v, i, glm::vec3(-0.46f, 0.83f, -3.74f), glm::vec3(-0.30f, 1.315f, -2.74f), 0.013f, 0.014f);
        appendStrutBetween(v, i, glm::vec3(+0.46f, 0.83f, -3.74f), glm::vec3(+0.30f, 1.315f, -2.74f), 0.013f, 0.014f);
        appendStrutBetween(v, i, glm::vec3(-0.30f, 1.315f, -2.74f), glm::vec3(0.0f, 1.332f, -2.78f), 0.014f, 0.016f);
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.332f, -2.78f), glm::vec3(+0.30f, 1.315f, -2.74f), 0.014f, 0.016f);
        // Windshield lower frame strip
        appendStrutBetween(v, i, glm::vec3(-0.46f, 0.83f, -3.74f), glm::vec3(0.0f, 0.99f, -3.40f), 0.011f, 0.012f);
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.99f, -3.40f), glm::vec3(+0.46f, 0.83f, -3.74f), 0.011f, 0.012f);
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendStrutBetween(v, i, glm::vec3(sx * 0.638f, 0.80f, -3.62f), glm::vec3(sx * 0.642f, 0.80f, -1.58f), 0.016f, 0.018f); // sill rail
            appendStrutBetween(v, i, glm::vec3(sx * 0.30f, 1.315f, -2.74f), glm::vec3(sx * 0.55f, 1.075f, -1.58f), 0.014f, 0.015f); // side window top rail
            appendStrutBetween(v, i, glm::vec3(sx * 0.625f, 0.80f, -2.28f), glm::vec3(sx * 0.475f, 1.16f, -2.28f), 0.010f, 0.011f); // side window divider
            appendStrutBetween(v, i, glm::vec3(sx * 0.642f, 0.80f, -1.60f), glm::vec3(sx * 0.55f, 1.075f, -1.58f), 0.014f, 0.016f); // rear pillar
        }
        // Sun visors stowed above the glareshield
        appendTransformedBox(v, i, T(-0.325f, 1.07f, -3.18f), glm::vec3(0.13f, 0.007f, 0.075f));
        appendTransformedBox(v, i, T(+0.325f, 1.07f, -3.18f), glm::vec3(0.13f, 0.007f, 0.075f));
        addStaticPart(v, i, glm::vec3(0.155f, 0.16f, 0.185f), glm::vec3(0.55f, 0.57f, 0.61f), 92.0f, glm::vec3(0.0f), 1);
    }

    // 7. Overhead panel: slimmer console with functional light switches plus clearly non-illuminated decorative switches/knobs
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.292f, -2.79f), glm::vec3(0.30f, 0.034f, 0.215f)); // console body
        appendTransformedBox(v, i, T(0.0f, 1.262f, -2.79f), glm::vec3(0.275f, 0.010f, 0.195f)); // face panel
        // Decorative (static, dark, non-illuminated) system switch rows: electrical, fuel, bleed/air, cabin
        for (int row = 0; row < 3; ++row) {
            for (int c2 = 0; c2 < 5; ++c2) {
                const float bx = -0.20f + static_cast<float>(c2) * 0.10f;
                const float bz = -3.00f + static_cast<float>(row) * 0.045f;
                appendTransformedBox(v, i, T(bx, 1.250f, bz), glm::vec3(0.009f, 0.006f, 0.009f));
                appendTransformedBox(v, i, T(bx, 1.242f, bz + 0.005f), glm::vec3(0.003f, 0.009f, 0.004f));
            }
        }
        // Decorative rotary knobs (cabin temperature / air / wiper)
        for (int k = 0; k < 4; ++k) {
            appendTransformedBox(v, i, T(-0.225f + static_cast<float>(k) * 0.15f, 1.249f, -2.655f), glm::vec3(0.013f, 0.010f, 0.013f));
        }
        appendTransformedBox(v, i, T(0.0f, 1.250f, -2.895f), glm::vec3(0.185f, 0.004f, 0.007f)); // label strip
        addStaticPart(v, i, glm::vec3(0.15f, 0.16f, 0.185f), glm::vec3(0.35f, 0.37f, 0.40f), 46.0f, glm::vec3(0.0f), 8);
        addStaticPart(v, i, glm::vec3(0.19f, 0.20f, 0.22f), glm::vec3(0.22f, 0.23f, 0.25f), 30.0f, glm::vec3(0.0f), 8);
    }

    // 8. Ceiling dome lights and warm cockpit flood strips (emissive interior illumination)
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(-0.23f, 1.298f, -2.42f), glm::vec3(0.18f, 0.008f, 0.032f));
        appendTransformedBox(v, i, T(+0.23f, 1.298f, -2.42f), glm::vec3(0.18f, 0.008f, 0.032f));
        appendTransformedBox(v, i, T(0.0f, 1.298f, -3.02f), glm::vec3(0.28f, 0.008f, 0.028f));
        addStaticPart(v, i, glm::vec3(0.30f, 0.27f, 0.22f), glm::vec3(0.10f), 24.0f, glm::vec3(0.30f, 0.24f, 0.15f), 8);
    }

    // 9. Small cockpit details: standby compass, circuit breakers, console keypads, pedal floor brackets, footwells
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.115f, -2.70f), glm::vec3(0.036f, 0.022f, 0.030f)); // standby compass pod
        for (int r = 0; r < 4; ++r) {
            for (int cCol = 0; cCol < 3; ++cCol) {
                appendTransformedBox(v, i, T(0.535f, 0.630f, -2.92f + static_cast<float>(r) * 0.038f + static_cast<float>(cCol % 2) * 0.018f),
                                     glm::vec3(0.008f, 0.006f, 0.009f)); // right console breakers
            }
        }
        // Left console FMS/CDU keypad rows (decorative, dark)
        for (int r = 0; r < 5; ++r) {
            for (int cCol = 0; cCol < 4; ++cCol) {
                appendTransformedBox(v, i, T(-0.652f + static_cast<float>(cCol) * 0.028f, 0.617f, -2.94f + static_cast<float>(r) * 0.040f),
                                     glm::vec3(0.010f, 0.004f, 0.012f));
            }
        }
        // Right console radio/nav knob cluster
        for (int k = 0; k < 3; ++k) {
            appendTransformedBox(v, i, T(+0.585f + static_cast<float>(k) * 0.042f, 0.626f, -2.58f), glm::vec3(0.012f, 0.010f, 0.012f));
        }
        // Pedal floor brackets and footwell pads for both seats
        for (float sx : { -0.37f, +0.37f }) {
            for (float px : { -0.14f, +0.14f }) {
                appendTransformedBox(v, i, T(sx + px, 0.262f, -3.27f), glm::vec3(0.032f, 0.010f, 0.10f));
            }
            appendTransformedBox(v, i, T(sx, 0.262f, -3.33f), glm::vec3(0.19f, 0.014f, 0.18f)); // footwell pad
        }
        addStaticPart(v, i, glm::vec3(0.16f, 0.17f, 0.19f), glm::vec3(0.32f, 0.34f, 0.36f), 40.0f, glm::vec3(0.0f), 8);
        addStaticPart(v, i, glm::vec3(0.13f, 0.14f, 0.16f), glm::vec3(0.18f, 0.19f, 0.21f), 30.0f, glm::vec3(0.0f), 8);
    }
}

void Cockpit::buildBoeing737Interior() {
    // Boeing 737-800 NG flight deck in cockpit-local space (eye point at 0, 1.00, -2.55).
    // Origin offset is (0, 0.32, -13.80) in aircraft space, so passenger-cabin geometry at
    // local z > -1.6 maps directly onto the fuselage cabin behind the flight deck.
    const StyleLayout lay = layoutFor(CockpitStyle::Boeing);
    const glm::mat4 pan = lay.panel;
    const auto T = [](float x, float y, float z) { return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z)); };
    const auto R = [](glm::mat4 m, float deg, const glm::vec3& axis) { return glm::rotate(m, glm::radians(deg), axis); };

    // 1. Flight-deck tub: floor, bulkheads, sidewalls and centre/side console structure
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 0.275f, -2.62f), glm::vec3(1.06f, 0.032f, 1.07f));    // floor
        appendTransformedBox(v, i, T(0.0f, 0.80f, -1.72f), glm::vec3(1.06f, 0.54f, 0.035f));     // rear bulkhead
        appendTransformedBox(v, i, T(0.0f, 0.50f, -3.68f), glm::vec3(1.02f, 0.34f, 0.035f));     // forward kick panel
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 1.06f, 0.44f, -2.62f), glm::vec3(0.032f, 0.16f, 1.05f)); // low sidewall below the side windows
            appendTransformedBox(v, i, T(sx * 0.90f, 0.45f, -2.72f), glm::vec3(0.095f, 0.14f, 0.50f)); // side console body
            appendTransformedBox(v, i, R(T(sx * 0.90f, 0.598f, -2.72f), -sx * 7.0f, glm::vec3(0.0f, 0.0f, 1.0f)),
                                 glm::vec3(0.104f, 0.012f, 0.52f));                              // side console top
        }
        // Centre pedestal between the crew seats (thrust quadrant, speed brake, flaps, radios)
        appendTransformedBox(v, i, T(0.0f, 0.415f, -2.62f), glm::vec3(0.165f, 0.145f, 0.58f));
        appendTransformedBox(v, i, T(0.0f, 0.556f, -2.62f), glm::vec3(0.176f, 0.012f, 0.565f));
        appendTransformedBox(v, i, T(0.0f, 0.50f, -2.06f), glm::vec3(0.165f, 0.06f, 0.06f));       // aft pedestal step
        appendTransformedBox(v, i, T(0.20f, 0.545f, -2.30f), glm::vec3(0.032f, 0.045f, 0.11f));    // stabiliser trim wheel housing
        appendTransformedBox(v, i, T(0.0f, 0.46f, -3.10f), glm::vec3(0.15f, 0.09f, 0.045f));       // forward radio bay
        appendTransformedBox(v, i, T(0.0f, 1.54f, -2.60f), glm::vec3(1.02f, 0.025f, 1.0f));       // cockpit roof / headliner
        addStaticPart(v, i, glm::vec3(0.115f, 0.125f, 0.15f), glm::vec3(0.16f, 0.17f, 0.20f), 22.0f, glm::vec3(0.0f), 8);
    }

    // 2. Main instrument panel, glareshield, annunciator + MCP housings
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, pan * T(0.0f, 0.0f, -0.022f), glm::vec3(1.05f, 0.21f, 0.022f));
        appendTransformedBox(v, i, pan * T(0.0f, -0.232f, -0.005f), glm::vec3(1.01f, 0.048f, 0.034f));
        appendTransformedBox(v, i, pan * T(0.0f, -0.16f, 0.008f), glm::vec3(0.96f, 0.012f, 0.012f)); // panel lower lip
        appendTransformedBox(v, i, R(T(0.0f, 0.796f, -3.40f), 5.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.07f, 0.018f, 0.14f)); // low glareshield pad
        appendTransformedBox(v, i, R(T(0.0f, 0.808f, -3.545f), -24.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.06f, 0.014f, 0.030f)); // front lip
        appendTransformedBox(v, i, lay.ann * T(0.0f, 0.0f, -0.014f), glm::vec3(lay.annHalfW + 0.012f, lay.annHalfH + 0.008f, 0.012f));   // annunciator housing
        appendTransformedBox(v, i, lay.mcpMat * T(lay.mcpQuadCx, lay.mcpQuadCy, -0.010f), glm::vec3(lay.mcpQuadHalfW + 0.012f, lay.mcpQuadHalfH + 0.010f, 0.012f)); // MCP housing
        appendTransformedBox(v, i, lay.mcpMat * T(0.0f, lay.mcpY, 0.014f), glm::vec3(0.36f, 0.026f, 0.012f)); // MCP button bar
        for (int side = -1; side <= 1; side += 2) {
            appendTransformedBox(v, i, pan * T(side * 0.965f, 0.03f, 0.012f), glm::vec3(0.058f, 0.155f, 0.012f)); // EFIS panel
        }
        appendTransformedBox(v, i, pan * T(lay.gear.x, lay.gear.y, 0.012f), glm::vec3(0.046f, 0.038f, 0.012f)); // gear lever gate
        addStaticPart(v, i, glm::vec3(0.13f, 0.14f, 0.17f), glm::vec3(0.13f, 0.13f, 0.15f), 16.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> pv; std::vector<uint32_t> pi;
        appendTransformedBox(pv, pi, R(T(0.0f, 0.811f, -3.40f), 5.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.06f, 0.010f, 0.125f)); // leather pad
        addStaticPart(pv, pi, glm::vec3(0.20f, 0.19f, 0.175f), glm::vec3(0.10f, 0.10f, 0.10f), 14.0f, glm::vec3(0.0f), 8);
    }

    // 3. Display bezels, EFIS knobs, pedestal gate plates and console panels (brushed metal)
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        const auto addFrame = [&](float cx, float cy, float hw, float hh) {
            appendTransformedBox(v, i, pan * T(cx, cy + hh + 0.006f, 0.008f), glm::vec3(hw + 0.010f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx, cy - hh - 0.006f, 0.008f), glm::vec3(hw + 0.010f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx - hw - 0.006f, cy, 0.008f), glm::vec3(0.006f, hh, 0.011f));
            appendTransformedBox(v, i, pan * T(cx + hw + 0.006f, cy, 0.008f), glm::vec3(0.006f, hh, 0.011f));
        };
        addFrame(-0.74f, 0.03f, 0.105f, 0.130f);  // captain PFD
        addFrame(-0.47f, 0.03f, 0.105f, 0.130f);  // captain ND
        addFrame(0.07f, 0.085f, 0.115f, 0.068f);  // upper EIS
        addFrame(0.07f, -0.065f, 0.115f, 0.068f); // lower EIS
        addFrame(0.285f, 0.03f, 0.085f, 0.054f);  // standby cluster
        addFrame(+0.47f, 0.03f, 0.105f, 0.130f);  // FO ND
        addFrame(+0.74f, 0.03f, 0.105f, 0.130f);  // FO PFD
        for (int side = -1; side <= 1; side += 2) {
            for (int k = 0; k < 5; ++k) {
                appendTransformedBox(v, i, pan * T(side * 0.965f, 0.145f - k * 0.058f, 0.028f), glm::vec3(0.022f, 0.016f, 0.014f)); // EFIS knobs
            }
        }
        // Pedestal quadrant gate plates
        appendTransformedBox(v, i, T(0.0f, 0.566f, -2.78f), glm::vec3(0.10f, 0.006f, 0.115f));    // thrust levers
        appendTransformedBox(v, i, T(lay.speedBrake.x, 0.566f, lay.speedBrake.z), glm::vec3(0.026f, 0.006f, 0.080f)); // speed brake
        appendTransformedBox(v, i, T(lay.flap.x, 0.566f, lay.flap.z), glm::vec3(0.028f, 0.006f, 0.095f));               // flap lever
        appendTransformedBox(v, i, T(lay.parkBrake.x, 0.566f, lay.parkBrake.z), glm::vec3(0.040f, 0.006f, 0.050f));     // parking brake
        appendTransformedBox(v, i, T(0.0f, 0.566f, -2.22f), glm::vec3(0.10f, 0.006f, 0.075f));     // aft pedestal radio plate
        appendTransformedBox(v, i, T(0.86f, 0.612f, -2.70f), glm::vec3(0.070f, 0.008f, 0.13f));    // right console dimmer panel
        appendTransformedBox(v, i, T(-0.86f, 0.606f, -2.72f), glm::vec3(0.074f, 0.008f, 0.34f));   // left console CDU panel
        addStaticPart(v, i, glm::vec3(0.19f, 0.205f, 0.235f), glm::vec3(0.42f, 0.44f, 0.48f), 48.0f, glm::vec3(0.0f), 8);
    }

    // 4. Captain and first-officer seats: dark leather, bolsters, headrests, armrests, harness
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (float sx : { -0.55f, +0.55f }) {
            appendTransformedBox(v, i, T(sx, 0.525f, -2.34f), glm::vec3(0.205f, 0.058f, 0.225f)); // seat pan
            appendTransformedBox(v, i, T(sx, 0.475f, -2.34f), glm::vec3(0.165f, 0.040f, 0.19f));
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.555f, -2.34f), glm::vec3(0.045f, 0.070f, 0.205f)); // pan bolsters
            }
            const glm::mat4 back = R(T(sx, 0.82f, -2.10f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f));
            appendTransformedBox(v, i, back, glm::vec3(0.185f, 0.27f, 0.055f));
            appendTransformedBox(v, i, back * T(0.0f, -0.085f, -0.058f), glm::vec3(0.145f, 0.075f, 0.028f));
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, back * T(bx, 0.0f, -0.012f), glm::vec3(0.045f, 0.25f, 0.070f));
            }
            appendTransformedBox(v, i, T(sx, 1.105f, -1.975f), glm::vec3(0.118f, 0.082f, 0.050f)); // headrest
            for (float bx : { -0.126f, +0.126f }) {
                appendTransformedBox(v, i, T(sx + bx, 1.105f, -1.965f), glm::vec3(0.026f, 0.072f, 0.055f));
            }
            for (float bx : { -0.250f, +0.250f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.675f, -2.36f), glm::vec3(0.032f, 0.028f, 0.19f)); // armrest
                appendStrutBetween(v, i, glm::vec3(sx + bx, 0.47f, -2.24f), glm::vec3(sx + bx, 0.66f, -2.26f), 0.018f, 0.022f);
            }
            appendTransformedBox(v, i, T(sx, 0.365f, -2.32f), glm::vec3(0.12f, 0.13f, 0.16f));  // pedestal
            appendTransformedBox(v, i, T(sx, 0.268f, -2.32f), glm::vec3(0.21f, 0.018f, 0.34f)); // floor rails
            for (float bx : { -0.085f, +0.085f }) {
                appendTransformedBox(v, i, back * T(bx, 0.045f, -0.064f), glm::vec3(0.020f, 0.200f, 0.008f)); // shoulder harness
            }
            for (float bx : { -0.110f, +0.110f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.615f, -2.25f), glm::vec3(0.022f, 0.014f, 0.100f)); // lap belts
            }
        }
        addStaticPart(v, i, glm::vec3(0.135f, 0.15f, 0.18f), glm::vec3(0.22f, 0.21f, 0.20f), 24.0f, glm::vec3(0.0f), 8);
    }

    // 5. Large 737 NG windshield and side windows: slim A-pillars, thin centre post, low
    //    header bow and big side openings so the outside view is open from both seats.
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendStrutBetween(v, i, glm::vec3(sx * 0.985f, 0.70f, -3.70f), glm::vec3(sx * 1.0f, 1.295f, -2.68f), 0.020f, 0.022f); // A-pillar
            appendStrutBetween(v, i, glm::vec3(sx * 1.0f, 1.295f, -2.68f), glm::vec3(sx * 1.03f, 1.11f, -1.70f), 0.017f, 0.019f); // side window top rail
            appendStrutBetween(v, i, glm::vec3(sx * 0.985f, 0.70f, -3.70f), glm::vec3(sx * 1.03f, 0.62f, -1.70f), 0.015f, 0.017f); // low window sill
            appendStrutBetween(v, i, glm::vec3(sx * 1.03f, 0.62f, -2.98f), glm::vec3(sx * 1.0f, 1.24f, -2.98f), 0.011f, 0.012f); // sliding window front post
            appendStrutBetween(v, i, glm::vec3(sx * 1.03f, 0.62f, -1.70f), glm::vec3(sx * 1.03f, 1.11f, -1.70f), 0.016f, 0.018f); // rear post
        }
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.765f, -3.685f), glm::vec3(0.0f, 1.30f, -2.68f), 0.011f, 0.012f); // slim centre post
        appendStrutBetween(v, i, glm::vec3(-1.0f, 1.295f, -2.68f), glm::vec3(0.0f, 1.30f, -2.68f), 0.019f, 0.021f); // header bow
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.30f, -2.68f), glm::vec3(+1.0f, 1.295f, -2.68f), 0.019f, 0.021f);
        appendTransformedBox(v, i, T(0.0f, 1.405f, -2.86f), glm::vec3(0.99f, 0.105f, 0.16f)); // roof cove above the header
        appendTransformedBox(v, i, T(-0.36f, 1.265f, -3.02f), glm::vec3(0.12f, 0.006f, 0.085f)); // sun visor (stowed under the roof cove)
        appendTransformedBox(v, i, T(+0.36f, 1.265f, -3.02f), glm::vec3(0.12f, 0.006f, 0.085f));
        appendTransformedBox(v, i, T(0.0f, 1.505f, -2.42f), glm::vec3(0.94f, 0.022f, 0.78f));   // roof header / headliner
        addStaticPart(v, i, glm::vec3(0.15f, 0.16f, 0.185f), glm::vec3(0.55f, 0.57f, 0.61f), 92.0f, glm::vec3(0.0f), 1);
    }

    // 6. Overhead panel: recognisable 737 system sections, mostly decorative static switches,
    //    with real clickable engine-start levers and exterior-light switches.
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.500f, -2.76f), glm::vec3(0.62f, 0.032f, 0.68f));  // console body
        appendTransformedBox(v, i, T(0.0f, 1.466f, -2.76f), glm::vec3(0.60f, 0.008f, 0.665f)); // face panel
        const float sec[8] = { -3.40f, -3.24f, -3.08f, -2.92f, -2.74f, -2.62f, -2.38f, -2.275f };
        for (int s = 0; s < 8; ++s) appendTransformedBox(v, i, T(0.0f, 1.4555f, sec[s]), glm::vec3(0.585f, 0.003f, 0.006f));
        // Sectioned sub-panel plates (alternating light/dark grey) for the overhead system layout
        for (int s = 0; s < 7; ++s) {
            if (s == 4 || s == 5) continue;
            appendTransformedBox(v, i, T(0.0f, 1.4545f, (sec[s] + sec[s + 1]) * 0.5f), glm::vec3(0.575f, 0.0035f, (sec[s] - sec[s + 1]) * 0.5f - 0.008f));
        }
        for (int e = 0; e < 2; ++e) appendTransformedBox(v, i, T(lay.overheadEngSw[e].x, 1.456f, lay.overheadEngSw[e].z), glm::vec3(0.045f, 0.004f, 0.042f));
        addStaticPart(v, i, glm::vec3(0.30f, 0.32f, 0.35f), glm::vec3(0.36f, 0.38f, 0.42f), 44.0f, glm::vec3(0.26f, 0.28f, 0.32f), 8);
        // Brushed decorative switch caps and rotary knobs (do not drive simulator systems)
        std::vector<AircraftVertex> sv; std::vector<uint32_t> si;
        for (int row = 0; row < 2; ++row) {
            for (int c = 0; c < 6; ++c) {
                const float x = -0.475f + c * 0.19f;
                appendTransformedBox(sv, si, T(x, 1.449f, -3.365f + row * 0.075f), glm::vec3(0.012f, 0.007f, 0.013f)); // FLT CONTROL
                appendTransformedBox(sv, si, T(x, 1.449f, -3.205f + row * 0.070f), glm::vec3(0.012f, 0.007f, 0.013f)); // ELECTRICAL
            }
        }
        for (int c = 0; c < 6; ++c) {
            const float x = -0.475f + c * 0.19f;
            appendTransformedBox(sv, si, T(x, 1.449f, -3.015f), glm::vec3(0.013f, 0.008f, 0.015f)); // FUEL PUMPS
            appendTransformedBox(sv, si, T(x, 1.449f, -2.67f), glm::vec3(0.012f, 0.007f, 0.012f));  // ANTI-ICE
            appendTransformedBox(sv, si, T(x, 1.449f, -2.535f), glm::vec3(0.011f, 0.007f, 0.011f)); // HYD / START selectors
            appendTransformedBox(sv, si, T(x, 1.449f, -2.335f), glm::vec3(0.012f, 0.007f, 0.012f)); // WINDOW HEAT
        }
        // Air-conditioning / pressurisation, wiper and lighting rotary knobs
        for (int k = 0; k < 5; ++k) appendOctaCylinderY(sv, si, T(-0.40f + k * 0.20f, 1.448f, -2.825f), 0.022f, 0.017f, 12);
        for (int k = 0; k < 3; ++k) appendOctaCylinderY(sv, si, T(-0.42f + k * 0.42f, 1.448f, -2.45f), 0.018f, 0.014f, 10);
        appendOctaCylinderY(sv, si, T(-0.50f, 1.448f, -2.145f), 0.020f, 0.016f, 12);
        appendOctaCylinderY(sv, si, T(+0.50f, 1.448f, -2.145f), 0.020f, 0.016f, 12);
        addStaticPart(sv, si, glm::vec3(0.50f, 0.52f, 0.55f), glm::vec3(0.62f, 0.64f, 0.68f), 64.0f, glm::vec3(0.0f), 8);
        // Backlit section label bars (soft emissive so the overhead reads clearly by day and night)
        std::vector<AircraftVertex> lv; std::vector<uint32_t> li;
        for (int s = 0; s < 8; ++s) appendTransformedBox(lv, li, T(0.0f, 1.4525f, sec[s] + 0.020f), glm::vec3(0.54f, 0.002f, 0.004f));
        appendTransformedBox(lv, li, T(0.0f, 1.4525f, -2.595f), glm::vec3(0.54f, 0.002f, 0.004f));
        appendTransformedBox(lv, li, T(0.0f, 1.4525f, -2.275f), glm::vec3(0.54f, 0.002f, 0.004f));
        addStaticPart(lv, li, glm::vec3(0.62f, 0.58f, 0.48f), glm::vec3(0.10f), 16.0f, glm::vec3(0.34f, 0.27f, 0.13f), 8);
    }

    // 7. Small flight-deck details: standby compass, CDU/radio keypads, breakers, pedal floor pads
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.13f, -2.72f), glm::vec3(0.035f, 0.022f, 0.030f)); // standby compass
        for (int r = 0; r < 6; ++r) for (int c = 0; c < 4; ++c)
            appendTransformedBox(v, i, T(-0.92f + c * 0.036f, 0.618f, -2.96f + r * 0.046f), glm::vec3(0.013f, 0.004f, 0.015f)); // left CDU
        for (int k = 0; k < 4; ++k) appendOctaCylinderY(v, i, T(0.83f + k * 0.042f, 0.625f, -2.62f), 0.014f, 0.012f, 10);
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 2; ++c)
            appendTransformedBox(v, i, T(0.84f + c * 0.045f, 0.618f, -2.86f + r * 0.045f), glm::vec3(0.008f, 0.004f, 0.010f)); // right breakers
        for (int r = 0; r < 2; ++r) for (int c = 0; c < 4; ++c)
            appendTransformedBox(v, i, T(-0.065f + c * 0.043f, 0.575f, -2.25f + r * 0.045f), glm::vec3(0.014f, 0.004f, 0.014f)); // pedestal radio
        for (float sx : { -0.55f, +0.55f }) {
            for (float px : { -0.15f, +0.15f }) appendTransformedBox(v, i, T(sx + px, 0.315f, -3.24f), glm::vec3(0.032f, 0.010f, 0.10f));
            appendTransformedBox(v, i, T(sx, 0.312f, -3.30f), glm::vec3(0.19f, 0.014f, 0.18f));
        }
        addStaticPart(v, i, glm::vec3(0.16f, 0.17f, 0.19f), glm::vec3(0.32f, 0.34f, 0.36f), 40.0f, glm::vec3(0.0f), 8);
    }

    // ------------------------------------------------------------------
    // 8. Passenger cabin (cabinOnly parts: drawn only when the camera is in the cabin)
    // ------------------------------------------------------------------
    const float cabinZ0 = -1.44f, cabinZ1 = 8.16f;
    const float cabinMid = (cabinZ0 + cabinZ1) * 0.5f, cabinHalf = (cabinZ1 - cabinZ0) * 0.5f;
    const float cabinFloorY = -0.87f, cabinCeilY = 1.08f;
    const float kWinPitch = 0.533f;
    const int kWinCount = 14;

    // 8a. Carpeted floor and aisle runner
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, cabinFloorY - 0.03f, cabinMid), glm::vec3(1.78f, 0.03f, cabinHalf));
        appendTransformedBox(v, i, T(0.0f, cabinFloorY + 0.004f, cabinMid), glm::vec3(0.25f, 0.005f, cabinHalf - 0.06f));
        addStaticPart(v, i, glm::vec3(0.10f, 0.12f, 0.17f), glm::vec3(0.05f), 10.0f, glm::vec3(0.0f), 8, true);
    }

    // 8b. Sidewalls with real window openings, ceiling, coves, partitions, doors and overhead bins
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, cabinCeilY + 0.03f, cabinMid), glm::vec3(1.78f, 0.03f, cabinHalf));
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 1.79f, cabinFloorY + 0.40f, cabinMid), glm::vec3(0.025f, 0.40f, cabinHalf)); // lower dado
            appendTransformedBox(v, i, T(sx * 1.79f, 0.76f, cabinMid), glm::vec3(0.025f, 0.32f, cabinHalf));             // upper sidewall
            appendTransformedBox(v, i, T(sx * 1.76f, cabinCeilY - 0.02f, cabinMid), glm::vec3(0.06f, 0.05f, cabinHalf)); // ceiling cove
            float prev = cabinZ0;
            for (int w = 0; w < kWinCount; ++w) {
                const float wz = 0.35f + static_cast<float>(w) * kWinPitch;
                const float f0 = prev, f1 = wz - 0.115f;
                if (f1 > f0 + 0.01f) appendTransformedBox(v, i, T(sx * 1.79f, 0.13f, (f0 + f1) * 0.5f), glm::vec3(0.025f, 0.185f, (f1 - f0) * 0.5f));
                prev = wz + 0.115f;
            }
            if (cabinZ1 - prev > 0.02f) appendTransformedBox(v, i, T(sx * 1.79f, 0.13f, (prev + cabinZ1) * 0.5f), glm::vec3(0.025f, 0.185f, (cabinZ1 - prev) * 0.5f));
            // Front and rear cabin door outlines
            for (float dz : { -0.98f, 7.48f }) {
                appendTransformedBox(v, i, T(sx * 1.768f, 0.16f, dz - 0.38f), glm::vec3(0.016f, 0.66f, 0.018f));
                appendTransformedBox(v, i, T(sx * 1.768f, 0.16f, dz + 0.38f), glm::vec3(0.016f, 0.66f, 0.018f));
                appendTransformedBox(v, i, T(sx * 1.768f, 0.84f, dz), glm::vec3(0.016f, 0.018f, 0.38f));
                appendTransformedBox(v, i, T(sx * 1.768f, -0.52f, dz), glm::vec3(0.016f, 0.018f, 0.38f));
            }
            // Overhead luggage bins (8 segments per side) with front lip
            for (int b = 0; b < 8; ++b) {
                const float zc = cabinZ0 + (static_cast<float>(b) + 0.5f) * (cabinZ1 - cabinZ0) / 8.0f;
                const float halfLen = (cabinZ1 - cabinZ0) / 16.0f - 0.012f;
                appendTransformedBox(v, i, T(sx * 1.40f, 0.865f, zc), glm::vec3(0.36f, 0.105f, halfLen));
                appendTransformedBox(v, i, T(sx * 1.045f, 0.77f, zc), glm::vec3(0.022f, 0.050f, halfLen));
            }
        }
        // Front partition with open entry doorway + rear bulkhead with rear doors/galley slab
        appendTransformedBox(v, i, T(-1.06f, 0.10f, -1.44f), glm::vec3(0.71f, 0.97f, 0.03f));
        appendTransformedBox(v, i, T(+1.06f, 0.10f, -1.44f), glm::vec3(0.71f, 0.97f, 0.03f));
        appendTransformedBox(v, i, T(0.0f, 0.94f, -1.44f), glm::vec3(0.35f, 0.13f, 0.03f));
        appendTransformedBox(v, i, T(0.0f, 0.10f, 8.14f), glm::vec3(1.78f, 0.97f, 0.03f));
        appendTransformedBox(v, i, T(-0.62f, 0.10f, 8.095f), glm::vec3(0.34f, 0.60f, 0.012f)); // rear door slab
        appendTransformedBox(v, i, T(+0.62f, 0.10f, 8.095f), glm::vec3(0.34f, 0.60f, 0.012f));
        addStaticPart(v, i, glm::vec3(0.54f, 0.56f, 0.60f), glm::vec3(0.14f, 0.10f, 0.08f), 22.0f, glm::vec3(0.30f, 0.31f, 0.33f), 8, true);
        std::vector<AircraftVertex> dv; std::vector<uint32_t> di;
        // Rear door slabs in slightly lighter trim
        appendTransformedBox(dv, di, T(-0.62f, 0.10f, 8.07f), glm::vec3(0.30f, 0.56f, 0.012f));
        appendTransformedBox(dv, di, T(+0.62f, 0.10f, 8.07f), glm::vec3(0.30f, 0.56f, 0.012f));
        addStaticPart(dv, di, glm::vec3(0.66f, 0.68f, 0.72f), glm::vec3(0.12f), 18.0f, glm::vec3(0.0f), 8, true);
    }

    // 8c. Cabin windows: dark gasket + daylight-blue pane aligned with the exterior window row
    {
        std::vector<AircraftVertex> gv, pv; std::vector<uint32_t> gi, pi;
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            for (int w = 0; w < kWinCount; ++w) {
                const float wz = 0.35f + static_cast<float>(w) * kWinPitch;
                appendTransformedBox(gv, gi, T(sx * 1.808f, 0.13f, wz), glm::vec3(0.014f, 0.172f, 0.122f));
                appendTransformedBox(pv, pi, T(sx * 1.790f, 0.13f, wz), glm::vec3(0.006f, 0.155f, 0.108f));
            }
        }
        addStaticPart(gv, gi, glm::vec3(0.16f, 0.18f, 0.22f), glm::vec3(0.25f), 40.0f, glm::vec3(0.0f), 8, true);
        addStaticPart(pv, pi, glm::vec3(0.50f, 0.64f, 0.82f), glm::vec3(0.10f), 12.0f, glm::vec3(0.26f, 0.36f, 0.50f), 8, true);
    }

    // 8d. Ceiling lighting strips (soft emissive)
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (int side = -1; side <= 1; side += 2) {
            appendTransformedBox(v, i, T(side * 0.62f, cabinCeilY - 0.012f, cabinMid), glm::vec3(0.06f, 0.008f, cabinHalf - 0.25f));
        }
        addStaticPart(v, i, glm::vec3(0.55f, 0.52f, 0.46f), glm::vec3(0.10f), 12.0f, glm::vec3(0.24f, 0.21f, 0.16f), 8, true);
    }

    // 8e. Economy 3-3 seating: 12 rows, aisle 0.52 m, seat pitch 0.76 m
    {
        std::vector<AircraftVertex> fv, sv; std::vector<uint32_t> fi, si;
        for (int row = 0; row < 12; ++row) {
            const float zRow = -0.95f + static_cast<float>(row) * 0.76f;
            for (int side = -1; side <= 1; side += 2) {
                for (int k = 0; k < 3; ++k) {
                    const float xc = static_cast<float>(side) * (0.49f + static_cast<float>(k) * 0.45f);
                    // Seat fabric: cushion, reclined backrest, headrest
                    appendTransformedBox(fv, fi, T(xc, -0.455f, zRow + 0.02f), glm::vec3(0.20f, 0.045f, 0.20f));
                    const glm::mat4 back = R(T(xc, -0.155f, zRow + 0.21f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f));
                    appendTransformedBox(fv, fi, back, glm::vec3(0.195f, 0.275f, 0.040f));
                    appendTransformedBox(fv, fi, R(T(xc, 0.125f, zRow + 0.245f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.120f, 0.065f, 0.032f));
                    // Seat frame, legs, floor rails and armrests
                    appendTransformedBox(sv, si, T(xc, -0.70f, zRow + 0.02f), glm::vec3(0.16f, 0.17f, 0.13f));
                    appendTransformedBox(sv, si, T(xc, -0.855f, zRow + 0.02f), glm::vec3(0.18f, 0.012f, 0.20f));
                    appendTransformedBox(sv, si, T(xc - 0.225f, -0.305f, zRow + 0.02f), glm::vec3(0.020f, 0.020f, 0.145f));
                    appendTransformedBox(sv, si, T(xc + 0.225f, -0.305f, zRow + 0.02f), glm::vec3(0.020f, 0.020f, 0.145f));
                }
            }
        }
        addStaticPart(fv, fi, glm::vec3(0.30f, 0.36f, 0.46f), glm::vec3(0.08f), 10.0f, glm::vec3(0.15f, 0.18f, 0.23f), 8, true);
        addStaticPart(sv, si, glm::vec3(0.20f, 0.21f, 0.23f), glm::vec3(0.25f), 30.0f, glm::vec3(0.0f), 8, true);
    }
}

void Cockpit::buildAirbusA320Interior() {
    // Airbus A320neo flight deck in cockpit-local space (eye point at 0, 1.00, -2.55).
    // Origin offset is (0, 0.35, -13.35) in aircraft space, so passenger-cabin geometry at
    // local z > -1.3 maps directly onto the fuselage cabin behind the flight deck.
    const StyleLayout lay = layoutFor(CockpitStyle::Airbus);
    const glm::mat4 pan = lay.panel;
    const auto T = [](float x, float y, float z) { return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z)); };
    const auto R = [](glm::mat4 m, float deg, const glm::vec3& axis) { return glm::rotate(m, glm::radians(deg), axis); };

    // 1. Flight-deck tub: floor, bulkheads, sidewalls, side consoles and centre pedestal
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 0.275f, -2.62f), glm::vec3(1.06f, 0.032f, 1.07f));    // floor
        appendTransformedBox(v, i, T(0.0f, 0.865f, -1.50f), glm::vec3(1.06f, 0.675f, 0.035f));    // rear bulkhead (floor to roof, no gap)
        appendTransformedBox(v, i, T(0.0f, 0.50f, -3.68f), glm::vec3(1.02f, 0.34f, 0.035f));      // forward kick panel
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 1.06f, 0.44f, -2.62f), glm::vec3(0.032f, 0.16f, 1.05f)); // low sidewall below the side windows
            appendTransformedBox(v, i, T(sx * 0.90f, 0.45f, -2.72f), glm::vec3(0.095f, 0.14f, 0.50f)); // side console body
            appendTransformedBox(v, i, R(T(sx * 0.90f, 0.598f, -2.72f), -sx * 7.0f, glm::vec3(0.0f, 0.0f, 1.0f)),
                                 glm::vec3(0.104f, 0.012f, 0.52f));                              // side console top (side-stick base)
            appendTransformedBox(v, i, T(sx * 1.03f, 1.435f, -2.00f), glm::vec3(0.030f, 0.125f, 0.56f)); // roof cant rail above the side windows (stops at the windshield header)
        }
        // Centre pedestal between the crew seats (thrust levers, speed brake, flaps, MCDUs)
        appendTransformedBox(v, i, T(0.0f, 0.415f, -2.66f), glm::vec3(0.165f, 0.145f, 0.56f));
        appendTransformedBox(v, i, T(0.0f, 0.556f, -2.66f), glm::vec3(0.176f, 0.012f, 0.555f));
        appendTransformedBox(v, i, T(0.0f, 0.50f, -2.08f), glm::vec3(0.165f, 0.06f, 0.08f));       // aft pedestal step
        appendTransformedBox(v, i, T(-0.20f, 0.548f, -2.26f), glm::vec3(0.032f, 0.045f, 0.085f));  // pitch trim wheel housing
        appendTransformedBox(v, i, T(0.0f, 1.555f, -2.00f), glm::vec3(1.04f, 0.025f, 0.56f));    // cockpit roof / headliner (starts at the windshield header)
        addStaticPart(v, i, glm::vec3(0.115f, 0.125f, 0.15f), glm::vec3(0.16f, 0.17f, 0.20f), 22.0f, glm::vec3(0.0f), 8);
    }

    // 2. Main instrument panel, glareshield, annunciator + FCU housings
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, pan * T(0.0f, 0.0f, -0.022f), glm::vec3(1.05f, 0.21f, 0.022f));
        appendTransformedBox(v, i, pan * T(0.0f, -0.232f, -0.005f), glm::vec3(1.01f, 0.048f, 0.034f)); // lower panel row
        appendTransformedBox(v, i, pan * T(0.0f, -0.172f, 0.008f), glm::vec3(0.96f, 0.012f, 0.012f));   // panel lower lip
        appendTransformedBox(v, i, R(T(0.0f, 0.910f, -3.44f), 6.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.07f, 0.016f, 0.16f)); // glareshield cowl under the FCU
        appendTransformedBox(v, i, R(T(0.0f, 0.922f, -3.575f), -24.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.06f, 0.012f, 0.030f)); // front lip below the windshield
        appendTransformedBox(v, i, lay.ann * T(0.0f, 0.0f, -0.016f), glm::vec3(lay.annHalfW + 0.012f, lay.annHalfH + 0.008f, 0.012f)); // annunciator housing
        appendTransformedBox(v, i, lay.mcpMat * T(lay.mcpQuadCx, lay.mcpQuadCy, -0.010f), glm::vec3(lay.mcpQuadHalfW + 0.012f, lay.mcpQuadHalfH + 0.010f, 0.012f)); // FCU housing
        appendTransformedBox(v, i, lay.mcpMat * T(lay.mcpQuadCx, lay.mcpY, 0.016f), glm::vec3(lay.mcpQuadHalfW - 0.006f, 0.020f, 0.012f)); // FCU lower ledge
        appendTransformedBox(v, i, pan * T(lay.gear.x, lay.gear.y, 0.012f), glm::vec3(0.050f, 0.042f, 0.012f)); // gear lever gate
        addStaticPart(v, i, glm::vec3(0.13f, 0.14f, 0.17f), glm::vec3(0.13f, 0.13f, 0.15f), 16.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> pv; std::vector<uint32_t> pi;
        appendTransformedBox(pv, pi, R(T(0.0f, 0.803f, -3.39f), 5.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(1.06f, 0.010f, 0.115f)); // glareshield pad
        addStaticPart(pv, pi, glm::vec3(0.20f, 0.19f, 0.175f), glm::vec3(0.10f, 0.10f, 0.10f), 14.0f, glm::vec3(0.0f), 8);
    }

    // 3. Display bezels, EFIS/ECAM control knobs, pedestal gates and console panels (brushed metal)
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        const auto addFrame = [&](float cx, float cy, float hw, float hh) {
            appendTransformedBox(v, i, pan * T(cx, cy + hh + 0.006f, 0.008f), glm::vec3(hw + 0.010f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx, cy - hh - 0.006f, 0.008f), glm::vec3(hw + 0.010f, 0.006f, 0.011f));
            appendTransformedBox(v, i, pan * T(cx - hw - 0.006f, cy, 0.008f), glm::vec3(0.006f, hh, 0.011f));
            appendTransformedBox(v, i, pan * T(cx + hw + 0.006f, cy, 0.008f), glm::vec3(0.006f, hh, 0.011f));
        };
        // Display sizes keep the 1024x512 atlas region aspect ratios (PFD 246x326, ECAM 252x162)
        // and sit high enough on the panel to be fully visible from the crew seats on 16:9.
        addFrame(-0.72f, 0.045f, 0.096f, 0.127f);  // captain PFD (outboard)
        addFrame(-0.45f, 0.045f, 0.096f, 0.127f);  // captain ND (inboard)
        addFrame(0.00f, 0.115f, 0.100f, 0.064f);   // ECAM upper (E/WD)
        addFrame(0.00f, -0.026f, 0.100f, 0.064f);  // ECAM lower (S/D)
        addFrame(+0.45f, 0.045f, 0.096f, 0.127f);  // first-officer ND
        addFrame(+0.72f, 0.045f, 0.096f, 0.127f);  // first-officer PFD
        // EFIS / ECAM control-panel rotary knobs on the lower panel row under each PFD
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, pan * T(sx * 0.69f, -0.17f, 0.014f), glm::vec3(0.115f, 0.036f, 0.008f)); // EFIS/ECAM control plate
            for (int k = 0; k < 3; ++k) {
                appendOctaCylinderY(v, i, pan * T(sx * (0.62f + k * 0.07f), -0.165f, 0.028f), 0.016f, 0.014f, 10);
            }
        }
        // Pedestal quadrant gate plates
        appendTransformedBox(v, i, T(0.0f, 0.568f, -2.86f), glm::vec3(0.085f, 0.006f, 0.15f));    // thrust levers
        appendTransformedBox(v, i, T(lay.speedBrake.x, 0.568f, lay.speedBrake.z), glm::vec3(0.024f, 0.006f, 0.080f)); // speed brake
        appendTransformedBox(v, i, T(lay.flap.x, 0.568f, lay.flap.z), glm::vec3(0.028f, 0.006f, 0.095f));               // flap lever
        appendTransformedBox(v, i, T(lay.parkBrake.x, 0.568f, lay.parkBrake.z), glm::vec3(0.038f, 0.006f, 0.050f));     // parking brake
        appendTransformedBox(v, i, T(0.0f, 0.568f, -2.25f), glm::vec3(0.10f, 0.006f, 0.075f));    // aft pedestal radio plate
        appendTransformedBox(v, i, T(0.86f, 0.612f, -2.70f), glm::vec3(0.070f, 0.008f, 0.13f));   // right console dimmer panel
        appendTransformedBox(v, i, T(-0.86f, 0.612f, -2.64f), glm::vec3(0.070f, 0.008f, 0.30f));  // left console side-stick panel
        addStaticPart(v, i, glm::vec3(0.19f, 0.205f, 0.235f), glm::vec3(0.42f, 0.44f, 0.48f), 48.0f, glm::vec3(0.0f), 8);
    }

    // 4. Captain and first-officer seats: dark leather, bolsters, headrests, armrests, harness
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        std::vector<AircraftVertex> hv; std::vector<uint32_t> hi;
        for (float sx : { -0.55f, +0.55f }) {
            appendTransformedBox(v, i, T(sx, 0.525f, -2.34f), glm::vec3(0.205f, 0.058f, 0.225f)); // seat pan
            appendTransformedBox(v, i, T(sx, 0.475f, -2.34f), glm::vec3(0.165f, 0.040f, 0.19f));
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.555f, -2.34f), glm::vec3(0.045f, 0.070f, 0.205f)); // pan bolsters
            }
            const glm::mat4 back = R(T(sx, 0.82f, -2.10f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f));
            appendTransformedBox(v, i, back, glm::vec3(0.185f, 0.27f, 0.055f));
            appendTransformedBox(v, i, back * T(0.0f, -0.085f, -0.058f), glm::vec3(0.145f, 0.075f, 0.028f));
            for (float bx : { -0.215f, +0.215f }) {
                appendTransformedBox(v, i, back * T(bx, 0.0f, -0.012f), glm::vec3(0.045f, 0.25f, 0.070f));
            }
            appendTransformedBox(hv, hi, T(sx, 1.105f, -1.975f), glm::vec3(0.118f, 0.082f, 0.050f)); // light headrest cover
            for (float bx : { -0.126f, +0.126f }) {
                appendTransformedBox(hv, hi, T(sx + bx, 1.105f, -1.965f), glm::vec3(0.026f, 0.072f, 0.055f));
            }
            for (float bx : { -0.250f, +0.250f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.675f, -2.36f), glm::vec3(0.032f, 0.028f, 0.19f)); // armrest
                appendStrutBetween(v, i, glm::vec3(sx + bx, 0.47f, -2.24f), glm::vec3(sx + bx, 0.66f, -2.26f), 0.018f, 0.022f);
            }
            appendTransformedBox(v, i, T(sx, 0.365f, -2.32f), glm::vec3(0.12f, 0.13f, 0.16f));  // pedestal
            appendTransformedBox(v, i, T(sx, 0.268f, -2.32f), glm::vec3(0.21f, 0.018f, 0.34f)); // floor rails
            for (float bx : { -0.085f, +0.085f }) {
                appendTransformedBox(v, i, back * T(bx, 0.045f, -0.064f), glm::vec3(0.020f, 0.200f, 0.008f)); // shoulder harness
            }
            for (float bx : { -0.110f, +0.110f }) {
                appendTransformedBox(v, i, T(sx + bx, 0.615f, -2.25f), glm::vec3(0.022f, 0.014f, 0.100f)); // lap belts
            }
        }
        addStaticPart(v, i, glm::vec3(0.16f, 0.175f, 0.21f), glm::vec3(0.22f, 0.21f, 0.20f), 24.0f, glm::vec3(0.0f), 8);
        addStaticPart(hv, hi, glm::vec3(0.32f, 0.34f, 0.38f), glm::vec3(0.14f, 0.14f, 0.15f), 16.0f, glm::vec3(0.0f), 8);
    }

    // 5. Flight-deck glazing frame: two forward windshields, sliding side windows and aft side
    //    windows (same pane coordinates as the Boeing-deck glass-effect layer).
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendStrutBetween(v, i, glm::vec3(sx * 0.985f, 0.70f, -3.70f), glm::vec3(sx * 1.0f, 1.295f, -2.68f), 0.022f, 0.024f); // A-pillar
            appendStrutBetween(v, i, glm::vec3(sx * 1.0f, 1.295f, -2.68f), glm::vec3(sx * 1.03f, 1.11f, -1.72f), 0.017f, 0.019f); // side window top rail
            appendStrutBetween(v, i, glm::vec3(sx * 0.985f, 0.70f, -3.70f), glm::vec3(sx * 1.03f, 0.62f, -1.72f), 0.015f, 0.017f); // low window sill
            appendStrutBetween(v, i, glm::vec3(sx * 1.03f, 0.62f, -2.96f), glm::vec3(sx * 1.0f, 1.24f, -2.96f), 0.011f, 0.012f); // sliding window front post
            appendStrutBetween(v, i, glm::vec3(sx * 1.03f, 0.62f, -1.72f), glm::vec3(sx * 1.03f, 1.11f, -1.72f), 0.016f, 0.018f); // rear post
        }
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.035f, -3.365f), glm::vec3(0.0f, 1.30f, -2.68f), 0.013f, 0.015f); // centre windshield post (stands on the FCU housing, never crosses the FCU windows)
        appendStrutBetween(v, i, glm::vec3(-1.0f, 1.295f, -2.68f), glm::vec3(0.0f, 1.30f, -2.68f), 0.019f, 0.021f); // header bow
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.30f, -2.68f), glm::vec3(+1.0f, 1.295f, -2.68f), 0.019f, 0.021f);
        appendTransformedBox(v, i, T(0.0f, 1.43f, -2.63f), glm::vec3(1.02f, 0.13f, 0.07f));    // header cove joining the header bow straight up to the roof (no overhang)
        appendTransformedBox(v, i, T(-0.36f, 1.26f, -2.73f), glm::vec3(0.12f, 0.008f, 0.06f)); // stowed sun visor folded under the header
        appendTransformedBox(v, i, T(+0.36f, 1.26f, -2.73f), glm::vec3(0.12f, 0.008f, 0.06f));
        // Side-window header fillers: a strip that follows the sloped top rail plus an upper
        // panel that closes the gap up to the roof (no sky gaps above the side windows).
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, R(T(sx * 1.02f, 1.3295f, -2.17f), 10.9f, glm::vec3(1.0f, 0.0f, 0.0f)),
                                 glm::vec3(0.022f, 0.130f, 0.50f));
            appendTransformedBox(v, i, T(sx * 1.02f, 1.44f, -2.17f), glm::vec3(0.022f, 0.100f, 0.50f));
        }
        addStaticPart(v, i, glm::vec3(0.15f, 0.16f, 0.185f), glm::vec3(0.55f, 0.57f, 0.61f), 92.0f, glm::vec3(0.0f), 1);
        // Soft ceiling flood-light strips on the headliner
        std::vector<AircraftVertex> lv; std::vector<uint32_t> li;
        for (int side = -1; side <= 1; side += 2) {
            appendTransformedBox(lv, li, T(side * 0.40f, 1.528f, -2.08f), glm::vec3(0.11f, 0.004f, 0.38f));
        }
        addStaticPart(lv, li, glm::vec3(0.62f, 0.61f, 0.57f), glm::vec3(0.10f), 18.0f, glm::vec3(0.10f, 0.098f, 0.090f), 8);
    }

    // 6. Overhead panel: Airbus system sections, mostly decorative static switches, with
    //    real clickable engine master switches and six exterior-light switches.
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.512f, -2.72f), glm::vec3(0.605f, 0.045f, 0.615f)); // console housing joined to the roof
        appendTransformedBox(v, i, T(0.0f, 1.490f, -2.72f), glm::vec3(0.58f, 0.032f, 0.60f));  // console body
        appendTransformedBox(v, i, T(0.0f, 1.456f, -2.72f), glm::vec3(0.56f, 0.008f, 0.585f)); // face panel
        const float sec[7] = { -3.30f, -3.16f, -3.00f, -2.74f, -2.58f, -2.34f, -2.16f };
        for (int s = 0; s < 7; ++s) appendTransformedBox(v, i, T(0.0f, 1.4455f, sec[s]), glm::vec3(0.55f, 0.003f, 0.006f));
        // Sectioned sub-panel plates (alternating light/dark grey) for the overhead system layout
        for (int s = 0; s < 6; ++s) {
            if (s == 2 || s == 4) continue;
            appendTransformedBox(v, i, T(0.0f, 1.4465f, (sec[s] + sec[s + 1]) * 0.5f), glm::vec3(0.545f, 0.0035f, (sec[s] - sec[s + 1]) * 0.5f - 0.008f));
        }
        appendTransformedBox(v, i, T(0.0f, 1.4465f, -2.87f), glm::vec3(0.545f, 0.0035f, 0.118f)); // EXT LT section plate
        for (int e = 0; e < 2; ++e) appendTransformedBox(v, i, T(lay.overheadEngSw[e].x, 1.447f, lay.overheadEngSw[e].z), glm::vec3(0.050f, 0.004f, 0.044f));
        addStaticPart(v, i, glm::vec3(0.30f, 0.32f, 0.35f), glm::vec3(0.36f, 0.38f, 0.42f), 44.0f, glm::vec3(0.26f, 0.28f, 0.32f), 8);
        // Brushed decorative switch caps and rotary knobs (do not drive simulator systems)
        std::vector<AircraftVertex> sv; std::vector<uint32_t> si;
        for (int c = 0; c < 8; ++c) {
            const float x = -0.43f + c * 0.123f;
            appendTransformedBox(sv, si, T(x, 1.442f, -3.255f), glm::vec3(0.012f, 0.007f, 0.013f)); // ADIRS
            appendTransformedBox(sv, si, T(x, 1.442f, -3.115f), glm::vec3(0.012f, 0.007f, 0.013f)); // ELECTRICAL
            appendTransformedBox(sv, si, T(x, 1.442f, -2.655f), glm::vec3(0.012f, 0.007f, 0.013f)); // ANTI-ICE
            appendTransformedBox(sv, si, T(x, 1.442f, -2.265f), glm::vec3(0.011f, 0.007f, 0.012f)); // HYD / CABIN
        }
        for (int k = 0; k < 5; ++k) appendOctaCylinderY(sv, si, T(-0.40f + k * 0.20f, 1.441f, -3.075f), 0.022f, 0.017f, 12);
        for (int k = 0; k < 4; ++k) appendOctaCylinderY(sv, si, T(-0.33f + k * 0.22f, 1.441f, -2.50f), 0.020f, 0.016f, 12);
        for (int k = 0; k < 3; ++k) appendOctaCylinderY(sv, si, T(-0.28f + k * 0.28f, 1.441f, -2.22f), 0.018f, 0.014f, 10);
        addStaticPart(sv, si, glm::vec3(0.50f, 0.52f, 0.55f), glm::vec3(0.62f, 0.64f, 0.68f), 64.0f, glm::vec3(0.0f), 8);
        // Backlit section label bars (soft emissive so the overhead reads clearly by day and night)
        std::vector<AircraftVertex> lv; std::vector<uint32_t> li;
        for (int s = 0; s < 7; ++s) appendTransformedBox(lv, li, T(0.0f, 1.4445f, sec[s] + 0.016f), glm::vec3(0.52f, 0.002f, 0.004f));
        appendTransformedBox(lv, li, T(0.0f, 1.4445f, -2.60f), glm::vec3(0.52f, 0.002f, 0.004f));
        appendTransformedBox(lv, li, T(0.0f, 1.4445f, -2.355f), glm::vec3(0.52f, 0.002f, 0.004f));
        addStaticPart(lv, li, glm::vec3(0.62f, 0.58f, 0.48f), glm::vec3(0.10f), 16.0f, glm::vec3(0.34f, 0.27f, 0.13f), 8);
    }

    // 7. Small flight-deck details: standby compass, cockpit door, breakers, radio keys, footwells
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, 1.125f, -2.70f), glm::vec3(0.035f, 0.022f, 0.030f)); // standby compass pod
        appendTransformedBox(v, i, T(0.62f, 0.84f, -1.462f), glm::vec3(0.36f, 0.56f, 0.012f)); // cockpit door inset
        appendTransformedBox(v, i, T(0.34f, 0.86f, -1.448f), glm::vec3(0.020f, 0.085f, 0.018f)); // cockpit door handle
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 6; ++c)
            appendTransformedBox(v, i, T(1.020f, 0.56f - r * 0.045f, -2.98f + c * 0.060f), glm::vec3(0.008f, 0.007f, 0.012f)); // right sidewall breakers
        for (int r = 0; r < 2; ++r) for (int c = 0; c < 4; ++c)
            appendTransformedBox(v, i, T(-0.065f + c * 0.043f, 0.575f, -2.27f + r * 0.045f), glm::vec3(0.014f, 0.004f, 0.014f)); // pedestal radio keys
        for (int k = 0; k < 4; ++k) appendOctaCylinderY(v, i, T(0.83f + k * 0.042f, 0.625f, -2.62f), 0.014f, 0.012f, 10);
        for (float sx : { -0.55f, +0.55f }) {
            for (float px : { -0.15f, +0.15f }) appendTransformedBox(v, i, T(sx + px, 0.315f, -3.24f), glm::vec3(0.032f, 0.010f, 0.10f));
            appendTransformedBox(v, i, T(sx, 0.312f, -3.30f), glm::vec3(0.19f, 0.014f, 0.18f)); // footwell pad
        }
        addStaticPart(v, i, glm::vec3(0.16f, 0.17f, 0.19f), glm::vec3(0.32f, 0.34f, 0.36f), 40.0f, glm::vec3(0.0f), 8);
    }

    // 7b. Forward pedestal MCDU bay: two control/display units angled toward the crew
    {
        const glm::mat4 mcdu = R(T(0.0f, 0.535f, -3.055f), -52.0f, glm::vec3(1.0f, 0.0f, 0.0f));
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, mcdu * T(0.0f, 0.0f, -0.012f), glm::vec3(0.17f, 0.105f, 0.012f)); // bay plate
        appendTransformedBox(v, i, mcdu * T(0.0f, 0.0f, 0.004f), glm::vec3(0.002f, 0.10f, 0.006f));  // centre divider
        addStaticPart(v, i, glm::vec3(0.22f, 0.235f, 0.265f), glm::vec3(0.40f, 0.42f, 0.46f), 40.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> sv; std::vector<uint32_t> si;
        for (int side = -1; side <= 1; side += 2) {
            const float cx = static_cast<float>(side) * 0.085f;
            for (int r = 0; r < 5; ++r) for (int c = 0; c < 5; ++c)
                appendTransformedBox(sv, si, mcdu * T(cx + (c - 2) * 0.026f, -0.012f - r * 0.020f, 0.003f), glm::vec3(0.010f, 0.006f, 0.004f)); // keypad
            appendTransformedBox(sv, si, mcdu * T(cx - 0.045f, 0.052f, 0.003f), glm::vec3(0.006f, 0.010f, 0.004f)); // LSK column
            appendTransformedBox(sv, si, mcdu * T(cx + 0.045f, 0.052f, 0.003f), glm::vec3(0.006f, 0.010f, 0.004f));
        }
        addStaticPart(sv, si, glm::vec3(0.36f, 0.38f, 0.41f), glm::vec3(0.55f, 0.56f, 0.60f), 60.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> dv; std::vector<uint32_t> di;
        for (int side = -1; side <= 1; side += 2)
            appendTransformedBox(dv, di, mcdu * T(static_cast<float>(side) * 0.085f, 0.052f, 0.004f), glm::vec3(0.036f, 0.028f, 0.003f)); // MCDU screen
        addStaticPart(dv, di, glm::vec3(0.05f, 0.10f, 0.11f), glm::vec3(0.70f, 0.75f, 0.78f), 110.0f, glm::vec3(0.020f, 0.055f, 0.060f), 8);
    }

    // ------------------------------------------------------------------
    // 8. Passenger cabin (cabinOnly parts: drawn only when the camera is in the cabin)
    // ------------------------------------------------------------------
    const float cabinZ0 = -1.26f, cabinZ1 = 10.95f;
    const float cabinMid = (cabinZ0 + cabinZ1) * 0.5f, cabinHalf = (cabinZ1 - cabinZ0) * 0.5f;
    const float cabinFloorY = -0.62f, cabinCeilY = 1.34f;
    const float kWinY = 0.48f, kWinPitch = 0.762f, kWinFirst = 0.86f;
    const int kWinCount = 13;

    // 8a. Carpeted floor and aisle runner
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, cabinFloorY - 0.03f, cabinMid), glm::vec3(1.86f, 0.03f, cabinHalf));
        appendTransformedBox(v, i, T(0.0f, cabinFloorY + 0.004f, cabinMid), glm::vec3(0.26f, 0.005f, cabinHalf - 0.06f));
        addStaticPart(v, i, glm::vec3(0.10f, 0.13f, 0.19f), glm::vec3(0.05f), 10.0f, glm::vec3(0.0f), 8, true);
    }

    // 8b. Sidewalls with window openings, ceiling, coves, partitions, doors and overhead bins
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.0f, cabinCeilY + 0.03f, cabinMid), glm::vec3(1.86f, 0.03f, cabinHalf));
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, T(sx * 1.87f, cabinFloorY + 0.47f, cabinMid), glm::vec3(0.025f, 0.47f, cabinHalf)); // lower dado
            appendTransformedBox(v, i, T(sx * 1.87f, 0.99f, cabinMid), glm::vec3(0.025f, 0.35f, cabinHalf));             // upper sidewall
            appendTransformedBox(v, i, T(sx * 1.82f, cabinCeilY - 0.02f, cabinMid), glm::vec3(0.06f, 0.05f, cabinHalf)); // ceiling cove
            float prev = cabinZ0;
            for (int w = 0; w < kWinCount; ++w) {
                const float wz = kWinFirst + static_cast<float>(w) * kWinPitch;
                const float f0 = prev, f1 = wz - 0.125f;
                if (f1 > f0 + 0.01f) appendTransformedBox(v, i, T(sx * 1.87f, kWinY, (f0 + f1) * 0.5f), glm::vec3(0.025f, 0.16f, (f1 - f0) * 0.5f));
                prev = wz + 0.125f;
            }
            if (cabinZ1 - prev > 0.02f) appendTransformedBox(v, i, T(sx * 1.87f, kWinY, (prev + cabinZ1) * 0.5f), glm::vec3(0.025f, 0.16f, (cabinZ1 - prev) * 0.5f));
            // Forward (L1/R1) and rear (L2/R2) cabin door outlines
            for (float dz : { -0.55f, 8.30f }) {
                appendTransformedBox(v, i, T(sx * 1.845f, 0.36f, dz - 0.38f), glm::vec3(0.016f, 0.94f, 0.018f));
                appendTransformedBox(v, i, T(sx * 1.845f, 0.36f, dz + 0.38f), glm::vec3(0.016f, 0.94f, 0.018f));
                appendTransformedBox(v, i, T(sx * 1.845f, 1.21f, dz), glm::vec3(0.016f, 0.018f, 0.38f));
                appendTransformedBox(v, i, T(sx * 1.845f, -0.52f, dz), glm::vec3(0.016f, 0.018f, 0.38f));
            }
            // Overhead luggage bins: 12 segments per side, hung from the ceiling down to the
            // cove line, each with a hinged lower lip on its aisle edge
            for (int b = 0; b < 12; ++b) {
                const float zc = cabinZ0 + (static_cast<float>(b) + 0.5f) * (cabinZ1 - cabinZ0) / 12.0f;
                const float halfLen = (cabinZ1 - cabinZ0) / 24.0f - 0.010f;
                appendTransformedBox(v, i, T(sx * 1.38f, 1.195f, zc), glm::vec3(0.50f, 0.175f, halfLen));
                appendTransformedBox(v, i, T(sx * 0.885f, 1.035f, zc), glm::vec3(0.020f, 0.032f, halfLen));
            }
        }
        // Front partition with open entry doorway + rear bulkhead
        appendTransformedBox(v, i, T(-1.08f, 0.36f, cabinZ0), glm::vec3(0.78f, 0.98f, 0.03f));
        appendTransformedBox(v, i, T(+1.08f, 0.36f, cabinZ0), glm::vec3(0.78f, 0.98f, 0.03f));
        appendTransformedBox(v, i, T(0.0f, 1.12f, cabinZ0), glm::vec3(0.32f, 0.22f, 0.03f));
        appendTransformedBox(v, i, T(0.0f, 0.36f, cabinZ1 - 0.02f), glm::vec3(1.86f, 0.98f, 0.03f));
        addStaticPart(v, i, glm::vec3(0.54f, 0.56f, 0.60f), glm::vec3(0.14f, 0.10f, 0.08f), 22.0f, glm::vec3(0.30f, 0.31f, 0.33f), 8, true);
        std::vector<AircraftVertex> dv; std::vector<uint32_t> di;
        // Rear door slabs and forward door slabs in the partition (slightly lighter trim)
        appendTransformedBox(dv, di, T(-0.62f, 0.32f, cabinZ1 - 0.055f), glm::vec3(0.30f, 0.58f, 0.012f));
        appendTransformedBox(dv, di, T(+0.62f, 0.32f, cabinZ1 - 0.055f), glm::vec3(0.30f, 0.58f, 0.012f));
        appendTransformedBox(dv, di, T(-0.62f, 0.32f, cabinZ0 + 0.035f), glm::vec3(0.30f, 0.58f, 0.010f));
        appendTransformedBox(dv, di, T(+0.62f, 0.32f, cabinZ0 + 0.035f), glm::vec3(0.30f, 0.58f, 0.010f));
        addStaticPart(dv, di, glm::vec3(0.66f, 0.68f, 0.72f), glm::vec3(0.12f), 18.0f, glm::vec3(0.0f), 8, true);
    }

    // 8c. Cabin windows: dark gasket + daylight-blue pane aligned with the exterior window row
    {
        std::vector<AircraftVertex> gv, pv; std::vector<uint32_t> gi, pi;
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            for (int w = 0; w < kWinCount; ++w) {
                const float wz = kWinFirst + static_cast<float>(w) * kWinPitch;
                appendTransformedBox(gv, gi, T(sx * 1.846f, kWinY, wz), glm::vec3(0.008f, 0.165f, 0.132f));
                appendTransformedBox(pv, pi, T(sx * 1.840f, kWinY, wz), glm::vec3(0.005f, 0.148f, 0.112f));
            }
        }
        addStaticPart(gv, gi, glm::vec3(0.16f, 0.18f, 0.22f), glm::vec3(0.25f), 40.0f, glm::vec3(0.0f), 8, true);
        addStaticPart(pv, pi, glm::vec3(0.50f, 0.64f, 0.82f), glm::vec3(0.10f), 12.0f, glm::vec3(0.26f, 0.36f, 0.50f), 8, true);
    }

    // 8d. Ceiling lighting strips (soft emissive) and red EXIT signs above the aisle
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (int side = -1; side <= 1; side += 2) {
            appendTransformedBox(v, i, T(side * 0.70f, cabinCeilY - 0.012f, cabinMid), glm::vec3(0.045f, 0.008f, cabinHalf - 0.35f));
        }
        addStaticPart(v, i, glm::vec3(0.70f, 0.69f, 0.66f), glm::vec3(0.10f), 12.0f, glm::vec3(0.14f, 0.135f, 0.125f), 8, true);
        std::vector<AircraftVertex> ev; std::vector<uint32_t> ei;
        for (float ez : { 0.15f, 7.65f }) appendTransformedBox(ev, ei, T(0.0f, 1.21f, ez), glm::vec3(0.11f, 0.026f, 0.012f));
        addStaticPart(ev, ei, glm::vec3(0.75f, 0.10f, 0.08f), glm::vec3(0.3f), 20.0f, glm::vec3(0.62f, 0.06f, 0.04f), 8, true);
    }

    // 8e. Economy 3-3 seating: 14 rows, 0.60 m aisle, 0.762 m seat pitch
    {
        std::vector<AircraftVertex> fv, hv, sv; std::vector<uint32_t> fi, hi, si;
        const float fy = cabinFloorY;
        for (int row = 0; row < 14; ++row) {
            const float zRow = 0.55f + static_cast<float>(row) * 0.762f;
            for (int side = -1; side <= 1; side += 2) {
                for (int k = 0; k < 3; ++k) {
                    const float xc = static_cast<float>(side) * (0.50f + static_cast<float>(k) * 0.45f);
                    // Seat fabric: cushion and reclined backrest
                    appendTransformedBox(fv, fi, T(xc, fy + 0.415f, zRow + 0.02f), glm::vec3(0.20f, 0.045f, 0.20f));
                    appendTransformedBox(fv, fi, R(T(xc, fy + 0.715f, zRow + 0.21f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.195f, 0.275f, 0.040f));
                    // Light headrest cover
                    appendTransformedBox(hv, hi, R(T(xc, fy + 0.995f, zRow + 0.245f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.125f, 0.068f, 0.036f));
                    // Seat frame, legs, floor rails and armrests
                    appendTransformedBox(sv, si, T(xc, fy + 0.17f, zRow + 0.02f), glm::vec3(0.16f, 0.17f, 0.13f));
                    appendTransformedBox(sv, si, T(xc, fy + 0.015f, zRow + 0.02f), glm::vec3(0.18f, 0.012f, 0.20f));
                    appendTransformedBox(sv, si, T(xc - 0.225f, fy + 0.565f, zRow + 0.02f), glm::vec3(0.020f, 0.020f, 0.145f));
                    appendTransformedBox(sv, si, T(xc + 0.225f, fy + 0.565f, zRow + 0.02f), glm::vec3(0.020f, 0.020f, 0.145f));
                }
            }
        }
        addStaticPart(fv, fi, glm::vec3(0.19f, 0.26f, 0.40f), glm::vec3(0.08f), 10.0f, glm::vec3(0.030f, 0.045f, 0.075f), 8, true);
        addStaticPart(hv, hi, glm::vec3(0.60f, 0.63f, 0.68f), glm::vec3(0.10f), 12.0f, glm::vec3(0.035f, 0.037f, 0.042f), 8, true);
        addStaticPart(sv, si, glm::vec3(0.20f, 0.21f, 0.23f), glm::vec3(0.25f), 30.0f, glm::vec3(0.0f), 8, true);
    }
}

void Cockpit::buildAirlineInterior(bool boeing) {
    const StyleLayout lay = layoutFor(boeing ? CockpitStyle::Boeing : CockpitStyle::Airbus);

    // 1. Flight-deck floor, sidewalls, bulkheads, side consoles and centre pedestal
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.33f, -2.64f)), glm::vec3(1.02f, 0.03f, 1.02f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.80f, -1.64f)), glm::vec3(1.04f, 0.54f, 0.04f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.52f, -3.66f)), glm::vec3(1.00f, 0.34f, 0.04f));
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 1.05f, 0.58f, -2.64f)), glm::vec3(0.03f, 0.28f, 1.00f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.94f, 0.52f, -2.74f)), glm::vec3(0.085f, 0.13f, 0.58f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.94f, 0.655f, -2.74f)), glm::vec3(0.10f, 0.016f, 0.60f));
        }
        // Centre pedestal between the two crew stations
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.46f, -2.74f)), glm::vec3(0.16f, 0.11f, 0.58f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.555f, -2.78f)), glm::vec3(0.15f, 0.010f, 0.17f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.16f, 0.552f, -2.74f)), glm::vec3(0.04f, 0.008f, 0.12f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.30f, 0.552f, -2.78f)), glm::vec3(0.035f, 0.008f, 0.10f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.20f, 0.554f, -2.55f)), glm::vec3(0.04f, 0.008f, 0.05f));
        addStaticPart(v, i, boeing ? glm::vec3(0.17f, 0.19f, 0.23f) : glm::vec3(0.15f, 0.17f, 0.19f), glm::vec3(0.14f), 20.0f, glm::vec3(0.0f), 8);
    }

    // 2. Main instrument panel backing, glareshield cowl, annunciator housing and MCP strip
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const glm::mat4 pan = lay.panel;
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.02f)), glm::vec3(lay.backHalfW, lay.backHalfH, 0.02f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -lay.backHalfH - 0.01f, -0.02f)), glm::vec3(lay.backHalfW - 0.03f, 0.018f, 0.035f));
        glm::mat4 gs = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.975f, -3.36f));
        gs = glm::rotate(gs, glm::radians(4.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, gs, glm::vec3(1.06f, 0.016f, 0.115f));
        appendTransformedBox(v, i, lay.ann * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.012f)), glm::vec3(lay.annHalfW + 0.012f, lay.annHalfH + 0.008f, 0.012f));
        const float mcpCx = lay.mcpX0 + 2.5f * lay.mcpStep;
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(mcpCx, lay.mcpY, 0.008f)), glm::vec3(3.2f * lay.mcpStep + 0.012f, 0.021f, 0.013f));
        addStaticPart(v, i, glm::vec3(0.13f, 0.14f, 0.17f), glm::vec3(0.13f, 0.13f, 0.15f), 16.0f, glm::vec3(0.0f), 8);
    }

    // 3. Metallic bezels around the glass displays and glareshield pushbuttons
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const glm::mat4 pan = lay.panel;
        const auto addFrame = [&](float cx, float cy, float hw, float hh) {
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy + hh + 0.007f, 0.008f)), glm::vec3(hw + 0.012f, 0.007f, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy - hh - 0.007f, 0.008f)), glm::vec3(hw + 0.012f, 0.007f, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx - hw - 0.007f, cy, 0.008f)), glm::vec3(0.007f, hh, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx + hw + 0.007f, cy, 0.008f)), glm::vec3(0.007f, hh, 0.012f));
        };
        addFrame(-0.90f, 0.02f, 0.115f, 0.150f);
        addFrame(-0.64f, 0.02f, 0.115f, 0.150f);
        addFrame(+0.64f, 0.02f, 0.115f, 0.150f);
        addFrame(+0.90f, 0.02f, 0.115f, 0.150f);
        if (boeing) {
            addFrame(0.0f, 0.0f, 0.19f, 0.150f);
        } else {
            addFrame(0.0f, 0.085f, 0.15f, 0.095f);
            addFrame(0.0f, -0.085f, 0.15f, 0.095f);
        }
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(-0.30f, 0.197f, 0.016f)), glm::vec3(0.022f, 0.010f, 0.010f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(-0.245f, 0.197f, 0.016f)), glm::vec3(0.022f, 0.010f, 0.010f));
        addStaticPart(v, i, glm::vec3(0.40f, 0.43f, 0.48f), glm::vec3(0.86f, 0.88f, 0.92f), 124.0f, glm::vec3(0.0f), 1);
    }

    // 4. Captain and first-officer seats with armrests and headrests
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        for (float sx : { -0.55f, +0.55f }) {
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.36f, -2.18f)), glm::vec3(0.21f, 0.06f, 0.23f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.30f, -2.18f)), glm::vec3(0.06f, 0.10f, 0.10f));
            glm::mat4 backM = glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.72f, -1.98f));
            backM = glm::rotate(backM, glm::radians(-12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            appendTransformedBox(v, i, backM, glm::vec3(0.20f, 0.32f, 0.05f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx, 1.09f, -1.88f)), glm::vec3(0.12f, 0.09f, 0.045f));
            for (float ax : { -0.235f, +0.235f }) {
                appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx + ax, 0.54f, -2.16f)), glm::vec3(0.030f, 0.032f, 0.19f));
            }
        }
        addStaticPart(v, i, glm::vec3(0.21f, 0.23f, 0.27f), glm::vec3(0.17f, 0.17f, 0.19f), 18.0f, glm::vec3(0.0f), 8);
    }

    // 5. Windshield pillars, overhead panel and side window frames
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-1.02f, 0.93f, -3.58f), glm::vec3(-0.74f, 1.50f, -2.55f), 0.022f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(+1.02f, 0.93f, -3.58f), glm::vec3(+0.74f, 1.50f, -2.55f), 0.022f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.74f, 1.50f, -2.55f), glm::vec3(+0.74f, 1.50f, -2.55f), 0.022f, 0.026f);
        appendStrutBetween(v, i, glm::vec3(-0.74f, 1.50f, -2.55f), glm::vec3(-1.02f, 1.24f, -1.64f), 0.020f, 0.022f);
        appendStrutBetween(v, i, glm::vec3(+0.74f, 1.50f, -2.55f), glm::vec3(+1.02f, 1.24f, -1.64f), 0.020f, 0.022f);
        appendStrutBetween(v, i, glm::vec3(-1.02f, 0.90f, -3.58f), glm::vec3(-1.02f, 0.86f, -1.64f), 0.022f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(+1.02f, 0.90f, -3.58f), glm::vec3(+1.02f, 0.86f, -1.64f), 0.022f, 0.024f);
        if (boeing) {
            // Classic 737 centre windshield post
            appendStrutBetween(v, i, glm::vec3(0.0f, 0.94f, -3.60f), glm::vec3(0.0f, 1.50f, -2.56f), 0.018f, 0.020f);
        }
        // Overhead switch panel ahead of the crew
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.44f, -2.95f)), glm::vec3(0.52f, 0.035f, 0.28f));
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 6; ++c) {
                appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.42f + 0.168f * c, 1.398f, -3.10f + 0.15f * r)), glm::vec3(0.022f, 0.012f, 0.026f));
            }
        }
        addStaticPart(v, i, glm::vec3(0.23f, 0.25f, 0.29f), glm::vec3(0.62f, 0.64f, 0.68f), 96.0f, glm::vec3(0.0f), 1);
    }
}

void Cockpit::buildCessna172Interior() {
    // Cessna 172 Skyhawk high-wing cabin in cockpit-local space. The pilot's left-seat eye
    // is the origin reference (0, 1.00, -2.55). Cabin centreline is at x = +0.33; floor at
    // y = -0.10, headliner at y = 1.12, instrument panel at z = -3.08, rear bulkhead z = -0.55.
    const StyleLayout lay = layoutFor(CockpitStyle::Cessna);
    const glm::mat4 pan = lay.panel;
    const auto T = [](float x, float y, float z) { return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z)); };
    const auto R = [](glm::mat4 m, float deg, const glm::vec3& axis) { return glm::rotate(m, glm::radians(deg), axis); };
    const float xc = 0.33f;
    const float xL = -0.335f, xR = 0.995f;
    const float zFront = -3.20f, zRear = -0.55f;
    const float zMid = (zFront + zRear) * 0.5f;
    const float zHalf = (zRear - zFront) * 0.5f;

    // 1. Cabin tub: floor, firewall, rear bulkhead, lower sidewalls and door armrests
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(xc, -0.115f, zMid), glm::vec3(0.68f, 0.020f, zHalf));        // carpeted floor
        appendTransformedBox(v, i, T(xc, 0.36f, -3.225f), glm::vec3(0.68f, 0.46f, 0.025f));       // firewall (up to the cowl top)
        appendTransformedBox(v, i, T(xc, 0.17f, -3.20f), glm::vec3(0.67f, 0.33f, 0.012f));        // kick panel
        appendTransformedBox(v, i, T(xc, 0.52f, -0.535f), glm::vec3(0.66f, 0.62f, 0.026f));       // rear bulkhead
        appendTransformedBox(v, i, T(xc, 0.95f, -0.56f), glm::vec3(0.56f, 0.10f, 0.02f));         // rear window shelf lip
        for (float sx : { xL, xR }) {
            appendTransformedBox(v, i, T(sx, 0.215f, zMid), glm::vec3(0.026f, 0.33f, zHalf));     // lower sidewall 0..0.52
            appendTransformedBox(v, i, T(sx + (sx < 0.0f ? 0.055f : -0.055f), 0.475f, -2.12f), glm::vec3(0.030f, 0.026f, 0.42f)); // door armrest
        }
        // Window pillars: B post between door and rear side window, C post at the rear corner
        for (float sx : { xL, xR }) {
            appendTransformedBox(v, i, T(sx, 0.83f, -1.01f), glm::vec3(0.030f, 0.31f, 0.065f));
            appendTransformedBox(v, i, T(sx, 0.83f, -0.50f), glm::vec3(0.030f, 0.31f, 0.065f));
            appendTransformedBox(v, i, T(sx, 0.525f, zMid), glm::vec3(0.045f, 0.020f, zHalf));     // window sill rail
            appendTransformedBox(v, i, T(sx, 1.04f, zMid), glm::vec3(0.045f, 0.045f, zHalf));       // roof cant rail
        }
        // Seat frames and lap belts
        for (float sx : { 0.0f, 0.66f }) {
            appendTransformedBox(v, i, T(sx, 0.03f, -1.95f), glm::vec3(0.20f, 0.115f, 0.27f));     // seat base
            for (float bx : { -0.075f, +0.075f }) {
                appendTransformedBox(v, i, R(T(sx + bx, 0.66f, -1.495f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.021f, 0.37f, 0.010f)); // shoulder belt
            }
            appendTransformedBox(v, i, T(sx, 0.335f, -1.60f), glm::vec3(0.10f, 0.022f, 0.012f));   // buckle
        }
        // Rear bench lap belts
        for (float bx : { -0.24f, +0.24f }) {
            for (float off : { -0.07f, +0.07f }) {
                appendTransformedBox(v, i, R(T(xc + bx + off, 0.60f, -0.585f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.021f, 0.33f, 0.010f));
            }
        }
        // Centre fuel selector / trim console between the front seats
        appendTransformedBox(v, i, T(xc, 0.02f, -2.10f), glm::vec3(0.075f, 0.11f, 0.36f));
        addStaticPart(v, i, glm::vec3(0.125f, 0.130f, 0.140f), glm::vec3(0.11f, 0.11f, 0.12f), 18.0f, glm::vec3(0.0f), 8);
    }

    // 2. Tan door cards, rear trim panel and parcel shelf
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (float sx : { xL, xR }) {
            const float in = (sx < 0.0f) ? 0.032f : -0.032f;
            appendTransformedBox(v, i, T(sx + in, 0.30f, -2.09f), glm::vec3(0.014f, 0.36f, 1.01f));  // door card (lower + mid)
            appendTransformedBox(v, i, T(sx + in, 0.44f, -2.98f), glm::vec3(0.014f, 0.28f, 0.16f));  // forward kick trim
            appendTransformedBox(v, i, T(sx + in, 0.62f, -0.825f), glm::vec3(0.014f, 0.085f, 0.275f)); // rear quarter trim
        }
        appendTransformedBox(v, i, T(xc, 0.50f, -0.512f), glm::vec3(0.60f, 0.46f, 0.014f));       // rear bulkhead trim
        addStaticPart(v, i, glm::vec3(0.44f, 0.41f, 0.36f), glm::vec3(0.16f, 0.15f, 0.13f), 22.0f, glm::vec3(0.0f), 8);
    }

    // 3. Headliner, dome lights and sun visors
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(xc, 1.095f, zMid), glm::vec3(0.655f, 0.016f, zHalf));          // roof / headliner (under the skin)
        appendTransformedBox(v, i, R(T(xc, 1.085f, -3.14f), 18.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.68f, 0.030f, 0.050f)); // windshield header
        addStaticPart(v, i, glm::vec3(0.60f, 0.58f, 0.53f), glm::vec3(0.12f, 0.12f, 0.11f), 20.0f, glm::vec3(0.0f), 8);
    }
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (float vx : { 0.05f, 0.62f }) {
            appendTransformedBox(v, i, R(T(vx, 1.078f, -2.99f), -12.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.115f, 0.007f, 0.055f)); // sun visor
        }
        appendTransformedBox(v, i, T(xc, 1.072f, -1.98f), glm::vec3(0.20f, 0.008f, 0.07f));       // overhead vent/console
        addStaticPart(v, i, glm::vec3(0.20f, 0.21f, 0.225f), glm::vec3(0.16f, 0.16f, 0.17f), 30.0f, glm::vec3(0.0f), 8);
    }

    // 4. Windscreen pillars, centre strip and interior frames
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-0.305f, 0.70f, -3.34f), glm::vec3(-0.305f, 1.095f, -3.15f), 0.022f, 0.020f); // left A-post
        appendStrutBetween(v, i, glm::vec3( 0.965f, 0.70f, -3.34f), glm::vec3( 0.965f, 1.095f, -3.15f), 0.022f, 0.020f); // right A-post
        appendStrutBetween(v, i, glm::vec3(xc, 0.72f, -3.37f), glm::vec3(xc, 1.095f, -3.17f), 0.015f, 0.014f);           // centre windshield strip
        appendStrutBetween(v, i, glm::vec3(-0.305f, 0.70f, -3.34f), glm::vec3(xc, 0.72f, -3.37f), 0.014f, 0.014f);        // lower left frame
        appendStrutBetween(v, i, glm::vec3(xc, 0.72f, -3.37f), glm::vec3(0.965f, 0.70f, -3.34f), 0.014f, 0.014f);         // lower right frame
        addStaticPart(v, i, glm::vec3(0.085f, 0.09f, 0.10f), glm::vec3(0.20f, 0.21f, 0.22f), 30.0f, glm::vec3(0.0f), 8);
    }

    // 5. Front seats (two), rear bench and headrests in tan leather
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (float sx : { 0.0f, 0.66f }) {
            appendTransformedBox(v, i, T(sx, 0.165f, -1.95f), glm::vec3(0.235f, 0.085f, 0.30f));       // cushion
            appendTransformedBox(v, i, R(T(sx, 0.62f, -1.58f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.225f, 0.41f, 0.060f)); // backrest
            appendTransformedBox(v, i, R(T(sx, 1.00f, -1.48f), 10.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.130f, 0.120f, 0.050f)); // headrest
            appendTransformedBox(v, i, T(sx - 0.235f, 0.24f, -1.95f), glm::vec3(0.020f, 0.125f, 0.22f)); // side bolster L
            appendTransformedBox(v, i, T(sx + 0.235f, 0.24f, -1.95f), glm::vec3(0.020f, 0.125f, 0.22f)); // side bolster R
        }
        appendTransformedBox(v, i, T(xc, 0.165f, -1.00f), glm::vec3(0.60f, 0.085f, 0.30f));           // rear bench cushion
        appendTransformedBox(v, i, R(T(xc, 0.60f, -0.66f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.60f, 0.38f, 0.058f)); // rear bench backrest
        appendTransformedBox(v, i, R(T(0.11f, 0.955f, -0.575f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.135f, 0.105f, 0.046f)); // headrest L
        appendTransformedBox(v, i, R(T(0.55f, 0.955f, -0.575f), 12.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.135f, 0.105f, 0.046f)); // headrest R
        addStaticPart(v, i, glm::vec3(0.47f, 0.42f, 0.35f), glm::vec3(0.20f, 0.18f, 0.15f), 26.0f, glm::vec3(0.0f), 8);
    }

    // 6. Instrument panel backing, glareshield and lower control panel
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, pan * T(0.0f, 0.0f, -0.020f), glm::vec3(0.50f, 0.25f, 0.018f));   // panel backing
        appendTransformedBox(v, i, pan * T(0.0f, -0.268f, -0.010f), glm::vec3(0.50f, 0.010f, 0.014f)); // panel lower lip
        appendTransformedBox(v, i, T(xc, 0.295f, -3.055f), glm::vec3(0.50f, 0.095f, 0.020f));         // lower control panel
        addStaticPart(v, i, glm::vec3(0.095f, 0.10f, 0.11f), glm::vec3(0.14f, 0.145f, 0.155f), 22.0f, glm::vec3(0.0f), 8);
    }
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, R(T(xc, 0.905f, -3.095f), 6.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.53f, 0.020f, 0.105f)); // glareshield
        appendTransformedBox(v, i, R(T(xc, 0.885f, -3.205f), -26.0f, glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.53f, 0.012f, 0.028f)); // front lip
        for (float bx : { -0.17f, 0.83f }) {
            appendTransformedBox(v, i, T(bx, 0.33f, -2.95f), glm::vec3(0.018f, 0.020f, 0.100f)); // flap gate / lever housing
        }
        addStaticPart(v, i, glm::vec3(0.060f, 0.063f, 0.068f), glm::vec3(0.10f, 0.10f, 0.10f), 18.0f, glm::vec3(0.0f), 8);
    }

    // 7. Panel controls: flap gate, mixture + carburettor heat knobs, primer, trim wheel, fuel selector
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.01f, 0.345f, -3.022f), glm::vec3(0.026f, 0.080f, 0.010f));        // flap lever slot plate
        appendTransformedBox(v, i, T(0.24f, 0.335f, -3.028f), glm::vec3(0.007f, 0.007f, 0.030f));        // mixture shaft
        appendTransformedBox(v, i, T(0.34f, 0.335f, -3.028f), glm::vec3(0.007f, 0.007f, 0.030f));        // carb heat shaft
        appendTransformedBox(v, i, T(0.46f, 0.34f, -3.040f), glm::vec3(0.045f, 0.045f, 0.008f));         // dimmer plate
        addStaticPart(v, i, glm::vec3(0.34f, 0.36f, 0.39f), glm::vec3(0.62f, 0.64f, 0.68f), 70.0f, glm::vec3(0.0f), 1);
        std::vector<AircraftVertex> kv; std::vector<uint32_t> ki;
        appendTransformedBox(kv, ki, T(0.24f, 0.335f, -3.065f), glm::vec3(0.024f, 0.024f, 0.016f));      // red mixture knob
        appendTransformedBox(kv, ki, T(0.58f, 0.35f, -3.030f), glm::vec3(0.016f, 0.016f, 0.014f));       // red primer knob
        addStaticPart(kv, ki, glm::vec3(0.56f, 0.09f, 0.07f), glm::vec3(0.50f, 0.40f, 0.38f), 52.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> bv; std::vector<uint32_t> bi;
        appendTransformedBox(bv, bi, T(0.34f, 0.335f, -3.065f), glm::vec3(0.025f, 0.025f, 0.016f));      // black carb heat knob
        addStaticPart(bv, bi, glm::vec3(0.065f, 0.07f, 0.078f), glm::vec3(0.36f, 0.38f, 0.40f), 48.0f, glm::vec3(0.0f), 8);
        std::vector<AircraftVertex> tv; std::vector<uint32_t> ti;
        appendOctaWheelX(tv, ti, glm::vec3(xc, 0.085f, -2.35f), 0.072f, 0.022f, 16);                     // pitch trim wheel
        appendOctaWheelX(tv, ti, glm::vec3(0.62f, 0.72f, -3.045f), 0.020f, 0.010f, 12);                   // clock set knob
        addStaticPart(tv, ti, glm::vec3(0.17f, 0.18f, 0.20f), glm::vec3(0.55f, 0.57f, 0.60f), 60.0f, glm::vec3(0.0f), 1);
        std::vector<AircraftVertex> fv; std::vector<uint32_t> fi;
        appendTransformedBox(fv, fi, T(xc, 0.155f, -2.30f), glm::vec3(0.045f, 0.022f, 0.045f));          // fuel selector handle
        addStaticPart(fv, fi, glm::vec3(0.55f, 0.09f, 0.07f), glm::vec3(0.50f, 0.40f, 0.38f), 46.0f, glm::vec3(0.0f), 8);
    }

    // 8. Warm cabin dome lights (emissive strips under the headliner)
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendTransformedBox(v, i, T(0.33f - 0.25f, 1.075f, -1.95f), glm::vec3(0.055f, 0.006f, 0.085f));
        appendTransformedBox(v, i, T(0.33f + 0.25f, 1.075f, -1.95f), glm::vec3(0.055f, 0.006f, 0.085f));
        addStaticPart(v, i, glm::vec3(0.32f, 0.29f, 0.22f), glm::vec3(0.10f), 24.0f, glm::vec3(0.34f, 0.27f, 0.15f), 8);
    }

    // 9. Small interior details: door handles, window latches, yoke boot wells, fire extinguisher
    {
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        for (float sx : { xL, xR }) {
            const float in = (sx < 0.0f) ? 0.05f : -0.05f;
            appendTransformedBox(v, i, T(sx + in, 0.40f, -2.60f), glm::vec3(0.018f, 0.022f, 0.095f)); // door handle
            appendTransformedBox(v, i, T(sx + in, 0.64f, -2.30f), glm::vec3(0.012f, 0.025f, 0.040f)); // window latch
            appendTransformedBox(v, i, T(sx + in, 0.71f, -0.72f), glm::vec3(0.012f, 0.025f, 0.040f)); // rear window latch
        }
        appendTransformedBox(v, i, T(0.0f, 0.33f, -3.035f), glm::vec3(0.060f, 0.060f, 0.010f));       // pilot yoke boot
        appendTransformedBox(v, i, T(0.66f, 0.33f, -3.035f), glm::vec3(0.060f, 0.060f, 0.010f));      // copilot yoke boot
        addStaticPart(v, i, glm::vec3(0.15f, 0.16f, 0.18f), glm::vec3(0.30f, 0.32f, 0.34f), 40.0f, glm::vec3(0.0f), 8);
    }
}

void Cockpit::buildFighterInterior() {
    const StyleLayout lay = layoutFor(CockpitStyle::Fighter);

    // 1. Compact tub, side consoles, ejection seat and stick boot
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.36f, -2.60f)), glm::vec3(0.46f, 0.03f, 0.96f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.78f, -1.66f)), glm::vec3(0.56f, 0.44f, 0.04f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.52f, -3.64f)), glm::vec3(0.46f, 0.30f, 0.04f));
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.58f, 0.62f, -2.62f)), glm::vec3(0.025f, 0.28f, 0.92f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.47f, 0.54f, -2.78f)), glm::vec3(0.075f, 0.10f, 0.46f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.47f, 0.648f, -2.78f)), glm::vec3(0.085f, 0.012f, 0.48f));
        }
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.35f, -2.36f)), glm::vec3(0.20f, 0.06f, 0.22f));
        glm::mat4 backM = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.74f, -2.16f));
        backM = glm::rotate(backM, glm::radians(-16.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, backM, glm::vec3(0.19f, 0.32f, 0.055f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.10f, -2.02f)), glm::vec3(0.105f, 0.085f, 0.05f));
        for (float sx : { -0.215f, +0.215f }) {
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.52f, -2.34f)), glm::vec3(0.035f, 0.19f, 0.20f));
        }
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.44f, -2.94f)), glm::vec3(0.055f, 0.05f, 0.055f));
        addStaticPart(v, i, glm::vec3(0.15f, 0.16f, 0.18f), glm::vec3(0.14f), 18.0f, glm::vec3(0.0f), 8);
    }

    // 2. Compact instrument panel, coaming, HUD projector/mount and annunciator bar
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const glm::mat4 pan = lay.panel;
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.02f)), glm::vec3(lay.backHalfW, lay.backHalfH, 0.02f));
        glm::mat4 gs = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.925f, -3.36f));
        gs = glm::rotate(gs, glm::radians(6.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, gs, glm::vec3(0.42f, 0.016f, 0.10f));
        appendTransformedBox(v, i, lay.ann * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.010f)), glm::vec3(lay.annHalfW + 0.012f, lay.annHalfH + 0.008f, 0.012f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.955f, -3.22f)), glm::vec3(0.085f, 0.035f, 0.075f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.14f, 1.02f, -3.13f)), glm::vec3(0.012f, 0.10f, 0.012f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(+0.14f, 1.02f, -3.13f)), glm::vec3(0.012f, 0.10f, 0.012f));
        const auto addFrame = [&](float cx, float cy, float hw, float hh) {
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy + hh + 0.006f, 0.008f)), glm::vec3(hw + 0.010f, 0.006f, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy - hh - 0.006f, 0.008f)), glm::vec3(hw + 0.010f, 0.006f, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx - hw - 0.006f, cy, 0.008f)), glm::vec3(0.006f, hh, 0.012f));
            appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(cx + hw + 0.006f, cy, 0.008f)), glm::vec3(0.006f, hh, 0.012f));
        };
        addFrame(-0.175f, 0.0f, 0.165f, 0.143f);
        addFrame(+0.175f, 0.02f, 0.165f, 0.096f);
        addStaticPart(v, i, glm::vec3(0.13f, 0.14f, 0.16f), glm::vec3(0.14f, 0.14f, 0.16f), 16.0f, glm::vec3(0.0f), 8);
    }

    // 3. Bubble canopy bow frames, sills and top rails
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-0.58f, 0.84f, -2.96f), glm::vec3(-0.46f, 1.32f, -3.02f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.46f, 1.32f, -3.02f), glm::vec3(0.0f, 1.54f, -3.05f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(+0.46f, 1.32f, -3.02f), glm::vec3(+0.58f, 0.84f, -2.96f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.54f, -3.05f), glm::vec3(+0.46f, 1.32f, -3.02f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.58f, 0.86f, -1.92f), glm::vec3(-0.44f, 1.34f, -1.98f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.44f, 1.34f, -1.98f), glm::vec3(0.0f, 1.55f, -2.02f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(+0.58f, 0.86f, -1.92f), glm::vec3(+0.44f, 1.34f, -1.98f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.55f, -2.02f), glm::vec3(+0.44f, 1.34f, -1.98f), 0.020f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.58f, 0.84f, -2.96f), glm::vec3(-0.58f, 0.86f, -1.92f), 0.022f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(+0.58f, 0.84f, -2.96f), glm::vec3(+0.58f, 0.86f, -1.92f), 0.022f, 0.024f);
        appendStrutBetween(v, i, glm::vec3(-0.28f, 1.49f, -3.0f), glm::vec3(-0.26f, 1.50f, -1.99f), 0.016f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(+0.28f, 1.49f, -3.0f), glm::vec3(+0.26f, 1.50f, -1.99f), 0.016f, 0.020f);
        addStaticPart(v, i, glm::vec3(0.20f, 0.22f, 0.25f), glm::vec3(0.60f, 0.62f, 0.66f), 88.0f, glm::vec3(0.0f), 1);
    }
}

void Cockpit::buildHudQuad() {
    if (m_hudVao != 0) { glDeleteBuffers(1, &m_hudEbo); glDeleteBuffers(1, &m_hudVbo); glDeleteVertexArrays(1, &m_hudVao); m_hudEbo = m_hudVbo = m_hudVao = 0; }
    m_hudIndexCount = 0;
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float hw = 0.125f, hh = 0.0875f;
    glm::mat4 M = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.035f, -3.16f));
    M = glm::rotate(M, glm::radians(-12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
    const auto p = [&](float lx, float ly) { return glm::vec3(M * glm::vec4(lx, ly, 0.0f, 1.0f)); };
    const float invW = 1.0f / static_cast<float>(kDisplayWidth);
    const float invH = 1.0f / static_cast<float>(kDisplayHeight);
    const auto uv = [&](float px, float py) { return glm::vec2(px * invW, 1.0f - py * invH); };
    // HUD atlas region: [8..328] x [8..232] (320x224, aspect matches the combiner glass)
    appendQuad(v, i, p(-hw, -hh), p(+hw, -hh), p(+hw, +hh), p(-hw, +hh),
               uv(8.0f, 232.0f), uv(328.0f, 232.0f), uv(328.0f, 8.0f), uv(8.0f, 8.0f));
    uploadPartMesh(v, i, m_hudVao, m_hudVbo, m_hudEbo, m_hudIndexCount);
    m_totalVertexCount += v.size();
    m_totalTriangleCount += i.size() / 3;
}

void Cockpit::rebuildInterior() {
    const auto freePart = [](auto& m) {
        if (m.ebo != 0) { glDeleteBuffers(1, &m.ebo); m.ebo = 0; }
        if (m.vbo != 0) { glDeleteBuffers(1, &m.vbo); m.vbo = 0; }
        if (m.vao != 0) { glDeleteVertexArrays(1, &m.vao); m.vao = 0; }
        m.indexCount = 0;
    };
    for (auto& p : m_staticParts) freePart(p);
    m_staticParts.clear();
    if (m_screenEbo != 0) { glDeleteBuffers(1, &m_screenEbo); m_screenEbo = 0; }
    if (m_screenVbo != 0) { glDeleteBuffers(1, &m_screenVbo); m_screenVbo = 0; }
    if (m_screenVao != 0) { glDeleteVertexArrays(1, &m_screenVao); m_screenVao = 0; }
    m_screenIndexCount = 0;
    buildInteriorGeometry();
    buildDisplayScreenQuads();
    buildHudQuad();
}

void Cockpit::setStyle(CockpitStyle style, const glm::vec3& eyeLocal) {
    // The Cessna 172 cabin is authored with cockpit-local (0, 1.00, -2.55) at the pilot's
    // left-seat eye, so its origin follows the eye in X as well as in Y and Z.
    const float originX = (style == CockpitStyle::Cessna) ? eyeLocal.x : 0.0f;
    const glm::vec3 origin(originX, eyeLocal.y - kBaseEyeY, eyeLocal.z - kBaseEyeZ);
    if (style == m_style && glm::length(origin - m_origin) < 1e-4f) return;
    m_style = style;
    m_origin = origin;
    if (m_initialized) rebuildInterior();
}

void Cockpit::buildDisplayScreenQuads() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float invW = 1.0f / static_cast<float>(kDisplayWidth);
    const float invH = 1.0f / static_cast<float>(kDisplayHeight);
    const auto uvFromPx = [&](float px, float py) -> glm::vec2 {
        return { px * invW, 1.0f - py * invH };
    };
    const auto addDisplayQuad = [&](const glm::mat4& M, float cx, float cy, float hw, float hh,
                                    float ax0, float ay0, float ax1, float ay1, float z = 0.004f) {
        const glm::vec3 tl = glm::vec3(M * glm::vec4(cx - hw, cy + hh, z, 1.0f));
        const glm::vec3 tr = glm::vec3(M * glm::vec4(cx + hw, cy + hh, z, 1.0f));
        const glm::vec3 br = glm::vec3(M * glm::vec4(cx + hw, cy - hh, z, 1.0f));
        const glm::vec3 bl = glm::vec3(M * glm::vec4(cx - hw, cy - hh, z, 1.0f));
        appendQuad(v, i, bl, br, tr, tl,
                   uvFromPx(ax0, ay1), uvFromPx(ax1, ay1), uvFromPx(ax1, ay0), uvFromPx(ax0, ay0));
    };

    if (m_style == CockpitStyle::BusinessJet) {
        const StyleLayout lay = layoutFor(CockpitStyle::BusinessJet);
        const glm::mat4 pan = lay.panel;
        // Dual-crew glass flight deck: captain PFD/ND, centre MFD, first-officer ND/PFD
        addDisplayQuad(pan, -0.345f, 0.030f, 0.074f, 0.098f, 4.0f, 4.0f, 250.0f, 330.0f);
        addDisplayQuad(pan, -0.190f, 0.030f, 0.074f, 0.098f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan,  0.000f, 0.026f, 0.092f, 0.104f, 646.0f, 6.0f, 1018.0f, 426.0f);
        addDisplayQuad(pan, +0.190f, 0.030f, 0.074f, 0.098f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan, +0.345f, 0.030f, 0.074f, 0.098f, 4.0f, 4.0f, 250.0f, 330.0f);
        // Master annunciator strip above the displays
        addDisplayQuad(lay.ann, 0.0f, 0.0f, 0.115f, 0.016f, 644.0f, 434.0f, 1020.0f, 508.0f, 0.002f);
    } else if (m_style == CockpitStyle::Boeing) {
        // 737 NG six-DU layout: Capt PFD/ND, upper+lower centre EIS, standby cluster, FO ND/PFD,
        // plus glareshield annunciators and a custom MCP readout + mode strip on the glareshield.
        const StyleLayout lay = layoutFor(CockpitStyle::Boeing);
        const glm::mat4 pan = lay.panel;
        addDisplayQuad(pan, -0.74f, 0.03f, 0.105f, 0.130f, 4.0f, 4.0f, 250.0f, 330.0f);
        addDisplayQuad(pan, -0.47f, 0.03f, 0.105f, 0.130f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan,  0.07f, 0.085f, 0.115f, 0.068f, 508.0f, 4.0f, 760.0f, 166.0f);
        addDisplayQuad(pan,  0.07f, -0.065f, 0.115f, 0.068f, 508.0f, 174.0f, 760.0f, 330.0f);
        addDisplayQuad(pan,  0.285f, 0.03f, 0.085f, 0.054f, 766.0f, 4.0f, 1018.0f, 164.0f);
        addDisplayQuad(pan, +0.47f, 0.03f, 0.105f, 0.130f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan, +0.74f, 0.03f, 0.105f, 0.130f, 4.0f, 4.0f, 250.0f, 330.0f);
        addDisplayQuad(lay.ann, 0.0f, 0.0f, 0.60f, 0.024f, 4.0f, 340.0f, 1018.0f, 404.0f, 0.002f);
        addDisplayQuad(lay.mcpMat, lay.mcpQuadCx, lay.mcpQuadCy, lay.mcpQuadHalfW, lay.mcpQuadHalfH, 4.0f, 410.0f, 1018.0f, 506.0f, 0.002f);
    } else if (m_style == CockpitStyle::Airbus) {
        // Airbus six-display layout: Capt PFD/ND, ECAM upper + lower centre, FO ND/PFD,
        // glareshield annunciators and the FCU readout strip on the glareshield.
        const StyleLayout lay = layoutFor(CockpitStyle::Airbus);
        const glm::mat4 pan = lay.panel;
        const glm::mat4 ann = lay.ann;
        addDisplayQuad(pan, -0.72f, 0.045f, 0.096f, 0.127f, 4.0f, 4.0f, 250.0f, 330.0f);
        addDisplayQuad(pan, -0.45f, 0.045f, 0.096f, 0.127f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan,  0.00f, 0.115f, 0.100f, 0.064f, 508.0f, 4.0f, 760.0f, 166.0f);
        addDisplayQuad(pan,  0.00f, -0.026f, 0.100f, 0.064f, 508.0f, 174.0f, 760.0f, 330.0f);
        addDisplayQuad(pan, +0.45f, 0.045f, 0.096f, 0.127f, 256.0f, 4.0f, 502.0f, 330.0f);
        addDisplayQuad(pan, +0.72f, 0.045f, 0.096f, 0.127f, 4.0f, 4.0f, 250.0f, 330.0f);
        addDisplayQuad(ann, 0.0f, 0.0f, 0.52f, 0.028f, 4.0f, 340.0f, 1018.0f, 404.0f, 0.002f);
        // FCU atlas region 350 x 96 (x 4..354, y 410..506): matches the 0.39 x 0.11 m FCU quad
        // aspect so the text is not squeezed.
        addDisplayQuad(lay.mcpMat, lay.mcpQuadCx, lay.mcpQuadCy, lay.mcpQuadHalfW, lay.mcpQuadHalfH, 4.0f, 410.0f, 354.0f, 506.0f, 0.002f);
    } else if (m_style == CockpitStyle::Fighter) {
        // Single-seat fighter: compact PFD + engine/CAS display + warning bar (HUD is a separate glass quad)
        const StyleLayout lay = layoutFor(CockpitStyle::Fighter);
        const glm::mat4 pan = lay.panel;
        addDisplayQuad(pan, -0.175f, 0.000f, 0.165f, 0.143f, 344.0f, 8.0f, 680.0f, 300.0f);
        addDisplayQuad(pan, +0.175f, 0.020f, 0.165f, 0.096f, 344.0f, 308.0f, 680.0f, 504.0f);
        addDisplayQuad(lay.ann, 0.0f, 0.0f, 0.17f, 0.022f, 688.0f, 340.0f, 1016.0f, 500.0f, 0.002f);
    } else {
        // Cessna 172 analog panel: the full 1024 x 512 atlas covers the panel face
        // (six-pack, engine cluster, avionics stack, switch row and compass card).
        const StyleLayout lay = layoutFor(CockpitStyle::Cessna);
        addDisplayQuad(lay.panel, 0.0f, 0.0f, 0.50f, 0.25f, 0.0f, 0.0f, 1024.0f, 512.0f, 0.004f);
    }

    uploadPartMesh(v, i, m_screenVao, m_screenVbo, m_screenEbo, m_screenIndexCount);
    m_totalVertexCount += v.size();
    m_totalTriangleCount += i.size() / 3;
}

void Cockpit::buildInteractiveControlMeshes() {
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.25f, -3.12f), glm::vec3(0.0f, 0.58f, -2.98f), 0.020f, 0.020f);
        uploadPartMesh(v, i, m_yokeColumnMesh.vao, m_yokeColumnMesh.vbo, m_yokeColumnMesh.ebo, m_yokeColumnMesh.indexCount);
        m_yokeColumnMesh.diffuse = glm::vec3(0.32f, 0.34f, 0.38f);
        m_yokeColumnMesh.specular = glm::vec3(0.70f);
        m_yokeColumnMesh.shininess = 96.0f;
        m_yokeColumnMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.0f)), glm::vec3(0.052f, 0.030f, 0.020f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -0.028f, 0.0f)), glm::vec3(0.150f, 0.013f, 0.014f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.145f, 0.025f, 0.01f)), glm::vec3(0.015f, 0.062f, 0.017f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(+0.145f, 0.025f, 0.01f)), glm::vec3(0.015f, 0.062f, 0.017f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.142f, 0.080f, 0.022f)), glm::vec3(0.010f, 0.010f, 0.010f));
        uploadPartMesh(v, i, m_yokeWheelMesh.vao, m_yokeWheelMesh.vbo, m_yokeWheelMesh.ebo, m_yokeWheelMesh.indexCount);
        m_yokeWheelMesh.diffuse = glm::vec3(0.18f, 0.20f, 0.23f);
        m_yokeWheelMesh.specular = glm::vec3(0.32f);
        m_yokeWheelMesh.shininess = 28.0f;
        m_yokeWheelMesh.matKind = 8;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.0f)), glm::vec3(0.048f, 0.052f, 0.014f));
        uploadPartMesh(v, i, m_pedalMesh.vao, m_pedalMesh.vbo, m_pedalMesh.ebo, m_pedalMesh.indexCount);
        m_pedalMesh.diffuse = glm::vec3(0.55f, 0.58f, 0.62f);
        m_pedalMesh.specular = glm::vec3(0.84f);
        m_pedalMesh.shininess = 112.0f;
        m_pedalMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-0.015f, 0.0f, 0.0f), glm::vec3(-0.015f, 0.088f, 0.0f), 0.005f, 0.005f);
        appendStrutBetween(v, i, glm::vec3(+0.015f, 0.0f, 0.0f), glm::vec3(+0.015f, 0.088f, 0.0f), 0.005f, 0.005f);
        appendOctaWheelX(v, i, glm::vec3(-0.016f, 0.095f, 0.0f), 0.018f, 0.014f, 12);
        appendOctaWheelX(v, i, glm::vec3(+0.016f, 0.095f, 0.0f), 0.018f, 0.014f, 12);
        uploadPartMesh(v, i, m_throttleKnobMesh.vao, m_throttleKnobMesh.vbo, m_throttleKnobMesh.ebo, m_throttleKnobMesh.indexCount);
        m_throttleKnobMesh.diffuse = glm::vec3(0.14f, 0.15f, 0.17f);
        m_throttleKnobMesh.specular = glm::vec3(0.45f);
        m_throttleKnobMesh.shininess = 60.0f;
        m_throttleKnobMesh.matKind = 8;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.075f, 0.0f), 0.0045f, 0.0045f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.082f, 0.0f)), glm::vec3(0.022f, 0.009f, 0.016f));
        uploadPartMesh(v, i, m_flapKnobMesh.vao, m_flapKnobMesh.vbo, m_flapKnobMesh.ebo, m_flapKnobMesh.indexCount);
        m_flapKnobMesh.diffuse = glm::vec3(0.62f, 0.64f, 0.67f);
        m_flapKnobMesh.specular = glm::vec3(0.45f);
        m_flapKnobMesh.shininess = 44.0f;
        m_flapKnobMesh.matKind = 8;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        // Slanted brushed metal lever arm + genuine circular tire-shaped landing gear knob
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.056f), 0.005f, 0.005f);
        appendOctaWheelX(v, i, glm::vec3(0.0f, 0.0f, 0.066f), 0.019f, 0.011f, 14);
        uploadPartMesh(v, i, m_gearKnobMesh.vao, m_gearKnobMesh.vbo, m_gearKnobMesh.ebo, m_gearKnobMesh.indexCount);
        m_gearKnobMesh.diffuse = glm::vec3(0.88f, 0.90f, 0.93f);
        m_gearKnobMesh.specular = glm::vec3(0.75f);
        m_gearKnobMesh.shininess = 90.0f;
        m_gearKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendOctaCylinderY(v, i, glm::mat4(1.0f), 0.021f, 0.016f, 12);
        uploadPartMesh(v, i, m_dimmerKnobMesh.vao, m_dimmerKnobMesh.vbo, m_dimmerKnobMesh.ebo, m_dimmerKnobMesh.indexCount);
        m_dimmerKnobMesh.diffuse = glm::vec3(0.36f, 0.40f, 0.45f);
        m_dimmerKnobMesh.specular = glm::vec3(0.82f);
        m_dimmerKnobMesh.shininess = 104.0f;
        m_dimmerKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.064f, 0.0f), 0.005f, 0.005f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.068f, 0.0f)), glm::vec3(0.026f, 0.009f, 0.012f));
        uploadPartMesh(v, i, m_parkingBrakeMesh.vao, m_parkingBrakeMesh.vbo, m_parkingBrakeMesh.ebo, m_parkingBrakeMesh.indexCount);
        m_parkingBrakeMesh.diffuse = glm::vec3(0.88f, 0.22f, 0.14f);
        m_parkingBrakeMesh.specular = glm::vec3(0.55f);
        m_parkingBrakeMesh.shininess = 64.0f;
        m_parkingBrakeMesh.matKind = 0;
    }
    {
        // Boeing 737 speed brake lever: slim arm with a wide flat paddle handle
        std::vector<AircraftVertex> v; std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.075f, 0.0f), 0.006f, 0.006f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.082f, 0.0f)), glm::vec3(0.038f, 0.008f, 0.020f));
        uploadPartMesh(v, i, m_speedBrakeMesh.vao, m_speedBrakeMesh.vbo, m_speedBrakeMesh.ebo, m_speedBrakeMesh.indexCount);
        m_speedBrakeMesh.diffuse = glm::vec3(0.62f, 0.64f, 0.67f);
        m_speedBrakeMesh.specular = glm::vec3(0.62f);
        m_speedBrakeMesh.shininess = 70.0f;
        m_speedBrakeMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::mat4(1.0f), glm::vec3(0.015f, 0.014f, 0.020f));
        uploadPartMesh(v, i, m_engineSwitchMesh.vao, m_engineSwitchMesh.vbo, m_engineSwitchMesh.ebo, m_engineSwitchMesh.indexCount);
        m_engineSwitchMesh.diffuse = glm::vec3(0.28f, 0.32f, 0.36f);
        m_engineSwitchMesh.specular = glm::vec3(0.70f);
        m_engineSwitchMesh.shininess = 86.0f;
        m_engineSwitchMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::mat4(1.0f), glm::vec3(0.019f, 0.012f, 0.008f));
        uploadPartMesh(v, i, m_mcpButtonMesh.vao, m_mcpButtonMesh.vbo, m_mcpButtonMesh.ebo, m_mcpButtonMesh.indexCount);
        m_mcpButtonMesh.diffuse = glm::vec3(0.24f, 0.27f, 0.32f);
        m_mcpButtonMesh.specular = glm::vec3(0.55f);
        m_mcpButtonMesh.shininess = 68.0f;
        m_mcpButtonMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        // Sidestick / centre stick: base boot, shaft, ergonomic grip and trigger head
        appendOctaCylinderY(v, i, glm::mat4(1.0f), 0.030f, 0.014f, 12);
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.012f, 0.0f), glm::vec3(0.0f, 0.085f, 0.0f), 0.011f, 0.011f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.105f, 0.004f)), glm::vec3(0.022f, 0.036f, 0.026f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.146f, -0.006f)), glm::vec3(0.018f, 0.012f, 0.022f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.108f, -0.024f)), glm::vec3(0.008f, 0.014f, 0.008f));
        uploadPartMesh(v, i, m_sidestickMesh.vao, m_sidestickMesh.vbo, m_sidestickMesh.ebo, m_sidestickMesh.indexCount);
        m_sidestickMesh.diffuse = glm::vec3(0.16f, 0.18f, 0.21f);
        m_sidestickMesh.specular = glm::vec3(0.40f);
        m_sidestickMesh.shininess = 36.0f;
        m_sidestickMesh.matKind = 8;
    }
    {
        // 737 windshield wiper arm (mesh frame: +X toward the centre post, +Y up the glass,
        // +Z toward the cabin). Pivot hub, arm rod, tension spring and blade bracket.
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.004f)), glm::vec3(0.026f, 0.026f, 0.010f));
        appendStrutBetween(v, i, glm::vec3(0.03f, 0.0f, 0.018f), glm::vec3(0.585f, 0.0f, 0.018f), 0.008f, 0.006f);
        appendStrutBetween(v, i, glm::vec3(0.40f, 0.0f, 0.010f), glm::vec3(0.575f, 0.0f, 0.010f), 0.004f, 0.004f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.605f, 0.0f, 0.018f)), glm::vec3(0.018f, 0.042f, 0.009f));
        uploadPartMesh(v, i, m_wiperArmMesh.vao, m_wiperArmMesh.vbo, m_wiperArmMesh.ebo, m_wiperArmMesh.indexCount);
        m_wiperArmMesh.diffuse = glm::vec3(0.10f, 0.11f, 0.13f);
        m_wiperArmMesh.specular = glm::vec3(0.46f);
        m_wiperArmMesh.shininess = 64.0f;
        m_wiperArmMesh.matKind = 1;
    }
    {
        // 737 windshield wiper blade: carrier bar, rubber squeegee and wiping lip.
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.605f, -0.19f, 0.016f), glm::vec3(0.605f, +0.19f, 0.016f), 0.007f, 0.007f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.605f, 0.0f, 0.010f)), glm::vec3(0.011f, 0.225f, 0.008f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.605f, 0.0f, 0.002f)), glm::vec3(0.005f, 0.225f, 0.004f));
        uploadPartMesh(v, i, m_wiperBladeMesh.vao, m_wiperBladeMesh.vbo, m_wiperBladeMesh.ebo, m_wiperBladeMesh.indexCount);
        m_wiperBladeMesh.diffuse = glm::vec3(0.045f, 0.045f, 0.050f);
        m_wiperBladeMesh.specular = glm::vec3(0.14f);
        m_wiperBladeMesh.shininess = 18.0f;
        m_wiperBladeMesh.matKind = 8;
    }
    {
        // 737 overhead windshield wiper switch: bezel plate, toggle lever and grip knob.
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.0f)), glm::vec3(0.024f, 0.004f, 0.024f));
        appendStrutBetween(v, i, glm::vec3(0.0f, -0.004f, 0.0f), glm::vec3(0.0f, -0.050f, 0.0f), 0.006f, 0.006f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -0.058f, 0.0f)), glm::vec3(0.013f, 0.011f, 0.013f));
        uploadPartMesh(v, i, m_wiperSwitchMesh.vao, m_wiperSwitchMesh.vbo, m_wiperSwitchMesh.ebo, m_wiperSwitchMesh.indexCount);
        m_wiperSwitchMesh.diffuse = glm::vec3(0.24f, 0.26f, 0.29f);
        m_wiperSwitchMesh.specular = glm::vec3(0.60f);
        m_wiperSwitchMesh.shininess = 72.0f;
        m_wiperSwitchMesh.matKind = 1;
    }
}

bool Cockpit::initialize(const std::string& fontPath) {
    releaseGL();
    if (!initializeAvionicsFBO(fontPath)) {
        return false;
    }
    buildInteriorGeometry();
    buildDisplayScreenQuads();
    buildInteractiveControlMeshes();
    buildHudQuad();
    m_initialized = true;
    return true;
}

// ----------------------------------------------------------------------------
// 2D Avionics Batch Drawing Helpers (renders to 1024x512 RGBA8 FBO)
// ----------------------------------------------------------------------------

void Cockpit::add2DRect(float x, float y, float w, float h, const glm::vec4& col) {
    m_2dVertices.push_back({ {x, y},         {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y},     {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y + h}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x, y},         {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y + h}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x, y + h},     {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DRectOutline(float x, float y, float w, float h, float t, const glm::vec4& col) {
    add2DRect(x, y, w, t, col);
    add2DRect(x, y + h - t, w, t, col);
    add2DRect(x, y + t, t, h - 2.0f * t, col);
    add2DRect(x + w - t, y + t, t, h - 2.0f * t, col);
}

void Cockpit::add2DLine(float x0, float y0, float x1, float y1, float thick, const glm::vec4& col) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float nx = (-dy / len) * (thick * 0.5f);
    const float ny = ( dx / len) * (thick * 0.5f);
    m_2dVertices.push_back({ {x0 + nx, y0 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 + nx, y1 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 - nx, y1 - ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x0 + nx, y0 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 - nx, y1 - ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x0 - nx, y0 - ny}, {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DTri(const glm::vec2& a, const glm::vec2& b, const glm::vec2& c, const glm::vec4& col) {
    m_2dVertices.push_back({ a, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ b, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ c, {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DCircle(float cx, float cy, float r, const glm::vec4& col, int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        add2DTri({ cx, cy },
                 { cx + std::cos(a0) * r, cy + std::sin(a0) * r },
                 { cx + std::cos(a1) * r, cy + std::sin(a1) * r }, col);
    }
}

void Cockpit::add2DCircleOutline(float cx, float cy, float r, float thick, const glm::vec4& col, int segs) {
    add2DArc(cx, cy, r, 0.0f, 360.0f, thick, col, segs);
}

void Cockpit::add2DArc(float cx, float cy, float r, float startCwDeg, float endCwDeg, float thick, const glm::vec4& col, int segs) {
    const float rIn = r - thick * 0.5f;
    const float rOut = r + thick * 0.5f;
    for (int s = 0; s < segs; ++s) {
        const float t0 = static_cast<float>(s) / static_cast<float>(segs);
        const float t1 = static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec2 d0 = cwDir(glm::mix(startCwDeg, endCwDeg, t0));
        const glm::vec2 d1 = cwDir(glm::mix(startCwDeg, endCwDeg, t1));
        const glm::vec2 c{ cx, cy };
        add2DTri(c + d0 * rIn, c + d0 * rOut, c + d1 * rOut, col);
        add2DTri(c + d0 * rIn, c + d1 * rOut, c + d1 * rIn, col);
    }
}

float Cockpit::measure2DText(const std::string& txt, float scale) const {
    float x = 0.0f;
    for (unsigned char ch : txt) {
        if (ch >= kFontFirstChar && ch < kFontFirstChar + kFontCharCount) {
            x += m_fontGlyphs[static_cast<size_t>(ch - kFontFirstChar)].xadvance * scale;
        }
    }
    return x;
}

void Cockpit::add2DText(const std::string& txt, float x, float y, float scale, const glm::vec4& col) {
    float penX = x;
    const float baseY = y + m_fontPixelHeight * 0.78f * scale;
    const float inv = 1.0f / static_cast<float>(kFontAtlasSize);
    for (unsigned char ch : txt) {
        if (ch < kFontFirstChar || ch >= kFontFirstChar + kFontCharCount) continue;
        const CockpitFontGlyph& g = m_fontGlyphs[static_cast<size_t>(ch - kFontFirstChar)];
        const float x0 = penX + g.xoff * scale;
        const float y0 = baseY + g.yoff * scale;
        const float x1 = x0 + static_cast<float>(g.x1 - g.x0) * scale;
        const float y1 = y0 + static_cast<float>(g.y1 - g.y0) * scale;
        const float s0 = static_cast<float>(g.x0) * inv;
        const float t0 = static_cast<float>(g.y0) * inv;
        const float s1 = static_cast<float>(g.x1) * inv;
        const float t1 = static_cast<float>(g.y1) * inv;
        m_2dVertices.push_back({ {x0, y0}, {s0, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y0}, {s1, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y1}, {s1, t1}, col, 1.0f });
        m_2dVertices.push_back({ {x0, y0}, {s0, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y1}, {s1, t1}, col, 1.0f });
        m_2dVertices.push_back({ {x0, y1}, {s0, t1}, col, 1.0f });
        penX += g.xadvance * scale;
    }
}

void Cockpit::add2DTextCentered(const std::string& txt, float cx, float y, float scale, const glm::vec4& col) {
    add2DText(txt, cx - measure2DText(txt, scale) * 0.5f, y, scale, col);
}

void Cockpit::flush2DBatch(int fboW, int fboH) {
    if (m_2dVertices.empty()) return;
    glBindFramebuffer(GL_FRAMEBUFFER, m_displayFbo);
    glViewport(0, 0, fboW, fboH);
    glClearColor(0.04f, 0.05f, 0.06f, (m_style == CockpitStyle::Fighter) ? 0.0f : 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    m_display2DShader.use();
    const glm::mat4 ortho = glm::ortho(0.0f, static_cast<float>(fboW), static_cast<float>(fboH), 0.0f, -1.0f, 1.0f);
    m_display2DShader.setMat4("uProjection", ortho);
    m_display2DShader.setInt("uFontAtlas", 0);

    m_display2DParity ^= 1;
    const int b = m_display2DParity;
    glBindVertexArray(m_display2DVao[b]);
    glBindBuffer(GL_ARRAY_BUFFER, m_display2DVbo[b]);

    const size_t baseVertCount = m_2dVertices.size();
    const bool drawGpsBg = (m_drawGpsBgQuad && m_gpsMapTex != 0);
    if (drawGpsBg) {
        static constexpr float mx0 = 660.0f, my0 = 42.0f, mx1 = 1004.0f, my1 = 294.0f;
        m_2dVertices.push_back({ {mx0, my0}, {0.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my0}, {1.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my1}, {1.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx0, my0}, {0.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my1}, {1.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx0, my1}, {0.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
    }

    const size_t bytes = m_2dVertices.size() * sizeof(Cockpit2DVertex);
    if (bytes > m_display2DVboBytes[b]) {
        m_display2DVboBytes[b] = bytes * 2;
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(m_display2DVboBytes[b]), nullptr, GL_STREAM_DRAW);
    }
    glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), m_2dVertices.data());

    glActiveTexture(GL_TEXTURE0);
    if (drawGpsBg) {
        glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
        glDrawArrays(GL_TRIANGLES, static_cast<GLint>(baseVertCount), 6);
    }

    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(baseVertCount));
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Cockpit::updateGpsMovingMapTexture(const NavigationSystem& nav,
                                        const Aircraft& aircraft,
                                        const Terrain& terrain,
                                        const City& city) {
    if (m_gpsMapTex == 0) return;
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const float hdg = aircraft.getHeadingDegrees();
    const bool trkUp = nav.isTrackUp();
    const int zoom = nav.getZoomIndex();
    float dHdg = std::abs(hdg - m_lastMapHeadingDeg);
    if (dHdg > 180.0f) dHdg = 360.0f - dHdg;
    const double dPos = std::hypot(pos.x - m_lastMapX, pos.z - m_lastMapZ);

    if (m_lastMapZoom == zoom && m_lastMapTrackUp == trkUp && dPos < 42.0 && (!trkUp || dHdg < 3.5f)) {
        return;
    }

    nav.rasterizeMovingMapRGBA(aircraft, terrain, city, 160, m_gpsMapBuffer);
    glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 160, 160, GL_RGBA, GL_UNSIGNED_BYTE, m_gpsMapBuffer.data());
    glBindTexture(GL_TEXTURE_2D, 0);

    m_lastMapX = pos.x;
    m_lastMapZ = pos.z;
    m_lastMapHeadingDeg = hdg;
    m_lastMapZoom = zoom;
    m_lastMapTrackUp = trkUp;
}

// ----------------------------------------------------------------------------
// Primary Flight Instruments (Stage 2)
// ----------------------------------------------------------------------------

void Cockpit::drawAirspeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    static constexpr float kMaxKts = 480.0f;
    static constexpr float kMaxArcDeg = 320.0f;
    const auto ktsToDeg = [](float kts) {
        return std::clamp(kts, 0.0f, kMaxKts) / kMaxKts * kMaxArcDeg;
    };

    // Colored operating arcs: Red stall (0..52), Green normal (60..424), Red Vmo (424..480), Inner White Flap (50..290)
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(0.0f),   ktsToDeg(52.0f),  4.5f, glm::vec4(0.95f, 0.20f, 0.18f, 1.0f), 12);
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(60.0f),  ktsToDeg(424.0f), 4.5f, glm::vec4(0.20f, 0.82f, 0.38f, 1.0f), 32);
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(424.0f), ktsToDeg(480.0f), 5.0f, glm::vec4(0.98f, 0.22f, 0.20f, 1.0f), 10);
    add2DArc(cx, cy, r - 15.0f, ktsToDeg(50.0f), ktsToDeg(290.0f), 3.0f, glm::vec4(0.92f, 0.94f, 0.98f, 0.95f), 22);

    for (int k = 0; k <= 480; k += 10) {
        const float deg = ktsToDeg(static_cast<float>(k));
        const glm::vec2 d = cwDir(deg);
        const bool major40 = (k % 40 == 0);
        const bool med20 = (k % 20 == 0);
        const float rIn = major40 ? (r - 24.0f) : (med20 ? (r - 18.0f) : (r - 13.0f));
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 6.0f), cy + d.y * (r - 6.0f),
                  major40 ? 2.4f : (med20 ? 1.5f : 1.0f), glm::vec4(0.94f, 0.96f, 0.99f, major40 ? 1.0f : 0.85f));
        if (k % 80 == 0 && k < 480) {
            char b[16];
            std::snprintf(b, sizeof(b), "%d", k);
            const glm::vec2 tp{ cx + d.x * (r - 36.0f), cy + d.y * (r - 36.0f) };
            add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.66f, glm::vec4(0.92f, 0.96f, 1.0f, 1.0f));
        }
    }

    add2DTextCentered("AIRSPEED", cx, cy - 34.0f, 0.62f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));
    add2DTextCentered("KTS", cx, cy - 20.0f, 0.56f, glm::vec4(0.55f, 0.68f, 0.80f, 1.0f));

    // Real-time acceleration airspeed trend arc (8-second predicted airspeed delta)
    const float iasKts = std::max(0.0f, tel.speedMps * 1.94384f);
    const float trendKts = std::clamp(iasKts + tel.accelMps2 * 1.94384f * 6.0f, 0.0f, kMaxKts);
    if (std::abs(trendKts - iasKts) > 2.0f) {
        const float d0 = ktsToDeg(iasKts);
        const float d1 = ktsToDeg(trendKts);
        const glm::vec4 tCol = (trendKts > iasKts) ? glm::vec4(0.28f, 0.98f, 0.58f, 0.88f) : glm::vec4(1.00f, 0.68f, 0.14f, 0.88f);
        add2DArc(cx, cy, r - 21.0f, std::min(d0, d1), std::max(d0, d1), 3.4f, tCol, 8);
    }

    // Moving white tapered needle rendered beneath digital inset box
    const glm::vec2 nd = cwDir(ktsToDeg(iasKts));
    const glm::vec2 np{ -nd.y, nd.x };
    const glm::vec2 tip{ cx + nd.x * (r - 13.0f), cy + nd.y * (r - 13.0f) };
    const glm::vec2 bL{ cx - nd.x * 16.0f + np.x * 4.0f, cy - nd.y * 16.0f + np.y * 4.0f };
    const glm::vec2 bR{ cx - nd.x * 16.0f - np.x * 4.0f, cy - nd.y * 16.0f - np.y * 4.0f };
    add2DTri(tip, bL, bR, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    // Digital IAS & Mach readout windows rendered on top
    const glm::vec4 digCol = (warn.stall || warn.overspeed)
        ? glm::vec4(1.0f, 0.30f, 0.25f, 1.0f)
        : glm::vec4(0.32f, 0.98f, 0.60f, 1.0f);
    add2DRect(cx - 28.0f, cy + 16.0f, 56.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 28.0f, cy + 16.0f, 56.0f, 20.0f, 1.5f, digCol);
    char ktsBuf[16];
    std::snprintf(ktsBuf, sizeof(ktsBuf), "%3.0f", iasKts);
    add2DTextCentered(ktsBuf, cx, cy + 17.5f, 0.82f, digCol);

    char machBuf[16];
    const float mach = std::clamp(tel.speedMps / 340.3f, 0.0f, 1.2f);
    std::snprintf(machBuf, sizeof(machBuf), "M.%02d", static_cast<int>(std::round(mach * 100.0f)) % 100);
    add2DTextCentered(machBuf, cx, cy + 40.0f, 0.48f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
}

void Cockpit::drawArtificialHorizon(float cx, float cy, float r, const CockpitTelemetry& tel) {
    // Horizon coordinate frame rotated opposite to aircraft bank angle
    const float rollRad = glm::radians(-tel.rollDeg);
    const glm::vec2 rightV{ std::cos(rollRad), std::sin(rollRad) };
    const glm::vec2 upV{ std::sin(rollRad), -std::cos(rollRad) };
    const glm::vec2 c{ cx, cy };

    const float pxPerDeg = 2.3f;
    const float clipR = r - 6.0f;
    const float h0 = -std::clamp(tel.pitchDeg * pxPerDeg, -clipR * 0.86f, clipR * 0.86f);

    // Clip Sky (s >= h0) and Earth Ground (s <= h0) directly inside circular dial face
    constexpr int kRimSegs = 48;
    constexpr float kTwoPi = 6.28318530718f;
    std::vector<glm::vec2> skyPoly;
    std::vector<glm::vec2> gndPoly;
    skyPoly.reserve(kRimSegs + 4);
    gndPoly.reserve(kRimSegs + 4);

    const auto rimPoint = [&](int s) -> glm::vec2 {
        const float a = kTwoPi * static_cast<float>(s % kRimSegs) / static_cast<float>(kRimSegs);
        return c + (std::cos(a) * clipR) * rightV + (std::sin(a) * clipR) * upV;
    };
    const auto rimHeight = [&](int s) -> float {
        const float a = kTwoPi * static_cast<float>(s % kRimSegs) / static_cast<float>(kRimSegs);
        return std::sin(a) * clipR;
    };

    for (int s = 0; s < kRimSegs; ++s) {
        const glm::vec2 p0 = rimPoint(s);
        const glm::vec2 p1 = rimPoint(s + 1);
        const float s0 = rimHeight(s);
        const float s1 = rimHeight(s + 1);
        const bool inSky0 = (s0 >= h0);
        const bool inSky1 = (s1 >= h0);
        if (inSky0) skyPoly.push_back(p0);
        else        gndPoly.push_back(p0);

        if (inSky0 != inSky1) {
            const float t = (h0 - s0) / (s1 - s0);
            const glm::vec2 inter = p0 + (p1 - p0) * t;
            skyPoly.push_back(inter);
            gndPoly.push_back(inter);
        }
    }

    const auto fillConvex = [&](const std::vector<glm::vec2>& poly, const glm::vec4& col) {
        if (poly.size() < 3) return;
        for (size_t k = 1; k + 1 < poly.size(); ++k) {
            add2DTri(poly[0], poly[k], poly[k + 1], col);
        }
    };
    fillConvex(skyPoly, glm::vec4(0.11f, 0.45f, 0.80f, 1.0f));
    fillConvex(gndPoly, glm::vec4(0.45f, 0.28f, 0.14f, 1.0f));

    // Horizon line intersecting circle cleanly
    const float chordHalf = std::sqrt(std::max(0.0f, clipR * clipR - h0 * h0));
    if (chordHalf > 4.0f) {
        const glm::vec2 hL = c + h0 * upV - chordHalf * rightV;
        const glm::vec2 hR = c + h0 * upV + chordHalf * rightV;
        add2DLine(hL.x, hL.y, hR.x, hR.y, 2.8f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    }

    // Pitch ladder (-30..+30 deg) clipped safely inside inner circle
    for (int deg = -30; deg <= 30; deg += 10) {
        if (deg == 0) continue;
        const float sRung = (static_cast<float>(deg) - tel.pitchDeg) * pxPerDeg;
        if (std::abs(sRung) > clipR * 0.72f) continue;
        const float maxW = std::sqrt(std::max(0.0f, (clipR * 0.82f) * (clipR * 0.82f) - sRung * sRung));
        const float halfW = std::min((std::abs(deg) == 20) ? 28.0f : 20.0f, maxW);
        if (halfW < 8.0f) continue;
        const glm::vec2 rc = c + sRung * upV;
        if (deg > 0) {
            add2DLine(rc.x - rightV.x * halfW, rc.y - rightV.y * halfW,
                      rc.x + rightV.x * halfW, rc.y + rightV.y * halfW,
                      2.0f, glm::vec4(0.96f, 0.98f, 1.0f, 0.95f));
        } else {
            // Dashed negative pitch bars
            add2DLine(rc.x - rightV.x * halfW, rc.y - rightV.y * halfW,
                      rc.x - rightV.x * (halfW * 0.3f), rc.y - rightV.y * (halfW * 0.3f),
                      2.0f, glm::vec4(0.96f, 0.92f, 0.82f, 0.95f));
            add2DLine(rc.x + rightV.x * (halfW * 0.3f), rc.y + rightV.y * (halfW * 0.3f),
                      rc.x + rightV.x * halfW, rc.y + rightV.y * halfW,
                      2.0f, glm::vec4(0.96f, 0.92f, 0.82f, 0.95f));
        }
    }

    // Outer circular mask ring & fixed top bank scale ticks (0, +-10, +-20, +-30, +-45, +-60)
    add2DCircleOutline(cx, cy, r - 3.5f, 7.0f, glm::vec4(0.07f, 0.08f, 0.10f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);
    for (int bank : { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 }) {
        const glm::vec2 bd = cwDir(static_cast<float>(bank));
        const bool maj = (bank == 0 || std::abs(bank) == 30 || std::abs(bank) == 60);
        const float tIn = maj ? (r - 17.0f) : (r - 13.0f);
        add2DLine(cx + bd.x * tIn, cy + bd.y * tIn, cx + bd.x * (r - 5.0f), cy + bd.y * (r - 5.0f),
                  maj ? 2.4f : 1.5f, (bank == 0) ? glm::vec4(1.0f, 0.65f, 0.12f, 1.0f) : glm::vec4(0.95f, 0.98f, 1.0f, 1.0f));
    }

    // Rotating roll bank pointer triangle & coordinated slip trapeze aligned with aircraft up vector
    const glm::vec2 bTip = c + upV * (r - 14.0f);
    const glm::vec2 bL = c + upV * (r - 25.0f) - rightV * 6.0f;
    const glm::vec2 bR = c + upV * (r - 25.0f) + rightV * 6.0f;
    add2DTri(bTip, bL, bR, glm::vec4(1.0f, 0.96f, 0.82f, 1.0f));
    const float slipPx = std::clamp(tel.slipFactor, -1.0f, 1.0f) * 9.0f;
    const glm::vec2 slipC = c + upV * (r - 29.0f) + rightV * slipPx;
    add2DLine(slipC.x - rightV.x * 6.0f, slipC.y - rightV.y * 6.0f,
              slipC.x + rightV.x * 6.0f, slipC.y + rightV.y * 6.0f, 2.5f, glm::vec4(1.0f, 0.94f, 0.72f, 0.95f));

    // Autopilot / ILS Flight Director Magenta Command Bars driven by live AP state
    if (tel.apState.master || tel.ilsTel.hasSignal) {
        float fdBankErr = 0.0f;
        if (tel.apState.master) {
            if (tel.apState.lateral == ApLateralMode::ApproachIls && tel.ilsTel.hasSignal) {
                fdBankErr = std::clamp(tel.ilsTel.locDevDots * 11.0f - tel.rollDeg, -24.0f, 24.0f);
            } else {
                float hdgErr = tel.apState.targetHeadingDeg - tel.headingDeg;
                if (hdgErr > 180.0f) hdgErr -= 360.0f;
                if (hdgErr < -180.0f) hdgErr += 360.0f;
                fdBankErr = std::clamp(hdgErr * 0.6f - tel.rollDeg, -24.0f, 24.0f);
            }
        } else if (tel.ilsTel.hasSignal) {
            fdBankErr = std::clamp(tel.ilsTel.locDevDots * 10.0f, -24.0f, 24.0f);
        }
        float fdPitchOff = 0.0f;
        if (tel.apState.master && tel.apState.vertical == ApVerticalMode::GlideSlope && tel.ilsTel.gsAlive) {
            fdPitchOff = std::clamp(-tel.ilsTel.gsDevDots * 6.5f, -18.0f, 18.0f);
        } else if (tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold) {
            const float altErrFt = tel.apState.targetAltitudeFt - tel.altitudeM * 3.28084f;
            fdPitchOff = std::clamp(-altErrFt * 0.045f, -18.0f, 18.0f);
        }
        const glm::vec4 fdMag(0.98f, 0.34f, 0.94f, 0.92f);
        add2DLine(cx + fdBankErr, cy - 26.0f, cx + fdBankErr, cy + 22.0f, 2.2f, fdMag);
        add2DLine(cx - 24.0f, cy + fdPitchOff, cx + 24.0f, cy + fdPitchOff, 2.2f, fdMag);
    }

    // Fixed bright orange aircraft reference gull-wing at exact center
    const glm::vec4 org(1.00f, 0.58f, 0.08f, 1.0f);
    add2DLine(cx - 28.0f, cy, cx - 10.0f, cy, 3.2f, org);
    add2DLine(cx - 10.0f, cy, cx, cy + 7.0f, 3.2f, org);
    add2DLine(cx, cy + 7.0f, cx + 10.0f, cy, 3.2f, org);
    add2DLine(cx + 10.0f, cy, cx + 28.0f, cy, 3.2f, org);
    add2DCircle(cx, cy, 3.5f, org, 12);

    // Stage 5: Live ILS Localizer (horizontal bottom) & Glideslope (vertical right) CDI deviation scales on ADI
    if (tel.ilsTel.hasSignal) {
        const glm::vec4 cMag(0.98f, 0.34f, 0.94f, 1.0f);
        const glm::vec4 cGrn(0.32f, 0.98f, 0.56f, 1.0f);
        const glm::vec4 scaleCol(0.85f, 0.90f, 0.96f, 0.85f);

        // Horizontal Localizer bar along lower inner dial
        const float locY = cy + r - 22.0f;
        add2DRect(cx - 38.0f, locY - 7.0f, 76.0f, 14.0f, glm::vec4(0.03f, 0.05f, 0.08f, 0.82f));
        for (int dot = -2; dot <= 2; ++dot) {
            const float dx = cx + static_cast<float>(dot) * 14.0f;
            if (dot == 0) add2DRectOutline(dx - 3.5f, locY - 3.5f, 7.0f, 7.0f, 1.2f, scaleCol);
            else          add2DCircle(dx, locY, 2.0f, scaleCol, 8);
        }
        const float locBugX = cx + std::clamp(tel.ilsTel.locDevDots / 2.5f, -1.0f, 1.0f) * 32.0f;
        const glm::vec4 locCol = tel.ilsTel.locCaptured ? cGrn : cMag;
        add2DTri({ locBugX, locY - 5.5f }, { locBugX + 5.0f, locY }, { locBugX, locY + 5.5f }, locCol);
        add2DTri({ locBugX, locY - 5.5f }, { locBugX, locY + 5.5f }, { locBugX - 5.0f, locY }, locCol);

        // Vertical Glideslope bar along right inner dial
        if (tel.ilsTel.gsAlive) {
            const float gsX = cx + r - 21.0f;
            add2DRect(gsX - 7.0f, cy - 38.0f, 14.0f, 76.0f, glm::vec4(0.03f, 0.05f, 0.08f, 0.82f));
            for (int dot = -2; dot <= 2; ++dot) {
                const float dy = cy + static_cast<float>(dot) * 14.0f;
                if (dot == 0) add2DRectOutline(gsX - 3.5f, dy - 3.5f, 7.0f, 7.0f, 1.2f, scaleCol);
                else          add2DCircle(gsX, dy, 2.0f, scaleCol, 8);
            }
            // Positive gsDevDots = beam ABOVE aircraft -> diamond shifted UP (-Y in ortho)
            const float gsBugY = cy - std::clamp(tel.ilsTel.gsDevDots / 2.5f, -1.0f, 1.0f) * 32.0f;
            const glm::vec4 gsCol = tel.ilsTel.gsCaptured ? cGrn : cMag;
            add2DTri({ gsX, gsBugY - 5.0f }, { gsX + 5.5f, gsBugY }, { gsX, gsBugY + 5.0f }, gsCol);
            add2DTri({ gsX, gsBugY - 5.0f }, { gsX, gsBugY + 5.0f }, { gsX - 5.5f, gsBugY }, gsCol);
        }
    }
}

void Cockpit::drawAltimeter(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    for (int t = 0; t < 50; ++t) {
        const float deg = static_cast<float>(t) * 7.2f; // 360 / 50
        const glm::vec2 d = cwDir(deg);
        const bool major = (t % 5 == 0);
        const float rIn = major ? (r - 19.0f) : (r - 12.0f);
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 5.0f), cy + d.y * (r - 5.0f),
                  major ? 2.4f : 1.2f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
        if (major) {
            char b[8];
            std::snprintf(b, sizeof(b), "%d", t / 5);
            const glm::vec2 tp{ cx + d.x * (r - 31.0f), cy + d.y * (r - 31.0f) };
            add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.72f, glm::vec4(0.95f, 0.98f, 1.0f, 1.0f));
        }
    }

    add2DTextCentered("ALT FT", cx, cy - 36.0f, 0.58f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));

    // Exact conversion: 1 m = 3.28084 feet
    const float altFeet = tel.altitudeM * 3.28084f;
    const float aglFeet = std::max(0.0f, tel.aglAltitudeM * 3.28084f);

    // AP Selected Altitude Target Bug (on 1,000-ft outer rim) & Kollsman barometric reference
    {
        const float bugAngleDeg = std::fmod(std::max(0.0f, tel.apState.targetAltitudeFt), 1000.0f) / 1000.0f * 360.0f;
        const glm::vec2 bd = cwDir(bugAngleDeg);
        const glm::vec2 bp{ -bd.y, bd.x };
        const glm::vec4 bugCol = (tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.95f);
        add2DTri(glm::vec2(cx, cy) + bd * (r - 15.0f),
                 glm::vec2(cx, cy) + bd * (r - 3.0f) - bp * 5.0f,
                 glm::vec2(cx, cy) + bd * (r - 3.0f) + bp * 5.0f, bugCol);
        add2DText("1013 HPA", cx + 22.0f, cy - 6.0f, 0.38f, glm::vec4(0.55f, 0.82f, 0.96f, 0.92f));
    }

    // Broad 1,000-ft hand + thin 100-ft needle rendered beneath digital readout drum
    const float angle1kDeg = std::fmod(std::max(0.0f, altFeet), 10000.0f) / 10000.0f * 360.0f;
    const glm::vec2 d1k = cwDir(angle1kDeg);
    const glm::vec2 p1k{ -d1k.y, d1k.x };
    add2DTri({ cx + d1k.x * (r - 36.0f), cy + d1k.y * (r - 36.0f) },
             { cx - d1k.x * 10.0f + p1k.x * 6.0f, cy - d1k.y * 10.0f + p1k.y * 6.0f },
             { cx - d1k.x * 10.0f - p1k.x * 6.0f, cy - d1k.y * 10.0f - p1k.y * 6.0f },
             glm::vec4(0.75f, 0.88f, 1.0f, 0.95f));

    const float angle100Deg = std::fmod(std::max(0.0f, altFeet), 1000.0f) / 1000.0f * 360.0f;
    const glm::vec2 d100 = cwDir(angle100Deg);
    const glm::vec2 p100{ -d100.y, d100.x };
    add2DTri({ cx + d100.x * (r - 12.0f), cy + d100.y * (r - 12.0f) },
             { cx - d100.x * 16.0f + p100.x * 3.5f, cy - d100.y * 16.0f + p100.y * 3.5f },
             { cx - d100.x * 16.0f - p100.x * 3.5f, cy - d100.y * 16.0f - p100.y * 3.5f },
             glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    add2DRect(cx - 34.0f, cy + 16.0f, 68.0f, 22.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 34.0f, cy + 16.0f, 68.0f, 22.0f, 1.5f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
    char altBuf[20];
    std::snprintf(altBuf, sizeof(altBuf), "%05.0f", std::max(0.0f, altFeet));
    add2DTextCentered(altBuf, cx, cy + 18.0f, 0.80f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));

    char aglBuf[20];
    std::snprintf(aglBuf, sizeof(aglBuf), "AGL %.0f", aglFeet);
    add2DTextCentered(aglBuf, cx, cy + 41.0f, 0.48f, glm::vec4(0.32f, 0.98f, 0.58f, 0.95f));
}

void Cockpit::drawTurnCoordinator(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    add2DTextCentered("TURN COORD", cx, cy - 58.0f, 0.56f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));
    add2DText("L", cx - r + 14.0f, cy - 12.0f, 0.72f, glm::vec4(0.94f, 0.97f, 1.0f, 1.0f));
    add2DText("R", cx + r - 24.0f, cy - 12.0f, 0.72f, glm::vec4(0.94f, 0.97f, 1.0f, 1.0f));

    // Standard-rate (+-20 deg) & level wing reference ticks
    for (float ang : { -20.0f, 0.0f, +20.0f }) {
        const float rr = glm::radians(ang);
        for (float side : { -1.0f, 1.0f }) {
            const float xIn = side * (r - 28.0f) * std::cos(rr);
            const float yIn = side * (r - 28.0f) * std::sin(rr);
            const float xOut = side * (r - 15.0f) * std::cos(rr);
            const float yOut = side * (r - 15.0f) * std::sin(rr);
            add2DLine(cx + xIn, cy - 6.0f + yIn, cx + xOut, cy - 6.0f + yOut, 2.4f,
                      glm::vec4(0.96f, 0.98f, 1.0f, 1.0f));
        }
    }

    // Miniature aircraft tilted proportionally to real turn rate (+ initial bank angle feel)
    const float tiltDeg = std::clamp(tel.turnRateDegPerSec * 4.5f + tel.rollDeg * 0.25f, -26.0f, 26.0f);
    const float rad = glm::radians(tiltDeg);
    const glm::vec2 wingV{ std::cos(rad), std::sin(rad) };
    const glm::vec2 tailV{ -std::sin(rad), std::cos(rad) };
    const glm::vec2 ac{ cx, cy - 6.0f };
    add2DLine(ac.x - wingV.x * 46.0f, ac.y - wingV.y * 46.0f,
              ac.x + wingV.x * 46.0f, ac.y + wingV.y * 46.0f, 4.0f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DLine(ac.x - tailV.x * 16.0f, ac.y - tailV.y * 16.0f,
              ac.x + tailV.x * 5.0f,  ac.y + tailV.y * 5.0f, 3.2f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DLine(ac.x - tailV.x * 13.0f - wingV.x * 14.0f, ac.y - tailV.y * 13.0f - wingV.y * 14.0f,
              ac.x - tailV.x * 13.0f + wingV.x * 14.0f, ac.y - tailV.y * 13.0f + wingV.y * 14.0f,
              2.6f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(ac.x, ac.y, 7.0f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f), 14);

    // Bottom curved inclinometer tube & slip/skid ball
    const float tubeY = cy + 44.0f;
    add2DRect(cx - 46.0f, tubeY - 9.0f, 92.0f, 18.0f, glm::vec4(0.84f, 0.90f, 0.88f, 0.90f));
    add2DRectOutline(cx - 46.0f, tubeY - 9.0f, 92.0f, 18.0f, 1.5f, glm::vec4(0.25f, 0.30f, 0.35f, 1.0f));
    const float ballX = cx + std::clamp(tel.slipFactor, -1.0f, 1.0f) * 32.0f;
    add2DCircle(ballX, tubeY, 6.8f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f), 14);
    add2DLine(cx - 9.0f, tubeY - 9.0f, cx - 9.0f, tubeY + 9.0f, 2.0f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f));
    add2DLine(cx + 9.0f, tubeY - 9.0f, cx + 9.0f, tubeY + 9.0f, 2.0f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f));

    char trBuf[20];
    std::snprintf(trBuf, sizeof(trBuf), "%+4.1f D/S", tel.turnRateDegPerSec);
    add2DTextCentered(trBuf, cx, cy + 60.0f, 0.48f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
}

void Cockpit::drawHeadingIndicator(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    // Compass rose rotated cleanly so actual heading sits at 12 o'clock top lubber mark
    for (int deg = 0; deg < 360; deg += 5) {
        const float relCwDeg = static_cast<float>(deg) - tel.headingDeg;
        const glm::vec2 d = cwDir(relCwDeg);
        const bool major30 = (deg % 30 == 0);
        const bool med10 = (deg % 10 == 0);
        const float rIn = major30 ? (r - 22.0f) : (med10 ? (r - 16.0f) : (r - 11.0f));
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 6.0f), cy + d.y * (r - 6.0f),
                  major30 ? 2.4f : 1.3f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));

        if (major30) {
            const char* label = nullptr;
            char numBuf[8];
            if (deg == 0) label = "N";
            else if (deg == 90) label = "E";
            else if (deg == 180) label = "S";
            else if (deg == 270) label = "W";
            else {
                std::snprintf(numBuf, sizeof(numBuf), "%02d", deg / 10);
                label = numBuf;
            }
            const glm::vec4 tCol = (deg == 0)
                ? glm::vec4(1.0f, 0.45f, 0.22f, 1.0f)
                : ((deg % 90 == 0) ? glm::vec4(0.45f, 0.90f, 1.0f, 1.0f) : glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
            const glm::vec2 tp{ cx + d.x * (r - 35.0f), cy + d.y * (r - 35.0f) };
            add2DTextCentered(label, tp.x, tp.y - 7.0f, (deg % 90 == 0) ? 0.78f : 0.62f, tCol);
        }
    }

    // Selected Autopilot Heading Bug Notch + Active GPS Bearing Pointer on outer HSI ring
    if (tel.gpsTel.hasActiveWaypoint) {
        const float gpsRelDeg = tel.gpsTel.bearingDeg - tel.headingDeg;
        const glm::vec2 gd = cwDir(gpsRelDeg);
        const glm::vec2 gp{ -gd.y, gd.x };
        add2DLine(cx + gd.x * (r - 28.0f), cy + gd.y * (r - 28.0f),
                  cx + gd.x * (r - 15.0f), cy + gd.y * (r - 15.0f), 2.4f, glm::vec4(0.28f, 0.94f, 1.0f, 0.95f));
        add2DTri(glm::vec2(cx, cy) + gd * (r - 11.0f),
                 glm::vec2(cx, cy) + gd * (r - 19.0f) - gp * 4.5f,
                 glm::vec2(cx, cy) + gd * (r - 19.0f) + gp * 4.5f, glm::vec4(0.28f, 0.94f, 1.0f, 0.95f));
    }
    {
        const float bugRelDeg = tel.apState.targetHeadingDeg - tel.headingDeg;
        const glm::vec2 bd = cwDir(bugRelDeg);
        const glm::vec2 bp{ -bd.y, bd.x };
        const glm::vec4 bugCol = (tel.apState.master && tel.apState.lateral == ApLateralMode::HeadingHold)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.95f);
        const glm::vec2 bIn  = glm::vec2(cx, cy) + bd * (r - 19.0f);
        const glm::vec2 bOut = glm::vec2(cx, cy) + bd * (r - 4.0f);
        add2DTri(bIn, bOut - bp * 6.5f, bOut + bp * 6.5f, bugCol);
    }

    // Fixed orange top lubber triangle & center jet icon
    const glm::vec4 org(1.00f, 0.58f, 0.08f, 1.0f);
    add2DTri({ cx, cy - r + 15.0f }, { cx - 6.0f, cy - r + 3.0f }, { cx + 6.0f, cy - r + 3.0f }, org);
    add2DLine(cx, cy - 18.0f, cx, cy + 16.0f, 2.4f, org);
    add2DLine(cx - 14.0f, cy - 3.0f, cx + 14.0f, cy - 3.0f, 2.4f, org);
    add2DLine(cx - 7.0f, cy + 11.0f, cx + 7.0f, cy + 11.0f, 2.0f, org);

    // Digital HDG box at bottom of dial
    const int hdgInt = ((static_cast<int>(std::round(tel.headingDeg)) % 360) + 360) % 360;
    add2DRect(cx - 28.0f, cy + 20.0f, 56.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 28.0f, cy + 20.0f, 56.0f, 20.0f, 1.5f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));
    char hBuf[12];
    std::snprintf(hBuf, sizeof(hBuf), "%03d", hdgInt);
    add2DTextCentered(hBuf, cx, cy + 21.0f, 0.78f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));
}

void Cockpit::drawVerticalSpeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    // Standard VSI: 0 at 9 o'clock (270 deg CW). Climb (+FPM) sweeps CW upward; Descent (-FPM) CCW downward.
    const auto fpmToCwDeg = [](float fpm) -> float {
        const float clamped = std::clamp(fpm, -12000.0f, 12000.0f);
        const float a = std::abs(clamped);
        float offset = 0.0f;
        if (a <= 2000.0f) {
            offset = (a / 2000.0f) * 90.0f; // High precision +-2000 FPM = 90 deg
        } else {
            offset = 90.0f + ((a - 2000.0f) / 10000.0f) * 72.0f; // +-2000..+-12000 FPM -> 90..162 deg
        }
        return (clamped >= 0.0f) ? (270.0f + offset) : (270.0f - offset);
    };

    for (float fpm : { -12000.0f, -6000.0f, -2000.0f, -1000.0f, 0.0f, 1000.0f, 2000.0f, 6000.0f, 12000.0f }) {
        const glm::vec2 d = cwDir(fpmToCwDeg(fpm));
        add2DLine(cx + d.x * (r - 20.0f), cy + d.y * (r - 20.0f),
                  cx + d.x * (r - 5.0f),  cy + d.y * (r - 5.0f),
                  2.4f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
        char b[8];
        if (fpm == 0.0f) std::snprintf(b, sizeof(b), "0");
        else             std::snprintf(b, sizeof(b), "%.0f", std::abs(fpm) / 1000.0f);
        const glm::vec2 tp{ cx + d.x * (r - 32.0f), cy + d.y * (r - 32.0f) };
        add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.62f, glm::vec4(0.92f, 0.96f, 1.0f, 1.0f));
    }

    add2DText("UP", cx - 18.0f, cy - 42.0f, 0.56f, glm::vec4(0.32f, 0.96f, 0.58f, 1.0f));
    add2DText("DN", cx - 18.0f, cy + 28.0f, 0.56f, glm::vec4(1.0f, 0.72f, 0.22f, 1.0f));
    add2DTextCentered("VS FPM", cx, cy - 16.0f, 0.50f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));

    // AP Vertical Speed Bug Marker when VS mode or armed
    {
        const glm::vec2 vd = cwDir(fpmToCwDeg(tel.apState.targetVsFpm));
        const glm::vec2 vp{ -vd.y, vd.x };
        const glm::vec4 vsCol = (tel.apState.master && tel.apState.vertical == ApVerticalMode::VerticalSpeed)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.90f);
        add2DTri(glm::vec2(cx, cy) + vd * (r - 16.0f),
                 glm::vec2(cx, cy) + vd * (r - 3.5f) - vp * 4.8f,
                 glm::vec2(cx, cy) + vd * (r - 3.5f) + vp * 4.8f, vsCol);
    }

    // Exact conversion: 1 m/s = 196.85 FPM
    const float vsFpm = tel.verticalSpeedMps * 196.85f;
    const glm::vec4 digCol = warn.highSinkRate
        ? glm::vec4(1.0f, 0.30f, 0.25f, 1.0f)
        : glm::vec4(0.32f, 0.98f, 0.60f, 1.0f);

    const glm::vec2 nd = cwDir(fpmToCwDeg(vsFpm));
    const glm::vec2 np{ -nd.y, nd.x };
    add2DTri({ cx + nd.x * (r - 12.0f), cy + nd.y * (r - 12.0f) },
             { cx - nd.x * 16.0f + np.x * 3.8f, cy - nd.y * 16.0f + np.y * 3.8f },
             { cx - nd.x * 16.0f - np.x * 3.8f, cy - nd.y * 16.0f - np.y * 3.8f },
             glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    add2DRect(cx + 10.0f, cy - 10.0f, 68.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx + 10.0f, cy - 10.0f, 68.0f, 20.0f, 1.4f, digCol);
    char vsBuf[16];
    std::snprintf(vsBuf, sizeof(vsBuf), "%+5.0f", vsFpm);
    add2DTextCentered(vsBuf, cx + 44.0f, cy - 8.0f, 0.64f, digCol);
}

void Cockpit::drawMfdHeaderTabs(float x, float y, float w, int activePage, const char* rightTag, const glm::vec4& rightCol) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);
    static const char* kMfdTabs[4] = { "ENG/FUEL", "GPS MAP", "AP/ILS", "EXT LTS" };
    const float tabW = 70.0f;
    for (int t = 0; t < 4; ++t) {
        const float tx = x + 10.0f + static_cast<float>(t) * (tabW + 5.0f);
        const bool sel = (activePage == t);
        add2DRect(tx, y + 7.0f, tabW, 20.0f, sel ? glm::vec4(0.10f, 0.34f, 0.46f, 0.95f) : glm::vec4(0.06f, 0.10f, 0.14f, 0.85f));
        add2DRectOutline(tx, y + 7.0f, tabW, 20.0f, sel ? 1.5f : 1.0f, sel ? cCyan : cDim);
        add2DTextCentered(kMfdTabs[t], tx + tabW * 0.5f, y + 10.0f, 0.46f, sel ? cCyan : cDim);
    }
    if (rightTag && rightTag[0] != '\0') {
        add2DText(rightTag, x + w - 62.0f, y + 11.0f, 0.46f, rightCol);
    }
    add2DLine(x + 12.0f, y + 32.0f, x + w - 12.0f, y + 32.0f, 1.5f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
}

void Cockpit::drawEngineAndSystemsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.26f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    char dimBuf[24];
    if (tel.backlightAuto) {
        std::snprintf(dimBuf, sizeof(dimBuf), "DIM AUTO");
    } else {
        std::snprintf(dimBuf, sizeof(dimBuf), "DIM %2.0f%%", tel.panelBacklight * 100.0f);
    }
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, dimBuf, cDim);

    char buf[64];
    // 1. Twin-Engine L/R Spool, EGT & Combined Thrust Readout
    const float thrPct = std::clamp(tel.throttle * 100.0f, 0.0f, 100.0f);
    const float pwrPct = std::clamp(tel.enginePower * 100.0f, 0.0f, 100.0f);
    const float colW = (w - 40.0f) * 0.5f;
    for (size_t e = 0; e < 2u; ++e) {
        const float ex = x + 14.0f + static_cast<float>(e) * (colW + 12.0f);
        const EngineLifecycleState st = tel.engineStates[e];
        glm::vec4 stCol = cGreen;
        if (st == EngineLifecycleState::Failed) stCol = cRed;
        else if (st == EngineLifecycleState::Off || st == EngineLifecycleState::Shutdown) stCol = cAmber;
        else if (st == EngineLifecycleState::Starting) stCol = cCyan;

        std::snprintf(buf, sizeof(buf), "ENG%d %s", static_cast<int>(e + 1), Aircraft::getEngineStateName(st));
        add2DText(buf, ex, y + 40.0f, 0.60f, stCol);

        const float n1Pct = std::clamp(tel.engineSpool[e] * 100.0f, 0.0f, 100.0f);
        add2DRect(ex, y + 60.0f, colW, 13.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
        add2DRectOutline(ex, y + 60.0f, colW, 13.0f, 1.2f, cDim);
        if (n1Pct > 0.5f) {
            add2DRect(ex + 2.0f, y + 62.0f, (colW - 4.0f) * (n1Pct / 100.0f), 9.0f, stCol);
        }
        std::snprintf(buf, sizeof(buf), "N1:%3.0f%% EGT:%3.0fC", n1Pct, tel.engineEgtC[e]);
        add2DText(buf, ex, y + 77.0f, 0.48f, cCyan);
    }

    const glm::vec4 pwrCol = warn.engineOut
        ? cRed
        : (warn.engineDamage ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "THR:%3.0f%%  TOTAL PWR:%3.0f%%  [%s]", thrPct, pwrPct, DamageSystem::getEngineLabel(tel.engineStatus));
    add2DText(buf, x + 14.0f, y + 98.0f, 0.54f, pwrCol);

    add2DLine(x + 12.0f, y + 120.0f, x + w - 12.0f, y + 120.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 2. Jet-A1 Fuel Management & Flow Gauge
    const float fuelPct = std::clamp(tel.fuelPercent, 0.0f, 100.0f);
    const glm::vec4 fuelCol = (tel.fuelEmpty || tel.lowFuelWarning)
        ? cRed
        : ((fuelPct < 26.0f) ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "FUEL %4.0f/%4.0f KG (%3.0f%%)", tel.fuelKg, tel.maxFuelKg, fuelPct);
    add2DText(buf, x + 14.0f, y + 128.0f, 0.60f, fuelCol);

    add2DRect(x + 14.0f, y + 148.0f, w - 28.0f, 13.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 148.0f, w - 28.0f, 13.0f, 1.2f, cDim);
    if (fuelPct > 0.4f) {
        add2DRect(x + 16.0f, y + 150.0f, (w - 32.0f) * (fuelPct / 100.0f), 9.0f, fuelCol);
    }

    if (tel.fuelFlowKgPerHr > 5.0f) {
        const float hrsRem = tel.fuelKg / tel.fuelFlowKgPerHr;
        const int minsRem = static_cast<int>(std::min(999.0f, hrsRem * 60.0f));
        std::snprintf(buf, sizeof(buf), "FF:%4.0f KG/HR  END:%02dh%02dm",
                      tel.fuelFlowKgPerHr, minsRem / 60, minsRem % 60);
    } else {
        std::snprintf(buf, sizeof(buf), "FF:   0 KG/HR  %s",
                      tel.fuelEmpty ? "TANKS EMPTY" : (tel.canRefuelHere ? "[F8] REFUEL READY" : "ENGINES CUTOFF"));
    }
    add2DText(buf, x + 14.0f, y + 165.0f, 0.52f, tel.canRefuelHere ? cCyan : (tel.fuelEmpty ? cRed : cDim));
    if (tel.canRefuelHere && tel.fuelFlowKgPerHr > 5.0f && fuelPct < 99.5f) {
        add2DText("[F8] REFUEL", x + w - 102.0f, y + 165.0f, 0.52f, cCyan);
    }

    add2DLine(x + 12.0f, y + 186.0f, x + w - 12.0f, y + 186.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 3. Airframe Structural Health & Damage State
    const float hpPct = std::clamp(tel.healthPercent, 0.0f, 100.0f);
    const glm::vec4 hpCol = (hpPct < 35.0f) ? cRed : ((hpPct < 70.0f) ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "AIRFRAME  %3.0f%% [%s]", hpPct, DamageSystem::getSeverityLabel(tel.damageSeverity));
    add2DText(buf, x + 14.0f, y + 194.0f, 0.62f, hpCol);
    add2DRect(x + 14.0f, y + 214.0f, w - 28.0f, 12.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 214.0f, w - 28.0f, 12.0f, 1.2f, cDim);
    if (hpPct > 0.5f) {
        add2DRect(x + 16.0f, y + 216.0f, (w - 32.0f) * (hpPct / 100.0f), 8.0f, hpCol);
    }

    add2DLine(x + 12.0f, y + 236.0f, x + w - 12.0f, y + 236.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 4. Flaps 4-Notch Step Gauge (0 / 10 / 20 / 30 deg)
    static const char* kFlapTags[4] = { "RET", "T/O", "APP", "LDG" };
    const char* tag = kFlapTags[std::clamp(tel.flapNotch, 0, 3)];
    const glm::vec4 flapCol = tel.flapOverspeedBlocked ? cRed : ((tel.flapNotch > 0) ? cCyan : cGreen);
    if (tel.flapOverspeedBlocked) {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [VFE BLK]", tel.flapAngleDeg);
    } else {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [%s]", tel.flapAngleDeg, tag);
    }
    add2DText(buf, x + 14.0f, y + 244.0f, 0.62f, flapCol);

    const float flapBarW = w - 28.0f;
    const float flapFrac = std::clamp(tel.flapAngleDeg / 30.0f, 0.0f, 1.0f);
    add2DRect(x + 14.0f, y + 266.0f, flapBarW, 12.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 266.0f, flapBarW, 12.0f, 1.2f, cDim);
    if (flapFrac > 0.01f) {
        add2DRect(x + 16.0f, y + 268.0f, (flapBarW - 4.0f) * flapFrac, 8.0f, flapCol);
    }
    for (int n = 0; n <= 3; ++n) {
        const float tx = x + 16.0f + (flapBarW - 4.0f) * (static_cast<float>(n) / 3.0f);
        add2DLine(tx, y + 264.0f, tx, y + 282.0f, (n == tel.flapNotch) ? 2.5f : 1.2f,
                  (n == tel.flapNotch) ? cCyan : cDim);
    }

    add2DLine(x + 12.0f, y + 292.0f, x + w - 12.0f, y + 292.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 5. Landing Gear 3-Green Indicator Lights + Status Text
    const char* gText = "GEAR DOWN & LOCKED";
    glm::vec4 gCol = cGreen;
    glm::vec4 lightCol = cGreen;
    if (tel.gearStatus == GearStatus::Collapsed) {
        gText = "GEAR COLLAPSED";
        gCol = cRed;
        lightCol = cRed;
    } else if (tel.gearStatus == GearStatus::Damaged) {
        gText = "GEAR DAMAGED";
        gCol = cAmber;
        lightCol = cAmber;
    } else if (tel.gearDeployState == GearDeploymentState::Moving) {
        gText = "GEAR IN TRANSIT";
        gCol = cAmber;
        lightCol = cAmber;
    } else if (tel.gearDeployState == GearDeploymentState::Up) {
        gText = "GEAR UP (RETRACTED)";
        gCol = warn.gearUp ? cRed : cDim;
        lightCol = warn.gearUp ? glm::vec4(0.85f, 0.16f, 0.14f, 1.0f) : glm::vec4(0.14f, 0.18f, 0.20f, 1.0f);
    }
    add2DText(gText, x + 14.0f, y + 302.0f, 0.64f, gCol);

    const float gy = y + 362.0f;
    const std::array<const char*, 3> gearNames{ "NOSE", "L MAIN", "R MAIN" };
    const std::array<float, 3> gearCx{ x + w * 0.5f, x + w * 0.24f, x + w * 0.76f };
    for (size_t gi = 0; gi < 3; ++gi) {
        const float px = gearCx[gi];
        const float py = (gi == 0) ? (gy - 16.0f) : (gy + 12.0f);
        add2DCircle(px, py, 14.0f, lightCol, 20);
        add2DCircleOutline(px, py, 14.0f, 2.0f, gCol, 20);
        add2DTextCentered(gearNames[gi], px, py - 6.0f, 0.44f, glm::vec4(0.03f, 0.04f, 0.05f, 1.0f));
    }
    const char* brkTxt = tel.parkingBrake ? "PRK BRK: SET" : (tel.brakePressure01 > 0.05f ? "BRK ACTIVE" : (tel.groundStopped ? "STOPPED" : "BRK REL"));
    const glm::vec4 brkCol = tel.parkingBrake ? cAmber : (tel.brakePressure01 > 0.05f ? cCyan : cDim);
    add2DText(brkTxt, x + 14.0f, y + 394.0f, 0.48f, brkCol);
    char ltSummary[48];
    std::snprintf(ltSummary, sizeof(ltSummary), "LTS:%c%c%c%c%c%c",
                  tel.extLights.landingLights ? 'L' : '-',
                  tel.extLights.taxiLights    ? 'T' : '-',
                  tel.extLights.parkingLights ? 'P' : '-',
                  tel.extLights.navLights     ? 'N' : '-',
                  tel.extLights.strobeLights  ? 'S' : '-',
                  tel.extLights.beaconLight   ? 'B' : '-');
    add2DText(ltSummary, x + w - 118.0f, y + 394.0f, 0.48f, cCyan);
}

void Cockpit::drawAutopilotAndIlsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.26f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "[TAB]", cDim);

    const AutopilotState& ap = tel.apState;
    const glm::vec4 apCol = ap.master ? cGreen : (ap.disconnectedBannerActive ? cRed : cAmber);
    add2DRect(x + 14.0f, y + 40.0f, w - 28.0f, 28.0f, ap.master ? glm::vec4(0.06f, 0.20f, 0.12f, 0.95f) : glm::vec4(0.08f, 0.10f, 0.14f, 0.90f));
    add2DRectOutline(x + 14.0f, y + 40.0f, w - 28.0f, 28.0f, 1.6f, apCol);
    char buf[80];
    if (ap.master) {
        std::snprintf(buf, sizeof(buf), "AUTOPILOT: ENGAGED  [%s / %s]",
                      Autopilot::getLateralModeName(ap.lateral),
                      Autopilot::getVerticalModeName(ap.vertical));
    } else if (ap.disconnectedBannerActive && !ap.disconnectReason.empty()) {
        std::snprintf(buf, sizeof(buf), "%.32s", ap.disconnectReason.c_str());
    } else {
        std::snprintf(buf, sizeof(buf), "AUTOPILOT: STANDBY  [PRESS U]");
    }
    add2DTextCentered(buf, x + w * 0.5f, y + 46.0f, 0.60f, apCol);

    // Active Flight Director Mode Tiles
    struct ModePill { const char* name; bool active; };
    const std::array<ModePill, 6> pills{{
        { "HDG [Y]",  ap.master && ap.lateral == ApLateralMode::HeadingHold },
        { "ALT [J]",  ap.master && ap.vertical == ApVerticalMode::AltitudeHold },
        { "VS [;]",   ap.master && ap.vertical == ApVerticalMode::VerticalSpeed },
        { "SPD [F4]", ap.master && ap.speedHold },
        { "NAV [X]",  ap.master && ap.lateral == ApLateralMode::NavGps },
        { "APR [F3]", ap.master && ap.lateral == ApLateralMode::ApproachIls }
    }};
    const float pillW = (w - 44.0f) / 3.0f;
    for (size_t p = 0; p < pills.size(); ++p) {
        const float px = x + 14.0f + static_cast<float>(p % 3) * (pillW + 8.0f);
        const float py = y + 76.0f + static_cast<float>(p / 3) * 28.0f;
        const bool act = pills[p].active;
        add2DRect(px, py, pillW, 22.0f, act ? glm::vec4(0.08f, 0.28f, 0.16f, 0.95f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.85f));
        add2DRectOutline(px, py, pillW, 22.0f, act ? 1.5f : 1.0f, act ? cGreen : cDim);
        add2DTextCentered(pills[p].name, px + pillW * 0.5f, py + 4.0f, 0.54f, act ? cGreen : cDim);
    }

    add2DLine(x + 12.0f, y + 138.0f, x + w - 12.0f, y + 138.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    add2DText("TARGET BUGS  ([F7] SEL  [-/+] ADJUST)", x + 14.0f, y + 146.0f, 0.52f, cCyan);

    struct BugRow { ApBugSelect id; const char* lbl; std::string val; };
    const int hdgI = ((static_cast<int>(std::round(ap.targetHeadingDeg)) % 360) + 360) % 360;
    char vH[24], vA[24], vV[24], vS[24];
    std::snprintf(vH, sizeof(vH), "%03d DEG", hdgI);
    std::snprintf(vA, sizeof(vA), "%.0f FT", ap.targetAltitudeFt);
    std::snprintf(vV, sizeof(vV), "%+.0f FPM", ap.targetVsFpm);
    std::snprintf(vS, sizeof(vS), "%.0f KTS", ap.targetSpeedKts);
    const std::array<BugRow, 4> rows{{
        { ApBugSelect::Heading,       "HEADING BUG",   vH },
        { ApBugSelect::Altitude,      "ALTITUDE BUG",  vA },
        { ApBugSelect::VerticalSpeed, "VERT SPD BUG",  vV },
        { ApBugSelect::Speed,         "AIRSPEED BUG",  vS }
    }};
    for (size_t r = 0; r < rows.size(); ++r) {
        const float ry = y + 168.0f + static_cast<float>(r) * 28.0f;
        const bool sel = (ap.selectedBug == rows[r].id);
        add2DRect(x + 14.0f, ry, w - 28.0f, 22.0f, sel ? glm::vec4(0.08f, 0.24f, 0.34f, 0.90f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.70f));
        add2DRectOutline(x + 14.0f, ry, w - 28.0f, 22.0f, sel ? 1.5f : 1.0f, sel ? cCyan : glm::vec4(0.20f, 0.32f, 0.40f, 0.65f));
        add2DText(sel ? "> " : "  ", x + 18.0f, ry + 4.0f, 0.54f, cCyan);
        add2DText(rows[r].lbl, x + 36.0f, ry + 4.0f, 0.54f, sel ? cCyan : cGreen);
        add2DText(rows[r].val, x + w - 118.0f, ry + 4.0f, 0.56f, sel ? cCyan : cGreen);
    }

    add2DLine(x + 12.0f, y + 280.0f, x + w - 12.0f, y + 280.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    const IlsTelemetry& ils = tel.ilsTel;
    std::snprintf(buf, sizeof(buf), "ILS %s RW%s  CRS:%03.0f  [%s]",
                  ils.airportCode.c_str(), ils.runwayDesignator.c_str(), ils.courseDeg,
                  IlsSystem::getPresetLabel(ils.selectedPreset));
    add2DText(buf, x + 14.0f, y + 286.0f, 0.50f, cCyan);

    const glm::vec4 ilsCol = ils.signalLostWarning
        ? cRed
        : ((ils.locCaptured && ils.gsCaptured) ? cGreen : (ils.hasSignal ? glm::vec4(0.96f, 0.40f, 0.92f, 1.0f) : cDim));
    std::snprintf(buf, sizeof(buf), "STAT: %s   THR: %.0f M",
                  ils.statusLabel.c_str(), std::max(0.0f, ils.distToThresholdM));
    add2DText(buf, x + 14.0f, y + 305.0f, 0.50f, ilsCol);

    if (ils.hasSignal) {
        const char clSide = (ils.centerlineErrorM >= 0.0f) ? 'R' : 'L';
        const char gsSide = (ils.glideHeightErrorM >= 0.0f) ? '+' : '-';
        std::snprintf(buf, sizeof(buf), "LOC %c%.1fM (%+.1fD)  |  GS %c%.1fM (%+.1fD)",
                      clSide, std::abs(ils.centerlineErrorM), ils.locDevDots,
                      gsSide, std::abs(ils.glideHeightErrorM), ils.gsDevDots);
        add2DText(buf, x + 14.0f, y + 324.0f, 0.46f, cCyan);

        // Horizontal LOC indicator bar inside MFD
        const float barX = x + 16.0f, barW = w - 32.0f, barY = y + 344.0f;
        add2DRect(barX, barY, barW, 12.0f, glm::vec4(0.05f, 0.08f, 0.12f, 1.0f));
        add2DRectOutline(barX, barY, barW, 12.0f, 1.0f, cDim);
        const float midX = barX + barW * 0.5f;
        add2DLine(midX, barY, midX, barY + 12.0f, 1.5f, cDim);
        const float needleX = midX + std::clamp(ils.locDevDots / 2.5f, -1.0f, 1.0f) * (barW * 0.46f);
        add2DRect(needleX - 4.0f, barY + 1.0f, 8.0f, 10.0f, ils.locCaptured ? cGreen : glm::vec4(0.96f, 0.40f, 0.92f, 1.0f));
    } else {
        add2DText("[F11] CYCLE RUNWAY  |  [F3] ARM APR APPROACH", x + 14.0f, y + 328.0f, 0.46f, cDim);
    }
    add2DText("STICK INPUT OR CRITICAL DMG DISENGAGES AP", x + 14.0f, y + 366.0f, 0.44f, cDim);
}

void Cockpit::drawGpsMovingMapMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cMag(0.96f, 0.36f, 0.92f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);
    const glm::vec4 cBg(0.03f, 0.05f, 0.07f, 1.0f);

    // Map viewport strictly kept open over (660..1004, 42..294) so procedural raster shines through
    const float mx0 = 660.0f, my0 = 42.0f, mw = 344.0f, mh = 252.0f;
    const float mx1 = mx0 + mw, my1 = my0 + mh;
    add2DRect(x, y, w, my0 - y, cBg);                       // Top bezel/header slab
    add2DRect(x, my1, w, (y + h) - my1, cBg);               // Bottom telemetry card slab
    add2DRect(x, my0, mx0 - x, mh, cBg);                    // Left margin slab
    add2DRect(mx1, my0, (x + w) - mx1, mh, cBg);            // Right margin slab
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    // Top MFD Page Tabs
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "GPS", cCyan);
    char rngBuf[24];
    std::snprintf(rngBuf, sizeof(rngBuf), "%s %1.1fK", tel.gpsTel.trackUp ? "TRK" : "N-UP",
                  tel.gpsTel.mapRangeMeters * 0.001f);
    add2DText(rngBuf, x + w - 82.0f, y + 11.0f, 0.48f, cCyan);
    add2DRectOutline(mx0, my0, mw, mh, 1.5f, glm::vec4(0.24f, 0.64f, 0.80f, 0.95f));

    const float mapCx = mx0 + mw * 0.5f;
    const float mapCy = my0 + mh * 0.5f;
    const float halfMinPx = std::min(mw, mh) * 0.5f;
    const float rangeM = std::max(500.0f, tel.gpsTel.mapRangeMeters);
    const float hdgRad = tel.gpsTel.trackUp ? glm::radians(tel.headingDeg) : 0.0f;
    const float cosH = std::cos(hdgRad);
    const float sinH = std::sin(hdgRad);

    auto worldToMap = [&](double wx, double wz, bool& outInside) -> glm::vec2 {
        const float offE = static_cast<float>(wx - tel.aircraftWorldX);
        const float offN = static_cast<float>(tel.aircraftWorldZ - wz); // -Z is North
        // Rotate clockwise from world (East, North) into Track-Up/North-Up map frame
        const float screenRight = ( offE * cosH - offN * sinH) / rangeM;
        const float screenUp    = ( offE * sinH + offN * cosH) / rangeM;
        const float sx = mapCx + screenRight * (mw * 0.5f);
        const float sy = mapCy - screenUp * (mh * 0.5f);
        outInside = (sx >= mx0 + 8.0f && sx <= mx1 - 8.0f && sy >= my0 + 8.0f && sy <= my1 - 8.0f);
        return { sx, sy };
    };

    // Range rings & North marker
    add2DCircleOutline(mapCx, mapCy, halfMinPx * 0.50f, 1.0f, glm::vec4(0.45f, 0.88f, 1.0f, 0.35f), 28);
    add2DCircleOutline(mapCx, mapCy, halfMinPx * 0.96f, 1.2f, glm::vec4(0.45f, 0.88f, 1.0f, 0.45f), 32);
    {
        const float northUpAngleRad = -hdgRad;
        const glm::vec2 nDir{ std::sin(northUpAngleRad), -std::cos(northUpAngleRad) };
        const glm::vec2 nPt = glm::vec2(mapCx, mapCy) + nDir * (halfMinPx * 0.88f);
        add2DTextCentered("N", nPt.x, nPt.y - 6.0f, 0.52f, glm::vec4(1.0f, 0.48f, 0.24f, 0.95f));
    }

    // Map scale bar (bottom-left inside the map viewport; area and zoom stay unchanged)
    {
        const float pxPerNm = ((mw * 0.5f) / rangeM) * 1852.0f;
        const float candidates[4] = { 5.0f, 2.0f, 1.0f, 0.5f };
        const char* labels[4] = { "5 NM", "2 NM", "1 NM", "0.5 NM" };
        int pick = 3;
        for (int i = 0; i < 4; ++i) {
            if (candidates[i] * pxPerNm <= mw * 0.32f) { pick = i; break; }
        }
        const float barPx = candidates[pick] * pxPerNm;
        const float bx0 = mx0 + 14.0f;
        const float bx1 = bx0 + barPx;
        const float by = my1 - 18.0f;
        add2DRect(bx0 - 7.0f, by - 26.0f, barPx + 66.0f, 38.0f, glm::vec4(0.02f, 0.04f, 0.06f, 0.72f));
        const glm::vec4 cBar(0.86f, 0.95f, 1.0f, 0.95f);
        add2DLine(bx0, by, bx1, by, 2.2f, cBar);
        add2DLine(bx0, by - 5.0f, bx0, by + 5.0f, 2.0f, cBar);
        add2DLine(bx1, by - 5.0f, bx1, by + 5.0f, 2.0f, cBar);
        add2DText(labels[pick], bx1 + 8.0f, by - 11.0f, 0.44f, cBar);
    }

    // Flight Plan Magenta Route Legs & Waypoint Icons
    if (tel.gpsWaypoints && !tel.gpsWaypoints->empty()) {
        const auto& wps = *tel.gpsWaypoints;
        for (size_t i = 0; i + 1 < wps.size(); ++i) {
            bool inA = false, inB = false;
            const glm::vec2 pA = worldToMap(wps[i].worldX, wps[i].worldZ, inA);
            const glm::vec2 pB = worldToMap(wps[i + 1].worldX, wps[i + 1].worldZ, inB);
            // Clip coarse segment inside viewport before submitting line
            const bool activeLeg = tel.gpsTel.hasActiveWaypoint && (i + 1 == tel.gpsTel.activeIndex);
            const glm::vec2 cA = glm::clamp(pA, glm::vec2(mx0 + 2.0f, my0 + 2.0f), glm::vec2(mx1 - 2.0f, my1 - 2.0f));
            const glm::vec2 cB = glm::clamp(pB, glm::vec2(mx0 + 2.0f, my0 + 2.0f), glm::vec2(mx1 - 2.0f, my1 - 2.0f));
            if (glm::length(cB - cA) > 2.0f && (inA || inB)) {
                add2DLine(cA.x, cA.y, cB.x, cB.y, activeLeg ? 2.4f : 1.5f,
                          activeLeg ? cMag : glm::vec4(0.86f, 0.34f, 0.78f, 0.68f));
            }
        }
        // Direct-to course line from ownship to active waypoint
        if (tel.gpsTel.hasActiveWaypoint && tel.gpsTel.activeIndex < wps.size()) {
            const NavWaypoint& aw = wps[tel.gpsTel.activeIndex];
            bool inA = false;
            const glm::vec2 pAct = worldToMap(aw.worldX, aw.worldZ, inA);
            const glm::vec2 clampedAct = glm::clamp(pAct, glm::vec2(mx0 + 3.0f, my0 + 3.0f), glm::vec2(mx1 - 3.0f, my1 - 3.0f));
            add2DLine(mapCx, mapCy, clampedAct.x, clampedAct.y, 1.8f, cCyan);
        }

        for (size_t i = 0; i < wps.size(); ++i) {
            bool inside = false;
            const glm::vec2 sp = worldToMap(wps[i].worldX, wps[i].worldZ, inside);
            if (!inside) continue;
            const bool isAct = tel.gpsTel.hasActiveWaypoint && (i == tel.gpsTel.activeIndex);
            const glm::vec4 wc = isAct ? cCyan : ((wps[i].kind == WaypointKind::Airport || wps[i].kind == WaypointKind::Runway) ? cGreen : cMag);
            const float dR = isAct ? 6.0f : 4.5f;
            add2DTri({ sp.x, sp.y - dR }, { sp.x + dR, sp.y }, { sp.x, sp.y + dR }, wc);
            add2DTri({ sp.x, sp.y - dR }, { sp.x, sp.y + dR }, { sp.x - dR, sp.y }, wc);
            add2DText(wps[i].id, sp.x + 8.0f, sp.y - 6.0f, 0.44f, wc);
        }
    }

    // Center Ownship Aircraft Marker (pointing along track/heading)
    const float noseAngleRad = tel.gpsTel.trackUp ? 0.0f : glm::radians(tel.headingDeg);
    const glm::vec2 fDir{ std::sin(noseAngleRad), -std::cos(noseAngleRad) };
    const glm::vec2 rDir{ -fDir.y, fDir.x };
    const glm::vec2 acPt(mapCx, mapCy);
    add2DTri(acPt + fDir * 11.0f, acPt - fDir * 6.0f - rDir * 8.0f, acPt - fDir * 6.0f + rDir * 8.0f, cAmber);

    // Bottom Navigation Telemetry Readouts
    char buf[80];
    const int brgI = ((static_cast<int>(std::round(tel.gpsTel.bearingDeg)) % 360) + 360) % 360;
    const float xtkAbsNm = std::abs(tel.gpsTel.crossTrackErrorKm) / 1.852f;
    const char xtkSide = (tel.gpsTel.crossTrackErrorKm >= 0.0f) ? 'R' : 'L';
    std::snprintf(buf, sizeof(buf), "ACTV: %s  (%s)", tel.gpsTel.activeId.c_str(), tel.gpsTel.activeName.c_str());
    add2DText(buf, x + 14.0f, my1 + 6.0f, 0.56f, cCyan);

    std::snprintf(buf, sizeof(buf), "DIST %5.2f NM   BRG %03d   XTK %c%4.2f NM",
                  tel.gpsTel.distanceNm, brgI, xtkSide, xtkAbsNm);
    add2DText(buf, x + 14.0f, my1 + 26.0f, 0.52f, cGreen);

    std::snprintf(buf, sizeof(buf), "GS %3.0f KTS   ETE %02d:%02d   NEXT %s",
                  tel.gpsTel.groundSpeedKts,
                  tel.gpsTel.eteSeconds / 60, tel.gpsTel.eteSeconds % 60,
                  tel.gpsTel.nextId.c_str());
    add2DText(buf, x + 14.0f, my1 + 46.0f, 0.52f, cCyan);

    add2DText("[B] NXT WPT  [F5] TRK/N  [F10] ZOOM  [X] NAV", x + 14.0f, my1 + 68.0f, 0.46f, cDim);
    add2DText("[F9] ADD WPT AHEAD   [BKSP] REMOVE CUSTOM", x + 14.0f, my1 + 86.0f, 0.44f, cDim);
}

void Cockpit::drawExteriorLightsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.28f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "[CLICK]", cCyan);

    add2DText("EXTERIOR LIGHTS CONTROL PANEL", x + 14.0f, y + 39.0f, 0.58f, cCyan);

    struct LightRowSpec {
        const char* name;
        const char* detail;
        bool on;
        glm::vec4 onColor;
    };
    const bool taxiGearOk = tel.gearDeployProgress > 0.70f;
    const std::array<LightRowSpec, 6> rows{{
        { "LANDING LIGHTS  [/]",   "DUAL WING BEAM",                 tel.extLights.landingLights, glm::vec4(0.95f, 0.98f, 1.00f, 1.0f) },
        { "TAXI LIGHTS     [']",   taxiGearOk ? "NOSE GEAR BEAM" : "GEAR UP (STOWED)", tel.extLights.taxiLights, taxiGearOk ? cAmber : cRed },
        { "PARKING LIGHTS  [7]",   "STAND FLOOD (NO BRK)",           tel.extLights.parkingLights, cCyan },
        { "NAVIGATION      [~]",   "L:RED  R:GRN  T:WHT",            tel.extLights.navLights,     cGreen },
        { "STROBE LIGHTS   [HM]",  "WINGTIP/TAIL FLASH",             tel.extLights.strobeLights,  glm::vec4(0.95f, 0.98f, 1.00f, 1.0f) },
        { "BEACON          [END]", "UPPER/LOWER RED SWEEP",          tel.extLights.beaconLight,   cRed }
    }};

    for (size_t r = 0; r < rows.size(); ++r) {
        const float ry = y + 60.0f + static_cast<float>(r) * 42.0f;
        const bool isOn = rows[r].on;
        add2DRect(x + 14.0f, ry, w - 28.0f, 34.0f, isOn ? glm::vec4(0.06f, 0.16f, 0.20f, 0.95f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.85f));
        add2DRectOutline(x + 14.0f, ry, w - 28.0f, 34.0f, isOn ? 1.5f : 1.0f, isOn ? rows[r].onColor : cDim);
        add2DText(rows[r].name, x + 22.0f, ry + 4.0f, 0.56f, isOn ? cCyan : cDim);
        add2DText(rows[r].detail, x + 22.0f, ry + 19.0f, 0.44f, isOn ? rows[r].onColor : cDim);

        const float pillX = x + w - 92.0f;
        add2DRect(pillX, ry + 5.0f, 68.0f, 24.0f, isOn ? glm::vec4(0.08f, 0.30f, 0.18f, 0.95f) : glm::vec4(0.10f, 0.12f, 0.15f, 0.95f));
        add2DRectOutline(pillX, ry + 5.0f, 68.0f, 24.0f, 1.4f, isOn ? rows[r].onColor : cDim);
        add2DTextCentered(isOn ? "ON" : "OFF", pillX + 34.0f, ry + 9.0f, 0.60f, isOn ? rows[r].onColor : cDim);
    }

    // Separate Ground Brakes & Parking Brake Card (kept independent from Parking Lights!)
    add2DLine(x + 12.0f, y + 320.0f, x + w - 12.0f, y + 320.0f, 1.5f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    add2DText("GROUND BRAKES & PARKING BRAKE", x + 14.0f, y + 326.0f, 0.52f, cCyan);
    const float by = y + 346.0f;
    const glm::vec4 pbCol = tel.parkingBrake ? cAmber : cGreen;
    add2DRect(x + 14.0f, by, w - 28.0f, 40.0f, tel.parkingBrake ? glm::vec4(0.24f, 0.14f, 0.04f, 0.95f) : glm::vec4(0.05f, 0.10f, 0.13f, 0.90f));
    add2DRectOutline(x + 14.0f, by, w - 28.0f, 40.0f, 1.5f, pbCol);
    add2DText("PARKING BRAKE [\\]", x + 22.0f, by + 5.0f, 0.54f, pbCol);
    char brkBuf[48];
    std::snprintf(brkBuf, sizeof(brkBuf), "WHEEL BRK [SPC]: %3.0f%%  %s",
                  tel.brakePressure01 * 100.0f,
                  tel.groundStopped ? "[STOPPED]" : "");
    add2DText(brkBuf, x + 22.0f, by + 22.0f, 0.46f, cCyan);
    const float pbPillX = x + w - 106.0f;
    add2DRect(pbPillX, by + 7.0f, 82.0f, 26.0f, tel.parkingBrake ? glm::vec4(0.38f, 0.18f, 0.04f, 0.95f) : glm::vec4(0.06f, 0.18f, 0.12f, 0.95f));
    add2DRectOutline(pbPillX, by + 7.0f, 82.0f, 26.0f, 1.4f, pbCol);
    add2DTextCentered(tel.parkingBrake ? "ENGAGED" : "RELEASED", pbPillX + 41.0f, by + 12.0f, 0.48f, pbCol);
    add2DText("PARKING LIGHTS DO NOT ENGAGE PARKING BRAKE", x + 14.0f, y + 394.0f, 0.44f, cDim);
}

void Cockpit::drawMasterAnnunciators(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, float timeSec) {
    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.04f, 0.05f, 1.0f));
    add2DRectOutline(x, y, w, h, 1.5f, glm::vec4(0.22f, 0.28f, 0.34f, 1.0f));

    struct TileSpec {
        const char* label;
        bool active;
        bool criticalRed;
        bool pulse;
    };
    const bool fuelTile = warn.lowFuel || tel.fuelEmpty;
    const bool engTile  = warn.engineOut || warn.engineDamage;
    const bool gpwsActive = (tel.gpwsAlert != GpwsWarningType::None);
    const char* gpwsTileLabel = gpwsActive ? getGpwsShortLabel(tel.gpwsAlert) : "LOW ALT";
    const bool gpwsTileRed = gpwsActive ? isGpwsCriticalRed(tel.gpwsAlert) : false;
    const std::array<TileSpec, 8> tiles{{
        { "STALL",       warn.stall,          true,  true  },
        { "OVERSPD",     warn.overspeed,      true,  true  },
        { fuelTile ? "LOW FUEL" : "LOW PWR", fuelTile || warn.lowEnginePower, tel.fuelEmpty, fuelTile },
        { warn.engineOut ? "ENG FAIL" : "ENG DMG", engTile, warn.engineOut || (tel.engineStatus >= EngineStatus::Critical), true },
        { "GEAR UP",     warn.gearUp || (tel.gpwsAlert == GpwsWarningType::TooLowGear), true, true },
        { "FLAP VFE",    warn.flapOverspeed,  false, true  },
        { "HI SINK",     warn.highSinkRate || (tel.gpwsAlert == GpwsWarningType::SinkRate), true, true },
        { gpwsTileLabel, warn.lowAltitude || gpwsActive, gpwsTileRed, true }
    }};

    const bool blinkOn = (std::sin(timeSec * 8.0f) > -0.35f);
    constexpr float kPad = 4.0f;
    const float tileW = (w - 5.0f * kPad) * 0.25f;
    const float tileH = (h - 3.0f * kPad) * 0.50f;

    for (size_t idx = 0; idx < tiles.size(); ++idx) {
        const int col = static_cast<int>(idx % 4);
        const int row = static_cast<int>(idx / 4);
        const float tx = x + kPad + static_cast<float>(col) * (tileW + kPad);
        const float ty = y + kPad + static_cast<float>(row) * (tileH + kPad);
        const TileSpec& t = tiles[idx];

        const bool lit = t.active && (!t.pulse || blinkOn);
        const glm::vec4 bgCol = lit
            ? (t.criticalRed ? glm::vec4(0.86f, 0.14f, 0.12f, 1.0f) : glm::vec4(0.92f, 0.62f, 0.10f, 1.0f))
            : (t.active ? glm::vec4(0.26f, 0.08f, 0.08f, 1.0f) : glm::vec4(0.08f, 0.10f, 0.13f, 1.0f));
        const glm::vec4 borderCol = t.active
            ? (t.criticalRed ? glm::vec4(1.0f, 0.35f, 0.30f, 1.0f) : glm::vec4(1.0f, 0.80f, 0.26f, 1.0f))
            : glm::vec4(0.22f, 0.26f, 0.32f, 1.0f);
        const glm::vec4 txtCol = lit
            ? (t.criticalRed ? glm::vec4(1.0f, 0.98f, 0.96f, 1.0f) : glm::vec4(0.05f, 0.05f, 0.05f, 1.0f))
            : glm::vec4(0.32f, 0.38f, 0.44f, 0.90f);

        add2DRect(tx, ty, tileW, tileH, bgCol);
        add2DRectOutline(tx, ty, tileW, tileH, 1.4f, borderCol);
        add2DTextCentered(t.label, tx + tileW * 0.5f, ty + tileH * 0.25f, 0.68f, txtCol);
    }
}


// ----------------------------------------------------------------------------
// Glass-cockpit display suites (Boeing 737, Airbus A320neo, F-16C)
// ----------------------------------------------------------------------------

void Cockpit::drawGlassPFD(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, bool airbus) {
    const glm::vec4 accent = airbus ? glm::vec4(0.20f, 0.82f, 0.96f, 1.0f) : glm::vec4(0.35f, 0.78f, 1.0f, 1.0f);
    add2DRect(x, y, w, h, glm::vec4(0.012f, 0.018f, 0.026f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, accent);

    const float iasKts = tel.speedMps * 1.94384f;
    const float altFt = tel.altitudeM * 3.28084f;
    char buf[48];
    const float tapeY0 = y + h * 0.17f;
    const float tapeY1 = y + h * 0.83f;
    const float tapeMid = (tapeY0 + tapeY1) * 0.5f;

    // Speed tape (left column)
    const float spX = x + 8.0f, spW = w * 0.21f;
    add2DRect(spX, tapeY0, spW, tapeY1 - tapeY0, glm::vec4(0.035f, 0.045f, 0.06f, 1.0f));
    add2DRectOutline(spX, tapeY0, spW, tapeY1 - tapeY0, 1.0f, glm::vec4(0.26f, 0.34f, 0.42f, 1.0f));
    add2DRect(spX, tapeY0, spW, 18.0f, glm::vec4(0.06f, 0.10f, 0.14f, 1.0f));
    add2DText("IAS KT", spX + 4.0f, tapeY0 + 2.0f, 0.38f, accent);
    for (int i = -5; i <= 5; ++i) {
        const float k = std::round(iasKts / 20.0f) * 20.0f + static_cast<float>(i) * 20.0f;
        if (k < 0.0f) continue;
        const float ty = tapeMid - (k - iasKts) * 1.9f;
        if (ty < tapeY0 + 22.0f || ty > tapeY1 - 6.0f) continue;
        add2DText(std::to_string(static_cast<int>(k)), spX + 5.0f, ty - 8.0f, 0.44f, glm::vec4(0.72f, 0.86f, 0.96f, 0.95f));
    }
    add2DRect(spX + spW - 2.0f, tapeMid - 13.0f, spW + 2.0f, 26.0f, glm::vec4(0.05f, 0.08f, 0.11f, 0.92f));
    add2DRectOutline(spX + spW - 2.0f, tapeMid - 13.0f, spW + 2.0f, 26.0f, 1.5f, accent);
    std::snprintf(buf, sizeof(buf), "%03d", static_cast<int>(std::lround(iasKts)));
    add2DText(buf, spX + spW + 3.0f, tapeMid - 9.0f, 0.70f, glm::vec4(1.0f));

    // Attitude indicator (centre)
    const float side = w * 0.50f;
    const float ax = x + w * 0.5f - side * 0.5f;
    const float ay = y + h * 0.5f - side * 0.5f;
    const float pitchPx = glm::clamp(tel.pitchDeg, -30.0f, 30.0f) / 30.0f * (side * 0.36f);
    const float rollPx = glm::clamp(tel.rollDeg, -60.0f, 60.0f) / 60.0f * (side * 0.16f);
    const float horY = ay + side * 0.5f + pitchPx;
    const glm::vec4 sky = airbus ? glm::vec4(0.04f, 0.22f, 0.46f, 1.0f) : glm::vec4(0.05f, 0.28f, 0.55f, 1.0f);
    const glm::vec4 gnd(0.34f, 0.20f, 0.07f, 1.0f);
    const float skyBot = glm::clamp(horY, ay, ay + side);
    add2DRect(ax, ay, side, skyBot - ay, sky);
    add2DRect(ax, skyBot, side, (ay + side) - skyBot, gnd);
    add2DLine(ax, glm::clamp(horY, ay + 2.0f, ay + side - 2.0f),
              ax + side, glm::clamp(horY + rollPx, ay + 2.0f, ay + side - 2.0f), 2.0f, glm::vec4(1.0f));
    for (int deg = -20; deg <= 20; deg += 10) {
        if (deg == 0) continue;
        const float ly = ay + side * 0.5f - (static_cast<float>(deg) - tel.pitchDeg) / 30.0f * (side * 0.36f);
        if (ly <= ay + 14.0f || ly >= ay + side - 14.0f) continue;
        const float tw = (deg % 20 == 0) ? side * 0.16f : side * 0.09f;
        add2DLine(ax + side * 0.5f - tw, ly, ax + side * 0.5f + tw, ly, 1.4f, glm::vec4(0.95f, 0.97f, 1.0f, 0.9f));
    }
    const float cx = ax + side * 0.5f, cy = ay + side * 0.5f;
    const glm::vec4 refCol = (warn.stall || warn.overspeed) ? glm::vec4(1.0f, 0.30f, 0.22f, 1.0f) : glm::vec4(1.0f, 0.85f, 0.15f, 1.0f);
    add2DLine(cx - side * 0.22f, cy, cx - side * 0.07f, cy, 2.6f, refCol);
    add2DLine(cx + side * 0.07f, cy, cx + side * 0.22f, cy, 2.6f, refCol);
    add2DCircle(cx, cy, 3.0f, refCol, 12);
    add2DRectOutline(ax, ay, side, side, 1.5f, accent);
    add2DArc(cx, ay + side * 0.10f, side * 0.56f, -60.0f, 60.0f, 2.0f, glm::vec4(0.85f, 0.9f, 0.95f, 0.7f), 18);

    // Altitude tape (right column)
    const float alX = x + w - 8.0f - w * 0.21f, alW = w * 0.21f;
    add2DRect(alX, tapeY0, alW, tapeY1 - tapeY0, glm::vec4(0.035f, 0.045f, 0.06f, 1.0f));
    add2DRectOutline(alX, tapeY0, alW, tapeY1 - tapeY0, 1.0f, glm::vec4(0.26f, 0.34f, 0.42f, 1.0f));
    add2DRect(alX, tapeY0, alW, 18.0f, glm::vec4(0.06f, 0.10f, 0.14f, 1.0f));
    add2DText("ALT FT", alX + 4.0f, tapeY0 + 2.0f, 0.38f, accent);
    for (int i = -5; i <= 5; ++i) {
        const float ft = std::round(altFt / 500.0f) * 500.0f + static_cast<float>(i) * 500.0f;
        if (ft < 0.0f) continue;
        const float ty = tapeMid - (ft - altFt) * 0.09f;
        if (ty < tapeY0 + 22.0f || ty > tapeY1 - 6.0f) continue;
        std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(ft));
        add2DText(buf, alX + 4.0f, ty - 8.0f, 0.40f, glm::vec4(0.72f, 0.86f, 0.96f, 0.95f));
    }
    add2DRect(alX - 3.0f, tapeMid - 13.0f, alW + 3.0f, 26.0f, glm::vec4(0.05f, 0.08f, 0.11f, 0.92f));
    add2DRectOutline(alX - 3.0f, tapeMid - 13.0f, alW + 3.0f, 26.0f, 1.5f, accent);
    std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(std::lround(altFt)));
    add2DText(buf, alX + 2.0f, tapeMid - 9.0f, 0.64f, glm::vec4(1.0f));

    // Heading strip (bottom) and model tag (top)
    const float hdgY = y + h * 0.86f;
    add2DRect(x + 10.0f, hdgY, w - 20.0f, h * 0.11f, glm::vec4(0.035f, 0.045f, 0.06f, 1.0f));
    add2DRectOutline(x + 10.0f, hdgY, w - 20.0f, h * 0.11f, 1.0f, glm::vec4(0.26f, 0.34f, 0.42f, 1.0f));
    const int hdgI = ((static_cast<int>(std::lround(tel.headingDeg)) % 360) + 360) % 360;
    std::snprintf(buf, sizeof(buf), "HDG %03d", hdgI);
    add2DTextCentered(buf, x + w * 0.5f, hdgY + 9.0f, 0.56f, glm::vec4(1.0f));
    add2DText(airbus ? "PFD   A320NEO" : "PFD   B737-800", x + 10.0f, y + 10.0f, 0.42f, accent);
}

void Cockpit::drawGlassND(float x, float y, float w, float h, const CockpitTelemetry& tel, bool airbus) {
    const glm::vec4 accent = airbus ? glm::vec4(0.20f, 0.82f, 0.96f, 1.0f) : glm::vec4(0.35f, 0.78f, 1.0f, 1.0f);
    const glm::vec4 cMag(0.96f, 0.36f, 0.92f, 1.0f);
    add2DRect(x, y, w, h, glm::vec4(0.012f, 0.018f, 0.026f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, accent);
    const float cx = x + w * 0.5f, cy = y + h * 0.56f;
    const float r = std::min(w, h) * 0.36f;
    add2DCircleOutline(cx, cy, r, 1.8f, glm::vec4(0.55f, 0.70f, 0.82f, 0.9f), 36);
    add2DCircleOutline(cx, cy, r * 0.55f, 1.0f, glm::vec4(0.35f, 0.48f, 0.58f, 0.7f), 28);
    for (int d = 0; d < 360; d += 30) {
        const float a = glm::radians(static_cast<float>(d) - tel.headingDeg);
        const glm::vec2 dir{ std::sin(a), -std::cos(a) };
        const int label = (d == 0) ? 36 : (d / 10);
        add2DTextCentered(std::to_string(label), cx + dir.x * (r + 10.0f), cy + dir.y * (r + 6.0f) - 7.0f, 0.40f, glm::vec4(0.85f, 0.92f, 0.98f, 0.95f));
        add2DLine(cx + dir.x * (r - 6.0f), cy + dir.y * (r - 6.0f), cx + dir.x * r, cy + dir.y * r, 1.4f, glm::vec4(0.85f, 0.92f, 0.98f, 0.9f));
    }
    add2DTri({ cx, cy - r * 0.20f }, { cx - 7.0f, cy + 8.0f }, { cx + 7.0f, cy + 8.0f }, glm::vec4(1.0f, 0.9f, 0.25f, 1.0f));
    add2DLine(cx, cy - r * 0.20f, cx, cy + r * 0.75f, 1.4f, glm::vec4(1.0f, 0.9f, 0.25f, 0.8f));
    char buf[64];
    if (tel.gpsTel.hasActiveWaypoint) {
        const float brg = glm::radians(tel.gpsTel.bearingDeg - tel.headingDeg);
        const glm::vec2 wp{ std::sin(brg) * r * 0.62f, -std::cos(brg) * r * 0.62f };
        add2DTri({ cx + wp.x, cy + wp.y - 6.0f }, { cx + wp.x + 6.0f, cy + wp.y }, { cx + wp.x, cy + wp.y + 6.0f }, cMag);
        add2DTri({ cx + wp.x, cy + wp.y - 6.0f }, { cx + wp.x, cy + wp.y + 6.0f }, { cx + wp.x - 6.0f, cy + wp.y }, cMag);
        add2DLine(cx, cy + 4.0f, cx + wp.x, cy + wp.y, 1.8f, cMag);
        add2DText(tel.gpsTel.activeId, cx + wp.x + 9.0f, cy + wp.y - 8.0f, 0.46f, cMag);
        std::snprintf(buf, sizeof(buf), "%s  %.1fNM", tel.gpsTel.activeId.c_str(), tel.gpsTel.distanceNm);
        add2DText(buf, x + 10.0f, y + 10.0f, 0.42f, cMag);
    } else {
        add2DText("NO ACTIVE WPT", x + 10.0f, y + 10.0f, 0.42f, glm::vec4(0.7f, 0.78f, 0.86f, 0.9f));
    }
    const int hdgI = ((static_cast<int>(std::lround(tel.headingDeg)) % 360) + 360) % 360;
    std::snprintf(buf, sizeof(buf), "HDG %03d  GS %3.0f", hdgI, tel.speedMps * 1.94384f);
    add2DTextCentered(buf, cx, y + h - 28.0f, 0.48f, glm::vec4(1.0f));
    add2DText(airbus ? "ND  A320NEO" : "ND  B737-800", x + w - 118.0f, y + 10.0f, 0.38f, accent);
}

void Cockpit::drawGlassEICAS(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, bool airbus, bool lowerPage) {
    const glm::vec4 accent = airbus ? glm::vec4(0.20f, 0.82f, 0.96f, 1.0f) : glm::vec4(0.35f, 0.78f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.28f, 0.24f, 1.0f);
    add2DRect(x, y, w, h, glm::vec4(0.012f, 0.018f, 0.026f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, accent);
    char buf[64];
    const int engCount = (tel.engineCount == 1) ? 1 : 2;
    const bool showSystems = airbus && lowerPage;
    add2DText(showSystems ? "ECAM SYS" : (airbus ? "ECAM E/WD" : "EICAS"), x + 10.0f, y + 8.0f, 0.46f, accent);

    if (!airbus && lowerPage) {
        // 737 lower DU: EICAS status / systems summary page
        add2DText("EICAS  STATUS / SYS", x + 10.0f, y + 30.0f, 0.42f, accent);
        float ly = y + 54.0f;
        const auto line = [&](const std::string& s, const glm::vec4& c) {
            add2DText(s, x + 12.0f, ly, 0.40f, c);
            ly += 20.0f;
        };
        for (int e = 0; e < engCount && ly < y + h - 30.0f; ++e) {
            const EngineLifecycleState st = tel.engineStates[static_cast<size_t>(e)];
            const char* stTxt = (st == EngineLifecycleState::Running) ? "RUN" : (st == EngineLifecycleState::Starting) ? "START" :
                                (st == EngineLifecycleState::Failed) ? "FAIL" : (st == EngineLifecycleState::Shutdown) ? "SHUT" : "OFF";
            std::snprintf(buf, sizeof(buf), "ENG %d  %-5s  N1 %3.0f%%  EGT %4.0fC", e + 1, stTxt,
                          tel.engineSpool[static_cast<size_t>(e)] * 100.0f, tel.engineEgtC[static_cast<size_t>(e)]);
            line(buf, st == EngineLifecycleState::Failed ? cRed : cGreen);
        }
        std::snprintf(buf, sizeof(buf), "FUEL %5.0f KG  FF %5.0f KG/H", tel.fuelKg, tel.fuelFlowKgPerHr);
        line(buf, (tel.lowFuelWarning || tel.fuelEmpty) ? cRed : glm::vec4(0.9f, 0.95f, 1.0f, 1.0f));
        std::snprintf(buf, sizeof(buf), "FLAPS %d (%2.0f)  SPOILER %2.0f  SB %s", tel.flapNotch, tel.flapAngleDeg,
                      tel.spoilerDeg, tel.speedBrakeArmed ? "ARM" : "DN");
        line(buf, cAmber);
        const char* gearTxt = (tel.gearDeployState == GearDeploymentState::Down) ? "DOWN" :
                              (tel.gearDeployState == GearDeploymentState::Up) ? "UP" : "TRANSIT";
        std::snprintf(buf, sizeof(buf), "GEAR %-7s  BRK %3.0f%%  PB %s", gearTxt, tel.brakePressure01 * 100.0f, tel.parkingBrake ? "SET" : "REL");
        line(buf, glm::vec4(0.72f, 0.84f, 0.94f, 1.0f));
        if (ly < y + h - 26.0f) {
            std::snprintf(buf, sizeof(buf), "AP %s  HDG %03.0f  ALT %5.0f  VS %+.0f", tel.apState.master ? "ON" : "OFF",
                          tel.apState.targetHeadingDeg, tel.apState.targetAltitudeFt, tel.apState.targetVsFpm);
            add2DText(buf, x + 12.0f, ly, 0.34f, glm::vec4(0.72f, 0.84f, 0.94f, 1.0f));
        }
        if (warn.anyMasterWarning() || warn.engineOut || warn.lowFuel) {
            const char* wtxt = warn.stall ? "STALL" : (warn.overspeed ? "OVERSPEED" : (warn.engineOut ? "ENGINE OUT" :
                               (warn.gearUp ? "GEAR" : (warn.lowFuel ? "LOW FUEL" : "WARNING"))));
            add2DRect(x + 8.0f, y + h - 24.0f, w - 16.0f, 18.0f, glm::vec4(0.55f, 0.10f, 0.08f, 0.95f));
            add2DTextCentered(wtxt, x + w * 0.5f, y + h - 22.0f, 0.42f, glm::vec4(1.0f, 0.95f, 0.9f, 1.0f));
        }
        return;
    }

    const float bottomBlockH = (h > 250.0f) ? 112.0f : 66.0f;
    const float fy = y + h - bottomBlockH;
    if (!showSystems) {
        const float colW = (w - 20.0f) / static_cast<float>(engCount);
        const float colTop = y + 32.0f;
        const float colH = std::max(30.0f, (fy - 6.0f) - colTop);
        for (int e = 0; e < engCount; ++e) {
            const float ex = x + 10.0f + colW * static_cast<float>(e);
            add2DRect(ex + 4.0f, colTop, colW - 8.0f, colH, glm::vec4(0.030f, 0.040f, 0.055f, 1.0f));
            add2DRectOutline(ex + 4.0f, colTop, colW - 8.0f, colH, 1.2f, accent);
            std::snprintf(buf, sizeof(buf), "ENG %d", e + 1);
            add2DTextCentered(buf, ex + colW * 0.5f, colTop + 4.0f, 0.48f, glm::vec4(1.0f));
            const float spool = tel.engineSpool[static_cast<size_t>(e)];
            const EngineLifecycleState st = tel.engineStates[static_cast<size_t>(e)];
            const float barX = ex + 13.0f, barW = colW - 26.0f, barY = colTop + 30.0f;
            const float barH = glm::clamp(colH * 0.30f, 18.0f, 62.0f);
            add2DRect(barX, barY, barW, barH, glm::vec4(0.06f, 0.08f, 0.10f, 1.0f));
            const float fill = glm::clamp(spool, 0.0f, 1.0f) * (barH - 4.0f);
            add2DRect(barX + 2.0f, barY + barH - 2.0f - fill, barW - 4.0f, fill, st == EngineLifecycleState::Failed ? cRed : cGreen);
            add2DRectOutline(barX, barY, barW, barH, 1.0f, glm::vec4(0.4f, 0.5f, 0.6f, 1.0f));
            std::snprintf(buf, sizeof(buf), "N1 %3.0f%%", spool * 100.0f);
            add2DTextCentered(buf, ex + colW * 0.5f, barY + barH + 4.0f, 0.46f, glm::vec4(1.0f));
            if (colH > 110.0f) {
                std::snprintf(buf, sizeof(buf), "EGT %4.0fC", tel.engineEgtC[static_cast<size_t>(e)]);
                add2DTextCentered(buf, ex + colW * 0.5f, barY + barH + 22.0f, 0.40f, cAmber);
            }
            if (colH > 140.0f) {
                const char* stTxt = (st == EngineLifecycleState::Running) ? "RUN" :
                                    (st == EngineLifecycleState::Starting) ? "START" :
                                    (st == EngineLifecycleState::Failed) ? "FAIL" :
                                    (st == EngineLifecycleState::Shutdown) ? "SHUT" : "OFF";
                add2DTextCentered(stTxt, ex + colW * 0.5f, barY + barH + 40.0f, 0.40f,
                                 st == EngineLifecycleState::Failed ? cRed : (st == EngineLifecycleState::Running ? cGreen : cAmber));
            }
        }
    }
    // Fuel & aircraft status block
    std::snprintf(buf, sizeof(buf), "FUEL %5.0f / %5.0f KG  %3.0f%%", tel.fuelKg, tel.maxFuelKg, tel.fuelPercent);
    add2DText(buf, x + 10.0f, fy, 0.42f, (tel.lowFuelWarning || tel.fuelEmpty) ? cRed : glm::vec4(0.9f, 0.95f, 1.0f, 1.0f));
    add2DRect(x + 10.0f, fy + 19.0f, w - 20.0f, 9.0f, glm::vec4(0.06f, 0.08f, 0.10f, 1.0f));
    const float fFill = glm::clamp(tel.fuelPercent / 100.0f, 0.0f, 1.0f);
    add2DRect(x + 11.0f, fy + 20.0f, (w - 22.0f) * fFill, 7.0f, (tel.lowFuelWarning || tel.fuelEmpty) ? cRed : cGreen);
    if (h > 250.0f) {
        std::snprintf(buf, sizeof(buf), "FF %6.0f KG/H   THR %3.0f%%", tel.fuelFlowKgPerHr, tel.throttle * 100.0f);
        add2DText(buf, x + 10.0f, fy + 32.0f, 0.40f, glm::vec4(0.72f, 0.84f, 0.94f, 1.0f));
        const char* gearTxt = (tel.gearDeployState == GearDeploymentState::Down) ? "GEAR DOWN" :
                              (tel.gearDeployState == GearDeploymentState::Up) ? "GEAR UP" : "GEAR TRANSIT";
        std::snprintf(buf, sizeof(buf), "FLAPS %d (%2.0f)   %s", tel.flapNotch, tel.flapAngleDeg, gearTxt);
        add2DText(buf, x + 10.0f, fy + 49.0f, 0.40f, glm::vec4(0.72f, 0.84f, 0.94f, 1.0f));
        if (showSystems || airbus) {
            std::snprintf(buf, sizeof(buf), "AP %s  BRK %3.0f%%  PB %s", tel.apState.master ? "ON" : "OFF",
                          tel.brakePressure01 * 100.0f, tel.parkingBrake ? "SET" : "REL");
            add2DText(buf, x + 10.0f, fy + 66.0f, 0.38f, glm::vec4(0.72f, 0.84f, 0.94f, 1.0f));
        }
    }
    if (warn.anyMasterWarning() || warn.engineOut || warn.lowFuel) {
        const char* wtxt = warn.stall ? "STALL" : (warn.overspeed ? "OVERSPEED" : (warn.engineOut ? "ENGINE OUT" :
                           (warn.gearUp ? "GEAR" : (warn.lowFuel ? "LOW FUEL" : "WARNING"))));
        add2DRect(x + 8.0f, y + h - 24.0f, w - 16.0f, 18.0f, glm::vec4(0.55f, 0.10f, 0.08f, 0.95f));
        add2DTextCentered(wtxt, x + w * 0.5f, y + h - 22.0f, 0.42f, glm::vec4(1.0f, 0.95f, 0.9f, 1.0f));
    }
}

void Cockpit::drawBoeingStandby(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    // 737 NG standby flight instruments: compact airspeed / attitude / altimeter cluster
    add2DRect(x, y, w, h, glm::vec4(0.02f, 0.024f, 0.03f, 1.0f));
    const float r = 36.0f;
    const float cy = y + h * 0.50f;
    drawAirspeedIndicator(x + w * 0.19f, cy, r, tel, warn);
    drawArtificialHorizon(x + w * 0.50f, cy, r, tel);
    drawAltimeter(x + w * 0.81f, cy, r, tel);
    add2DTextCentered("STANDBY INSTRUMENTS", x + w * 0.5f, y + h - 16.0f, 0.28f, glm::vec4(0.70f, 0.78f, 0.86f, 0.9f));
}

void Cockpit::drawBoeingMcp(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    // Boeing 737 Mode Control Panel strip: SPD / HDG / ALT / V/S windows + mode annunciators.
    // Reflecting the simulator autopilot state (selected bugs, AP/FD/NAV/APR/ALT/VS modes).
    const glm::vec4 accent(0.35f, 0.78f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.24f, 0.95f, 0.48f, 1.0f);
    const glm::vec4 cOff(0.22f, 0.25f, 0.29f, 1.0f);
    const glm::vec4 cLit(0.86f, 0.95f, 1.0f, 1.0f);
    add2DRect(x, y, w, h, glm::vec4(0.030f, 0.034f, 0.042f, 1.0f));
    add2DRectOutline(x + 1.0f, y + 1.0f, w - 2.0f, h - 2.0f, 1.5f, glm::vec4(0.20f, 0.24f, 0.29f, 1.0f));
    const AutopilotState& ap = tel.apState;
    const float boxY = y + 5.0f, boxH = 52.0f, boxW = (w - 5.0f * 8.0f) / 4.0f;
    char b0[24], b1[24], b2[24], b3[24];
    std::snprintf(b0, sizeof(b0), "%3.0f", ap.targetSpeedKts);
    std::snprintf(b1, sizeof(b1), "%03.0f", ap.targetHeadingDeg);
    std::snprintf(b2, sizeof(b2), "%5.0f", ap.targetAltitudeFt);
    std::snprintf(b3, sizeof(b3), "%+.0f", ap.targetVsFpm);
    static const char* kLabels[4] = { "SPD", "HDG", "ALT FT", "V/S FPM" };
    const char* vals[4] = { b0, b1, b2, b3 };
    const bool act[4] = { ap.speedHold, ap.master && ap.lateral == ApLateralMode::HeadingHold,
                          ap.master && ap.vertical == ApVerticalMode::AltitudeHold,
                          ap.master && ap.vertical == ApVerticalMode::VerticalSpeed };
    for (int b = 0; b < 4; ++b) {
        const float bx = x + 8.0f + static_cast<float>(b) * (boxW + 8.0f);
        add2DRect(bx, boxY, boxW, boxH, glm::vec4(0.055f, 0.062f, 0.075f, 1.0f));
        add2DRectOutline(bx, boxY, boxW, boxH, 1.0f, act[b] ? cGreen : accent);
        add2DText(kLabels[b], bx + 8.0f, boxY + 4.0f, 0.34f, glm::vec4(0.72f, 0.80f, 0.90f, 1.0f));
        add2DTextCentered(vals[b], bx + boxW * 0.5f, boxY + 18.0f, 0.92f, act[b] ? cLit : glm::vec4(0.72f, 0.82f, 0.92f, 1.0f));
    }
    struct Mode { const char* name; bool on; };
    const Mode modes[8] = {
        { "FD", true },
        { "A/P", ap.master },
        { "LNAV", ap.master && ap.lateral == ApLateralMode::NavGps },
        { "HDG SEL", ap.master && ap.lateral == ApLateralMode::HeadingHold },
        { "APP", ap.master && ap.lateral == ApLateralMode::ApproachIls },
        { "V/S", ap.master && ap.vertical == ApVerticalMode::VerticalSpeed },
        { "ALT HLD", ap.master && ap.vertical == ApVerticalMode::AltitudeHold },
        { "SPD", ap.speedHold }
    };
    const float rowY = y + 64.0f, rowH = 24.0f;
    const float cellW = (w - 16.0f) / 8.0f;
    for (int m = 0; m < 8; ++m) {
        const float mx = x + 8.0f + static_cast<float>(m) * cellW;
        add2DRect(mx + 2.0f, rowY, cellW - 4.0f, rowH, modes[m].on ? glm::vec4(0.05f, 0.22f, 0.12f, 1.0f) : glm::vec4(0.045f, 0.05f, 0.06f, 1.0f));
        add2DRectOutline(mx + 2.0f, rowY, cellW - 4.0f, rowH, 1.0f, modes[m].on ? cGreen : cOff);
        add2DTextCentered(modes[m].name, mx + cellW * 0.5f, rowY + 5.0f, 0.40f, modes[m].on ? cGreen : glm::vec4(0.42f, 0.46f, 0.52f, 1.0f));
    }
}

void Cockpit::drawAirbusFcu(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    // Airbus FCU strip on the glareshield. Top band: four value windows (SPD, HDG, ALT,
    // V/S) with a clickable decrease / increase triangle at each side and a clickable centre
    // value. Bottom band: seven mode cells (AP, HDG, ALT, V/S, NAV, APPR, A/THR). The values
    // are the shared simulator autopilot selected bugs; green = mode engaged/active, cyan =
    // selected but not active. There are no separate Airbus managed/selected modes.
    const glm::vec4 accent(0.20f, 0.82f, 0.96f, 1.0f);
    const glm::vec4 cGreen(0.24f, 0.95f, 0.48f, 1.0f);
    const glm::vec4 cCyan(0.30f, 0.78f, 1.00f, 1.0f);
    const glm::vec4 cOff(0.24f, 0.27f, 0.32f, 1.0f);
    const glm::vec4 cLit(0.92f, 0.98f, 1.00f, 1.0f);
    const glm::vec4 cDim(0.68f, 0.74f, 0.82f, 1.0f);
    add2DRect(x, y, w, h, glm::vec4(0.026f, 0.030f, 0.038f, 1.0f));
    add2DRectOutline(x + 1.0f, y + 1.0f, w - 2.0f, h - 2.0f, 1.5f, glm::vec4(0.20f, 0.24f, 0.29f, 1.0f));
    const AutopilotState& ap = tel.apState;
    // Atlas region 350 x 96. Windows y+2..y+48 (v >= 0.50), mode keys y+52..y+94 (v <= 0.47).
    const float gap = 3.0f, margin = 3.0f;
    const float winW = (w - 5.0f * gap) / 4.0f;
    const float winY = y + 2.0f, winH = 46.0f;
    char b0[24], b1[24], b2[24], b3[24];
    std::snprintf(b0, sizeof(b0), "%3.0f", ap.targetSpeedKts);
    std::snprintf(b1, sizeof(b1), "%03.0f", ap.targetHeadingDeg);
    std::snprintf(b2, sizeof(b2), "%5.0f", ap.targetAltitudeFt);
    std::snprintf(b3, sizeof(b3), "%+.0f", ap.targetVsFpm);
    static const char* kLabels[4] = { "SPD", "HDG", "ALT", "V/S" };
    const char* vals[4] = { b0, b1, b2, b3 };
    const bool act[4] = { ap.speedHold, ap.master && ap.lateral == ApLateralMode::HeadingHold,
                          ap.master && ap.vertical == ApVerticalMode::AltitudeHold,
                          ap.master && ap.vertical == ApVerticalMode::VerticalSpeed };
    for (int b = 0; b < 4; ++b) {
        const float bx = x + margin + static_cast<float>(b) * (winW + gap);
        add2DRect(bx, winY, winW, winH, glm::vec4(0.050f, 0.058f, 0.070f, 1.0f));
        add2DRectOutline(bx, winY, winW, winH, 1.6f, act[b] ? cGreen : accent);
        add2DTextCentered(kLabels[b], bx + winW * 0.5f, winY + 2.0f, 0.50f, glm::vec4(0.82f, 0.88f, 0.95f, 1.0f));
        add2DTextCentered(vals[b], bx + winW * 0.5f, winY + 14.0f, 0.78f, act[b] ? cLit : cCyan);
        // Decrease (left) and increase (right) touch zones
        const float aCy = winY + 30.0f;
        add2DTri({ bx + 4.0f, aCy }, { bx + 14.0f, aCy - 7.0f }, { bx + 14.0f, aCy + 7.0f }, accent);
        add2DTri({ bx + winW - 4.0f, aCy }, { bx + winW - 14.0f, aCy - 7.0f }, { bx + winW - 14.0f, aCy + 7.0f }, accent);
    }
    struct FcuMode { const char* name; bool on; };
    const FcuMode modes[7] = {
        { "AP", ap.master },
        { "HDG", ap.master && ap.lateral == ApLateralMode::HeadingHold },
        { "ALT", ap.master && ap.vertical == ApVerticalMode::AltitudeHold },
        { "V/S", ap.master && ap.vertical == ApVerticalMode::VerticalSpeed },
        { "NAV", ap.master && ap.lateral == ApLateralMode::NavGps },
        { "APPR", ap.master && ap.lateral == ApLateralMode::ApproachIls },
        { "A/THR", ap.speedHold }
    };
    const float rowY = y + 52.0f, rowH = 42.0f;
    const float cellW = (w - 2.0f * margin) / 7.0f;
    for (int m = 0; m < 7; ++m) {
        const float mx = x + margin + static_cast<float>(m) * cellW;
        add2DRect(mx + 1.0f, rowY, cellW - 2.0f, rowH, modes[m].on ? glm::vec4(0.05f, 0.28f, 0.13f, 1.0f) : glm::vec4(0.050f, 0.056f, 0.068f, 1.0f));
        add2DRectOutline(mx + 1.0f, rowY, cellW - 2.0f, rowH, 1.4f, modes[m].on ? cGreen : cOff);
        add2DTextCentered(modes[m].name, mx + cellW * 0.5f, rowY + 8.0f, 0.70f, modes[m].on ? cGreen : cDim);
        if (modes[m].on) {
            // Active lamp bar along the top edge of the key
            add2DRect(mx + 7.0f, rowY + 2.0f, cellW - 14.0f, 2.5f, cGreen);
        }
    }
}

void Cockpit::drawFighterHud(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    // Drawn over a transparent atlas region (alpha-only symbols for the HUD combiner glass).
    // Region is 320x224 px, mapped 1:1 onto the fighter HUD combiner quad.
    const glm::vec4 c(0.30f, 1.00f, 0.50f, 0.96f);
    const glm::vec4 cDim(0.30f, 1.00f, 0.50f, 0.55f);
    const float cx = x + w * 0.5f;
    const float cy = y + h * 0.46f;
    char buf[48];

    // Heading tape (top)
    const float tapeX = cx - w * 0.30f, tapeW = w * 0.60f, tapeY = y + 8.0f, tapeH = 30.0f;
    add2DRectOutline(tapeX, tapeY, tapeW, tapeH, 2.2f, cDim);
    for (int d = -30; d <= 30; d += 10) {
        const float hd = tel.headingDeg + static_cast<float>(d);
        const float px = cx + static_cast<float>(d) / 30.0f * (tapeW * 0.42f);
        const int hi = ((static_cast<int>(std::lround(hd)) % 360) + 360) % 360;
        if (d == 0) {
            std::snprintf(buf, sizeof(buf), "%03d", hi);
            add2DTextCentered(buf, px, tapeY + 4.0f, 0.86f, c);
        } else {
            std::snprintf(buf, sizeof(buf), "%02d", hi / 10);
            add2DTextCentered(buf, px, tapeY + 6.0f, 0.64f, cDim);
        }
    }
    add2DTri({ cx, tapeY + tapeH + 2.0f }, { cx - 6.0f, tapeY + tapeH + 12.0f }, { cx + 6.0f, tapeY + tapeH + 12.0f }, c);

    // Gun cross / boresight reticle and lift-vector circle
    add2DLine(cx - 34.0f, cy, cx - 11.0f, cy, 3.4f, c);
    add2DLine(cx + 11.0f, cy, cx + 34.0f, cy, 3.4f, c);
    add2DLine(cx, cy - 34.0f, cx, cy - 11.0f, 3.4f, c);
    add2DLine(cx, cy + 11.0f, cx, cy + 34.0f, 3.4f, c);
    add2DCircleOutline(cx, cy, 42.0f, 2.6f, cDim, 28);

    // Flight path marker
    const float fpmX = cx + glm::clamp(tel.slipFactor, -1.0f, 1.0f) * w * 0.17f;
    const float fpmY = cy - glm::clamp(tel.pitchDeg, -18.0f, 18.0f) * 1.6f;
    add2DCircleOutline(fpmX, fpmY, 11.0f, 3.0f, c, 18);
    add2DLine(fpmX - 22.0f, fpmY, fpmX - 11.0f, fpmY, 3.4f, c);
    add2DLine(fpmX + 11.0f, fpmY, fpmX + 22.0f, fpmY, 3.4f, c);
    add2DLine(fpmX, fpmY - 11.0f, fpmX, fpmY - 20.0f, 3.4f, c);

    // Pitch ladder
    const float ppd = 4.2f;
    for (int deg = -30; deg <= 30; deg += 10) {
        const float ly = cy - (static_cast<float>(deg) - tel.pitchDeg) * ppd;
        if (ly < y + 52.0f || ly > y + h - 60.0f) continue;
        const float half = (deg == 0) ? w * 0.22f : w * 0.15f;
        add2DLine(cx - half, ly, cx + half, ly, 2.6f, deg == 0 ? c : cDim);
        if (deg != 0) {
            add2DLine(cx - half, ly, cx - half, ly + (deg > 0 ? 9.0f : -9.0f), 2.6f, cDim);
            add2DLine(cx + half, ly, cx + half, ly + (deg > 0 ? 9.0f : -9.0f), 2.6f, cDim);
            std::snprintf(buf, sizeof(buf), "%d", deg);
            add2DText(buf, cx - half - 30.0f, ly - 9.0f, 0.62f, cDim);
        }
    }

    // Airspeed (left) and altitude (right) readouts
    add2DRectOutline(x + 6.0f, cy - 26.0f, 80.0f, 38.0f, 2.4f, c);
    std::snprintf(buf, sizeof(buf), "%3.0f", tel.speedMps * 1.94384f);
    add2DText(buf, x + 13.0f, cy - 23.0f, 1.22f, c);
    add2DText("KCAS", x + 9.0f, cy + 18.0f, 0.70f, cDim);
    add2DRectOutline(x + w - 96.0f, cy - 26.0f, 90.0f, 38.0f, 2.4f, c);
    std::snprintf(buf, sizeof(buf), "%5.0f", tel.altitudeM * 3.28084f);
    add2DText(buf, x + w - 89.0f, cy - 22.0f, 1.02f, c);
    add2DText("ALT FT", x + w - 90.0f, cy + 18.0f, 0.70f, cDim);

    // Bottom data block (G, thrust, airframe, warnings)
    std::snprintf(buf, sizeof(buf), "G %.1f   THR %3.0f%%", tel.gLoad, tel.throttle * 100.0f);
    add2DText(buf, x + 8.0f, y + h - 44.0f, 0.78f, c);
    std::snprintf(buf, sizeof(buf), "F-16C   %s", tel.gearDeployState == GearDeploymentState::Down ? "GEAR DN" : "GEAR UP");
    add2DText(buf, x + 8.0f, y + h - 22.0f, 0.74f, c);
    if (warn.stall || warn.overspeed) {
        add2DTextCentered(warn.stall ? "STALL" : "OVERSPEED", cx, cy + 50.0f, 0.96f, glm::vec4(1.0f, 0.35f, 0.25f, 0.96f));
    }
    if (tel.gpwsAlert != GpwsWarningType::None) {
        add2DTextCentered("PULL UP", cx, cy + 70.0f, 1.00f, glm::vec4(1.0f, 0.35f, 0.25f, 0.96f));
    }
}

void Cockpit::drawCessnaPanel(const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    // Classic Cessna 172 analog panel drawn into the full 1024 x 512 atlas that maps
    // 1:1 onto the 1.0 x 0.5 m instrument panel face (atlas x = local panel x).
    const glm::vec4 cPanel(0.105f, 0.110f, 0.120f, 1.0f);
    const glm::vec4 cPlate(0.085f, 0.090f, 0.100f, 1.0f);
    const glm::vec4 cDark(0.028f, 0.032f, 0.038f, 1.0f);
    const glm::vec4 cBezel(0.46f, 0.48f, 0.51f, 1.0f);
    const glm::vec4 cFace(0.026f, 0.030f, 0.036f, 1.0f);
    const glm::vec4 cMark(0.93f, 0.95f, 0.97f, 1.0f);
    const glm::vec4 cSub(0.68f, 0.74f, 0.80f, 1.0f);
    const glm::vec4 cGreen(0.20f, 0.80f, 0.36f, 1.0f);
    const glm::vec4 cRed(0.95f, 0.22f, 0.18f, 1.0f);
    const glm::vec4 cAmber(0.98f, 0.66f, 0.14f, 1.0f);
    const glm::vec4 cYellow(0.95f, 0.86f, 0.20f, 1.0f);
    const glm::vec4 cCyan(0.35f, 0.90f, 1.00f, 1.0f);
    const glm::vec4 cMagenta(0.90f, 0.30f, 0.86f, 1.0f);
    const float kDeg300 = 300.0f;
    const auto deg300 = [&](float frac) { return 240.0f + kDeg300 * std::clamp(frac, 0.0f, 1.08f); };

    // ---- Panel plate, sub-panel outlines and mounting screws ----
    add2DRect(0.0f, 0.0f, 1024.0f, 512.0f, cPanel);
    const auto plate = [&](float x, float y, float w, float h) {
        add2DRect(x, y, w, h, cPlate);
        add2DRectOutline(x, y, w, h, 1.5f, glm::vec4(0.20f, 0.21f, 0.23f, 1.0f));
    };
    plate(6.0f, 6.0f, 346.0f, 234.0f);    // pilot six-pack
    plate(358.0f, 6.0f, 134.0f, 356.0f);  // engine cluster
    plate(500.0f, 6.0f, 344.0f, 500.0f);  // avionics stack
    plate(852.0f, 6.0f, 164.0f, 500.0f);  // right (compass, placards, breakers, glove box)
    plate(358.0f, 372.0f, 134.0f, 134.0f); // switch row
    plate(6.0f, 250.0f, 346.0f, 256.0f);   // lower-left placards (behind the yoke)
    const auto screw = [&](float x, float y) {
        add2DCircle(x, y, 2.6f, glm::vec4(0.05f, 0.055f, 0.06f, 1.0f), 8);
        add2DLine(x - 1.6f, y, x + 1.6f, y, 0.9f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
    };
    for (float sx : { 12.0f, 346.0f, 364.0f, 486.0f, 506.0f, 838.0f, 858.0f, 1010.0f }) {
        screw(sx, 12.0f); screw(sx, 500.0f);
    }
    for (float sy : { 12.0f, 120.0f, 240.0f, 360.0f, 480.0f }) { screw(12.0f, sy); screw(1010.0f, sy); }

    // ---- Gauge primitives ----
    const auto gaugeFace = [&](float cx, float cy, float r) {
        add2DCircle(cx, cy, r + 2.0f, cBezel, 36);
        add2DCircle(cx, cy, r, cFace, 36);
        add2DCircleOutline(cx, cy, r + 0.5f, 1.0f, glm::vec4(0.16f, 0.17f, 0.19f, 1.0f), 36);
    };
    const auto tick = [&](float cx, float cy, float r, float cwDeg, float len, float th, const glm::vec4& col) {
        const glm::vec2 d = cwDir(cwDeg);
        add2DLine(cx + d.x * (r - len), cy + d.y * (r - len), cx + d.x * (r - 3.0f), cy + d.y * (r - 3.0f), th, col);
    };
    const auto needle = [&](float cx, float cy, float r, float cwDeg, float len, float tail, float w, const glm::vec4& col) {
        (void)r;
        const glm::vec2 d = cwDir(cwDeg);
        const glm::vec2 p(-d.y, d.x);
        add2DTri({ cx + d.x * len, cy + d.y * len },
                 { cx - d.x * tail + p.x * w, cy - d.y * tail + p.y * w },
                 { cx - d.x * tail - p.x * w, cy - d.y * tail - p.y * w }, col);
        add2DCircle(cx, cy, w * 1.6f, glm::vec4(0.22f, 0.23f, 0.25f, 1.0f), 12);
    };
    const auto tickLabel = [&](float cx, float cy, float r, float cwDeg, const char* txt, float sc) {
        const glm::vec2 d = cwDir(cwDeg);
        add2DTextCentered(txt, cx + d.x * (r - 18.0f), cy + d.y * (r - 18.0f) - 5.5f, sc, cMark);
    };

    // ---- 1. Pilot six-pack: airspeed, attitude, altimeter, turn coordinator, DG, VSI ----
    // Airspeed indicator 40-160 kt (white 33-85, green 40-127, yellow 127-160, red radial 160)
    {
        const float cx = 60.0f, cy = 58.0f, r = 46.0f;
        gaugeFace(cx, cy, r);
        const float maxKts = 170.0f;
        const auto a = [&](float k) { return deg300(k / maxKts); };
        add2DArc(cx, cy, r - 8.0f, a(33.0f), a(85.0f), 4.0f, glm::vec4(0.92f, 0.94f, 0.97f, 1.0f), 12);
        add2DArc(cx, cy, r - 5.5f, a(40.0f), a(127.0f), 2.2f, cGreen, 12);
        add2DArc(cx, cy, r - 5.5f, a(127.0f), a(160.0f), 2.2f, cYellow, 8);
        tick(cx, cy, r, a(160.0f), 11.0f, 2.8f, cRed);
        for (int k = 0; k <= 160; k += 10) {
            const bool major = (k % 20 == 0);
            tick(cx, cy, r, a(static_cast<float>(k)), major ? 9.0f : 5.0f, major ? 1.7f : 1.0f, cMark);
            if (k % 40 == 0) {
                char buf[8]; std::snprintf(buf, sizeof(buf), "%d", k);
                tickLabel(cx, cy, r, a(static_cast<float>(k)), buf, 0.50f);
            }
        }
        add2DTextCentered("AIRSPEED", cx, cy - 15.0f, 0.38f, cSub);
        add2DTextCentered("KNOTS", cx, cy + 19.0f, 0.40f, cSub);
        const float kts = std::max(0.0f, tel.speedMps * 1.94384f);
        needle(cx, cy, r, a(kts), r - 9.0f, 8.0f, 2.4f, cMark);
        if (warn.stall) add2DTextCentered("STALL", cx, cy + 31.0f, 0.42f, cRed);
        else if (warn.overspeed) add2DTextCentered("OVERSPD", cx, cy + 31.0f, 0.38f, cRed);
    }
    // Attitude indicator
    {
        const float cx = 170.0f, cy = 58.0f, r = 50.0f;
        gaugeFace(cx, cy, r);
        drawArtificialHorizon(cx, cy, r - 2.0f, tel);
        add2DCircleOutline(cx, cy, r, 2.0f, cBezel, 40);
    }
    // Altimeter: long 100 ft needle, short 1000 ft needle, 10000 ft pointer, digital readout
    {
        const float cx = 292.0f, cy = 58.0f, r = 46.0f;
        gaugeFace(cx, cy, r);
        for (int t = 0; t < 50; ++t) {
            const float deg = deg300(static_cast<float>(t) / 50.0f);
            const bool major = (t % 5 == 0);
            tick(cx, cy, r, deg, major ? 9.0f : 5.0f, major ? 1.7f : 1.0f, cMark);
            if (major) {
                char buf[8];
                if (t == 0) std::snprintf(buf, sizeof(buf), "0"); else std::snprintf(buf, sizeof(buf), "%d", t / 5);
                tickLabel(cx, cy, r, deg, buf, 0.50f);
            }
        }
        const float altFt = std::max(0.0f, tel.altitudeM * 3.28084f);
        const float f10k = std::fmod(altFt / 10000.0f, 1.0f);
        const float f1k = std::fmod(altFt / 1000.0f, 10.0f) / 10.0f;
        const float f100 = std::fmod(altFt / 100.0f, 10.0f) / 10.0f;
        {
            const glm::vec2 d = cwDir(deg300(f10k));
            const glm::vec2 p(-d.y, d.x);
            const glm::vec2 base(cx + d.x * (r - 16.0f), cy + d.y * (r - 16.0f));
            add2DTri(base + d * 9.0f, base + p * 5.0f, base - p * 5.0f, cMark);
        }
        needle(cx, cy, r, deg300(f1k), r - 22.0f, 6.0f, 4.0f, cMark);
        needle(cx, cy, r, deg300(f100), r - 10.0f, 8.0f, 2.2f, cMark);
        add2DRect(cx - 26.0f, cy + 22.0f, 52.0f, 12.0f, cDark);
        add2DRectOutline(cx - 26.0f, cy + 22.0f, 52.0f, 12.0f, 1.0f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
        char buf[16]; std::snprintf(buf, sizeof(buf), "%5d FT", static_cast<int>(std::round(altFt)));
        add2DTextCentered(buf, cx, cy + 23.5f, 0.46f, cMark);
        add2DTextCentered("ALT", cx, cy - 15.0f, 0.40f, cSub);
        add2DTextCentered("29.92", cx + 10.0f, cy - 2.0f, 0.34f, cSub);
    }
    // Turn coordinator: miniature aircraft bank + standard-rate marks + inclinometer ball
    {
        const float cx = 60.0f, cy = 166.0f, r = 42.0f;
        gaugeFace(cx, cy, r);
        add2DTextCentered("TURN COORDINATOR", cx, cy - 30.0f, 0.30f, cSub);
        add2DTextCentered("L", cx - 25.0f, cy - 15.0f, 0.42f, cMark);
        add2DTextCentered("R", cx + 17.0f, cy - 15.0f, 0.42f, cMark);
        for (float sx : { -1.0f, 1.0f }) {
            add2DLine(cx + sx * 21.0f, cy - 2.0f, cx + sx * 25.0f, cy + 6.0f, 2.0f, cMark);
            add2DCircle(cx + sx * 15.0f, cy - 2.0f, 1.6f, cMark, 8);
        }
        const float tiltDeg = std::clamp(tel.turnRateDegPerSec * 3.0f + tel.rollDeg * 0.25f, -26.0f, 26.0f);
        const float rad = glm::radians(tiltDeg);
        const glm::vec2 wv(std::cos(rad), std::sin(rad));
        const glm::vec2 tv(-std::sin(rad), std::cos(rad));
        const glm::vec2 ac(cx, cy - 8.0f);
        add2DLine(ac.x - wv.x * 34.0f, ac.y - wv.y * 34.0f, ac.x + wv.x * 34.0f, ac.y + wv.y * 34.0f, 3.4f, cMark);
        add2DLine(ac.x - wv.x * 13.0f - tv.x * 10.0f, ac.y - wv.y * 13.0f - tv.y * 10.0f, ac.x - wv.x * 13.0f + tv.x * 10.0f, ac.y - wv.y * 13.0f + tv.y * 10.0f, 2.2f, cMark);
        add2DLine(ac.x - tv.x * 14.0f, ac.y - tv.y * 14.0f, ac.x + wv.x * 17.0f - tv.x * 14.0f, ac.y + wv.y * 17.0f - tv.y * 14.0f, 2.6f, cMark);
        add2DLine(ac.x + wv.x * 17.0f - tv.x * 14.0f, ac.y + wv.y * 17.0f - tv.y * 14.0f, ac.x + wv.x * 17.0f, ac.y + wv.y * 17.0f, 2.6f, cMark);
        add2DLine(ac.x, ac.y - 4.0f, ac.x, ac.y + 4.0f, 2.2f, cMark);
        add2DRect(cx - 30.0f, cy + 23.0f, 60.0f, 10.0f, glm::vec4(0.78f, 0.84f, 0.82f, 0.95f));
        add2DRectOutline(cx - 30.0f, cy + 23.0f, 60.0f, 10.0f, 1.2f, glm::vec4(0.20f, 0.24f, 0.28f, 1.0f));
        add2DLine(cx - 6.0f, cy + 23.0f, cx - 6.0f, cy + 33.0f, 1.4f, cDark);
        add2DLine(cx + 6.0f, cy + 23.0f, cx + 6.0f, cy + 33.0f, 1.4f, cDark);
        add2DCircle(cx + std::clamp(tel.slipFactor, -1.0f, 1.0f) * 22.0f, cy + 28.0f, 4.0f, cDark, 10);
    }
    // Heading indicator (directional gyro)
    {
        gaugeFace(170.0f, 166.0f, 44.0f);
        drawHeadingIndicator(170.0f, 166.0f, 41.0f, tel);
    }
    // Vertical speed indicator, -2000 .. +2000 ft/min
    {
        const float cx = 292.0f, cy = 166.0f, r = 42.0f;
        gaugeFace(cx, cy, r);
        const auto fpmDeg = [](float fpm) { return 270.0f + std::clamp(fpm / 2000.0f, -1.0f, 1.0f) * 120.0f; };
        for (int k = -20; k <= 20; ++k) {
            const bool major = (k % 5 == 0);
            tick(cx, cy, r, fpmDeg(static_cast<float>(k) * 100.0f), major ? 9.0f : 4.5f, major ? 1.7f : 1.0f, cMark);
            if (major) {
                char buf[8]; std::snprintf(buf, sizeof(buf), "%d", std::abs(k) / 5);
                if (k == 0) std::snprintf(buf, sizeof(buf), "0");
                tickLabel(cx, cy, r, fpmDeg(static_cast<float>(k) * 100.0f), buf, 0.48f);
            }
        }
        add2DTextCentered("VERT SPEED", cx, cy - 15.0f, 0.34f, cSub);
        add2DTextCentered("100 FT/MIN", cx, cy + 16.0f, 0.34f, cSub);
        needle(cx, cy, r, fpmDeg(tel.verticalSpeedMps * 196.8504f), r - 8.0f, 8.0f, 2.2f, cMark);
    }

    // ---- 2. Engine cluster: tachometer, oil temp/pressure, EGT, fuel L/R, ammeter ----
    const bool engRun = (tel.engineStates[0] == EngineLifecycleState::Running ||
                         tel.engineStates[0] == EngineLifecycleState::Starting);
    const float sp = std::clamp(tel.engineSpool[0], 0.0f, 1.0f);
    const float oilTempF = engRun ? (150.0f + 90.0f * sp + (tel.engineEgtC[0] - 430.0f) * 0.05f) : 68.0f;
    const float oilPressPsi = engRun ? (46.0f + 34.0f * sp) : 0.0f;
    const float egtF = engRun ? (tel.engineEgtC[0] * 1.80f + 32.0f) : 60.0f;
    const float amps = engRun ? (3.0f + 21.0f * sp) : -5.0f;
    {
        const float cx = 425.0f, cy = 58.0f, r = 50.0f;
        gaugeFace(cx, cy, r);
        add2DArc(cx, cy, r - 8.0f, deg300(2100.0f / 3000.0f), deg300(2700.0f / 3000.0f), 3.6f, cGreen, 12);
        add2DArc(cx, cy, r - 8.0f, deg300(2700.0f / 3000.0f), deg300(3000.0f / 3000.0f), 3.6f, cRed, 8);
        for (int k = 0; k <= 30; ++k) {
            const bool major = (k % 5 == 0);
            tick(cx, cy, r, deg300(static_cast<float>(k) / 30.0f), major ? 9.0f : 4.5f, major ? 1.7f : 1.0f, cMark);
            if (major) {
                char buf[8]; std::snprintf(buf, sizeof(buf), "%d", k);
                tickLabel(cx, cy, r, deg300(static_cast<float>(k) / 30.0f), buf, 0.50f);
            }
        }
        add2DTextCentered("RPM x100", cx, cy - 15.0f, 0.38f, cSub);
        add2DRect(cx - 22.0f, cy + 20.0f, 44.0f, 12.0f, cDark);
        add2DRectOutline(cx - 22.0f, cy + 20.0f, 44.0f, 12.0f, 1.0f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
        char rpmBuf[16];
        std::snprintf(rpmBuf, sizeof(rpmBuf), "%4d", static_cast<int>(std::round(tel.engineRpm)));
        add2DTextCentered(rpmBuf, cx, cy + 21.5f, 0.48f, cMark);
        needle(cx, cy, r, deg300(std::clamp(tel.engineRpm / 3000.0f, 0.0f, 1.0f)), r - 9.0f, 9.0f, 2.6f, cMark);
        if (!engRun) add2DTextCentered("ENG OFF", cx, cy + 34.0f, 0.40f, cAmber);
    }
    const auto smallGauge = [&](float cx, float cy, float r, const char* title, float frac, const glm::vec4& arcCol, const char* valText, const glm::vec4& valCol) {
        gaugeFace(cx, cy, r);
        for (int k = 0; k <= 8; ++k) {
            const bool major = (k % 2 == 0);
            tick(cx, cy, r, deg300(static_cast<float>(k) / 8.0f), major ? 6.5f : 3.5f, major ? 1.5f : 0.9f, cMark);
        }
        if (arcCol.a > 0.01f) add2DArc(cx, cy, r - 5.0f, deg300(0.18f), deg300(0.82f), 2.2f, arcCol, 10);
        add2DTextCentered(title, cx, cy - 8.0f, 0.36f, cSub);
        if (valText) add2DTextCentered(valText, cx, cy + 4.0f, 0.38f, valCol);
        needle(cx, cy, r, deg300(std::clamp(frac, 0.0f, 1.0f)), r - 6.0f, 5.0f, 1.8f, cMark);
    };
    char tmp[24];
    std::snprintf(tmp, sizeof(tmp), "%3.0f F", oilTempF);
    smallGauge(388.0f, 148.0f, 25.0f, "OIL TEMP", (oilTempF - 75.0f) / 175.0f, cGreen, tmp, engRun ? cMark : cAmber);
    std::snprintf(tmp, sizeof(tmp), "%3.0f PSI", oilPressPsi);
    smallGauge(446.0f, 148.0f, 25.0f, "OIL PRESS", oilPressPsi / 100.0f, cGreen, tmp, engRun ? cMark : cRed);
    std::snprintf(tmp, sizeof(tmp), "%4.0f F", egtF);
    smallGauge(417.0f, 208.0f, 25.0f, "EGT", egtF / 1600.0f, cGreen, tmp, engRun ? cMark : cSub);
    const float fuelFrac = std::clamp(tel.fuelPercent / 100.0f, 0.0f, 1.0f);
    const glm::vec4 fuelCol = warn.lowFuel ? cAmber : cGreen;
    std::snprintf(tmp, sizeof(tmp), "%3.0f%%", tel.fuelPercent);
    smallGauge(388.0f, 268.0f, 25.0f, "FUEL L", fuelFrac, fuelCol, tmp, warn.lowFuel ? cAmber : cMark);
    smallGauge(446.0f, 268.0f, 25.0f, "FUEL R", fuelFrac, fuelCol, tmp, warn.lowFuel ? cAmber : cMark);
    add2DTextCentered("E", 368.0f, 266.0f, 0.36f, cSub);
    add2DTextCentered("F", 468.0f, 266.0f, 0.36f, cSub);
    std::snprintf(tmp, sizeof(tmp), "%+3.0f A", amps);
    smallGauge(417.0f, 328.0f, 25.0f, "AMPS", 0.5f + amps / 120.0f, glm::vec4(0.0f), tmp, engRun ? cMark : cAmber);

    // ---- 3. Avionics stack: GNS-style navigator, COM/NAV radio, transponder, audio panel ----
    {
        const float x0 = 520.0f, y0 = 14.0f, w = 268.0f, h = 252.0f;
        add2DRect(x0, y0, w, h, glm::vec4(0.070f, 0.075f, 0.083f, 1.0f));
        add2DRectOutline(x0, y0, w, h, 3.0f, glm::vec4(0.32f, 0.34f, 0.37f, 1.0f));
        const float sx = x0 + 34.0f, sy = y0 + 14.0f, sw = 184.0f, sh = 150.0f;
        add2DRect(sx, sy, sw, sh, glm::vec4(0.015f, 0.060f, 0.080f, 1.0f));
        add2DRectOutline(sx, sy, sw, sh, 2.0f, glm::vec4(0.10f, 0.14f, 0.16f, 1.0f));
        const float mcx = sx + sw * 0.5f, mcy = sy + sh * 0.58f;
        add2DCircleOutline(mcx, mcy, 24.0f, 1.0f, glm::vec4(0.09f, 0.30f, 0.33f, 1.0f), 22);
        add2DCircleOutline(mcx, mcy, 46.0f, 1.0f, glm::vec4(0.09f, 0.30f, 0.33f, 1.0f), 26);
        add2DLine(mcx - 40.0f, mcy, mcx + 40.0f, mcy, 1.2f, glm::vec4(0.80f, 0.84f, 0.86f, 0.45f));
        add2DLine(mcx, mcy, mcx, sy + 6.0f, 2.0f, cMagenta);
        add2DTri({ mcx, mcy - 7.0f }, { mcx - 5.0f, mcy + 6.0f }, { mcx + 5.0f, mcy + 6.0f }, cMark);
        add2DText("ENR", sx + 4.0f, sy + 3.0f, 0.40f, cCyan);
        char buf[48];
        std::snprintf(buf, sizeof(buf), "GS %3.0fKT", tel.gpsTel.groundSpeedKts);
        add2DText(buf, sx + 4.0f, sy + 19.0f, 0.40f, cMark);
        std::snprintf(buf, sizeof(buf), "DTK %03.0f", tel.gpsTel.desiredTrackDeg);
        add2DText(buf, sx + 4.0f, sy + 35.0f, 0.40f, cMark);
        if (tel.gpsTel.hasActiveWaypoint) {
            std::snprintf(buf, sizeof(buf), "WPT %s", tel.gpsTel.activeId.c_str());
            add2DText(buf, sx + 4.0f, sy + 51.0f, 0.40f, cCyan);
            std::snprintf(buf, sizeof(buf), "DIS %.1fNM", tel.gpsTel.distanceNm);
            add2DText(buf, sx + 4.0f, sy + sh - 32.0f, 0.40f, cMark);
            std::snprintf(buf, sizeof(buf), "BRG %03.0f", tel.gpsTel.bearingDeg);
            add2DText(buf, sx + 4.0f, sy + sh - 16.0f, 0.40f, cMark);
        } else {
            add2DText("NO ROUTE", sx + 4.0f, sy + sh - 16.0f, 0.40f, cAmber);
        }
        for (int k = 0; k < 5; ++k) {
            add2DRect(x0 + 7.0f, sy + 8.0f + static_cast<float>(k) * 28.0f, 18.0f, 18.0f, glm::vec4(0.20f, 0.21f, 0.23f, 1.0f));
            add2DRect(x0 + w - 25.0f, sy + 8.0f + static_cast<float>(k) * 28.0f, 18.0f, 18.0f, glm::vec4(0.20f, 0.21f, 0.23f, 1.0f));
        }
        add2DRect(x0 + 34.0f, y0 + 172.0f, 184.0f, 66.0f, glm::vec4(0.015f, 0.050f, 0.062f, 1.0f));
        add2DText("COM 118.300", x0 + 38.0f, y0 + 175.0f, 0.46f, cMark);
        add2DText("STBY 124.850", x0 + 38.0f, y0 + 190.0f, 0.38f, cSub);
        add2DText("NAV 110.30", x0 + 38.0f, y0 + 208.0f, 0.44f, cMark);
        add2DText("STBY 108.00", x0 + 38.0f, y0 + 223.0f, 0.38f, cSub);
        add2DCircle(x0 + w - 26.0f, y0 + 190.0f, 11.0f, glm::vec4(0.18f, 0.19f, 0.21f, 1.0f), 14);
        add2DCircle(x0 + w - 26.0f, y0 + 218.0f, 11.0f, glm::vec4(0.18f, 0.19f, 0.21f, 1.0f), 14);
        add2DTextCentered("C", x0 + w - 26.0f, y0 + 184.0f, 0.36f, cSub);
        add2DTextCentered("V", x0 + w - 26.0f, y0 + 212.0f, 0.36f, cSub);
    }
    {
        // Secondary COM/NAV radio
        add2DRect(520.0f, 276.0f, 268.0f, 62.0f, glm::vec4(0.070f, 0.075f, 0.083f, 1.0f));
        add2DRectOutline(520.0f, 276.0f, 268.0f, 62.0f, 2.5f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
        add2DText("COM1  118.300   124.850", 534.0f, 284.0f, 0.50f, cMark);
        add2DText("NAV1  110.30    108.00", 534.0f, 302.0f, 0.46f, cSub);
        for (int k = 0; k < 6; ++k) add2DRect(536.0f + static_cast<float>(k) * 40.0f, 322.0f, 34.0f, 10.0f, glm::vec4(0.18f, 0.19f, 0.21f, 1.0f));
        // Transponder
        add2DRect(520.0f, 348.0f, 268.0f, 52.0f, glm::vec4(0.070f, 0.075f, 0.083f, 1.0f));
        add2DRectOutline(520.0f, 348.0f, 268.0f, 52.0f, 2.5f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
        add2DText("XPDR", 534.0f, 358.0f, 0.46f, cSub);
        add2DRect(584.0f, 354.0f, 76.0f, 28.0f, cDark);
        add2DText("1200", 596.0f, 360.0f, 0.66f, cCyan);
        add2DText("ALT", 674.0f, 360.0f, 0.46f, cGreen);
        add2DText("IDENT", 742.0f, 360.0f, 0.40f, cSub);
        // Audio panel
        add2DRect(520.0f, 410.0f, 268.0f, 42.0f, glm::vec4(0.070f, 0.075f, 0.083f, 1.0f));
        add2DRectOutline(520.0f, 410.0f, 268.0f, 42.0f, 2.5f, glm::vec4(0.30f, 0.32f, 0.35f, 1.0f));
        add2DText("AUDIO PANEL", 534.0f, 417.0f, 0.42f, cSub);
        for (int k = 0; k < 8; ++k) add2DRect(538.0f + static_cast<float>(k) * 29.0f, 432.0f, 22.0f, 12.0f, (k == 0 || k == 3) ? glm::vec4(0.10f, 0.42f, 0.18f, 1.0f) : glm::vec4(0.16f, 0.17f, 0.19f, 1.0f));
        // Flight timer / OAT line at the bottom of the stack
        char buf[32];
        const float oatC = 15.0f - 0.00198f * (tel.altitudeM * 3.28084f);
        std::snprintf(buf, sizeof(buf), "OAT %+5.1f C   TAS %3.0f KT", oatC, tel.speedMps * 1.94384f);
        add2DTextCentered(buf, 686.0f, 478.0f, 0.46f, cSub);
    }

    // ---- 4. Rocker switch row: battery, alternator, avionics, lights ----
    {
        const float x0 = 362.0f, y0 = 378.0f;
        const bool swOn[8] = {
            engRun, engRun, engRun,
            tel.extLights.landingLights, tel.extLights.navLights, tel.extLights.beaconLight,
            tel.extLights.strobeLights, tel.extLights.taxiLights
        };
        static const char* kSwNames[8] = { "BAT", "ALT", "AVN", "LDG", "NAV", "BCN", "STRB", "TAXI" };
        for (int k = 0; k < 8; ++k) {
            const float cx = x0 + 4.0f + static_cast<float>(k % 2) * 66.0f;
            const float cy = y0 + 6.0f + static_cast<float>(k / 2) * 33.0f;
            add2DRect(cx, cy, 60.0f, 30.0f, glm::vec4(0.055f, 0.060f, 0.068f, 1.0f));
            add2DRectOutline(cx, cy, 60.0f, 30.0f, 1.0f, glm::vec4(0.20f, 0.21f, 0.23f, 1.0f));
            add2DRect(cx + 6.0f, cy + 6.0f, 16.0f, 18.0f, swOn[k] ? glm::vec4(0.14f, 0.50f, 0.24f, 1.0f) : glm::vec4(0.16f, 0.17f, 0.19f, 1.0f));
            add2DLine(cx + 14.0f, cy + 7.0f, cx + 14.0f, cy + 23.0f, 1.0f, glm::vec4(0.04f, 0.045f, 0.05f, 1.0f));
            add2DText(kSwNames[k], cx + 26.0f, cy + 8.0f, 0.42f, cMark);
        }
    }

    // ---- 5. Right side: magnetic compass card, warning lamps, title, circuit breakers, glove box ----
    {
        const float cx = 934.0f, cy = 62.0f, r = 40.0f;
        add2DCircle(cx, cy, r + 3.0f, cBezel, 36);
        add2DCircle(cx, cy, r, cFace, 36);
        for (int d = 0; d < 360; d += 30) {
            const float rel = static_cast<float>(d) - tel.headingDeg;
            const glm::vec2 dir = cwDir(rel);
            const bool cardinal = (d % 90 == 0);
            add2DLine(cx + dir.x * (r - 12.0f), cy + dir.y * (r - 12.0f), cx + dir.x * (r - 4.0f), cy + dir.y * (r - 4.0f), cardinal ? 2.0f : 1.0f, cMark);
            if (cardinal) {
                const char* t = (d == 0) ? "N" : ((d == 90) ? "E" : ((d == 180) ? "S" : "W"));
                add2DTextCentered(t, cx + dir.x * (r - 21.0f) - 0.0f, cy + dir.y * (r - 21.0f) - 5.5f, 0.52f, (d == 0) ? glm::vec4(1.0f, 0.50f, 0.25f, 1.0f) : cMark);
            }
        }
        add2DTri({ cx, cy - r + 2.0f }, { cx - 5.0f, cy - r + 12.0f }, { cx + 5.0f, cy - r + 12.0f }, cYellow);
        add2DLine(cx - 10.0f, cy, cx + 10.0f, cy, 1.6f, cSub);
        add2DTextCentered("MAG COMPASS", cx, cy + r + 6.0f, 0.36f, cSub);
        // Warning lamps row (illuminate only when active)
        const bool lampStall = warn.stall;
        const bool lampFuel = warn.lowFuel;
        const bool lampEng = warn.engineOut || tel.engineStates[0] == EngineLifecycleState::Failed;
        const bool lampSpd = warn.overspeed;
        const bool lampAlt = warn.lowAltitude || warn.highSinkRate;
        const auto lamp = [&](float x, const char* text, bool on, const glm::vec4& col) {
            add2DRect(x, 122.0f, 76.0f, 18.0f, on ? glm::vec4(col.r * 0.55f, col.g * 0.55f, col.b * 0.55f, 1.0f) : glm::vec4(0.045f, 0.050f, 0.055f, 1.0f));
            add2DRectOutline(x, 122.0f, 76.0f, 18.0f, 1.0f, glm::vec4(0.22f, 0.23f, 0.25f, 1.0f));
            add2DTextCentered(text, x + 38.0f, 125.0f, 0.40f, on ? glm::vec4(1.0f) : glm::vec4(0.32f, 0.33f, 0.35f, 1.0f));
        };
        lamp(858.0f, "STALL", lampStall, cRed);
        lamp(938.0f, "LOW FUEL", lampFuel, cAmber);
        lamp(858.0f, "ENG OUT", lampEng, cRed);
        lamp(938.0f, "LOW ALT", lampAlt, cAmber);
        lamp(858.0f, "OVERSPD", lampSpd, cRed);
        lamp(938.0f, "ANNUN", lampStall || lampFuel || lampEng || lampSpd || lampAlt, cRed);
        add2DTextCentered("CESSNA 172S", cx, 152.0f, 0.62f, cMark);
        add2DTextCentered("SKYHAWK", cx, 168.0f, 0.56f, cSub);
        add2DTextCentered("N172SK", cx, 186.0f, 0.52f, cSub);
        // Circuit breakers (two columns)
        for (int row = 0; row < 6; ++row) {
            for (int col = 0; col < 3; ++col) {
                const float bx = 868.0f + static_cast<float>(col) * 44.0f, by = 214.0f + static_cast<float>(row) * 20.0f;
                add2DCircle(bx, by, 5.5f, glm::vec4(0.03f, 0.035f, 0.04f, 1.0f), 10);
                add2DCircleOutline(bx, by, 5.5f, 1.2f, glm::vec4(0.42f, 0.44f, 0.47f, 1.0f), 10);
                add2DTextCentered("C/B", bx, by - 5.0f, 0.26f, cSub);
            }
        }
        // Glove box door
        add2DRect(864.0f, 352.0f, 138.0f, 96.0f, glm::vec4(0.075f, 0.080f, 0.090f, 1.0f));
        add2DRectOutline(864.0f, 352.0f, 138.0f, 96.0f, 2.0f, glm::vec4(0.28f, 0.30f, 0.32f, 1.0f));
        add2DTextCentered("GLOVE BOX", 933.0f, 372.0f, 0.44f, cSub);
        add2DRect(912.0f, 420.0f, 42.0f, 9.0f, glm::vec4(0.24f, 0.25f, 0.27f, 1.0f));
        add2DTextCentered("CARBURETOR HEAT / MIXTURE", 933.0f, 460.0f, 0.28f, cSub);
    }

    // ---- 6. Lower-left placards (partly behind the control yoke) ----
    {
        add2DText("CESSNA 172S SKYHAWK", 22.0f, 262.0f, 0.46f, cSub);
        add2DText("NORMAL / UTILITY CATEGORY", 22.0f, 280.0f, 0.34f, cSub);
        add2DText("AIRSPEED LIMITS", 22.0f, 304.0f, 0.38f, cMark);
        add2DText("VNE 160 KT   VNO 127 KT   VA 105 KT", 22.0f, 320.0f, 0.34f, cSub);
        add2DText("VFE 10 DEG 110 KT   30 DEG 85 KT", 22.0f, 336.0f, 0.34f, cSub);
        add2DText("BEFORE TAKEOFF", 22.0f, 362.0f, 0.38f, cMark);
        add2DText("1 FLAPS 0-10 DEG   2 TRIM SET", 22.0f, 378.0f, 0.34f, cSub);
        add2DText("3 MIXTURE RICH   4 THROTTLE 1800 RPM", 22.0f, 394.0f, 0.34f, cSub);
        add2DText("FLAP SETTINGS", 260.0f, 362.0f, 0.36f, cMark);
        add2DText("UP / 10 / 20 / 30", 260.0f, 378.0f, 0.34f, cSub);
        char flapBuf[24];
        std::snprintf(flapBuf, sizeof(flapBuf), "FLAPS %2.0f DEG", tel.flapAngleDeg);
        add2DText(flapBuf, 260.0f, 394.0f, 0.36f, cCyan);
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 5; ++c) {
                add2DRect(292.0f + static_cast<float>(c) * 10.0f, 434.0f + static_cast<float>(r) * 10.0f, 8.0f, 3.0f, glm::vec4(0.03f, 0.035f, 0.04f, 1.0f));
            }
        }
        add2DTextCentered("STALL WARNING HORN", 314.0f, 496.0f - 8.0f, 0.30f, cSub);
    }
}

void Cockpit::updateDisplayTexture(const CockpitTelemetry& tel, float timeSeconds) {
    if (m_displayFbo == 0) return;

    m_2dVertices.clear();
    m_drawGpsBgQuad = (tel.mfdPage == 1) && (m_style == CockpitStyle::BusinessJet);

    const CockpitWarningState warn = evaluateWarnings(tel);

    switch (m_style) {
        case CockpitStyle::Boeing:
            drawGlassPFD(4.0f, 4.0f, 246.0f, 326.0f, tel, warn, false);
            drawGlassND(256.0f, 4.0f, 246.0f, 326.0f, tel, false);
            drawGlassEICAS(508.0f, 4.0f, 252.0f, 162.0f, tel, warn, false, false);   // upper EIS
            drawGlassEICAS(508.0f, 174.0f, 252.0f, 156.0f, tel, warn, false, true);  // lower EIS status
            drawBoeingStandby(766.0f, 4.0f, 252.0f, 160.0f, tel, warn);
            drawMasterAnnunciators(4.0f, 340.0f, 1014.0f, 64.0f, tel, warn, timeSeconds);
            drawBoeingMcp(4.0f, 410.0f, 1014.0f, 96.0f, tel);
            break;
        case CockpitStyle::Airbus:
            drawGlassPFD(4.0f, 4.0f, 246.0f, 326.0f, tel, warn, true);
            drawGlassND(256.0f, 4.0f, 246.0f, 326.0f, tel, true);
            drawGlassEICAS(508.0f, 4.0f, 252.0f, 162.0f, tel, warn, true, false);
            drawGlassEICAS(508.0f, 174.0f, 252.0f, 156.0f, tel, warn, true, true);
            drawMasterAnnunciators(4.0f, 340.0f, 1014.0f, 64.0f, tel, warn, timeSeconds);
            drawAirbusFcu(4.0f, 410.0f, 350.0f, 96.0f, tel);
            break;
        case CockpitStyle::Fighter:
            drawFighterHud(8.0f, 8.0f, 320.0f, 224.0f, tel, warn);
            drawGlassPFD(344.0f, 8.0f, 336.0f, 292.0f, tel, warn, false);
            drawGlassEICAS(344.0f, 308.0f, 336.0f, 196.0f, tel, warn, false, false);
            drawMasterAnnunciators(688.0f, 340.0f, 328.0f, 160.0f, tel, warn, timeSeconds);
            break;
        case CockpitStyle::Cessna:
            drawCessnaPanel(tel, warn);
            break;
        case CockpitStyle::BusinessJet:
        default:
            // Dual-crew glass avionics: two PFD/ND pairs sampling the glass display regions,
            // centre MFD (interactive tabs/pages: engines, GPS map, autopilot/ILS, exterior lights)
            drawGlassPFD(4.0f, 4.0f, 246.0f, 326.0f, tel, warn, false);
            drawGlassND(256.0f, 4.0f, 246.0f, 326.0f, tel, false);
            if (tel.mfdPage == 1) {
                drawGpsMovingMapMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
            } else if (tel.mfdPage == 2) {
                drawAutopilotAndIlsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
            } else if (tel.mfdPage == 3) {
                drawExteriorLightsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
            } else {
                drawEngineAndSystemsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel, warn);
            }
            drawMasterAnnunciators(644.0f, 434.0f, 376.0f, 74.0f, tel, warn, timeSeconds);
            break;
    }

    flush2DBatch(kDisplayWidth, kDisplayHeight);
}

CockpitTelemetry Cockpit::buildTelemetry(const Aircraft& aircraft,
                                          const FlightControlInput& input,
                                          const DamageSystem& damageSystem,
                                          float aglAltitudeM,
                                          bool lowAltWarning,
                                          bool gearUpApproachWarning,
                                          bool crashModeEnabled,
                                          float nightFactor,
                                          float turnRateDegPerSec,
                                          float slipFactor,
                                          float effectiveBacklight,
                                          bool autoBacklight) {
    CockpitTelemetry tel;
    tel.speedMps = aircraft.getSpeed();
    tel.maxSpeedMps = aircraft.getMaxSpeed();
    tel.stallSpeedKts = std::max(52.0f, aircraft.getStallSpeedMps() * 1.94384f);
    tel.aircraftWorldX = aircraft.getWorldPosition().x;
    tel.aircraftWorldZ = aircraft.getWorldPosition().z;
    tel.altitudeM = aircraft.getPosition().y;
    tel.aglAltitudeM = aglAltitudeM;
    tel.headingDeg = aircraft.getHeadingDegrees();
    tel.pitchDeg = aircraft.getPitchDegrees();
    tel.rollDeg = aircraft.getRollDegrees();
    tel.verticalSpeedMps = aircraft.getVelocity().y;
    tel.turnRateDegPerSec = turnRateDegPerSec;
    tel.slipFactor = slipFactor;
    tel.throttle = aircraft.getThrottle();
    tel.enginePower = aircraft.getEnginePower();
    for (size_t e = 0; e < 2u; ++e) {
        const TwinEngineUnit& eng = aircraft.getEngine(static_cast<int>(e));
        tel.engineStates[e] = eng.state;
        tel.engineSpool[e] = eng.spool01;
        tel.engineEgtC[e] = eng.egtCelsius;
    }
    tel.fuelKg = aircraft.getFuelKg();
    tel.maxFuelKg = aircraft.getMaxFuelKg();
    tel.fuelPercent = aircraft.getFuelPercent();
    tel.fuelFlowKgPerHr = aircraft.getFuelFlowKgPerHr();
    tel.lowFuelWarning = aircraft.isLowFuel();
    tel.fuelEmpty = aircraft.isFuelEmpty();
    tel.pitchInput = input.pitch;
    tel.rollInput = input.roll;
    tel.yawInput = input.yaw;
    tel.flapNotch = aircraft.getFlapNotch();
    tel.flapAngleDeg = aircraft.getFlapAngleDegrees();
    tel.flapOverspeedBlocked = aircraft.isFlapOverspeedBlocked();
    tel.gearCommandedDown = aircraft.isGearCommandedDown();
    tel.gearDeployProgress = aircraft.getGearDeployProgress();
    tel.gearDeployState = aircraft.getGearDeploymentState();
    tel.gearStatus = damageSystem.getGearStatus();
    tel.healthPercent = damageSystem.getHealthPercent();
    tel.damageSeverity = damageSystem.getSeverity();
    tel.engineStatus = damageSystem.getEngineStatus();
    tel.crashed = crashModeEnabled && damageSystem.isCrashed();
    tel.crashMode = crashModeEnabled;
    tel.lowAltitudeWarning = lowAltWarning;
    tel.gearUpWarning = gearUpApproachWarning;
    tel.nightFactor = nightFactor;
    tel.panelBacklight = effectiveBacklight;
    tel.backlightAuto = autoBacklight;
    tel.extLights = aircraft.getExteriorLights();
    tel.parkingBrake = aircraft.isParkingBrakeEngaged();
    tel.brakePressure01 = aircraft.getBrakePressure01();
    tel.groundStopped = aircraft.isGroundStopped();
    tel.spoilerDeg = aircraft.getSpoilerAngleDeg();
    tel.speedBrakeArmed = aircraft.isSpeedBrakeArmed();
    tel.cockpitStyle = aircraft.getSpec().cockpitStyle;
    tel.engineCount = aircraft.getSpec().engineCount;
    tel.pistonProp = (aircraft.getSpec().engineKind == EngineKind::PistonProp);
    tel.engineRpm = tel.pistonProp ? aircraft.getPropRpm() : 0.0f;
    return tel;
}

CockpitWarningState Cockpit::evaluateWarnings(const CockpitTelemetry& tel) {
    CockpitWarningState w;
    const float iasKts = tel.speedMps * 1.94384f;
    w.stall = (tel.aglAltitudeM > 3.5f) && (iasKts < tel.stallSpeedKts) && !tel.crashed;
    w.overspeed = (iasKts > tel.maxSpeedMps * 1.94384f * 0.91f);
    w.lowEnginePower = (tel.aglAltitudeM > 8.0f) && (tel.enginePower < 0.22f) && (iasKts < 120.0f) && !tel.crashed;
    w.engineDamage = (tel.engineStatus >= EngineStatus::Degraded);
    w.gearUp = tel.gearUpWarning || ((tel.aglAltitudeM > 2.0f && tel.aglAltitudeM < 180.0f && tel.verticalSpeedMps < -2.0f &&
                                      tel.gearDeployState != GearDeploymentState::Down));
    w.flapOverspeed = tel.flapOverspeedBlocked;
    w.highSinkRate = (tel.aglAltitudeM > 2.5f && tel.aglAltitudeM < 240.0f && tel.verticalSpeedMps < -8.5f);
    w.lowAltitude = tel.lowAltitudeWarning || isGpwsCriticalRed(tel.gpwsAlert) ||
                    (tel.gpwsAlert == GpwsWarningType::TooLowTerrain) || (tel.gpwsAlert == GpwsWarningType::DontSink);
    w.lowFuel = (tel.lowFuelWarning || tel.fuelEmpty) && !tel.crashed;
    // Only evaluate engines that the airframe actually has (single-engine types ignore the unused slot).
    const int activeEngines = (tel.engineCount == 1) ? 1 : 2;
    bool anyEngineOut = false;
    for (int e = 0; e < activeEngines; ++e) {
        const EngineLifecycleState st = tel.engineStates[static_cast<size_t>(e)];
        if (st == EngineLifecycleState::Failed || st == EngineLifecycleState::Off) anyEngineOut = true;
    }
    w.engineOut = anyEngineOut && !tel.crashed;
    return w;
}

void Cockpit::adjustBacklightPreset() {
    m_backlightPresetIdx = (m_backlightPresetIdx + 1) % 5;
}

void Cockpit::setBacklightPreset(int levelIndex) {
    m_backlightPresetIdx = std::clamp(levelIndex, 0, 4);
}

float Cockpit::getEffectiveBacklight(float nightFactor) const {
    static constexpr std::array<float, 5> kLevels{ 0.0f, 0.28f, 0.55f, 0.82f, 1.00f };
    if (m_backlightPresetIdx == 0) {
        return glm::mix(0.24f, 0.86f, std::clamp(nightFactor, 0.0f, 1.0f));
    }
    return kLevels[static_cast<size_t>(m_backlightPresetIdx)];
}

void Cockpit::render(const Shader& aircraftShader,
                     const glm::mat4& aircraftModelMtx,
                     const glm::mat4& viewMtx,
                     const glm::mat4& projMtx,
                     const glm::vec3& cameraRelPos,
                     const glm::vec3& sunDir,
                     const glm::vec3& lightColor,
                     const glm::vec3& ambientColor,
                     const CockpitTelemetry& tel,
                     CockpitControlId hoveredControl) const {
    aircraftShader.use();
    aircraftShader.setBool("uHasTexture", false);
    aircraftShader.setFloat("uNightFactor", tel.nightFactor);
    aircraftShader.setFloat("uAcBeamAlpha", 0.0f);
    // Soft cabin bounce light: keeps the interior materials readable in daylight and dims them at night.
    const glm::vec3 cabinAmbient = ambientColor * (1.0f + 0.55f * (1.0f - 0.7f * tel.nightFactor)) +
                                   glm::vec3(0.050f, 0.046f, 0.042f) * (1.0f - 0.72f * tel.nightFactor);
    aircraftShader.setVec3("uAmbientColor", cabinAmbient);

    const StyleLayout lay = layoutFor(m_style);
    const glm::mat4 baseM = aircraftModelMtx * glm::translate(glm::mat4(1.0f), m_origin);
    // Passenger-cabin geometry is only drawn when the camera is inside the cabin volume.
    // aircraftModelMtx is camera-relative: translation = aircraft origin relative to camera.
    (void)cameraRelPos; // camera position is derived from the camera-relative model matrix
    const glm::vec3 acRel = glm::vec3(aircraftModelMtx[3]);
    const glm::vec3 camLocal = glm::transpose(glm::mat3(aircraftModelMtx)) * (-acRel) - m_origin;
    const bool cabinVisible = (camLocal.x > -2.0f && camLocal.x < 2.0f && camLocal.z > -1.3f && camLocal.z < 9.0f);

    const auto drawPart = [&](const CockpitPartMesh& p, const glm::mat4& localMtx,
                              const glm::vec3& extraEmissive = glm::vec3(0.0f),
                              const glm::vec3* overrideDiffuse = nullptr) {
        if (p.vao == 0 || p.indexCount == 0) return;
        const glm::mat4 modelM = baseM * localMtx;
        aircraftShader.setMat4("uModel", modelM);
        aircraftShader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(modelM))));
        aircraftShader.setVec3("uMatDiffuse", overrideDiffuse ? *overrideDiffuse : p.diffuse);
        aircraftShader.setVec3("uMatSpecular", p.specular);
        aircraftShader.setFloat("uMatShininess", p.shininess);
        aircraftShader.setInt("uAcMatKind", p.matKind);
        aircraftShader.setVec3("uMatEmissive", p.emissive + extraEmissive);
        glBindVertexArray(p.vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(p.indexCount), GL_UNSIGNED_INT, nullptr);
    };

    const float nightFlood = tel.nightFactor * (0.22f + 0.78f * tel.panelBacklight);
    const glm::vec3 subtlePanelGlow = glm::vec3(0.055f, 0.085f, 0.110f) * nightFlood;
    const glm::vec3 subtleCtrlGlow = glm::vec3(0.036f, 0.056f, 0.074f) * nightFlood;
    // The Cessna 172 cabin is a small, sun-lit enclosure: add a warm daytime bounce term so the
    // headliner, seats and trim stay readable when they face away from the sun.
    glm::vec3 staticGlow = subtlePanelGlow;
    if (m_style == CockpitStyle::Cessna) {
        staticGlow += glm::vec3(0.17f, 0.165f, 0.155f) * (1.0f - 0.55f * tel.nightFactor);
    }
    for (const CockpitPartMesh& p : m_staticParts) {
        if (p.cabinOnly && !cabinVisible) continue;
        drawPart(p, glm::mat4(1.0f), staticGlow);
    }

    // Animated flight controls
    const float pitchPullZ = tel.pitchInput * 0.048f;
    const float rollWheelDeg = tel.rollInput * 52.0f;
    if (lay.showYoke) {
        const int yokeCount = lay.dualControls ? 2 : 1;
        for (int yi = 0; yi < yokeCount; ++yi) {
            const glm::vec3 colBase = (yi == 0) ? lay.yokeColBase
                : glm::vec3(lay.yoke2X, lay.yokeColBase.y, lay.yokeColBase.z);
            const glm::vec3 wheelBase = (yi == 0) ? lay.yokeWheel
                : glm::vec3(lay.yoke2X, lay.yokeWheel.y, lay.yokeWheel.z);
            // Column mesh is authored at x=0 around the legacy pivot; translate it to this crew station.
            const glm::vec3 colAuthored(0.0f, 0.25f, -3.12f);
            glm::mat4 yokeColM = glm::translate(glm::mat4(1.0f), colBase);
            yokeColM = glm::rotate(yokeColM, glm::radians(pitchPullZ * 220.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            yokeColM = glm::translate(yokeColM, -colAuthored);
            drawPart(m_yokeColumnMesh, yokeColM, subtleCtrlGlow);

            glm::mat4 yokeWheelM = glm::translate(glm::mat4(1.0f), wheelBase + glm::vec3(0.0f, 0.0f, pitchPullZ));
            yokeWheelM = glm::rotate(yokeWheelM, glm::radians(-rollWheelDeg), glm::vec3(0.0f, 0.0f, 1.0f));
            drawPart(m_yokeWheelMesh, yokeWheelM, subtleCtrlGlow);
        }
    }
    if (lay.showSideStick || lay.showCenterStick) {
        // Airbus side-sticks: captain stick on the left console, mirrored first-officer stick on the right
        const int stickCount = lay.dualSideSticks ? 2 : 1;
        for (int si = 0; si < stickCount; ++si) {
            glm::vec3 sp = lay.stickPos;
            if (si == 1) sp.x = -sp.x;
            glm::mat4 stickM = glm::translate(glm::mat4(1.0f), sp);
            stickM = glm::rotate(stickM, glm::radians(-tel.pitchInput * 14.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            stickM = glm::rotate(stickM, glm::radians(-tel.rollInput * 16.0f), glm::vec3(0.0f, 0.0f, 1.0f));
            drawPart(m_sidestickMesh, stickM, subtleCtrlGlow);
        }
    }

    // Boeing 737 windshield wipers: one arm and blade per front pane, pivoting at the outer
    // lower corner of the pane and sweeping up across the glass. Parked at 12 deg, full
    // sweep at 68 deg. The glass shader clears the same swept band of rain.
    if (m_style == CockpitStyle::Boeing) {
        const glm::vec3 upT(0.0f, 0.490f, 0.872f);
        const glm::vec3 inward(0.0f, -0.872f, 0.490f);
        const float sweepRad[2] = {
            glm::mix(0.21f, 1.19f, std::clamp(tel.wiperAngleL, 0.0f, 1.0f)),
            glm::mix(0.21f, 1.19f, std::clamp(tel.wiperAngleR, 0.0f, 1.0f))
        };
        for (int s = 0; s < 2; ++s) {
            const float sx = (s == 0) ? -1.0f : +1.0f;
            const glm::vec3 pivot(sx * 0.985f, 0.745f, -3.665f);
            glm::mat4 B(1.0f);
            B[0] = glm::vec4(-sx, 0.0f, 0.0f, 0.0f); // toward the centre post
            B[1] = glm::vec4(upT, 0.0f);             // up along the glass
            B[2] = glm::vec4(inward, 0.0f);          // toward the cabin
            B[3] = glm::vec4(pivot + inward * 0.026f, 1.0f);
            const glm::mat4 wiperM = B * glm::rotate(glm::mat4(1.0f), sweepRad[s], glm::vec3(0.0f, 0.0f, 1.0f));
            drawPart(m_wiperArmMesh, wiperM, subtleCtrlGlow);
            drawPart(m_wiperBladeMesh, wiperM, subtleCtrlGlow);
        }

        // Overhead three-position wiper switch (OFF / SLOW / FAST)
        if (glm::length(lay.wiperSwitch) > 0.01f) {
            const int wm = std::clamp(tel.wiperMode, 0, 2);
            glm::mat4 wM = glm::translate(glm::mat4(1.0f), lay.wiperSwitch);
            wM = glm::rotate(wM, glm::radians(wm == 0 ? 30.0f : ((wm == 1) ? 0.0f : -30.0f)), glm::vec3(0.0f, 0.0f, 1.0f));
            const glm::vec3 wDiff = (wm == 0) ? glm::vec3(0.24f, 0.26f, 0.29f) : glm::vec3(0.88f, 0.74f, 0.30f);
            const glm::vec3 wGlow = (wm == 0)
                ? glm::vec3(0.02f, 0.03f, 0.04f) * nightFlood
                : ((wm == 1) ? glm::vec3(0.80f, 0.52f, 0.12f) : glm::vec3(0.30f, 0.74f, 0.34f)) * (0.35f + 0.65f * tel.panelBacklight);
            drawPart(m_wiperSwitchMesh, wM,
                     wGlow + ((hoveredControl == CockpitControlId::WiperSwitch) ? glm::vec3(0.08f, 0.20f, 0.22f) : glm::vec3(0.0f)), &wDiff);
        }
    }

    const float pedalShiftZ = tel.yawInput * 0.042f;
    drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(lay.pedalX - 0.14f, lay.pedalY, lay.pedalZ - pedalShiftZ)), subtleCtrlGlow);
    drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(lay.pedalX + 0.14f, lay.pedalY, lay.pedalZ + pedalShiftZ)), subtleCtrlGlow);
    if (lay.dualControls) {
        drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(lay.pedal2X + 0.14f, lay.pedalY, lay.pedalZ - pedalShiftZ)), subtleCtrlGlow);
        drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(lay.pedal2X - 0.14f, lay.pedalY, lay.pedalZ + pedalShiftZ)), subtleCtrlGlow);
    }

    const float thrTravelZ = glm::mix(+0.10f, -0.10f, tel.throttle);
    const glm::vec3 hoverEmis(0.08f, 0.20f, 0.22f);
    drawPart(m_throttleKnobMesh,
             glm::translate(glm::mat4(1.0f), lay.throttle + glm::vec3(0.0f, 0.0f, thrTravelZ)),
             subtleCtrlGlow + ((hoveredControl == CockpitControlId::ThrottleLever) ? hoverEmis : glm::vec3(0.0f)));

    const float flapFrac = std::clamp(tel.flapAngleDeg / 30.0f, 0.0f, 1.0f);
    const float flapZ = glm::mix(-0.09f, +0.09f, flapFrac);
    drawPart(m_flapKnobMesh,
             glm::translate(glm::mat4(1.0f), lay.flap + glm::vec3(0.0f, 0.0f, flapZ)),
             subtleCtrlGlow + ((hoveredControl == CockpitControlId::FlapLever) ? hoverEmis : glm::vec3(0.0f)));

    if (lay.showGearLever) {
        const float gearTiltDeg = glm::mix(-24.0f, +24.0f, tel.gearDeployProgress);
        const glm::vec3 gearLedColor = (tel.gearStatus == GearStatus::Damaged || tel.gearStatus == GearStatus::Collapsed)
            ? glm::vec3(0.55f, 0.20f, 0.05f)
            : ((tel.gearDeployState == GearDeploymentState::Moving)
                ? glm::vec3(0.48f, 0.32f, 0.04f)
                : (tel.gearDeployState == GearDeploymentState::Down ? glm::vec3(0.08f, 0.45f, 0.14f) : glm::vec3(0.45f, 0.08f, 0.08f)));
        glm::mat4 gearM = lay.gearOnPanel
            ? (lay.panel * glm::translate(glm::mat4(1.0f), lay.gear))
            : glm::translate(glm::mat4(1.0f), lay.gear);
        gearM = glm::rotate(gearM, glm::radians(-gearTiltDeg), glm::vec3(1.0f, 0.0f, 0.0f));
        drawPart(m_gearKnobMesh, gearM,
                 gearLedColor * (0.4f + 0.6f * tel.panelBacklight) +
                     ((hoveredControl == CockpitControlId::GearLever) ? hoverEmis : glm::vec3(0.0f)));
    }

    drawPart(m_dimmerKnobMesh,
             glm::translate(glm::mat4(1.0f), lay.dimmer),
             glm::vec3(0.04f, 0.10f, 0.12f) * tel.panelBacklight +
                 ((hoveredControl == CockpitControlId::LightingDimmer) ? hoverEmis : glm::vec3(0.0f)));

    // Parking Brake T-Handle on the sub-console
    {
        glm::mat4 pbM = glm::translate(glm::mat4(1.0f), lay.parkBrake);
        pbM = glm::rotate(pbM, glm::radians(tel.parkingBrake ? +26.0f : -12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 pbEmis = tel.parkingBrake
            ? glm::vec3(0.55f, 0.22f, 0.04f) * (0.4f + 0.6f * tel.panelBacklight)
            : glm::vec3(0.02f, 0.08f, 0.04f) * tel.panelBacklight;
        drawPart(m_parkingBrakeMesh, pbM,
                 pbEmis + ((hoveredControl == CockpitControlId::ParkingBrakeLever) ? hoverEmis : glm::vec3(0.0f)));
    }

    // Boeing 737 speed brake lever on the centre pedestal (armed / deployed state)
    if (lay.hasSpeedBrakeLever) {
        const float sbFrac = glm::clamp(tel.spoilerDeg / 45.0f, 0.0f, 1.0f);
        const float sbZ = glm::mix(-0.075f, +0.065f, sbFrac);
        glm::mat4 sbM = glm::translate(glm::mat4(1.0f), lay.speedBrake + glm::vec3(0.0f, 0.0f, sbZ));
        sbM = glm::rotate(sbM, glm::radians(-18.0f * sbFrac), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 sbEmis = (tel.speedBrakeArmed || tel.spoilerDeg > 1.0f)
            ? glm::vec3(0.55f, 0.34f, 0.04f) * (0.35f + 0.65f * tel.panelBacklight)
            : glm::vec3(0.0f);
        drawPart(m_speedBrakeMesh, sbM,
                 subtleCtrlGlow + sbEmis + ((hoveredControl == CockpitControlId::SpeedBrakeLever) ? hoverEmis : glm::vec3(0.0f)));
    }

    // Engine starter/cutoff switches (single switch on single-engine fighters)
    {
        const int swCount = (tel.engineCount == 1) ? 1 : 2;
        for (int e = 0; e < swCount; ++e) {
            const EngineLifecycleState st = tel.engineStates[static_cast<size_t>(e)];
            const bool isOn = (st == EngineLifecycleState::Running || st == EngineLifecycleState::Starting);
            const bool onOverhead = (lay.overheadEngCount > 1);
            const glm::vec3 swPos = onOverhead ? lay.overheadEngSw[e] : lay.engSw[e];
            glm::mat4 swM = glm::translate(glm::mat4(1.0f), swPos);
            if (onOverhead) swM = glm::scale(swM, glm::vec3(0.82f));
            swM = glm::rotate(swM, glm::radians(isOn ? -18.0f : +18.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            glm::vec3 swGlow(0.08f, 0.08f, 0.09f);
            if (st == EngineLifecycleState::Running)       swGlow = glm::vec3(0.10f, 0.45f, 0.18f);
            else if (st == EngineLifecycleState::Starting) swGlow = glm::vec3(0.10f, 0.40f, 0.55f);
            else if (st == EngineLifecycleState::Failed)   swGlow = glm::vec3(0.55f, 0.08f, 0.06f);
            const CockpitControlId swId = (e == 0) ? CockpitControlId::Engine1Switch : CockpitControlId::Engine2Switch;
            drawPart(m_engineSwitchMesh, swM,
                     swGlow * (0.4f + 0.6f * tel.panelBacklight) + ((hoveredControl == swId) ? hoverEmis : glm::vec3(0.0f)));
        }
    }

    // Overhead panel light switches (business jet): each toggles a real exterior light circuit
    if (lay.overheadLightCount > 0) {
        const bool swOn[6] = {
            tel.extLights.landingLights, tel.extLights.taxiLights, tel.extLights.parkingLights,
            tel.extLights.navLights, tel.extLights.strobeLights, tel.extLights.beaconLight
        };
        for (int s = 0; s < lay.overheadLightCount && s < 6; ++s) {
            const bool on = swOn[s];
            glm::mat4 swM = glm::translate(glm::mat4(1.0f), lay.overheadLights[s]);
            swM = glm::scale(swM, glm::vec3(0.68f));
            swM = glm::rotate(swM, glm::radians(on ? -16.0f : +16.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            const glm::vec3 swDiff = on ? glm::vec3(0.92f, 0.72f, 0.30f) : glm::vec3(0.20f, 0.21f, 0.24f);
            const glm::vec3 swGlow = on ? glm::vec3(0.95f, 0.66f, 0.22f) * (0.35f + 0.65f * tel.panelBacklight)
                                        : glm::vec3(0.02f, 0.03f, 0.04f) * nightFlood;
            const CockpitControlId sid = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::ExtLightLanding) + s);
            drawPart(m_engineSwitchMesh, swM,
                     swGlow + ((hoveredControl == sid) ? hoverEmis : glm::vec3(0.0f)), &swDiff);
        }
    }

    // Autopilot Mode Control Panel (MCP) illuminated pushbuttons
    if (m_style != CockpitStyle::Airbus && m_style != CockpitStyle::Cessna) {
        const glm::mat4 pan = lay.mcpMat;
        const std::array<bool, 6> activeFlags{{
            tel.apState.master,
            tel.apState.master && tel.apState.lateral == ApLateralMode::HeadingHold,
            tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold,
            tel.apState.master && tel.apState.vertical == ApVerticalMode::VerticalSpeed,
            tel.apState.master && tel.apState.lateral == ApLateralMode::NavGps,
            tel.apState.master && tel.apState.lateral == ApLateralMode::ApproachIls
        }};
        for (int b = 0; b < 6; ++b) {
            const float bx = lay.mcpX0 + static_cast<float>(b) * lay.mcpStep;
            const bool act = activeFlags[static_cast<size_t>(b)];
            const CockpitControlId bid = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::McpAp) + b);
            const glm::vec3 btnCol = act ? glm::vec3(0.16f, 0.72f, 0.34f) : glm::vec3(0.24f, 0.27f, 0.32f);
            const glm::vec3 btnGlow = act
                ? glm::vec3(0.10f, 0.48f, 0.18f) * (0.45f + 0.55f * tel.panelBacklight)
                : glm::vec3(0.02f, 0.04f, 0.06f) * nightFlood;
            drawPart(m_mcpButtonMesh,
                     pan * glm::translate(glm::mat4(1.0f), glm::vec3(bx, lay.mcpY, 0.021f)),
                     btnGlow + ((hoveredControl == bid) ? hoverEmis : glm::vec3(0.0f)),
                     &btnCol);
        }
    }

    // Avionics glass: all displays in one draw call, then the transparent HUD combiner for fighters
    if (m_screenVao != 0 && m_displayTex != 0 && m_panel3DShader.isValid()) {
        m_panel3DShader.use();
        m_panel3DShader.setMat4("uModel", baseM);
        m_panel3DShader.setMat4("uView", viewMtx);
        m_panel3DShader.setMat4("uProjection", projMtx);
        m_panel3DShader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(baseM))));
        m_panel3DShader.setVec3("uSunDir", sunDir);
        m_panel3DShader.setVec3("uSunColor", lightColor);
        m_panel3DShader.setVec3("uAmbientColor", ambientColor);
        m_panel3DShader.setFloat("uBacklight", tel.panelBacklight);
        m_panel3DShader.setFloat("uNightFactor", tel.nightFactor);
        m_panel3DShader.setFloat("uHudGlass", 0.0f);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, m_displayTex);
        m_panel3DShader.setInt("uDisplayTex", 0);

        glBindVertexArray(m_screenVao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_screenIndexCount), GL_UNSIGNED_INT, nullptr);

        if (m_style == CockpitStyle::Fighter && m_hudVao != 0 && m_hudIndexCount > 0) {
            // HUD symbology: only glyph pixels survive the shader discard, so they blend over the scene
            // and keep their depth against the sky/terrain passes that render later in the frame.
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            m_panel3DShader.setFloat("uHudGlass", 1.0f);
            glBindVertexArray(m_hudVao);
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_hudIndexCount), GL_UNSIGNED_INT, nullptr);
            m_panel3DShader.setFloat("uHudGlass", 0.0f);
            glDisable(GL_BLEND);
        }
    }

    glBindVertexArray(0);
}

CockpitRayHit Cockpit::pickControlAtScreenPos(double mouseX,
                                              double mouseY,
                                              int screenWidth,
                                              int screenHeight,
                                              const glm::mat4& aircraftModelMtx,
                                              const glm::mat4& viewMtx,
                                              const glm::mat4& projMtx) const {
    CockpitRayHit bestHit;
    if (screenWidth <= 0 || screenHeight <= 0) return bestHit;

    const StyleLayout lay = layoutFor(m_style);

    const float ndcX = (2.0f * static_cast<float>(mouseX) / static_cast<float>(screenWidth)) - 1.0f;
    const float ndcY = 1.0f - (2.0f * static_cast<float>(mouseY) / static_cast<float>(screenHeight));

    const glm::mat4 invVp = glm::inverse(projMtx * viewMtx);
    glm::vec4 pNear = invVp * glm::vec4(ndcX, ndcY, -1.0f, 1.0f);
    glm::vec4 pFar  = invVp * glm::vec4(ndcX, ndcY,  1.0f, 1.0f);
    pNear /= pNear.w;
    pFar  /= pFar.w;

    // Transform the world-space cursor ray into the cockpit-local frame.
    const glm::mat4 invModel = glm::inverse(aircraftModelMtx);
    const glm::vec3 rayOrig = glm::vec3(invModel * pNear) - m_origin;
    const glm::vec3 rayEnd  = glm::vec3(invModel * pFar) - m_origin;
    const glm::vec3 rayDir  = glm::normalize(rayEnd - rayOrig);

    float bestT = std::numeric_limits<float>::max();

    auto testAabb = [&](const glm::vec3& bMin, const glm::vec3& bMax, float& outT) -> bool {
        float tMin = 0.02f;
        float tMax = 4.0f;
        for (int axis = 0; axis < 3; ++axis) {
            const float d = rayDir[axis];
            if (std::abs(d) < 1e-6f) {
                if (rayOrig[axis] < bMin[axis] || rayOrig[axis] > bMax[axis]) return false;
            } else {
                float t0 = (bMin[axis] - rayOrig[axis]) / d;
                float t1 = (bMax[axis] - rayOrig[axis]) / d;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) return false;
            }
        }
        outT = tMin;
        return true;
    };
    const auto testBox = [&](const glm::vec3& center, const glm::vec3& half,
                             CockpitControlId id, const char* label) {
        float t = 0.0f;
        if (testAabb(center - half, center + half, t) && t < bestT) {
            bestT = t;
            bestHit.control = id;
            bestHit.distance = t;
            bestHit.label = label;
        }
    };

    // 1. Throttle lever
    {
        float t = 0.0f;
        if (testAabb(lay.throttle - glm::vec3(0.06f, 0.09f, 0.11f), lay.throttle + glm::vec3(0.06f, 0.09f, 0.11f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::ThrottleLever;
            bestHit.distance = t;
            const glm::vec3 hitPt = rayOrig + rayDir * t;
            const float z0 = lay.throttle.z + 0.10f, z1 = lay.throttle.z - 0.10f;
            bestHit.suggestedThrottle01 = std::clamp((z0 - hitPt.z) / (z0 - z1), 0.0f, 1.0f);
            bestHit.label = "THROTTLE LEVER (CLICK/DRAG)";
        }
    }

    // 2. Flap lever
    testBox(lay.flap, glm::vec3(0.045f, 0.09f, 0.10f), CockpitControlId::FlapLever, "FLAP LEVER (CLICK TO CYCLE)");

    // 3. Landing gear lever (panel-mounted or centre-pedestal-mounted)
    if (lay.showGearLever) {
        const glm::vec3 gCenter = lay.gearOnPanel ? glm::vec3(lay.panel * glm::vec4(lay.gear, 1.0f)) : lay.gear;
        testBox(gCenter, glm::vec3(0.06f, 0.08f, 0.07f), CockpitControlId::GearLever, "LANDING GEAR LEVER (CLICK TO TOGGLE)");
    }

    // 4. Instrument dimmer knob
    testBox(lay.dimmer, glm::vec3(0.05f, 0.055f, 0.05f), CockpitControlId::LightingDimmer, "INSTRUMENT DIMMER [K]");

    // 4b. Parking brake lever + engine start switches (overhead on the 737, pedestal on others)
    testBox(lay.parkBrake, glm::vec3(0.05f, 0.065f, 0.075f), CockpitControlId::ParkingBrakeLever, "PARKING BRAKE LEVER [\\]");
    if (lay.hasSpeedBrakeLever) {
        testBox(lay.speedBrake, glm::vec3(0.045f, 0.085f, 0.085f), CockpitControlId::SpeedBrakeLever, "SPEED BRAKE LEVER (CLICK or '[')");
    }
    {
        const bool onOverhead = (lay.overheadEngCount > 1);
        const glm::vec3 sw0 = onOverhead ? lay.overheadEngSw[0] : lay.engSw[0];
        const glm::vec3 sw1 = onOverhead ? lay.overheadEngSw[1] : lay.engSw[1];
        const glm::vec3 swHalf = onOverhead ? glm::vec3(0.04f, 0.045f, 0.045f) : glm::vec3(0.029f, 0.05f, 0.045f);
        testBox(sw0, swHalf, CockpitControlId::Engine1Switch, onOverhead ? "ENGINE 1 START LEVER [8]" : "ENGINE 1 MASTER [8]");
        if (glm::length(lay.engSw[1] - lay.engSw[0]) > 0.01f || onOverhead) {
            testBox(sw1, swHalf, CockpitControlId::Engine2Switch, onOverhead ? "ENGINE 2 START LEVER [9]" : "ENGINE 2 MASTER [9]");
        }
    }

    // 4c. Autopilot MCP pushbuttons (not used on the Airbus FCU: its mode keys are the
    // textured cells on the FCU readout strip, picked in 4c-2; the Cessna 172 has no autopilot).
    if (m_style != CockpitStyle::Airbus && m_style != CockpitStyle::Cessna) {
        const glm::mat4 panM = lay.mcpMat;
        static const char* kMcpLabels[6] = {
            "AP MASTER [U]", "AP HDG HOLD [Y]", "AP ALT HOLD [J]",
            "AP VS HOLD [;]", "AP GPS NAV [X]", "AP ILS APR [F3]"
        };
        for (int b = 0; b < 6; ++b) {
            const float bx = lay.mcpX0 + static_cast<float>(b) * lay.mcpStep;
            const glm::vec3 c = glm::vec3(panM * glm::vec4(bx, lay.mcpY, 0.022f, 1.0f));
            float t = 0.0f;
            if (testAabb(c - glm::vec3(0.021f, 0.020f, 0.024f), c + glm::vec3(0.021f, 0.020f, 0.024f), t) && t < bestT) {
                bestT = t;
                bestHit.control = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::McpAp) + b);
                bestHit.distance = t;
                bestHit.label = kMcpLabels[b];
            }
        }
    }

    // 4c-2. Airbus FCU readout quad: value windows (left half - / right half +) and mode cells.
    // Atlas layout (1014 x 96 at 4,410): value windows y+3..y+45 (v >= 0.50), mode row y+49..y+93
    // (v <= 0.48).
    if (m_style == CockpitStyle::Airbus) {
        const glm::mat4 fcuM = lay.mcpMat;
        const glm::vec3 fcuC = glm::vec3(fcuM * glm::vec4(lay.mcpQuadCx, lay.mcpQuadCy, 0.004f, 1.0f));
        const glm::vec3 fcuN = glm::normalize(glm::mat3(fcuM) * glm::vec3(0.0f, 0.0f, 1.0f));
        const float denom = glm::dot(rayDir, fcuN);
        if (std::abs(denom) > 1e-5f) {
            const float tHit = glm::dot(fcuC - rayOrig, fcuN) / denom;
            if (tHit > 0.02f && tHit < bestT) {
                const glm::vec3 hit = rayOrig + rayDir * tHit;
                const glm::vec3 loc = glm::vec3(glm::inverse(fcuM) * glm::vec4(hit, 1.0f));
                const float u = (loc.x - (lay.mcpQuadCx - lay.mcpQuadHalfW)) / (2.0f * lay.mcpQuadHalfW);
                const float v = (loc.y - (lay.mcpQuadCy - lay.mcpQuadHalfH)) / (2.0f * lay.mcpQuadHalfH);
                if (u >= 0.0f && u <= 1.0f && v >= 0.0f && v <= 1.0f) {
                    // Atlas region 350 x 96 at (4,410): same constants as drawAirbusFcu().
                    if (v >= 0.50f) {
                        const float uPx = u * 350.0f;
                        const float winW = (350.0f - 5.0f * 3.0f) / 4.0f;
                        for (int win = 0; win < 4; ++win) {
                            const float wx0 = 3.0f + static_cast<float>(win) * (winW + 3.0f);
                            if (uPx < wx0 || uPx > wx0 + winW) continue;
                            const bool dec = (uPx - wx0) < winW * 0.5f;
                            static const CockpitControlId kDec[4] = { CockpitControlId::FcuSpdDown, CockpitControlId::FcuHdgDown,
                                                                      CockpitControlId::FcuAltDown, CockpitControlId::FcuVsDown };
                            static const CockpitControlId kInc[4] = { CockpitControlId::FcuSpdUp, CockpitControlId::FcuHdgUp,
                                                                      CockpitControlId::FcuAltUp, CockpitControlId::FcuVsUp };
                            static const char* kDecLbl[4] = { "FCU SPEED -5 KT", "FCU HEADING -5 DEG",
                                                              "FCU ALTITUDE -500 FT", "FCU V/S -100 FPM" };
                            static const char* kIncLbl[4] = { "FCU SPEED +5 KT", "FCU HEADING +5 DEG",
                                                              "FCU ALTITUDE +500 FT", "FCU V/S +100 FPM" };
                            bestT = tHit;
                            bestHit.distance = tHit;
                            bestHit.control = dec ? kDec[win] : kInc[win];
                            bestHit.label = dec ? kDecLbl[win] : kIncLbl[win];
                            break;
                        }
                    } else if (v <= 0.47f && v >= 0.01f) {
                        const float cellW = (350.0f - 6.0f) / 7.0f;
                        const int cell = static_cast<int>((u * 350.0f - 3.0f) / cellW);
                        if (cell >= 0 && cell < 6) {
                            static const char* kFcuModeLbl[6] = { "FCU AP [U]", "FCU HDG [Y]", "FCU ALT [J]",
                                                                  "FCU V/S [;]", "FCU NAV [X]", "FCU APPR [F3]" };
                            bestT = tHit;
                            bestHit.distance = tHit;
                            bestHit.control = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::McpAp) + cell);
                            bestHit.label = kFcuModeLbl[cell];
                        } else if (cell == 6) {
                            bestT = tHit;
                            bestHit.distance = tHit;
                            bestHit.control = CockpitControlId::FcuAthr;
                            bestHit.label = "FCU A/THR SPEED [F4]";
                        }
                    }
                }
            }
        }
    }

    // 4d. Overhead panel light switches (business jet)
    if (lay.overheadLightCount > 0) {
        static const char* kOhLabels[6] = {
            "OVERHEAD: LANDING LIGHTS [/]", "OVERHEAD: TAXI LIGHTS [']",
            "OVERHEAD: PARKING LIGHTS [7]", "OVERHEAD: NAV LIGHTS [~]",
            "OVERHEAD: STROBE LIGHTS [HOME]", "OVERHEAD: BEACON LIGHT [END]"
        };
        for (int s = 0; s < lay.overheadLightCount && s < 6; ++s) {
            float t = 0.0f;
            if (testAabb(lay.overheadLights[s] - glm::vec3(0.035f, 0.042f, 0.045f),
                         lay.overheadLights[s] + glm::vec3(0.035f, 0.030f, 0.045f), t) && t < bestT) {
                bestT = t;
                bestHit.distance = t;
                bestHit.control = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::ExtLightLanding) + s);
                bestHit.label = kOhLabels[s];
            }
        }
    }
    if (glm::length(lay.wiperSwitch) > 0.01f) {
        testBox(lay.wiperSwitch, glm::vec3(0.055f, 0.065f, 0.055f), CockpitControlId::WiperSwitch,
                "WINDSHIELD WIPERS: OFF / SLOW / FAST [F12]");
    }

    // 5. Panel displays: full page/tab/switch picking on the business jet, page cycle on glass flight decks
    if (m_style == CockpitStyle::BusinessJet) {
        const glm::mat4 panMtx = lay.panel;
        const glm::mat4 invPan = glm::inverse(panMtx);
        const glm::vec3 pOrig = glm::vec3(invPan * glm::vec4(rayOrig, 1.0f));
        const glm::vec3 pEnd  = glm::vec3(invPan * glm::vec4(rayEnd,  1.0f));
        const glm::vec3 pDir  = pEnd - pOrig;
        if (std::abs(pDir.z) > 1e-5f) {
            const float planeT = (0.002f - pOrig.z) / pDir.z;
            if (planeT > 0.02f && planeT < bestT) {
                const glm::vec3 hitPan = pOrig + pDir * planeT;
                const glm::vec3 hitLocal = glm::vec3(panMtx * glm::vec4(hitPan, 1.0f));
                const float localT = glm::length(hitLocal - rayOrig);
                const bool onMfd = (hitPan.x >= -0.092f && hitPan.x <= 0.092f && hitPan.y >= -0.078f && hitPan.y <= 0.130f);
                const bool onPfdNd = (((hitPan.x >= -0.428f && hitPan.x <= -0.107f) || (hitPan.x >= 0.107f && hitPan.x <= 0.428f)) &&
                                      hitPan.y >= -0.072f && hitPan.y <= 0.132f);
                if (onPfdNd && localT < bestT) {
                    bestT = localT;
                    bestHit.distance = localT;
                    bestHit.control = CockpitControlId::MfdModeButton;
                    bestHit.label = "PFD/ND PAGE CYCLE [TAB]";
                } else if (onMfd && localT < bestT) {
                    bestT = localT;
                    bestHit.distance = localT;
                    const float ax = 646.0f + ((hitPan.x + 0.092f) / 0.184f) * 372.0f;
                    const float ay = 6.0f + ((0.130f - hitPan.y) / 0.208f) * 420.0f;

                    bool matched = false;
                    if (ay >= 10.0f && ay <= 38.0f) {
                        static constexpr CockpitControlId kTabIds[4] = {
                            CockpitControlId::MfdTab0, CockpitControlId::MfdTab1,
                            CockpitControlId::MfdTab2, CockpitControlId::MfdTab3
                        };
                        static const char* kTabLabels[4] = {
                            "MFD: ENG/FUEL", "MFD: GPS MAP", "MFD: AP/ILS", "MFD: EXT LIGHTS"
                        };
                        for (int t = 0; t < 4; ++t) {
                            const float tx = 656.0f + static_cast<float>(t) * 75.0f;
                            if (ax >= tx && ax <= tx + 70.0f) {
                                bestHit.control = kTabIds[t];
                                bestHit.label = kTabLabels[t];
                                matched = true;
                                break;
                            }
                        }
                    }
                    if (!matched && m_mfdPage == 3) {
                        if (ax >= 660.0f && ax <= 1004.0f) {
                            if (ay >= 64.0f && ay <= 316.0f) {
                                const int row = static_cast<int>((ay - 66.0f) / 42.0f);
                                static constexpr CockpitControlId kSwIds[6] = {
                                    CockpitControlId::ExtLightLanding, CockpitControlId::ExtLightTaxi,
                                    CockpitControlId::ExtLightParking, CockpitControlId::ExtLightNav,
                                    CockpitControlId::ExtLightStrobe,  CockpitControlId::ExtLightBeacon
                                };
                                static const char* kSwLabels[6] = {
                                    "TOGGLE LANDING LIGHTS [/]", "TOGGLE TAXI LIGHTS [']",
                                    "TOGGLE PARKING LIGHTS [7]", "TOGGLE NAV LIGHTS [~]",
                                    "TOGGLE STROBE LIGHTS [HOME]", "TOGGLE BEACON LIGHT [END]"
                                };
                                if (row >= 0 && row < 6) {
                                    bestHit.control = kSwIds[row];
                                    bestHit.label = kSwLabels[row];
                                    matched = true;
                                }
                            } else if (ay >= 348.0f && ay <= 394.0f) {
                                bestHit.control = CockpitControlId::MfdParkingBrake;
                                bestHit.label = "TOGGLE PARKING BRAKE [\\]";
                                matched = true;
                            }
                        }
                    }
                    if (!matched) {
                        bestHit.control = CockpitControlId::MfdModeButton;
                        bestHit.label = "MFD PAGE CYCLE [TAB]";
                    }
                }
            }
        }
    } else if (m_style != CockpitStyle::Cessna) {
        const glm::mat4 panMtx = lay.panel;
        const glm::mat4 invPan = glm::inverse(panMtx);
        const glm::vec3 pOrig = glm::vec3(invPan * glm::vec4(rayOrig, 1.0f));
        const glm::vec3 pEnd  = glm::vec3(invPan * glm::vec4(rayEnd,  1.0f));
        const glm::vec3 pDir  = pEnd - pOrig;
        if (std::abs(pDir.z) > 1e-5f) {
            const float planeT = (0.002f - pOrig.z) / pDir.z;
            if (planeT > 0.02f && planeT < bestT) {
                const glm::vec3 hitPan = pOrig + pDir * planeT;
                const glm::vec3 hitLocal = glm::vec3(panMtx * glm::vec4(hitPan, 1.0f));
                const float localT = glm::length(hitLocal - rayOrig);
                bool onDisplay = false;
                if (m_style == CockpitStyle::Fighter) {
                    onDisplay = (std::abs(hitPan.x + 0.175f) <= 0.165f && std::abs(hitPan.y) <= 0.143f) ||
                                (std::abs(hitPan.x - 0.175f) <= 0.165f && std::abs(hitPan.y - 0.02f) <= 0.096f);
                } else {
                    onDisplay = (hitPan.x >= -0.97f && hitPan.x <= -0.50f && hitPan.y >= -0.14f && hitPan.y <= 0.17f) ||
                                (std::abs(hitPan.x) <= 0.20f && std::abs(hitPan.y) <= 0.17f);
                }
                if (onDisplay && localT < bestT) {
                    bestT = localT;
                    bestHit.distance = localT;
                    bestHit.control = CockpitControlId::MfdModeButton;
                    bestHit.label = "DISPLAY PAGE CYCLE [TAB]";
                }
            }
        }
    }

    return bestHit;
}
