#include "GlassEffects.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

struct GlassVertex {
    glm::vec3 pos;
    glm::vec2 uv;
    glm::vec3 normal;
    float pane;
};

void addQuad(std::vector<GlassVertex>& out,
             const glm::vec3& bl, const glm::vec3& br,
             const glm::vec3& tr, const glm::vec3& tl,
             const glm::vec3& n, float pane) {
    const glm::vec2 uv0(0.0f, 0.0f), uv1(1.0f, 0.0f), uv2(1.0f, 1.0f), uv3(0.0f, 1.0f);
    out.push_back({ bl, uv0, n, pane });
    out.push_back({ br, uv1, n, pane });
    out.push_back({ tr, uv2, n, pane });
    out.push_back({ bl, uv0, n, pane });
    out.push_back({ tr, uv2, n, pane });
    out.push_back({ tl, uv3, n, pane });
}

float smoothStep01(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

} // namespace

bool GlassEffects::initialize() {
    if (!m_shader.loadFromFiles("shaders/windshield.vert", "shaders/windshield.frag")) {
        std::cerr << "[GlassEffects] Failed to load windshield shaders.\n";
        return false;
    }

    m_shaderReady = true;
    buildPaneGeometry();
    return true;
}

void GlassEffects::setCockpitDeck(bool boeingDeck) {
    if (m_boeingDeck == boeingDeck && !m_cessnaDeck) return;
    m_boeingDeck = boeingDeck;
    m_cessnaDeck = false;
    if (m_shaderReady) buildPaneGeometry();
}

void GlassEffects::setCessnaDeck(bool cessnaDeck) {
    if (m_cessnaDeck == cessnaDeck && !m_boeingDeck) return;
    m_cessnaDeck = cessnaDeck;
    m_boeingDeck = false;
    if (m_shaderReady) buildPaneGeometry();
}

void GlassEffects::buildPaneGeometry() {
    // Legacy aperture: A-pillar struts from (+-0.52, 0.84, -3.32) to (+-0.36, 1.24, -2.84),
    // centre post at x = 0 and side sills at x = +-0.58 between z = -3.32 and z = -1.72.
    // Boeing 737 deck: big sloped windshield panes between the centre post and the slim
    // A-pillars, plus the large sliding side windows (matches the interior frames and wipers).
    std::vector<GlassVertex> verts;
    verts.reserve(24);
    const glm::vec3 frontN = glm::normalize(glm::vec3(0.0f, 0.62f, -0.78f));
    if (m_cessnaDeck) {
        // Cessna 172: sloped windshield split by the centre strip (z -2.26 cowl top to -1.72 roof)
        // plus the door windows and rear passenger side windows.
        const glm::vec3 cessnaN = glm::normalize(glm::vec3(0.0f, 0.78f, -0.62f));
        addQuad(verts,
                { -0.625f, 0.660f, -2.265f }, { -0.015f, 0.680f, -2.265f },
                { -0.015f, 0.960f, -1.720f }, { -0.625f, 0.940f, -1.720f },
                cessnaN, 0.0f);
        addQuad(verts,
                {  0.015f, 0.680f, -2.265f }, {  0.625f, 0.660f, -2.265f },
                {  0.625f, 0.940f, -1.720f }, {  0.015f, 0.960f, -1.720f },
                cessnaN, 1.0f);
        // Door windows (left pane 2, right pane 3)
        addQuad(verts,
                { -0.686f, 0.370f, -1.265f }, { -0.686f, 0.370f,  0.520f },
                { -0.666f, 0.875f,  0.520f }, { -0.672f, 0.875f, -1.265f },
                glm::vec3(-1.0f, 0.0f, 0.0f), 2.0f);
        addQuad(verts,
                {  0.686f, 0.370f,  0.520f }, {  0.686f, 0.370f, -1.265f },
                {  0.672f, 0.875f, -1.265f }, {  0.666f, 0.875f,  0.520f },
                glm::vec3(1.0f, 0.0f, 0.0f), 3.0f);
        // Rear side windows (left pane 2, right pane 3)
        addQuad(verts,
                { -0.650f, 0.580f, 0.580f }, { -0.640f, 0.580f, 1.020f },
                { -0.580f, 0.840f, 1.020f }, { -0.610f, 0.840f, 0.580f },
                glm::vec3(-0.94f, 0.34f, 0.0f), 2.0f);
        addQuad(verts,
                {  0.640f, 0.580f, 1.020f }, {  0.650f, 0.580f, 0.580f },
                {  0.610f, 0.840f, 0.580f }, {  0.580f, 0.840f, 1.020f },
                glm::vec3(0.94f, 0.34f, 0.0f), 3.0f);
    } else if (m_boeingDeck) {
        const glm::vec3 deckN = glm::normalize(glm::vec3(0.0f, 0.872f, -0.490f));
        // Left front pane (pane 0): u = 0 at the outboard A-pillar, u = 1 at the centre post
        addQuad(verts,
                { -0.995f, 0.720f, -3.692f }, { -0.015f, 0.770f, -3.672f },
                { -0.015f, 1.292f, -2.685f }, { -1.005f, 1.292f, -2.685f },
                deckN, 0.0f);
        // Right front pane (pane 1): u = 0 at the centre post, u = 1 at the outboard A-pillar
        addQuad(verts,
                {  0.015f, 0.770f, -3.672f }, {  0.995f, 0.720f, -3.692f },
                {  1.005f, 1.292f, -2.685f }, {  0.015f, 1.292f, -2.685f },
                deckN, 1.0f);
        // Left and right sliding side windows (panes 2 and 3)
        addQuad(verts,
                { -1.035f, 0.610f, -2.960f }, { -1.035f, 0.610f, -1.720f },
                { -1.035f, 1.110f, -1.720f }, { -1.035f, 1.140f, -2.960f },
                glm::vec3(-1.0f, 0.0f, 0.0f), 2.0f);
        addQuad(verts,
                {  1.035f, 0.610f, -1.720f }, {  1.035f, 0.610f, -2.960f },
                {  1.035f, 1.140f, -2.960f }, {  1.035f, 1.110f, -1.720f },
                glm::vec3(1.0f, 0.0f, 0.0f), 3.0f);
    } else {
        // Left front pane (pane 0)
        addQuad(verts,
                { -0.520f, 0.845f, -3.320f }, { -0.020f, 0.860f, -3.300f },
                { -0.020f, 1.240f, -2.845f }, { -0.360f, 1.240f, -2.845f },
                frontN, 0.0f);
        // Right front pane (pane 1)
        addQuad(verts,
                {  0.020f, 0.860f, -3.300f }, {  0.520f, 0.845f, -3.320f },
                {  0.360f, 1.240f, -2.845f }, {  0.020f, 1.240f, -2.845f },
                frontN, 1.0f);
        // Left side window (pane 2) and right side window (pane 3)
        addQuad(verts,
                { -0.575f, 0.735f, -3.200f }, { -0.575f, 0.745f, -1.720f },
                { -0.575f, 1.145f, -1.720f }, { -0.575f, 0.880f, -3.050f },
                glm::vec3(-1.0f, 0.0f, 0.0f), 2.0f);
        addQuad(verts,
                {  0.575f, 0.745f, -1.720f }, {  0.575f, 0.735f, -3.200f },
                {  0.575f, 0.880f, -3.050f }, {  0.575f, 1.145f, -1.720f },
                glm::vec3(1.0f, 0.0f, 0.0f), 3.0f);
    }

    if (m_vao == 0) glGenVertexArrays(1, &m_vao);
    if (m_vbo == 0) glGenBuffers(1, &m_vbo);
    m_vertexCount = static_cast<int>(verts.size());
    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(GlassVertex)),
                 verts.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GlassVertex),
                          reinterpret_cast<void*>(offsetof(GlassVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(GlassVertex),
                          reinterpret_cast<void*>(offsetof(GlassVertex, uv)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(GlassVertex),
                          reinterpret_cast<void*>(offsetof(GlassVertex, normal)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(GlassVertex),
                          reinterpret_cast<void*>(offsetof(GlassVertex, pane)));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void GlassEffects::releaseGL() {
    if (m_vbo != 0) { glDeleteBuffers(1, &m_vbo); m_vbo = 0; }
    if (m_vao != 0) { glDeleteVertexArrays(1, &m_vao); m_vao = 0; }
    m_vertexCount = 0;
    m_shaderReady = false;
}

void GlassEffects::cycleWiperMode() {
    switch (m_wiperMode) {
    case WiperMode::Off:  m_wiperMode = WiperMode::Slow; break;
    case WiperMode::Slow: m_wiperMode = WiperMode::Fast; break;
    default:              m_wiperMode = WiperMode::Off; break;
    }
}

const char* GlassEffects::getWiperModeName(WiperMode mode) {
    switch (mode) {
    case WiperMode::Slow: return "SLOW";
    case WiperMode::Fast: return "FAST";
    default: return "OFF";
    }
}

float GlassEffects::estimateDropCoverage(float rain01, float snow01, float speed01) {
    const float precipitation = std::clamp(rain01 + snow01 * 0.85f, 0.0f, 1.0f);
    return std::clamp(precipitation * (1.0f - 0.45f * std::clamp(speed01, 0.0f, 1.0f)), 0.0f, 1.0f);
}

float GlassEffects::estimateWiperClearFraction(WiperMode mode, bool precipitation) {
    if (!precipitation || mode == WiperMode::Off) {
        return 0.0f;
    }
    // One blade sweep clears roughly a third of a pane; two blades clear the front aperture.
    return (mode == WiperMode::Fast) ? 0.34f : 0.31f;
}

float GlassEffects::estimateHighSpeedRetention(float speed01) {
    return std::clamp(1.0f - 0.45f * speed01, 0.0f, 1.0f);
}

void GlassEffects::update(const Conditions& c) {
    if (!m_enabled || c.effectsLevel <= 0) {
        m_rainFilm = 0.0f;
        m_precipitationActive = false;
        m_wiperLeft = m_wiperRight = 0.0f;
        return;
    }

    const float dt = std::clamp(c.deltaTime, 0.0f, 0.1f);
    const float rain = std::clamp(c.rainIntensity, 0.0f, 1.0f);
    const float snow = std::clamp(c.snowIntensity, 0.0f, 1.0f);
    m_precipitationActive = (rain + snow) > 0.02f;

    const float filmTarget = std::max(rain, snow * 0.7f);
    m_rainFilm += (filmTarget - m_rainFilm) * (1.0f - std::exp(-2.2f * dt));
    m_snowFilm += (snow - m_snowFilm) * (1.0f - std::exp(-2.2f * dt));
    m_speed01 = std::clamp(std::abs(c.speedMps) / 240.0f, 0.0f, 1.0f);
    m_night = std::clamp(c.nightFactor, 0.0f, 1.0f);
    m_sunFacing = std::clamp(c.sunFacing, 0.0f, 1.0f);
    // Lateral slide of the water film follows roll/yaw; high speed pushes it outward.
    m_flowX = std::clamp(c.localVelocity.x / 32.0f + c.yawRateRad * 0.35f,
                         -1.0f, 1.0f) * (0.35f + 0.65f * m_speed01);

    // Wipers: the switch commands the sweep directly, so they run in rain or when
    // switched on manually. They park and hold at zero when switched off.
    if (m_wiperMode != WiperMode::Off) {
        const float cyclesPerSecond = (m_wiperMode == WiperMode::Fast) ? 1.30f : 0.62f;
        m_wiperPhase += dt * cyclesPerSecond;
        m_wiperPhase -= std::floor(m_wiperPhase);
        const float t = m_wiperPhase;
        float sweep;
        if (t < 0.44f) {
            sweep = t / 0.44f;
        } else if (t < 0.84f) {
            sweep = 1.0f - (t - 0.44f) / 0.40f;
        } else {
            sweep = 0.0f; // parked dwell
        }
        const float eased = smoothStep01(sweep);
        m_wiperLeft = eased;
        m_wiperRight = smoothStep01(std::clamp(sweep + 0.02f, 0.0f, 1.0f));
    } else {
        m_wiperLeft += (0.0f - m_wiperLeft) * (1.0f - std::exp(-6.0f * dt));
        m_wiperRight = m_wiperLeft;
        m_wiperPhase = 0.0f;
    }

    // Interior condensation: humid air on a cold pane. Warm/dry air or defog clears it.
    const float humidity = std::clamp(c.humidity01, 0.0f, 1.0f);
    const float coldness = std::clamp((14.0f - c.outsideTempC) / 26.0f, 0.0f, 1.0f);
    const float fogTarget = std::clamp(((humidity - 0.42f) / 0.58f) *
                                       (0.30f + 0.70f * coldness) * 0.90f, 0.0f, 0.85f);
    float fogRate;
    if (m_defogActive) {
        fogRate = -0.55f;
    } else if (fogTarget > m_fog01) {
        fogRate = 0.045f + 0.05f * humidity;
    } else {
        fogRate = -0.055f * (1.0f - coldness * 0.6f);
    }
    m_fog01 = std::clamp(m_fog01 + fogRate * dt, 0.0f, 0.85f);

    // Frost/ice: only below freezing; melts when warm, or quickly with de-ice.
    const float iceTarget = (c.outsideTempC < 1.0f)
        ? std::clamp((-c.outsideTempC) / 18.0f, 0.0f, 1.0f) * (0.45f + 0.55f * humidity) * 0.82f
        : 0.0f;
    float iceRate;
    if (m_deiceActive) {
        iceRate = -0.38f;
    } else if (iceTarget > m_ice01) {
        iceRate = 0.012f + 0.03f * (1.0f - humidity) + 0.02f * std::abs(c.speedMps) / 120.0f;
    } else {
        iceRate = -0.04f;
    }
    m_ice01 = std::clamp(m_ice01 + iceRate * dt, 0.0f, 0.82f);

}

void GlassEffects::render(const glm::mat4& view,
                          const glm::mat4& projection,
                          const glm::mat4& aircraftModel,
                          const glm::vec3& cameraLocalPos,
                          const glm::vec3& sunDirLocal,
                          const glm::vec3& lightColor,
                          const glm::vec3& ambientColor,
                          bool lookBackBlendHigh,
                          float simTimeSeconds) const {
    if (!m_enabled || m_vao == 0 || !m_shader.isValid() || lookBackBlendHigh) {
        return;
    }

    // Water film drift: gravity plus the component of the local airflow over the glass.
    glm::vec2 flow(m_flowX, -1.0f + m_speed01 * 0.65f);
    const float flowLen = glm::length(flow);
    if (flowLen > 1e-4f) {
        flow /= flowLen;
    }

    m_shader.use();
    m_shader.setMat4("uModel", aircraftModel);
    m_shader.setMat4("uView", view);
    m_shader.setMat4("uProjection", projection);
    m_shader.setFloat("uTime", simTimeSeconds);
    m_shader.setFloat("uRain", m_rainFilm);
    m_shader.setFloat("uSnow", m_snowFilm);
    m_shader.setFloat("uSpeed01", m_speed01);
    m_shader.setFloat("uFog", m_fog01);
    m_shader.setFloat("uIce", m_ice01);
    m_shader.setFloat("uNight", m_night);
    m_shader.setVec2("uFlow", flow);
    m_shader.setVec2("uWiperPos", glm::vec2(m_wiperLeft, m_wiperRight));
    m_shader.setFloat("uWiperOn", (m_wiperMode != WiperMode::Off) ? 1.0f : 0.0f);
    m_shader.setFloat("uBoeingDeck", m_boeingDeck ? 1.0f : 0.0f);
    m_shader.setVec3("uSunDirLocal", sunDirLocal);
    m_shader.setVec3("uLightColor", lightColor);
    m_shader.setVec3("uAmbientColor", ambientColor);
    m_shader.setVec3("uCameraLocalPos", cameraLocalPos);
    m_shader.setFloat("uSunFacing", m_sunFacing);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glBindVertexArray(m_vao);
    glDrawArrays(GL_TRIANGLES, 0, m_vertexCount);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glDisable(GL_BLEND);
}
