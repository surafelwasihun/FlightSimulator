#include "Lighting.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

float smoothstepRange(float edge0, float edge1, float x) {
    const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

} // namespace

Lighting::~Lighting() {
    if (m_mistVbo != 0) glDeleteBuffers(1, &m_mistVbo);
    if (m_mistVao != 0) glDeleteVertexArrays(1, &m_mistVao);
}

bool Lighting::initializeMist() {
    if (!m_fogShader.loadFromFiles("shaders/fog.vert", "shaders/fog.frag")) {
        return false;
    }

    const float quadVerts[] = {
        -1.0f, 0.0f, -1.0f,
        -1.0f, 0.0f,  1.0f,
         1.0f, 0.0f,  1.0f,
        -1.0f, 0.0f, -1.0f,
         1.0f, 0.0f,  1.0f,
         1.0f, 0.0f, -1.0f
    };

    glGenVertexArrays(1, &m_mistVao);
    glGenBuffers(1, &m_mistVbo);
    glBindVertexArray(m_mistVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_mistVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVerts), quadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    glBindVertexArray(0);
    return true;
}

void Lighting::setTimeHours(float hours) {
    m_timeHours = std::fmod(hours, 24.0f);
    if (m_timeHours < 0.0f) m_timeHours += 24.0f;
    recomputeLighting();
}

void Lighting::advanceTimeHours(float deltaHours) {
    setTimeHours(m_timeHours + deltaHours);
}

void Lighting::cycleTimePreset() {
    // Step cleanly through Dawn -> Midday -> Sunset -> Night
    if (m_timeHours < 8.5f) {
        setTimeHours(12.25f);
    } else if (m_timeHours < 16.0f) {
        setTimeHours(18.10f);
    } else if (m_timeHours < 20.5f) {
        setTimeHours(23.50f);
    } else {
        setTimeHours(6.20f);
    }
}

void Lighting::update(float deltaTime) {
    if (m_autoCycle) {
        const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
        m_timeHours = std::fmod(m_timeHours + dt * m_hoursPerSecond, 24.0f);
    }
    recomputeLighting();
}

void Lighting::recomputeLighting() {
    // Map 24h clock: 6:00 sunrise (+X), 12:00 solar noon, 18:00 sunset (-X), 0:00 midnight
    constexpr float kTwoPi = 6.283185307f;
    const float hourAngle = ((m_timeHours - 6.0f) / 24.0f) * kTwoPi;

    // Slight orbital tilt gives scenic 3D relief across north-facing peaks
    const float sunX = std::cos(hourAngle);
    const float sunY = std::sin(hourAngle) * 0.88f;
    const float sunZ = -0.34f - 0.18f * std::sin(hourAngle);

    m_sunDirection = glm::normalize(glm::vec3(sunX, sunY, sunZ));
    m_moonDirection = glm::normalize(glm::vec3(-sunX, -sunY * 0.85f, -sunZ));
    m_sunElevationDeg = glm::degrees(std::asin(std::clamp(m_sunDirection.y, -1.0f, 1.0f)));

    // Smooth blending factors across twilight and night
    const float dayWeight     = smoothstepRange(4.0f, 22.0f, m_sunElevationDeg);
    const float horizonGlow   = smoothstepRange(-10.0f, 2.0f, m_sunElevationDeg) *
                                (1.0f - smoothstepRange(4.0f, 24.0f, m_sunElevationDeg));
    m_nightFactor             = 1.0f - smoothstepRange(-10.0f, 4.0f, m_sunElevationDeg);
    m_starVisibility          = 1.0f - smoothstepRange(-11.0f, 5.0f, m_sunElevationDeg);

    // Richer HDR-ready Sky & Light Palette: Midnight Indigo -> Golden-Amber Twilight -> Clear Highland Sun
    const glm::vec3 nightZenith(0.012f, 0.024f, 0.062f);
    const glm::vec3 twilightZenith(0.11f, 0.19f, 0.46f);
    const glm::vec3 dayZenith(0.14f, 0.44f, 0.88f);

    const glm::vec3 nightHorizon(0.038f, 0.068f, 0.140f);
    const glm::vec3 twilightHorizon(0.68f, 0.44f, 0.45f);
    const glm::vec3 dayHorizon(0.60f, 0.78f, 0.94f);

    m_skyZenithColor = glm::mix(nightZenith, dayZenith, dayWeight);
    m_skyZenithColor = glm::mix(m_skyZenithColor, twilightZenith, horizonGlow * 0.82f);

    m_skyHorizonColor = glm::mix(nightHorizon, dayHorizon, dayWeight);
    m_skyHorizonColor = glm::mix(m_skyHorizonColor, twilightHorizon, horizonGlow * 0.90f);

    // Directional light hands off from warm golden sunlight (with HDR peak >1.0) to cool silver moonlight
    const glm::vec3 twilightSun(1.00f, 0.50f, 0.20f);
    const glm::vec3 noonSun(1.00f, 0.96f, 0.90f);
    const glm::vec3 solarColor = glm::mix(twilightSun * 1.24f, noonSun * 1.24f, dayWeight) *
                                 smoothstepRange(-8.5f, 4.5f, m_sunElevationDeg);
    const glm::vec3 moonColor(0.28f, 0.39f, 0.64f);

    if (m_sunDirection.y >= -0.02f) {
        m_activeLightDir = glm::normalize(glm::vec3(m_sunDirection.x, std::max(0.06f, m_sunDirection.y), m_sunDirection.z));
        m_activeLightColor = glm::mix(moonColor, solarColor, smoothstepRange(-2.0f, 6.0f, m_sunElevationDeg));
    } else {
        m_activeLightDir = glm::normalize(glm::vec3(m_moonDirection.x, std::max(0.18f, m_moonDirection.y), m_moonDirection.z));
        m_activeLightColor = glm::mix(solarColor, moonColor, m_nightFactor);
    }

    // Sky-tinted ambient lighting so cast shadows show cool sky fill instead of flat gray
    const glm::vec3 nightAmbient(0.075f, 0.105f, 0.20f);
    const glm::vec3 twilightAmbient(0.24f, 0.22f, 0.33f);
    const glm::vec3 dayAmbient(0.26f, 0.37f, 0.54f);

    m_ambientColor = glm::mix(nightAmbient, dayAmbient, dayWeight);
    m_ambientColor = glm::mix(m_ambientColor, twilightAmbient, horizonGlow * 0.76f);
}

glm::vec3 Lighting::getEffectiveLightColor(const WeatherParams& weather, float lightningFlash) const {
    const glm::vec3 lightning(0.80f, 0.90f, 1.00f);
    return glm::clamp(m_activeLightColor * weather.sunAttenuation + lightning * lightningFlash * 1.55f, 0.0f, 2.4f);
}

glm::vec3 Lighting::getEffectiveHorizonColor(const WeatherParams& weather, float lightningFlash) const {
    const glm::vec3 lightning(0.65f, 0.78f, 0.95f);
    return glm::clamp(m_skyHorizonColor * weather.skyTint + weather.fogColorBias + lightning * lightningFlash * 0.35f, 0.0f, 1.0f);
}

glm::vec3 Lighting::getEffectiveZenithColor(const WeatherParams& weather, float lightningFlash) const {
    const glm::vec3 lightning(0.65f, 0.78f, 0.95f);
    return glm::clamp(m_skyZenithColor * weather.skyTint + lightning * lightningFlash * 0.45f, 0.0f, 1.0f);
}

namespace {
// Mirrors the shaders' toLinear(): pow(max(srgb, 0), 2.2) per channel.
glm::vec3 srgbToLinear(const glm::vec3& srgb) {
    return glm::vec3(std::pow(std::max(srgb.r, 0.0f), 2.2f),
                     std::pow(std::max(srgb.g, 0.0f), 2.2f),
                     std::pow(std::max(srgb.b, 0.0f), 2.2f));
}
} // namespace

void Lighting::applyToShader(const Shader& shader,
                             float aircraftAltitude,
                             const WeatherParams& weather,
                             float lightningFlash) const {
    const glm::vec3 lightning(0.75f, 0.85f, 1.00f);
    const glm::vec3 effLight   = getEffectiveLightColor(weather, lightningFlash);
    const glm::vec3 effAmbient = glm::clamp(m_ambientColor * weather.ambientIntensity + lightning * lightningFlash * 0.55f, 0.0f, 1.2f);
    const glm::vec3 effHorizon = getEffectiveHorizonColor(weather, lightningFlash);
    const glm::vec3 effZenith  = getEffectiveZenithColor(weather, lightningFlash);

    shader.use();
    shader.setVec3("uSunDir", m_activeLightDir);
    shader.setVec3("uSunColor", effLight);
    shader.setVec3("uAmbientColor", effAmbient);
    shader.setVec3("uSkyHorizonColor", effHorizon);
    shader.setVec3("uSkyZenithColor", effZenith);
    // Linear-space copies: fragment shaders sample these instead of running pow() per pixel.
    const glm::vec3 effLightClamped = glm::min(effLight, glm::vec3(1.0f));
    const float effLightGain = std::max(std::max(effLight.r, std::max(effLight.g, effLight.b)), 1.0f);
    shader.setVec3("uSunColorLin", srgbToLinear(effLightClamped) * effLightGain);
    shader.setVec3("uAmbientColorLin", srgbToLinear(effAmbient));
    shader.setVec3("uSkyHorizonColorLin", srgbToLinear(effHorizon));
    shader.setVec3("uSkyZenithColorLin", srgbToLinear(effZenith));
    shader.setFloat("uAircraftAltitude", aircraftAltitude);
    shader.setFloat("uVisibilityMeters", weather.visibilityMeters);
    shader.setFloat("uWeatherWetness", weather.wetness);
    shader.setFloat("uWeatherSnowCover", weather.snowCover);
    shader.setFloat("uCloudCoverage", weather.cloudCoverage);
}

void Lighting::renderValleyMist(const glm::mat4& projection, const glm::mat4& view,
                                const glm::dvec3& cameraWorldPos, float aircraftAltitude,
                                const WeatherParams& weather, float lightningFlash, float timeSeconds) const {
    if (m_mistVao == 0 || !m_fogShader.isValid()) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    m_fogShader.use();
    m_fogShader.setMat4("uProjection", projection);
    m_fogShader.setMat4("uView", view);
    m_fogShader.setVec3("uCameraPos", glm::vec3(0.0f, static_cast<float>(cameraWorldPos.y), 0.0f));
    const double wrapPeriod = 4096.0 / 0.0014;
    m_fogShader.setVec2("uMistOffset", glm::vec2(
        static_cast<float>(std::fmod(cameraWorldPos.x, wrapPeriod)),
        static_cast<float>(std::fmod(cameraWorldPos.z, wrapPeriod))
    ));
    m_fogShader.setVec3("uSunDir", m_activeLightDir);
    m_fogShader.setVec3("uSunColor", getEffectiveLightColor(weather, lightningFlash));
    m_fogShader.setVec3("uSkyHorizonColor", getEffectiveHorizonColor(weather, lightningFlash));
    m_fogShader.setFloat("uAircraftAltitude", aircraftAltitude);
    m_fogShader.setFloat("uMistOpacity", weather.mistOpacity);
    m_fogShader.setFloat("uTime", timeSeconds);
    m_fogShader.setFloat("uMistRadius", 3600.0f);
    m_fogShader.setFloat("uMistAltitude", 48.0f);

    glBindVertexArray(m_mistVao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

const char* Lighting::getDayPhaseName() const {
    if (m_timeHours >= 5.2f && m_timeHours < 7.8f)  return "DAWN";
    if (m_timeHours >= 7.8f && m_timeHours < 16.8f) return "DAY";
    if (m_timeHours >= 16.8f && m_timeHours < 19.6f) return "DUSK";
    return "NIGHT";
}

std::string Lighting::getFormattedTime() const {
    const int totalMinutes = static_cast<int>(std::floor(m_timeHours * 60.0f)) % (24 * 60);
    const int hh = totalMinutes / 60;
    const int mm = totalMinutes % 60;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%02d:%02d %s", hh, mm, getDayPhaseName());
    return std::string(buf);
}
