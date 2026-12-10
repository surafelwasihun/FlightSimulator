#include "Weather.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace {

inline float wrapCoord(float val, float halfExtent) {
    const float full = 2.0f * halfExtent;
    float m = std::fmod(val + halfExtent, full);
    if (m < 0.0f) m += full;
    return m - halfExtent;
}

} // namespace

Weather::~Weather() {
    glDeleteBuffers(2, m_vbo);
    glDeleteVertexArrays(2, m_vao);
}

const char* Weather::getWeatherName(WeatherType type) {
    switch (type) {
    case WeatherType::Sunny:  return "SUNNY";
    case WeatherType::Cloudy: return "CLOUDY";
    case WeatherType::Rainy:  return "RAINY";
    case WeatherType::Foggy:  return "FOGGY";
    case WeatherType::Stormy: return "STORMY";
    case WeatherType::Snowy:  return "SNOWY";
    default:                  return "SUNNY";
    }
}

WeatherParams Weather::getPresetParams(WeatherType type) {
    WeatherParams p;
    switch (type) {
    case WeatherType::Sunny:
        p.cloudCoverage = 0.22f;
        p.cloudDarkness = 0.02f;
        p.sunAttenuation = 1.00f;
        p.ambientIntensity = 1.00f;
        p.visibilityMeters = 4200.0f;
        p.mistOpacity = 0.14f;
        p.rainIntensity = 0.0f;
        p.snowIntensity = 0.0f;
        p.wetness = 0.0f;
        p.snowCover = 0.0f;
        p.windSpeedMps = 5.0f;
        p.windDirectionDeg = 225.0f;
        p.turbulenceStrength = 0.02f;
        p.skyTint = glm::vec3(1.00f, 1.00f, 1.00f);
        p.fogColorBias = glm::vec3(0.00f, 0.00f, 0.00f);
        break;

    case WeatherType::Cloudy:
        p.cloudCoverage = 0.80f;
        p.cloudDarkness = 0.40f;
        p.sunAttenuation = 0.64f;
        p.ambientIntensity = 0.90f;
        p.visibilityMeters = 3100.0f;
        p.mistOpacity = 0.20f;
        p.rainIntensity = 0.0f;
        p.snowIntensity = 0.0f;
        p.wetness = 0.08f;
        p.snowCover = 0.0f;
        p.windSpeedMps = 11.0f;
        p.windDirectionDeg = 250.0f;
        p.turbulenceStrength = 0.12f;
        p.skyTint = glm::vec3(0.76f, 0.81f, 0.88f);
        p.fogColorBias = glm::vec3(0.01f, 0.02f, 0.03f);
        break;

    case WeatherType::Rainy:
        p.cloudCoverage = 0.92f;
        p.cloudDarkness = 0.68f;
        p.sunAttenuation = 0.38f;
        p.ambientIntensity = 0.82f;
        p.visibilityMeters = 1850.0f;
        p.mistOpacity = 0.30f;
        p.rainIntensity = 0.82f;
        p.snowIntensity = 0.0f;
        p.wetness = 0.95f;
        p.snowCover = 0.0f;
        p.windSpeedMps = 17.5f;
        p.windDirectionDeg = 265.0f;
        p.turbulenceStrength = 0.32f;
        p.skyTint = glm::vec3(0.50f, 0.56f, 0.66f);
        p.fogColorBias = glm::vec3(-0.04f, -0.02f, 0.02f);
        break;

    case WeatherType::Foggy:
        p.cloudCoverage = 0.65f;
        p.cloudDarkness = 0.32f;
        p.sunAttenuation = 0.45f;
        p.ambientIntensity = 0.96f;
        p.visibilityMeters = 540.0f;
        p.mistOpacity = 0.56f;
        p.rainIntensity = 0.0f;
        p.snowIntensity = 0.0f;
        p.wetness = 0.30f;
        p.snowCover = 0.0f;
        p.windSpeedMps = 3.5f;
        p.windDirectionDeg = 195.0f;
        p.turbulenceStrength = 0.03f;
        p.skyTint = glm::vec3(0.84f, 0.86f, 0.89f);
        p.fogColorBias = glm::vec3(0.09f, 0.10f, 0.11f);
        break;

    case WeatherType::Stormy:
        p.cloudCoverage = 0.98f;
        p.cloudDarkness = 0.90f;
        p.sunAttenuation = 0.22f;
        p.ambientIntensity = 0.65f;
        p.visibilityMeters = 880.0f;
        p.mistOpacity = 0.44f;
        p.rainIntensity = 1.00f;
        p.snowIntensity = 0.0f;
        p.wetness = 1.00f;
        p.snowCover = 0.0f;
        p.windSpeedMps = 28.0f;
        p.windDirectionDeg = 285.0f;
        p.turbulenceStrength = 1.00f;
        p.skyTint = glm::vec3(0.42f, 0.47f, 0.56f);
        p.fogColorBias = glm::vec3(-0.08f, -0.06f, -0.02f);
        break;

    case WeatherType::Snowy:
        p.cloudCoverage = 0.88f;
        p.cloudDarkness = 0.30f;
        p.sunAttenuation = 0.58f;
        p.ambientIntensity = 1.05f;
        p.visibilityMeters = 1050.0f;
        p.mistOpacity = 0.36f;
        p.rainIntensity = 0.0f;
        p.snowIntensity = 0.95f;
        p.wetness = 0.15f;
        p.snowCover = 0.92f;
        p.windSpeedMps = 12.5f;
        p.windDirectionDeg = 315.0f;
        p.turbulenceStrength = 0.22f;
        p.skyTint = glm::vec3(0.86f, 0.90f, 0.96f);
        p.fogColorBias = glm::vec3(0.11f, 0.12f, 0.14f);
        break;

    default:
        break;
    }
    return p;
}

void Weather::setWindOverride(float directionDeg, float speedMps) {
    m_windOverride = true;
    m_windOverrideDirectionDeg = std::fmod(directionDeg + 360.0f, 360.0f);
    m_windOverrideSpeedMps = std::max(0.0f, speedMps);
}

void Weather::clearWindOverride() {
    m_windOverride = false;
}

bool Weather::initialize() {
    if (!m_particleShader.loadFromFiles("shaders/particle.vert", "shaders/particle.frag")) {
        return false;
    }

    m_current = getPresetParams(m_targetType);

    std::mt19937 rng(1337u);
    std::uniform_real_distribution<float> distXZ(-kBoxHalfXZ, kBoxHalfXZ);
    std::uniform_real_distribution<float> distY(-kBoxHalfY, kBoxHalfY);
    std::uniform_real_distribution<float> distSpeed(0.82f, 1.24f);
    std::uniform_real_distribution<float> distPhase(0.0f, 6.283185f);
    std::uniform_real_distribution<float> distSize(0.75f, 1.35f);

    m_particles.resize(kMaxParticles);
    for (auto& pt : m_particles) {
        pt.localOffset = glm::vec3(distXZ(rng), distY(rng), distXZ(rng));
        pt.speedScale = distSpeed(rng);
        pt.swayPhase = distPhase(rng);
        pt.sizeScale = distSize(rng);
    }

    m_particleVerts.reserve(static_cast<size_t>(kMaxParticles) * 6);
    const size_t initCap = static_cast<size_t>(kMaxParticles) * 6 * sizeof(ParticleVertex);
    glGenVertexArrays(2, m_vao);
    glGenBuffers(2, m_vbo);
    for (int b = 0; b < 2; ++b) {
        m_vboCapacityBytes[b] = initCap;
        glBindVertexArray(m_vao[b]);
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(initCap), nullptr, GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(ParticleVertex),
                              reinterpret_cast<void*>(offsetof(ParticleVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(ParticleVertex),
                              reinterpret_cast<void*>(offsetof(ParticleVertex, uv)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(ParticleVertex),
                              reinterpret_cast<void*>(offsetof(ParticleVertex, alpha)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(ParticleVertex),
                              reinterpret_cast<void*>(offsetof(ParticleVertex, isSnow)));
    }
    glBindVertexArray(0);
    return true;
}

void Weather::setWeather(WeatherType type, bool immediate) {
    m_targetType = type;
    if (immediate) {
        m_current = getPresetParams(type);
        if (type == WeatherType::Stormy) {
            m_lightningFlash = 0.0f;
        }
    }
}

void Weather::setParticleScale(float scale) {
    m_particleScale = std::clamp(scale, 0.25f, 1.50f);
}

void Weather::cycleNextWeather() {
    const int next = (static_cast<int>(m_targetType) + 1) % static_cast<int>(WeatherType::Count);
    setWeather(static_cast<WeatherType>(next), false);
}

void Weather::update(float deltaTime, const glm::dvec3& cameraWorldPos, float timeSeconds) {
    const float dt = std::clamp(deltaTime, 0.0f, 0.05f);

    if (m_autoMode) {
        m_autoTimer += dt;
        if (m_autoTimer >= m_autoInterval) {
            m_autoTimer = 0.0f;
            cycleNextWeather();
        }
    }

    // Smoothly interpolate all weather parameters over ~3.5 seconds
    const WeatherParams target = getPresetParams(m_targetType);
    const float blend = 1.0f - std::exp(-dt * 0.65f);
    auto lerpVal = [blend](float a, float b) { return a + (b - a) * blend; };

    m_current.cloudCoverage      = lerpVal(m_current.cloudCoverage,      target.cloudCoverage);
    m_current.cloudDarkness      = lerpVal(m_current.cloudDarkness,      target.cloudDarkness);
    m_current.sunAttenuation     = lerpVal(m_current.sunAttenuation,     target.sunAttenuation);
    m_current.ambientIntensity   = lerpVal(m_current.ambientIntensity,   target.ambientIntensity);
    m_current.visibilityMeters   = lerpVal(m_current.visibilityMeters,   target.visibilityMeters);
    m_current.mistOpacity        = lerpVal(m_current.mistOpacity,        target.mistOpacity);
    m_current.rainIntensity      = lerpVal(m_current.rainIntensity,      target.rainIntensity);
    m_current.snowIntensity      = lerpVal(m_current.snowIntensity,      target.snowIntensity);
    m_current.wetness            = lerpVal(m_current.wetness,            target.wetness);
    m_current.snowCover          = lerpVal(m_current.snowCover,          target.snowCover);
    m_current.windSpeedMps       = lerpVal(m_current.windSpeedMps,       target.windSpeedMps);
    m_current.turbulenceStrength = lerpVal(m_current.turbulenceStrength, target.turbulenceStrength);
    m_current.skyTint            = glm::mix(m_current.skyTint,      target.skyTint,      blend);
    m_current.fogColorBias       = glm::mix(m_current.fogColorBias, target.fogColorBias, blend);

    // Shortest-angle interpolation for wind direction
    float dirDiff = target.windDirectionDeg - m_current.windDirectionDeg;
    if (dirDiff > 180.0f) dirDiff -= 360.0f;
    if (dirDiff < -180.0f) dirDiff += 360.0f;
    m_current.windDirectionDeg = std::fmod(m_current.windDirectionDeg + dirDiff * blend + 360.0f, 360.0f);

    if (m_windOverride) {
        m_current.windDirectionDeg = m_windOverrideDirectionDeg;
        m_current.windSpeedMps = m_windOverrideSpeedMps;
    }

    // Occasional lightning bolts during stormy weather
    if (m_current.turbulenceStrength > 0.55f) {
        m_lightningCooldown -= dt;
        if (m_lightningCooldown <= 0.0f) {
            m_lightningFlash = 1.0f;
            // Pseudo-random interval 3.2 - 7.0 seconds
            m_lightningCooldown = 3.2f + 3.8f * std::abs(std::sin(timeSeconds * 1.93f + 0.7f));
        }
    }
    m_lightningFlash = std::max(0.0f, m_lightningFlash - dt * 4.5f);

    // Advect rain & snow particles inside the camera-relative volume
    glm::vec3 camDelta(0.0f);
    if (m_hasPrevCam) {
        camDelta = glm::vec3(cameraWorldPos - m_prevCameraPos);
    }
    m_prevCameraPos = cameraWorldPos;
    m_hasPrevCam = true;

    const float activePrecip = std::max(m_current.rainIntensity, m_current.snowIntensity);
    if (activePrecip <= 0.01f) {
        return;
    }

    const bool isSnow = (m_current.snowIntensity > m_current.rainIntensity);
    const glm::vec3 wind = getWindVector();
    const float baseFall = isSnow ? -4.8f : -36.0f;
    const glm::vec3 velBase = wind * (isSnow ? 0.55f : 0.70f);
    const glm::vec3 velDtFixed = velBase * dt - camDelta;

    for (auto& pt : m_particles) {
        glm::vec3 offsetDelta = velDtFixed;
        offsetDelta.y += baseFall * pt.speedScale * dt;
        if (isSnow) {
            offsetDelta.x += std::sin(timeSeconds * 1.9f + pt.swayPhase) * (2.2f * dt);
            offsetDelta.z += std::cos(timeSeconds * 1.6f + pt.swayPhase * 1.3f) * (2.2f * dt);
        }

        pt.localOffset += offsetDelta;
        pt.localOffset.x = wrapCoord(pt.localOffset.x, kBoxHalfXZ);
        pt.localOffset.y = wrapCoord(pt.localOffset.y, kBoxHalfY);
        pt.localOffset.z = wrapCoord(pt.localOffset.z, kBoxHalfXZ);
    }
}

void Weather::renderParticles(const glm::mat4& view,
                              const glm::mat4& projection,
                              const glm::vec3& cameraForward,
                              const glm::vec3& lightColor,
                              float timeSeconds) {
    const float precip = std::max(m_current.rainIntensity, m_current.snowIntensity);
    if (precip <= 0.02f || m_vao[0] == 0 || !m_particleShader.isValid()) {
        return;
    }

    const bool isSnow = (m_current.snowIntensity > m_current.rainIntensity);
    // Distance-conscious particle budget + forward cone culling keep dense visual rain/snow without rear-hemisphere overdraw
    const int baseCount = static_cast<int>(2600.0f * precip * m_particleScale);
    const int activeCount = std::clamp(baseCount, 60, kMaxParticles);

    const glm::vec3 camFwd = glm::normalize(cameraForward);
    const glm::vec3 wind = getWindVector();
    const glm::vec3 fallDir = glm::normalize(wind * 0.45f + glm::vec3(0.0f, isSnow ? -5.0f : -36.0f, 0.0f));
    const glm::vec3 camRight = glm::normalize(glm::cross(camFwd, glm::vec3(0.0f, 1.0f, 0.0f)));
    const glm::vec3 camUp = glm::normalize(glm::cross(camRight, camFwd));
    glm::vec3 rainSideVec = glm::cross(camFwd, fallDir);
    const float rainSideLen = glm::length(rainSideVec);
    rainSideVec = (rainSideLen > 1e-4f) ? (rainSideVec / rainSideLen) : camRight;

    m_particleVerts.clear();
    const float snowFlag = isSnow ? 1.0f : 0.0f;

    // Offset particles around camera-relative render origin (0, camY, 0)
    const float camY = static_cast<float>(m_prevCameraPos.y);

    for (int i = 0; i < activeCount; ++i) {
        const WeatherParticle& pt = m_particles[static_cast<size_t>(i)];

        // Cull particles behind the camera or wide outside horizontal/vertical FOV before building quads
        const float fwdProj = glm::dot(pt.localOffset, camFwd);
        if (fwdProj < -1.5f || fwdProj > 56.0f) {
            continue;
        }
        const float rightProj = std::abs(glm::dot(pt.localOffset, camRight));
        if (rightProj > fwdProj * 1.18f + 2.5f) {
            continue;
        }
        const float upProj = std::abs(glm::dot(pt.localOffset, camUp));
        if (upProj > fwdProj * 0.85f + 2.5f) {
            continue;
        }

        // Fade smoothly near edges & suppress redundant ultra-far tiny slivers
        const float distXZSq = pt.localOffset.x * pt.localOffset.x + pt.localOffset.z * pt.localOffset.z;
        if (distXZSq > 54.0f * 54.0f) continue;
        const float distXZ = std::sqrt(distXZSq);
        const float edgeFade = 1.0f - std::clamp((distXZ - 32.0f) / (kBoxHalfXZ - 32.0f), 0.0f, 1.0f);
        const float closeFade = std::clamp((distXZ - 2.2f) / 3.5f, 0.25f, 1.0f);
        const float alpha = (isSnow ? 0.80f : 0.48f) * precip * edgeFade * closeFade;
        if (alpha < 0.02f) continue;

        const glm::vec3 center(pt.localOffset.x, camY + pt.localOffset.y, pt.localOffset.z);
        glm::vec3 halfWidthVec;
        glm::vec3 halfLenVec;
        if (isSnow) {
            const float r = 0.095f * pt.sizeScale;
            halfWidthVec = camRight * r;
            halfLenVec   = camUp * r;
        } else {
            const float halfW = 0.028f * pt.sizeScale;
            const float halfL = 0.72f * pt.speedScale;
            halfWidthVec = rainSideVec * halfW;
            halfLenVec   = fallDir * halfL;
        }

        const glm::vec3 p0 = center - halfWidthVec - halfLenVec;
        const glm::vec3 p1 = center + halfWidthVec - halfLenVec;
        const glm::vec3 p2 = center + halfWidthVec + halfLenVec;
        const glm::vec3 p3 = center - halfWidthVec + halfLenVec;

        m_particleVerts.push_back({ p0, {0.0f, 0.0f}, alpha, snowFlag });
        m_particleVerts.push_back({ p1, {1.0f, 0.0f}, alpha, snowFlag });
        m_particleVerts.push_back({ p2, {1.0f, 1.0f}, alpha, snowFlag });
        m_particleVerts.push_back({ p0, {0.0f, 0.0f}, alpha, snowFlag });
        m_particleVerts.push_back({ p2, {1.0f, 1.0f}, alpha, snowFlag });
        m_particleVerts.push_back({ p3, {0.0f, 1.0f}, alpha, snowFlag });
    }

    if (m_particleVerts.empty()) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    m_particleShader.use();
    m_particleShader.setMat4("uView", view);
    m_particleShader.setMat4("uProjection", projection);
    m_particleShader.setVec3("uLightColor", lightColor);
    (void)timeSeconds;

    m_vboParity ^= 1;
    const int b = m_vboParity;
    glBindVertexArray(m_vao[b]);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
    const size_t bytes = m_particleVerts.size() * sizeof(ParticleVertex);
    if (bytes > m_vboCapacityBytes[b]) {
        m_vboCapacityBytes[b] = bytes * 2;
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(m_vboCapacityBytes[b]), nullptr, GL_STREAM_DRAW);
    }
    glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), m_particleVerts.data());
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_particleVerts.size()));

    glBindVertexArray(0);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

glm::vec3 Weather::getWindVector() const {
    // Wind direction follows aviation convention (direction wind blows FROM -> air moves opposite)
    const float rad = glm::radians(m_current.windDirectionDeg + 180.0f);
    return glm::vec3(std::sin(rad), 0.0f, -std::cos(rad)) * m_current.windSpeedMps;
}

glm::vec3 Weather::getTurbulenceAngular(float timeSeconds) const {
    const float s = m_current.turbulenceStrength;
    if (s <= 0.01f) return glm::vec3(0.0f);

    // Smooth bounded multi-frequency buffeting (rad/s) that keeps aircraft controllable
    const float pitchTurb = s * 0.14f * (std::sin(timeSeconds * 3.1f) * 0.6f + std::cos(timeSeconds * 5.7f) * 0.4f);
    const float yawTurb   = s * 0.08f * (std::cos(timeSeconds * 2.3f + 1.1f) * 0.7f + std::sin(timeSeconds * 4.4f) * 0.3f);
    const float rollTurb  = s * 0.26f * (std::sin(timeSeconds * 2.8f + 0.4f) * 0.65f + std::sin(timeSeconds * 6.3f) * 0.35f);
    return glm::vec3(pitchTurb, yawTurb, rollTurb);
}

float Weather::getTurbulenceVertical(float timeSeconds) const {
    const float s = m_current.turbulenceStrength;
    if (s <= 0.01f) return 0.0f;
    return s * 8.5f * (std::sin(timeSeconds * 2.4f + 2.0f) * 0.6f + std::cos(timeSeconds * 4.9f) * 0.4f);
}
