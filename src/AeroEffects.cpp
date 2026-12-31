#include "AeroEffects.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace EffectEnvironment {

float outsideTemperatureC(float altitudeM, const WeatherParams& wx) {
    float temp = 15.0f - 0.0065f * std::max(altitudeM, 0.0f);
    if (wx.snowIntensity > 0.30f) {
        temp -= 13.0f;
    } else if (wx.rainIntensity > 0.25f) {
        temp -= 6.0f;
    } else if (wx.cloudCoverage > 0.60f) {
        temp -= 2.0f;
    }
    if (wx.sunAttenuation > 0.90f) {
        temp += 4.0f;
    }
    return temp;
}

float humidity01(const WeatherParams& wx) {
    const float h = 0.34f + wx.rainIntensity * 0.55f + wx.snowIntensity * 0.30f +
                    wx.mistOpacity * 0.50f + wx.cloudCoverage * 0.20f;
    return std::clamp(h, 0.0f, 1.0f);
}

} // namespace EffectEnvironment

bool AeroEffects::initialize() {
    if (!m_shader.loadFromFiles("shaders/aero_particle.vert", "shaders/aero_particle.frag")) {
        std::cerr << "[AeroEffects] Failed to load aero particle shaders.\n";
        return false;
    }

    const float corners[8] = { -1.0f, -1.0f,  1.0f, -1.0f,  -1.0f, 1.0f,  1.0f, 1.0f };

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glGenBuffers(1, &m_instanceVbo);

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(corners), corners, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

    m_instanceCapacity = static_cast<size_t>(kMaxParticles);
    glBindBuffer(GL_ARRAY_BUFFER, m_instanceVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(m_instanceCapacity * sizeof(GPUInstance)),
                 nullptr, GL_DYNAMIC_DRAW);

    const GLsizei stride = static_cast<GLsizei>(sizeof(GPUInstance));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, pos)));
    glVertexAttribDivisor(1, 1);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, sizeX)));
    glVertexAttribDivisor(2, 1);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, color)));
    glVertexAttribDivisor(3, 1);
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, sizeY)));
    glVertexAttribDivisor(4, 1);
    glEnableVertexAttribArray(5);
    glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, alpha)));
    glVertexAttribDivisor(5, 1);
    glEnableVertexAttribArray(6);
    glVertexAttribPointer(6, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, rot)));
    glVertexAttribDivisor(6, 1);
    glEnableVertexAttribArray(7);
    glVertexAttribPointer(7, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, kind)));
    glVertexAttribDivisor(7, 1);
    glEnableVertexAttribArray(8);
    glVertexAttribPointer(8, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, seed)));
    glVertexAttribDivisor(8, 1);
    glEnableVertexAttribArray(9);
    glVertexAttribPointer(9, 1, GL_FLOAT, GL_FALSE, stride,
                          reinterpret_cast<void*>(offsetof(GPUInstance, fog)));
    glVertexAttribDivisor(9, 1);

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    m_particles.reserve(static_cast<size_t>(kMaxParticles));
    m_instances.reserve(static_cast<size_t>(kMaxParticles));
    return true;
}

void AeroEffects::releaseGL() {
    if (m_instanceVbo != 0) { glDeleteBuffers(1, &m_instanceVbo); m_instanceVbo = 0; }
    if (m_vbo != 0) { glDeleteBuffers(1, &m_vbo); m_vbo = 0; }
    if (m_vao != 0) { glDeleteVertexArrays(1, &m_vao); m_vao = 0; }
}

void AeroEffects::reset() {
    m_particles.clear();
    m_instances.clear();
    for (float& a : m_spawnAcc) a = 0.0f;
    for (float& i : m_intensity) i = 0.0f;
}

float AeroEffects::nextRandom() {
    m_rng = std::fmod(m_rng * 16807.0f + 0.7139f, 1.0f);
    return m_rng;
}

float AeroEffects::estimateAngleOfAttackDeg(float gLoad, float pitchRateRad, float speedMps) {
    const float loadTerm = std::max(0.0f, gLoad - 1.0f) * 11.0f;
    const float pitchTerm = std::abs(pitchRateRad) * 34.0f;
    const float slowTerm = (speedMps > 1.0f) ? std::clamp(60.0f / speedMps, 0.0f, 2.5f) * 3.0f : 0.0f;
    return std::clamp(2.5f + loadTerm + pitchTerm + slowTerm, -4.0f, 32.0f);
}

AeroEffects::Intensities AeroEffects::computeIntensities(const Conditions& c) {
    Intensities out;
    const float humidity = std::clamp(c.humidity01, 0.0f, 1.0f);
    const float speed01 = std::clamp(c.speedMps / 220.0f, 0.0f, 1.0f);
    const float liftDemand = std::clamp((c.gLoad - 1.10f) / 2.20f, 0.0f, 1.0f) +
                             std::clamp(std::abs(c.bankDeg) / 90.0f, 0.0f, 1.0f) * 0.30f +
                             std::clamp(c.aoaDeg / 30.0f, 0.0f, 1.0f) * 0.45f;
    const float lift01 = std::clamp(liftDemand, 0.0f, 1.0f);

    // Wingtip vortices need lift, humidity and airflow. Level cruise shows only a faint trail.
    out.wingtipVortex = (c.speedMps > 22.0f)
        ? std::clamp((0.06f + 1.25f * lift01) * humidity * (0.30f + 0.70f * speed01), 0.0f, 1.0f)
        : 0.0f;

    // Contrail: cold air at altitude with enough humidity and at least one running engine.
    const float altitudeFactor = std::clamp((c.altitudeM - 950.0f) / 550.0f, 0.0f, 1.0f);
    const float coldFactor = std::clamp((10.0f - c.outsideTempC) / 22.0f, 0.0f, 1.0f);
    out.contrail = (c.runningEngines > 0)
        ? std::clamp(altitudeFactor * (0.28f + 0.72f * coldFactor) * humidity *
                     (0.35f + 0.65f * std::clamp(c.enginePower01 * 2.0f, 0.0f, 1.0f)), 0.0f, 1.0f)
        : 0.0f;

    // Wing condensation during high-G / high-AoA manoeuvres in humid air.
    out.wingCondensation = std::clamp((lift01 - 0.28f) / 0.72f, 0.0f, 1.0f) * humidity *
                           std::clamp(c.speedMps / 95.0f, 0.0f, 1.0f);

    // Subtle airflow traces: only once the wing works the air (high AoA at speed).
    out.airflow = std::clamp(speed01 * std::clamp((c.aoaDeg - 9.0f) / 13.0f, 0.0f, 1.0f) * 0.55f, 0.0f, 1.0f);
    return out;
}

void AeroEffects::spawn(int kind,
                        const glm::dvec3& pos,
                        const glm::vec3& vel,
                        float life,
                        float sizeStart,
                        float sizeEnd,
                        float alpha,
                        float spin) {
    if (m_particles.size() >= static_cast<size_t>(kMaxParticles)) {
        // Keep tactical F-16 cues visible if the environmental pool is saturated.
        // Environmental particles are the first to be displaced; the pool stays fixed.
        if (kind < 4) return;
        const auto replace = std::find_if(m_particles.begin(), m_particles.end(),
                                          [](const Particle& p) { return p.kind < 4; });
        if (replace == m_particles.end()) return;
        m_particles.erase(replace);
    }
    Particle p;
    p.pos = pos;
    p.vel = vel;
    p.age = 0.0f;
    p.life = life;
    p.sizeStart = sizeStart;
    p.sizeEnd = sizeEnd;
    p.alpha = alpha;
    p.rot = nextRandom() * 6.2831853f;
    p.spin = spin;
    p.kind = kind;
    m_particles.push_back(p);
}

void AeroEffects::emitF16CannonShot(const glm::dvec3& muzzleWorld, const glm::vec3& velocity) {
    spawn(4, muzzleWorld, velocity, 0.20f, 0.025f, 0.018f, 0.98f, 0.0f);
    spawn(5, muzzleWorld, velocity * 0.015f, 0.055f, 0.060f, 0.20f, 1.0f, 0.0f);
}

void AeroEffects::emitF16Flare(const glm::dvec3& releaseWorld, const glm::vec3& velocity) {
    spawn(6, releaseWorld, velocity, 2.65f, 0.17f, 0.075f, 1.00f, 1.2f);
    spawn(7, releaseWorld, velocity * 0.86f, 1.25f, 0.56f, 0.18f, 0.74f, -0.8f);
}

void AeroEffects::emitF16Chaff(const glm::dvec3& releaseWorld, const glm::vec3& velocity) {
    // A single dispenser release blooms into a compact, low-count foil cloud.
    for (int i = 0; i < 20; ++i) {
        const glm::vec3 scatter((nextRandom() - 0.5f) * 15.0f,
                                (nextRandom() - 0.5f) * 12.0f,
                                (nextRandom() - 0.5f) * 15.0f);
        const float life = 2.6f + nextRandom() * 1.7f;
        const float size = 0.055f + nextRandom() * 0.035f;
        spawn(8, releaseWorld, velocity + scatter, life, size, size * 0.58f,
              0.72f + nextRandom() * 0.22f, (nextRandom() - 0.5f) * 13.0f);
    }
}

void AeroEffects::emitF16TrainingThreat(const glm::dvec3& threatWorld, const glm::vec3& velocity) {
    // A small red seeker body is re-emitted along its simulated path; no collision
    // object is added to the flight model.
    spawn(9, threatWorld, velocity, 0.20f, 0.24f, 0.14f, 0.98f, 0.0f);
}

void AeroEffects::emitF16MissileMotor(const glm::dvec3& missileWorld, const glm::vec3& velocity) {
    spawn(10, missileWorld, velocity, 0.065f, 0.26f, 0.12f, 1.00f, 0.0f);
    spawn(5, missileWorld, velocity, 0.05f, 0.20f, 0.48f, 0.90f, 0.0f);
}

void AeroEffects::emitF16MissileSmoke(const glm::dvec3& missileWorld, const glm::vec3& velocity) {
    spawn(11, missileWorld, velocity, 2.4f + nextRandom() * 1.8f, 0.38f, 2.9f, 0.56f,
          (nextRandom() - 0.5f) * 0.9f);
}

void AeroEffects::update(const Aircraft& aircraft,
                         const WeatherParams& wx,
                         float gLoad,
                         float nightFactor,
                         float deltaTime,
                         int effectsLevel) {
    (void)nightFactor;
    const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
    const float windRad = glm::radians(wx.windDirectionDeg);
    const glm::vec3 wind(std::sin(windRad) * wx.windSpeedMps,
                         0.0f,
                         std::cos(windRad) * wx.windSpeedMps);
    auto advanceParticle = [&](Particle& p) {
        if (p.kind == 6 || p.kind == 7) {
            p.vel.y -= (p.kind == 6 ? 5.2f : 3.8f) * dt;
            p.vel += (wind - p.vel) * std::min(0.32f * dt, 1.0f);
        } else if (p.kind == 8) {
            p.vel.y -= 0.85f * dt;
            p.vel += (wind - p.vel) * std::min(0.95f * dt, 1.0f);
        } else if (p.kind == 11) {
            // Missile exhaust smoke: stops quickly and drifts with the wind.
            p.vel += (wind * 0.35f - p.vel) * std::min(2.0f * dt, 1.0f);
            p.vel.y += 0.30f * dt;
        }
        p.pos += glm::dvec3(p.vel) * static_cast<double>(dt);
    };
    if (!m_enabled || effectsLevel <= 0) {
        size_t particleIndex = 0;
        while (particleIndex < m_particles.size()) {
            Particle& p = m_particles[particleIndex];
            if (p.kind < 4) { p = m_particles.back(); m_particles.pop_back(); continue; }
            p.age += dt;
            advanceParticle(p);
            if (p.age >= p.life) { p = m_particles.back(); m_particles.pop_back(); continue; }
            ++particleIndex;
        }
        m_instances.clear();
        for (float& a : m_spawnAcc) a = 0.0f;
        for (float& i : m_intensity) i = 0.0f;
        return;
    }

    const float levelScale = (effectsLevel <= 1) ? 0.55f : 1.0f;
    const glm::dvec3 acPos = aircraft.getWorldPosition();
    const glm::quat ori = aircraft.getOrientation();

    Conditions c;
    c.speedMps = aircraft.getSpeed();
    c.altitudeM = static_cast<float>(acPos.y);
    c.outsideTempC = EffectEnvironment::outsideTemperatureC(c.altitudeM, wx);
    c.humidity01 = EffectEnvironment::humidity01(wx);
    c.gLoad = gLoad;
    c.aoaDeg = estimateAngleOfAttackDeg(gLoad, aircraft.getPitchRate(), c.speedMps);
    c.bankDeg = aircraft.getRollDegrees();
    c.enginePower01 = aircraft.getEnginePower();
    c.runningEngines = aircraft.getRunningEngineCount();
    c.nightFactor = nightFactor;

    const Intensities target = computeIntensities(c);
    const float rates[4] = { target.wingtipVortex, target.contrail,
                             target.wingCondensation, target.airflow };
    for (int i = 0; i < 4; ++i) {
        m_intensity[i] += (rates[i] - m_intensity[i]) * (1.0f - std::exp(-3.5f * dt));
    }

    const float spawnRate[4] = { 58.0f, 42.0f, 46.0f, 14.0f };
    for (int i = 0; i < 4; ++i) {
        m_spawnAcc[i] += spawnRate[i] * m_intensity[i] * levelScale * dt;
    }

    // Wingtip emitters use the airframe bounds from models/aircraft.obj
    // (span +-6.84 m) and the model wing trailing edge around z = +2.1 m.
    const glm::vec3 tipL(-6.70f, 0.28f, 2.15f);
    const glm::vec3 tipR( 6.70f, 0.28f, 2.15f);
    const glm::vec3 engineL(-1.35f, 0.20f, 5.05f);
    const glm::vec3 engineR( 1.35f, 0.20f, 5.05f);

    while (m_spawnAcc[0] >= 1.0f) {
        m_spawnAcc[0] -= 1.0f;
        for (int side = 0; side < 2; ++side) {
            const glm::vec3 local = (side == 0) ? tipL : tipR;
            const glm::vec3 jitter((nextRandom() - 0.5f) * 0.35f,
                                   (nextRandom() - 0.5f) * 0.25f,
                                   (nextRandom() - 0.5f) * 0.45f);
            const glm::vec3 rel = ori * (local + jitter);
            const glm::vec3 swirl = ori * glm::vec3(0.0f,
                                    (nextRandom() - 0.5f) * 1.6f,
                                    0.0f);
            spawn(0, acPos + glm::dvec3(rel), wind * 0.25f + swirl,
                  1.7f + nextRandom() * 1.1f, 0.30f, 3.4f, 0.44f,
                  (nextRandom() - 0.5f) * 2.4f);
        }
    }

    while (m_spawnAcc[1] >= 1.0f) {
        m_spawnAcc[1] -= 1.0f;
        for (int side = 0; side < 2; ++side) {
            const glm::vec3 local = (side == 0) ? engineL : engineR;
            const glm::vec3 rel = ori * (local + glm::vec3((nextRandom() - 0.5f) * 0.30f,
                                                           (nextRandom() - 0.5f) * 0.20f,
                                                           (nextRandom() - 0.5f) * 0.30f));
            const glm::vec3 drift = wind * 0.55f + glm::vec3(0.0f, -0.09f, 0.0f);
            spawn(1, acPos + glm::dvec3(rel), drift,
                  22.0f + nextRandom() * 14.0f, 0.65f, 6.5f, 0.30f,
                  (nextRandom() - 0.5f) * 0.35f);
        }
    }

    while (m_spawnAcc[2] >= 1.0f) {
        m_spawnAcc[2] -= 1.0f;
        const float side = (nextRandom() < 0.5f) ? -1.0f : 1.0f;
        const float spanT = 0.30f + nextRandom() * 0.55f;
        const glm::vec3 local(side * (1.8f + spanT * 3.0f),
                              0.22f + (nextRandom() - 0.5f) * 0.10f,
                              1.55f + (nextRandom() - 0.5f) * 0.55f);
        const glm::vec3 rel = ori * local;
        const glm::vec3 drift = wind * 0.65f + ori * glm::vec3(side * 0.35f, 0.0f, 0.55f);
        spawn(2, acPos + glm::dvec3(rel), drift,
              1.1f + nextRandom() * 0.7f, 0.26f, 1.8f, 0.42f,
              (nextRandom() - 0.5f) * 0.7f);
    }

    while (m_spawnAcc[3] >= 1.0f) {
        m_spawnAcc[3] -= 1.0f;
        const float side = (nextRandom() < 0.5f) ? -1.0f : 1.0f;
        const glm::vec3 local(side * (2.0f + nextRandom() * 4.0f),
                              0.16f, 1.20f + nextRandom() * 0.9f);
        const glm::vec3 rel = ori * local;
        const glm::vec3 drift = ori * glm::vec3(0.0f, 0.0f, 2.2f) + wind * 0.2f;
        spawn(3, acPos + glm::dvec3(rel), drift,
              0.28f + nextRandom() * 0.18f, 0.05f, 0.16f, 0.030f, 0.0f);
    }

    // Advance and compact the pool (swap-remove keeps it allocation free).
    size_t i = 0;
    while (i < m_particles.size()) {
        Particle& p = m_particles[i];
        p.age += dt;
        if (p.age >= p.life) {
            p = m_particles.back();
            m_particles.pop_back();
            continue;
        }
        advanceParticle(p);
        p.rot += p.spin * dt;
        ++i;
    }
}

void AeroEffects::render(const glm::mat4& view,
                         const glm::mat4& projection,
                         const glm::dvec3& cameraWorldPos,
                         const glm::vec3& cameraForward,
                         const glm::vec3& lightColor,
                         const glm::vec3& ambientColor,
                         float nightFactor,
                         float fogStart,
                         float fogEnd) const {
    const bool hasF16Effects = std::any_of(m_particles.begin(), m_particles.end(), [](const Particle& p) { return p.kind >= 4; });
    if ((!m_enabled && !hasF16Effects) || m_particles.empty() || m_vao == 0 || !m_shader.isValid()) {
        return;
    }

    const glm::vec3 fwd = glm::normalize(cameraForward);
    const glm::vec3 right = glm::normalize(glm::cross(fwd, glm::vec3(0.0f, 1.0f, 0.0f)));
    const glm::vec3 up = glm::normalize(glm::cross(right, fwd));

    m_instances.clear();
    for (const Particle& p : m_particles) {
        const glm::dvec3 delta = p.pos - cameraWorldPos;
        const float dist = static_cast<float>(glm::length(delta));
        if (dist > 9000.0f) {
            continue;
        }
        // Renderer convention: camera-relative X/Z, absolute world Y.
        const glm::vec3 rel(static_cast<float>(delta.x),
                            static_cast<float>(p.pos.y),
                            static_cast<float>(delta.z));
        if (glm::dot(rel, fwd) < -25.0f) {
            continue;
        }

        const float t = std::clamp(p.age / std::max(p.life, 1e-3f), 0.0f, 1.0f);
        const float fadeIn = std::clamp(p.age / (p.kind >= 4 ? 0.008f : 0.14f), 0.0f, 1.0f);
        const float fadeOut = 1.0f - std::clamp((t - 0.55f) / 0.45f, 0.0f, 1.0f);
        const float alpha = p.alpha * fadeIn * fadeOut;
        if (alpha < 0.004f) {
            continue;
        }
        const float size = p.sizeStart + (p.sizeEnd - p.sizeStart) * t;

        GPUInstance inst;
        inst.pos = rel;
        inst.sizeX = size;
        inst.sizeY = (p.kind == 3) ? size * 3.4f :
                     (p.kind == 4 ? size * 7.0f :
                     (p.kind == 7 ? size * 1.55f :
                     (p.kind == 8 ? size * 0.55f :
                     (p.kind == 9 ? size * 3.6f :
                     (p.kind == 10 ? size * 3.4f : size)))));
        if (p.kind == 0) {
            inst.color = glm::vec3(0.92f, 0.95f, 1.00f);
        } else if (p.kind == 1) {
            inst.color = glm::vec3(0.92f, 0.94f, 0.98f);
        } else if (p.kind == 2) {
            inst.color = glm::vec3(0.88f, 0.92f, 0.96f);
        } else if (p.kind == 3) {
            inst.color = glm::vec3(0.78f, 0.84f, 0.92f);
        } else if (p.kind == 4) {
            inst.color = glm::vec3(1.00f, 0.54f, 0.10f);
        } else if (p.kind == 5) {
            inst.color = glm::vec3(1.00f, 0.78f, 0.30f);
        } else if (p.kind == 6) {
            inst.color = glm::vec3(1.00f, 0.91f, 0.58f);
        } else if (p.kind == 7) {
            inst.color = glm::vec3(1.00f, 0.36f, 0.055f);
        } else if (p.kind == 8) {
            inst.color = glm::vec3(0.82f, 0.91f, 1.00f);
        } else if (p.kind == 9) {
            inst.color = glm::vec3(1.00f, 0.12f, 0.065f);
        } else if (p.kind == 10) {
            inst.color = glm::vec3(1.00f, 0.64f, 0.24f);
        } else {
            inst.color = glm::vec3(0.88f, 0.89f, 0.92f);
        }
        inst.alpha = alpha;
        if (p.kind == 4 || p.kind == 9 || p.kind == 10) {
            const glm::vec3 viewVel = glm::mat3(view) * p.vel;
            inst.rot = std::atan2(viewVel.y, viewVel.x) + 1.5707963f;
        } else {
            inst.rot = p.rot;
        }
        inst.kind = static_cast<float>(p.kind);
        inst.seed = std::fmod(static_cast<float>(p.age) * 0.37f + p.rot * 0.1f, 1.0f);
        inst.fog = 1.0f - std::clamp((dist - fogStart) / std::max(fogEnd - fogStart, 1.0f), 0.0f, 0.90f);
        m_instances.push_back(inst);
        if (m_instances.size() >= m_instanceCapacity) {
            break;
        }
    }
    if (m_instances.empty()) {
        return;
    }

    m_shader.use();
    m_shader.setMat4("uView", view);
    m_shader.setMat4("uProjection", projection);
    m_shader.setVec3("uCamRight", right);
    m_shader.setVec3("uCamUp", up);
    m_shader.setVec3("uLightColor", lightColor);
    m_shader.setVec3("uAmbientColor", ambientColor);
    m_shader.setFloat("uNight", nightFactor);
    m_shader.setFloat("uFogStart", fogStart);
    m_shader.setFloat("uFogEnd", fogEnd);

    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_instanceVbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0,
                    static_cast<GLsizeiptr>(m_instances.size() * sizeof(GPUInstance)),
                    m_instances.data());
    glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(m_instances.size()));
    glBindVertexArray(0);

    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glDisable(GL_BLEND);
}
