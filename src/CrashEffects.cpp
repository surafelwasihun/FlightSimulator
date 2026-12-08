#include "CrashEffects.h"

#include <algorithm>
#include <cmath>
#include <iostream>

CrashEffects::~CrashEffects() {
    glDeleteBuffers(2, m_vbo);
    glDeleteVertexArrays(2, m_vao);
}

bool CrashEffects::initialize() {
    if (!m_shader.loadFromFiles("shaders/crash_particle.vert", "shaders/crash_particle.frag")) {
        std::cerr << "[CrashEffects Error] Failed to load crash particle shaders.\n";
        return false;
    }

    m_pool.assign(kMaxParticles, CrashParticle{});
    m_vertices.reserve(kMaxParticles * 6);

    glGenVertexArrays(2, m_vao);
    glGenBuffers(2, m_vbo);
    const size_t initCap = kMaxParticles * 6 * sizeof(CrashParticleVertex);

    for (int b = 0; b < 2; ++b) {
        m_vboCapacityBytes[b] = initCap;
        glBindVertexArray(m_vao[b]);
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(initCap), nullptr, GL_STREAM_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(CrashParticleVertex),
                              reinterpret_cast<void*>(offsetof(CrashParticleVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(CrashParticleVertex),
                              reinterpret_cast<void*>(offsetof(CrashParticleVertex, uv)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(CrashParticleVertex),
                              reinterpret_cast<void*>(offsetof(CrashParticleVertex, color)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(CrashParticleVertex),
                              reinterpret_cast<void*>(offsetof(CrashParticleVertex, pType)));
    }
    glBindVertexArray(0);
    return true;
}

void CrashEffects::clear() {
    for (CrashParticle& p : m_pool) {
        p.active = false;
    }
    m_vertices.clear();
    m_activeCount = 0;
    m_trailAccumulator = 0.0f;
}

float CrashEffects::randRange(float lo, float hi) {
    m_rngState ^= m_rngState << 13;
    m_rngState ^= m_rngState >> 17;
    m_rngState ^= m_rngState << 5;
    const float u = static_cast<float>(m_rngState & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
    return lo + u * (hi - lo);
}

void CrashEffects::emitParticle(const CrashParticle& p) {
    if (m_pool.empty()) return;
    CrashParticle& slot = m_pool[m_cursor];
    slot = p;
    slot.active = true;
    slot.age = 0.0f;
    m_cursor = (m_cursor + 1) % m_pool.size();
}

void CrashEffects::spawnImpactBurst(const glm::dvec3& worldPos,
                                    const glm::vec3& normal,
                                    float intensityScale,
                                    bool withFireAndDebris) {
    const float scale = std::clamp(intensityScale, 0.3f, 2.0f);
    const glm::vec3 nrm = (glm::length(normal) > 0.01f) ? glm::normalize(normal) : glm::vec3(0.0f, 1.0f, 0.0f);

    const int sparkCount = static_cast<int>(24.0f * scale);
    for (int i = 0; i < sparkCount; ++i) {
        CrashParticle p;
        p.type = CrashParticleType::Spark;
        p.worldPos = worldPos + glm::dvec3(randRange(-0.8f, 0.8f), randRange(-0.4f, 0.6f), randRange(-0.8f, 0.8f));
        p.velocity = nrm * randRange(8.0f, 24.0f) + glm::vec3(randRange(-14.0f, 14.0f), randRange(2.0f, 14.0f), randRange(-14.0f, 14.0f));
        p.color = glm::vec3(1.0f, randRange(0.55f, 0.88f), 0.25f);
        p.lifetime = randRange(0.35f, 0.75f);
        p.sizeStart = randRange(0.35f, 0.70f);
        p.sizeEnd = 0.08f;
        p.alpha = 0.95f;
        p.gravity = -18.0f;
        emitParticle(p);
    }

    const int smokeCount = static_cast<int>(16.0f * scale);
    for (int i = 0; i < smokeCount; ++i) {
        CrashParticle p;
        p.type = CrashParticleType::Smoke;
        p.worldPos = worldPos + glm::dvec3(randRange(-1.5f, 1.5f), randRange(0.0f, 1.2f), randRange(-1.5f, 1.5f));
        p.velocity = nrm * randRange(2.0f, 7.0f) + glm::vec3(randRange(-4.0f, 4.0f), randRange(2.0f, 6.0f), randRange(-4.0f, 4.0f));
        const float shade = randRange(0.18f, 0.36f);
        p.color = glm::vec3(shade, shade, shade);
        p.lifetime = randRange(1.2f, 2.2f);
        p.sizeStart = randRange(1.4f, 2.4f);
        p.sizeEnd = randRange(5.0f, 8.5f);
        p.alpha = 0.68f;
        p.gravity = 2.0f;
        emitParticle(p);
    }

    if (withFireAndDebris) {
        const int debrisCount = static_cast<int>(20.0f * scale);
        for (int i = 0; i < debrisCount; ++i) {
            CrashParticle p;
            p.type = CrashParticleType::Debris;
            p.worldPos = worldPos;
            p.velocity = nrm * randRange(8.0f, 22.0f) + glm::vec3(randRange(-16.0f, 16.0f), randRange(6.0f, 20.0f), randRange(-16.0f, 16.0f));
            p.color = (i % 3 == 0) ? glm::vec3(0.45f, 0.42f, 0.40f) : glm::vec3(0.14f, 0.14f, 0.16f);
            p.lifetime = randRange(1.0f, 1.9f);
            p.sizeStart = randRange(0.28f, 0.68f);
            p.sizeEnd = p.sizeStart * 0.82f;
            p.alpha = 0.95f;
            p.gravity = -16.0f;
            emitParticle(p);
        }
    }
}

void CrashEffects::spawnExplosionCrash(const glm::dvec3& worldPos, const glm::vec3& normal) {
    spawnImpactBurst(worldPos, normal, 1.85f, true);

    for (int i = 0; i < 60; ++i) {
        CrashParticle p;
        p.type = CrashParticleType::Fire;
        p.worldPos = worldPos + glm::dvec3(randRange(-2.2f, 2.2f), randRange(0.0f, 2.0f), randRange(-2.2f, 2.2f));
        p.velocity = glm::vec3(randRange(-11.0f, 11.0f), randRange(4.0f, 16.0f), randRange(-11.0f, 11.0f));
        p.color = glm::vec3(2.3f, randRange(0.65f, 1.25f), 0.18f);
        p.lifetime = randRange(0.60f, 1.25f);
        p.sizeStart = randRange(1.8f, 3.4f);
        p.sizeEnd = randRange(4.8f, 7.8f);
        p.alpha = 0.92f;
        p.gravity = 3.2f;
        emitParticle(p);
    }

    for (int i = 0; i < 42; ++i) {
        CrashParticle p;
        p.type = CrashParticleType::Smoke;
        p.worldPos = worldPos + glm::dvec3(randRange(-2.6f, 2.6f), randRange(0.5f, 2.5f), randRange(-2.6f, 2.6f));
        p.velocity = glm::vec3(randRange(-8.0f, 8.0f), randRange(5.0f, 15.0f), randRange(-8.0f, 8.0f));
        const float shade = randRange(0.06f, 0.14f);
        p.color = glm::vec3(shade);
        p.lifetime = randRange(1.8f, 3.2f);
        p.sizeStart = randRange(2.2f, 3.8f);
        p.sizeEnd = randRange(7.5f, 12.2f);
        p.alpha = 0.72f;
        p.gravity = 2.4f;
        emitParticle(p);
    }
}

void CrashEffects::update(float deltaTime,
                          const glm::dvec3& aircraftPos,
                          const glm::vec3& aircraftForward,
                          bool emitSmokeTrail,
                          bool emitFireTrail,
                          bool emitWreckPlume) {
    const float dt = std::clamp(deltaTime, 0.0f, 0.05f);

    if (emitSmokeTrail || emitFireTrail || emitWreckPlume) {
        m_trailAccumulator += dt;
        const float interval = emitWreckPlume ? 0.030f : (emitFireTrail ? 0.025f : 0.045f);
        while (m_trailAccumulator >= interval) {
            m_trailAccumulator -= interval;
            const glm::dvec3 engineOrigin = emitWreckPlume
                ? aircraftPos + glm::dvec3(randRange(-1.8f, 1.8f), 0.4, randRange(-1.8f, 1.8f))
                : aircraftPos - glm::dvec3(aircraftForward) * 3.8 + glm::dvec3(randRange(-0.8f, 0.8f), 0.1, randRange(-0.8f, 0.8f));

            if (emitSmokeTrail || emitWreckPlume) {
                CrashParticle s;
                s.type = CrashParticleType::Smoke;
                s.worldPos = engineOrigin;
                s.velocity = glm::vec3(randRange(-1.8f, 1.8f), randRange(3.2f, 7.5f), randRange(-1.8f, 1.8f));
                const float shade = emitWreckPlume ? randRange(0.05f, 0.12f) : randRange(0.18f, 0.34f);
                s.color = glm::vec3(shade);
                s.lifetime = emitWreckPlume ? randRange(2.2f, 3.4f) : randRange(1.2f, 2.0f);
                s.sizeStart = emitWreckPlume ? randRange(2.2f, 3.6f) : randRange(1.1f, 2.0f);
                s.sizeEnd = emitWreckPlume ? randRange(10.0f, 15.0f) : randRange(4.8f, 7.6f);
                s.alpha = emitWreckPlume ? 0.82f : 0.60f;
                s.gravity = 1.6f;
                emitParticle(s);
            }

            if (emitFireTrail || emitWreckPlume) {
                CrashParticle f;
                f.type = CrashParticleType::Fire;
                f.worldPos = engineOrigin;
                f.velocity = glm::vec3(randRange(-1.5f, 1.5f), randRange(2.5f, 6.2f), randRange(-1.5f, 1.5f));
                f.color = glm::vec3(2.2f, randRange(0.55f, 1.15f), 0.14f);
                f.lifetime = emitWreckPlume ? randRange(0.45f, 0.85f) : randRange(0.22f, 0.45f);
                f.sizeStart = emitWreckPlume ? randRange(1.8f, 3.4f) : randRange(0.95f, 1.7f);
                f.sizeEnd = emitWreckPlume ? randRange(3.6f, 5.8f) : randRange(1.8f, 2.8f);
                f.alpha = 0.92f;
                f.gravity = 2.8f;
                emitParticle(f);
            }
        }
    }

    size_t active = 0;
    for (CrashParticle& p : m_pool) {
        if (!p.active) continue;
        p.age += dt;
        if (p.age >= p.lifetime) {
            p.active = false;
            continue;
        }
        p.velocity.y += p.gravity * dt;
        p.velocity *= std::max(0.0f, 1.0f - 0.65f * dt);
        p.worldPos += glm::dvec3(p.velocity) * static_cast<double>(dt);
        ++active;
    }
    m_activeCount = active;
}

void CrashEffects::render(const glm::mat4& view,
                          const glm::mat4& projection,
                          const glm::dvec3& cameraWorldPos) {
    if (m_vao == 0 || m_activeCount == 0 || !m_shader.isValid()) {
        return;
    }

    m_vertices.clear();
    const glm::vec3 camRight(view[0][0], view[1][0], view[2][0]);
    const glm::vec3 camUp(view[0][1], view[1][1], view[2][1]);

    for (const CrashParticle& p : m_pool) {
        if (!p.active) continue;
        const float t = std::clamp(p.age / std::max(p.lifetime, 0.01f), 0.0f, 1.0f);
        const float size = p.sizeStart + (p.sizeEnd - p.sizeStart) * t;
        const float fadeIn = std::clamp(t * 6.0f, 0.0f, 1.0f);
        const float fadeOut = std::pow(1.0f - t, (p.type == CrashParticleType::Smoke) ? 1.15f : 1.45f);
        const float a = p.alpha * fadeIn * fadeOut;
        if (a <= 0.01f) continue;

        const glm::vec3 relPos(
            static_cast<float>(p.worldPos.x - cameraWorldPos.x),
            static_cast<float>(p.worldPos.y),
            static_cast<float>(p.worldPos.z - cameraWorldPos.z)
        );
        const glm::vec3 rx = camRight * size;
        const glm::vec3 ry = camUp * size;
        const glm::vec4 col(p.color, a);
        const float pt = static_cast<float>(p.type);

        const glm::vec3 p0 = relPos - rx - ry;
        const glm::vec3 p1 = relPos + rx - ry;
        const glm::vec3 p2 = relPos + rx + ry;
        const glm::vec3 p3 = relPos - rx + ry;

        m_vertices.push_back({ p0, {0.0f, 0.0f}, col, pt });
        m_vertices.push_back({ p1, {1.0f, 0.0f}, col, pt });
        m_vertices.push_back({ p2, {1.0f, 1.0f}, col, pt });
        m_vertices.push_back({ p0, {0.0f, 0.0f}, col, pt });
        m_vertices.push_back({ p2, {1.0f, 1.0f}, col, pt });
        m_vertices.push_back({ p3, {0.0f, 1.0f}, col, pt });
    }

    if (m_vertices.empty()) return;

    m_shader.use();
    m_shader.setMat4("uView", view);
    m_shader.setMat4("uProjection", projection);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    m_vboParity ^= 1;
    const int b = m_vboParity;
    glBindVertexArray(m_vao[b]);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
    const size_t bytesNeeded = m_vertices.size() * sizeof(CrashParticleVertex);
    if (bytesNeeded > m_vboCapacityBytes[b]) {
        m_vboCapacityBytes[b] = bytesNeeded * 2;
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(m_vboCapacityBytes[b]), nullptr, GL_STREAM_DRAW);
    }
    glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytesNeeded), m_vertices.data());
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_vertices.size()));

    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glDisable(GL_BLEND);
}
