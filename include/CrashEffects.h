#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <cstdint>
#include <vector>

enum class CrashParticleType : uint8_t {
    Smoke = 0,
    Fire = 1,
    Spark = 2,
    Debris = 3
};

struct CrashParticle {
    glm::dvec3 worldPos{ 0.0 };
    glm::vec3 velocity{ 0.0f };
    glm::vec3 color{ 1.0f };
    float age = 0.0f;
    float lifetime = 1.0f;
    float sizeStart = 1.0f;
    float sizeEnd = 2.0f;
    float alpha = 1.0f;
    float gravity = 0.0f;
    CrashParticleType type = CrashParticleType::Smoke;
    bool active = false;
};

struct CrashParticleVertex {
    glm::vec3 pos;
    glm::vec2 uv;
    glm::vec4 color;
    float pType;
};

// Lightweight GPU billboard particle pool for impact sparks, debris, damage smoke, and crash fires.
class CrashEffects {
public:
    CrashEffects() = default;
    ~CrashEffects();

    CrashEffects(const CrashEffects&) = delete;
    CrashEffects& operator=(const CrashEffects&) = delete;

    bool initialize();
    void clear();

    void spawnImpactBurst(const glm::dvec3& worldPos,
                          const glm::vec3& normal,
                          float intensityScale,
                          bool withFireAndDebris);

    void spawnExplosionCrash(const glm::dvec3& worldPos, const glm::vec3& normal);

    void update(float deltaTime,
                const glm::dvec3& aircraftPos,
                const glm::vec3& aircraftForward,
                bool emitSmokeTrail,
                bool emitFireTrail,
                bool emitWreckPlume);

    void render(const glm::mat4& view,
                const glm::mat4& projection,
                const glm::dvec3& cameraWorldPos);

    size_t getActiveParticleCount() const { return m_activeCount; }

private:
    static constexpr size_t kMaxParticles = 1200;

    std::vector<CrashParticle> m_pool;
    std::vector<CrashParticleVertex> m_vertices;
    size_t m_cursor = 0;
    size_t m_activeCount = 0;
    float m_trailAccumulator = 0.0f;
    uint32_t m_rngState = 0x9E3779B9u;

    Shader m_shader;
    GLuint m_vao[2] = { 0, 0 };
    GLuint m_vbo[2] = { 0, 0 };
    size_t m_vboCapacityBytes[2] = { 0, 0 };
    int m_vboParity = 0;

    float randRange(float lo, float hi);
    void emitParticle(const CrashParticle& p);
};
