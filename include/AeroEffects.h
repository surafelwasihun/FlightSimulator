#pragma once

#include "Aircraft.h"
#include "Shader.h"
#include "Weather.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <cstddef>
#include <vector>

// Shared environmental estimates used by the visual effect systems.
namespace EffectEnvironment {
    // Standard-atmosphere temperature with weather offsets (deg C).
    float outsideTemperatureC(float altitudeM, const WeatherParams& wx);
    // Relative humidity proxy in 0..1 derived from the current weather state.
    float humidity01(const WeatherParams& wx);
}

// Advanced aerodynamic visuals: wingtip vortices, high-altitude contrails,
// wing condensation sheets and subtle airflow streaks.
// All particles live in one fixed-capacity pool; positions are stored in world
// space and converted to camera-relative floats only at draw time.
class AeroEffects {
public:
    struct Conditions {
        float speedMps = 80.0f;
        float altitudeM = 0.0f;
        float outsideTempC = 15.0f;
        float humidity01 = 0.5f;
        float gLoad = 1.0f;
        float aoaDeg = 3.0f;
        float bankDeg = 0.0f;
        float enginePower01 = 0.5f;
        int runningEngines = 2;
        float nightFactor = 0.0f;
    };

    struct Intensities {
        float wingtipVortex = 0.0f;
        float contrail = 0.0f;
        float wingCondensation = 0.0f;
        float airflow = 0.0f;
    };

    bool initialize();
    void releaseGL();

    void update(const Aircraft& aircraft,
                const WeatherParams& wx,
                float gLoad,
                float nightFactor,
                float deltaTime,
                int effectsLevel);

    // F-16-only M61 visual shot: a fast glowing tracer and a brief muzzle flash.
    void emitF16CannonShot(const glm::dvec3& muzzleWorld, const glm::vec3& velocity);
    // F-16-only training stores. Velocities are world-space and include aircraft
    // motion, so released effects continue naturally as the aircraft turns.
    void emitF16Flare(const glm::dvec3& releaseWorld, const glm::vec3& velocity);
    void emitF16Chaff(const glm::dvec3& releaseWorld, const glm::vec3& velocity);
    void emitF16TrainingThreat(const glm::dvec3& threatWorld, const glm::vec3& velocity);
    // F-16-only launched missile: motor plume and a fading white exhaust smoke trail.
    void emitF16MissileMotor(const glm::dvec3& missileWorld, const glm::vec3& velocity);
    void emitF16MissileSmoke(const glm::dvec3& missileWorld, const glm::vec3& velocity);

    void render(const glm::mat4& view,
                const glm::mat4& projection,
                const glm::dvec3& cameraWorldPos,
                const glm::vec3& cameraForward,
                const glm::vec3& lightColor,
                const glm::vec3& ambientColor,
                float nightFactor,
                float fogStart,
                float fogEnd) const;

    void setEnabled(bool on) { m_enabled = on; }
    bool isEnabled() const { return m_enabled; }
    void reset();

    static Intensities computeIntensities(const Conditions& c);
    // Angle-of-attack proxy (deg) from load factor, pitch rate and speed.
    static float estimateAngleOfAttackDeg(float gLoad, float pitchRateRad, float speedMps);

    size_t getActiveParticleCount() const { return m_particles.size(); }
    float getIntensity(int kind) const { return (kind >= 0 && kind < 4) ? m_intensity[kind] : 0.0f; }
    static constexpr int kMaxParticles = 1200;

private:
    struct Particle {
        glm::dvec3 pos{ 0.0 };
        glm::vec3 vel{ 0.0f };
        float age = 0.0f;
        float life = 0.0f;
        float sizeStart = 0.0f;
        float sizeEnd = 0.0f;
        float alpha = 0.0f;
        float rot = 0.0f;
        float spin = 0.0f;
        int kind = 0; // 0-3 aero, 4-5 cannon, 6-7 flare, 8 chaff, 9 training threat, 10 missile plume, 11 missile smoke
    };

    struct GPUInstance {
        glm::vec3 pos{ 0.0f };
        float sizeX = 0.0f;
        glm::vec3 color{ 1.0f };
        float sizeY = 0.0f;
        float alpha = 0.0f;
        float rot = 0.0f;
        float kind = 0.0f;
        float seed = 0.0f;
        float fog = 1.0f;
    };

    Shader m_shader;
    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    GLuint m_instanceVbo = 0;
    size_t m_instanceCapacity = 0;

    std::vector<Particle> m_particles;
    mutable std::vector<GPUInstance> m_instances;

    bool m_enabled = true;

    float m_intensity[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float m_spawnAcc[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float m_rng = 0.3719f;

    float nextRandom();
    void spawn(int kind,
               const glm::dvec3& pos,
               const glm::vec3& vel,
               float life,
               float sizeStart,
               float sizeEnd,
               float alpha,
               float spin);
};
