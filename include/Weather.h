#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

enum class WeatherType {
    Sunny = 0,
    Cloudy = 1,
    Rainy = 2,
    Foggy = 3,
    Stormy = 4,
    Snowy = 5,
    Count = 6
};

struct WeatherParams {
    float cloudCoverage      = 0.25f;
    float cloudDarkness      = 0.0f;
    float sunAttenuation     = 1.0f;
    float ambientIntensity   = 1.0f;
    float visibilityMeters   = 4200.0f;
    float mistOpacity        = 0.16f;
    float rainIntensity      = 0.0f;
    float snowIntensity      = 0.0f;
    float wetness            = 0.0f;
    float snowCover          = 0.0f;
    float windSpeedMps       = 5.0f;
    float windDirectionDeg   = 235.0f;
    float turbulenceStrength = 0.0f;
    glm::vec3 skyTint        = glm::vec3(1.0f);
    glm::vec3 fogColorBias   = glm::vec3(0.0f);
};

struct WeatherParticle {
    glm::vec3 localOffset; // Wrapped inside [-boxHalf, +boxHalf] relative to camera
    float speedScale;
    float swayPhase;
    float sizeScale;
};

struct ParticleVertex {
    glm::vec3 pos;
    glm::vec2 uv;
    float alpha;
    float isSnow;
};

// Manages the 6 dynamic weather states, smooth transitions, auto cycling,
// wind/turbulence fields, lightning flashes, and camera-relative rain/snow particles.
class Weather {
public:
    Weather() = default;
    ~Weather();

    Weather(const Weather&) = delete;
    Weather& operator=(const Weather&) = delete;

    bool initialize();
    void update(float deltaTime, const glm::dvec3& cameraWorldPos, float timeSeconds);
    void renderParticles(const glm::mat4& view,
                         const glm::mat4& projection,
                         const glm::vec3& cameraForward,
                         const glm::vec3& lightColor,
                         float timeSeconds);

    void setWeather(WeatherType type, bool immediate = false);
    void cycleNextWeather();
    void setAutoMode(bool enabled) { m_autoMode = enabled; }
    void toggleAutoMode() { m_autoMode = !m_autoMode; }
    void setParticleScale(float scale);

    // Test/demo override: pins the live wind while weather visuals still blend normally.
    void setWindOverride(float directionDeg, float speedMps);
    void clearWindOverride();

    WeatherType getTargetType() const { return m_targetType; }
    bool isAutoMode() const { return m_autoMode; }
    const WeatherParams& getCurrentParams() const { return m_current; }
    float getLightningFlash() const { return m_lightningFlash; }

    glm::vec3 getWindVector() const;
    glm::vec3 getTurbulenceAngular(float timeSeconds) const; // pitch, yaw, roll rates (rad/s)
    float getTurbulenceVertical(float timeSeconds) const;

    static const char* getWeatherName(WeatherType type);
    static WeatherParams getPresetParams(WeatherType type);

private:
    WeatherType m_targetType = WeatherType::Sunny;
    WeatherParams m_current;
    bool m_autoMode = false;
    float m_autoTimer = 0.0f;
    float m_autoInterval = 28.0f;

    float m_lightningFlash = 0.0f;
    float m_lightningCooldown = 4.5f;
    glm::dvec3 m_prevCameraPos{0.0, 0.0, 0.0};
    bool m_hasPrevCam = false;

    static constexpr int kMaxParticles = 4200;
    static constexpr float kBoxHalfXZ = 58.0f;
    static constexpr float kBoxHalfY  = 34.0f;
    float m_particleScale = 1.0f;
    bool m_windOverride = false;
    float m_windOverrideDirectionDeg = 0.0f;
    float m_windOverrideSpeedMps = 0.0f;

    std::vector<WeatherParticle> m_particles;
    std::vector<ParticleVertex> m_particleVerts;
    Shader m_particleShader;
    GLuint m_vao[2] = { 0, 0 };
    GLuint m_vbo[2] = { 0, 0 };
    size_t m_vboCapacityBytes[2] = { 0, 0 };
    int m_vboParity = 0;
};
