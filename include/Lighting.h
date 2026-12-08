#pragma once

#include "Shader.h"
#include "Weather.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <string>

// Manages a continuous 24-hour day/night cycle, dynamic directional sunlight/moonlight,
// atmospheric sky colors, and valley mist layers.
class Lighting {
public:
    Lighting() = default;
    ~Lighting();

    Lighting(const Lighting&) = delete;
    Lighting& operator=(const Lighting&) = delete;

    bool initializeMist();
    void update(float deltaTime);

    void setTimeHours(float hours);
    void advanceTimeHours(float deltaHours);
    void cycleTimePreset();
    void toggleAutoCycle() { m_autoCycle = !m_autoCycle; }
    bool isAutoCycleEnabled() const { return m_autoCycle; }

    void applyToShader(const Shader& shader,
                       float aircraftAltitude = 200.0f,
                       const WeatherParams& weather = WeatherParams{},
                       float lightningFlash = 0.0f) const;
    void renderValleyMist(const glm::mat4& projection, const glm::mat4& view,
                          const glm::dvec3& cameraWorldPos, float aircraftAltitude,
                          const WeatherParams& weather, float lightningFlash, float timeSeconds) const;

    glm::vec3 getEffectiveLightColor(const WeatherParams& weather, float lightningFlash) const;
    glm::vec3 getEffectiveHorizonColor(const WeatherParams& weather, float lightningFlash) const;
    glm::vec3 getEffectiveZenithColor(const WeatherParams& weather, float lightningFlash) const;

    const glm::vec3& getSunDirection() const { return m_sunDirection; }
    const glm::vec3& getMoonDirection() const { return m_moonDirection; }
    const glm::vec3& getActiveLightDirection() const { return m_activeLightDir; }
    const glm::vec3& getSunColor() const { return m_activeLightColor; }
    const glm::vec3& getAmbientColor() const { return m_ambientColor; }
    const glm::vec3& getSkyZenithColor() const { return m_skyZenithColor; }
    const glm::vec3& getSkyHorizonColor() const { return m_skyHorizonColor; }
    float getSunElevationDegrees() const { return m_sunElevationDeg; }
    float getTimeHours() const { return m_timeHours; }
    float getStarVisibility() const { return m_starVisibility; }
    float getNightFactor() const { return m_nightFactor; }
    std::string getFormattedTime() const;
    const char* getDayPhaseName() const;

private:
    float m_timeHours = 10.5f;         // 0..24 continuous clock (starts 10:30 AM)
    float m_hoursPerSecond = 0.08f;    // Full 24-hour cycle in ~5 minutes
    bool m_autoCycle = true;

    float m_sunElevationDeg = 52.0f;
    float m_starVisibility = 0.0f;
    float m_nightFactor = 0.0f;

    glm::vec3 m_sunDirection{0.65f, 0.55f, -0.45f};
    glm::vec3 m_moonDirection{-0.65f, 0.55f, 0.45f};
    glm::vec3 m_activeLightDir{0.65f, 0.55f, -0.45f};
    glm::vec3 m_activeLightColor{1.0f, 0.95f, 0.86f};
    glm::vec3 m_ambientColor{0.28f, 0.36f, 0.48f};
    glm::vec3 m_skyZenithColor{0.20f, 0.48f, 0.84f};
    glm::vec3 m_skyHorizonColor{0.64f, 0.80f, 0.94f};

    Shader m_fogShader;
    GLuint m_mistVao = 0;
    GLuint m_mistVbo = 0;

    void recomputeLighting();
};
