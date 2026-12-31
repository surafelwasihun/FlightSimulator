#pragma once

#include "Aircraft.h"
#include "Shader.h"
#include "Weather.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

// Cockpit windshield glass treatment: animated rain droplets, animated wipers,
// Fresnel/sun glare, interior fogging and frost/ice accumulation.
// Droplets and films are generated procedurally in the fragment shader, so the
// CPU only advances a few scalars per frame.
class GlassEffects {
public:
    enum class WiperMode : int {
        Off = 0,
        Slow = 1,
        Fast = 2
    };

    struct Conditions {
        float rainIntensity = 0.0f;
        float snowIntensity = 0.0f;
        float humidity01 = 0.5f;
        float outsideTempC = 15.0f;
        float speedMps = 0.0f;
        float altitudeM = 0.0f;
        glm::vec3 localVelocity{ 0.0f }; // aircraft-local airflow (m/s)
        float rollRateRad = 0.0f;
        float yawRateRad = 0.0f;
        float sunFacing = 0.0f;          // 0..1 view alignment with the sun
        float nightFactor = 0.0f;
        float timeSeconds = 0.0f;
        float deltaTime = 0.016f;
        int effectsLevel = 2;            // 0 = off, 1 = reduced, 2 = full
        bool cockpitView = false;
    };

    bool initialize();
    void releaseGL();

    // Advances wipers, rain film, fog and ice. Deterministic for a given input sequence.
    void update(const Conditions& c);

    // Renders the glass panes in aircraft local space (call inside the cockpit scene pass).
    void render(const glm::mat4& view,
                const glm::mat4& projection,
                const glm::mat4& aircraftModel,
                const glm::vec3& cameraLocalPos,
                const glm::vec3& sunDirLocal,
                const glm::vec3& lightColor,
                const glm::vec3& ambientColor,
                bool lookBackBlendHigh,
                float simTimeSeconds) const;

    void cycleWiperMode();
    void setWiperMode(WiperMode mode) { m_wiperMode = mode; }
    WiperMode getWiperMode() const { return m_wiperMode; }
    // Selects the flight-deck glass layout: true = Boeing 737 large windshield panes
    // that match the 737 interior frames and 3D wipers; false = legacy cockpit aperture.
    void setCockpitDeck(bool boeingDeck);
    // Selects the Cessna 172 high-wing glass layout (sloped windshield + door / rear side panes).
    void setCessnaDeck(bool cessnaDeck);

    void setDefogActive(bool on) { m_defogActive = on; }
    bool isDefogActive() const { return m_defogActive; }
    void setDeiceActive(bool on) { m_deiceActive = on; }
    bool isDeiceActive() const { return m_deiceActive; }

    void setEnabled(bool on) { m_enabled = on; }
    bool isEnabled() const { return m_enabled; }

    float getFogAmount() const { return m_fog01; }
    float getIceAmount() const { return m_ice01; }
    float getRainFilm() const { return m_rainFilm; }
    float getWiperAngle(int pane) const { return (pane == 0) ? m_wiperLeft : m_wiperRight; }
    bool wipersActiveInPrecipitation() const { return m_wiperMode != WiperMode::Off && m_precipitationActive; }

    // Testable, GPU-independent estimates used by the self-verification suite.
    static float estimateDropCoverage(float rain01, float snow01, float speed01);
    static float estimateWiperClearFraction(WiperMode mode, bool precipitation);
    static float estimateHighSpeedRetention(float speed01);

    static const char* getWiperModeName(WiperMode mode);

private:
    void buildPaneGeometry();

    Shader m_shader;
    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    int m_vertexCount = 0;
    bool m_shaderReady = false;
    bool m_boeingDeck = false;
    bool m_cessnaDeck = false;

    bool m_enabled = true;
    WiperMode m_wiperMode = WiperMode::Off;
    bool m_defogActive = false;
    bool m_deiceActive = false;

    float m_wiperLeft = 0.0f;
    float m_wiperRight = 0.0f;
    float m_wiperPhase = 0.0f;
    float m_rainFilm = 0.0f;
    float m_snowFilm = 0.0f;
    float m_fog01 = 0.0f;
    float m_ice01 = 0.0f;
    float m_speed01 = 0.0f;
    float m_night = 0.0f;
    float m_sunFacing = 0.0f;
    float m_flowX = 0.0f;
    bool m_precipitationActive = false;
};
