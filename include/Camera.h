#pragma once

#include "Aircraft.h"

#include <glm/glm.hpp>

enum class CameraMode {
    ThirdPersonChase = 0,
    FirstPersonCockpit = 1,
    CinematicCrash = 2
};

// Manages smooth third-person chase, first-person cockpit, camera shake, and cinematic crash orbit cameras.
class Camera {
public:
    Camera() = default;

    void snapToAircraft(const Aircraft& aircraft);
    void update(const Aircraft& aircraft,
                float deltaTime,
                float gLoad = 1.0f,
                float longAccelMps2 = 0.0f,
                float turbulenceStrength = 0.0f,
                float simTimeSec = 0.0f);

    void toggleMode();
    void setMode(CameraMode mode) { m_mode = mode; }
    void startCrashCamera(const glm::dvec3& wreckPos);
    void exitCrashCamera(const Aircraft& aircraft);
    void triggerShake(float intensity, float duration);

    // Clamped cockpit pilot head look & FOV zoom (deg)
    void addCockpitLookDelta(float yawDeltaDeg, float pitchDeltaDeg);
    void setCockpitLookAngles(float yawDeg, float pitchDeg, float fovDeg = 64.0f);
    void adjustCockpitFov(float deltaDeg);
    void resetCockpitView();
    float getCockpitYawDeg() const { return m_cockpitYawDeg; }
    float getCockpitPitchDeg() const { return m_cockpitPitchDeg; }
    float getCockpitTargetFovDeg() const { return m_cockpitTargetFovDeg; }

    CameraMode getMode() const { return m_mode; }
    const char* getModeName() const {
        if (m_mode == CameraMode::CinematicCrash) return "CRASH CAM";
        return (m_mode == CameraMode::ThirdPersonChase) ? "CHASE" : "COCKPIT";
    }

    glm::mat4 getViewMatrix() const;
    glm::mat4 getProjectionMatrix(float aspectRatio, float nearPlane = 0.35f, float farPlane = 8500.0f) const;

    const glm::dvec3& getWorldPosition() const { return m_position; }
    glm::vec3 getCameraRelativeRenderPos() const {
        return glm::vec3(0.0f, static_cast<float>(m_position.y), 0.0f);
    }
    glm::vec3 getForward() const { return glm::normalize(glm::vec3(m_target - m_position)); }
    glm::vec3 getRight() const { return glm::normalize(glm::cross(getForward(), m_up)); }
    float getFovDegrees() const { return m_fovDegrees; }

private:
    CameraMode m_mode = CameraMode::ThirdPersonChase;
    CameraMode m_preCrashMode = CameraMode::ThirdPersonChase;

    glm::dvec3 m_position{0.0, 200.0, 240.0};
    glm::dvec3 m_target{0.0, 200.0, 200.0};
    glm::vec3 m_up{0.0f, 1.0f, 0.0f};
    float m_fovDegrees = 58.0f;
    bool m_initialized = false;

    float m_cockpitYawDeg = 0.0f;
    float m_cockpitPitchDeg = 0.0f;
    float m_cockpitTargetFovDeg = 64.0f;

    glm::dvec3 m_crashWreckPos{0.0};
    float m_crashOrbitAngle = 0.6f;
    float m_shakeIntensity = 0.0f;
    float m_shakeDuration = 0.0f;
    float m_shakeElapsed = 0.0f;
    glm::vec3 m_cockpitHeadOffset{0.0f};
};
