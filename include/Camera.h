#pragma once

#include "Aircraft.h"

#include <glm/glm.hpp>

enum class CameraMode {
    ThirdPersonChase = 0,
    FirstPersonCockpit = 1,
    CinematicCrash = 2,
    ExternalRear = 3,
    ExteriorOrbit = 4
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

    // Fixed exterior shot around the aircraft: azimuth 0 = behind (rear view),
    // 180 = ahead of the nose (front view), 90 = right side; elevation 0..90 deg.
    void setExteriorOrbit(float azimuthDeg, float elevationDeg, float distanceM, float targetY = 0.55f);
    // Focused exterior shot: same orbit, but aimed at an arbitrary aircraft-local point.
    void setExteriorOrbitFocus(float azimuthDeg, float elevationDeg, float distanceM, const glm::vec3& targetLocal);

    // Lateral seat offset in aircraft local space (e.g. copilot seat) for cockpit views.
    void setCockpitSeatOffset(const glm::vec3& localOffset) { m_cockpitSeatOffset = localOffset; }

    // Hold-to-look-back: blends the cockpit head 180 deg about the yaw axis while
    // keeping the eye at the pilot seat, then returns smoothly on release.
    void setLookBackActive(bool active) { m_lookBackTarget = active ? 1.0f : 0.0f; }
    bool isLookBackActive() const { return m_lookBackTarget > 0.5f; }
    float getLookBackBlend() const { return m_lookBackBlend; }
    void startCrashCamera(const glm::dvec3& wreckPos);
    void exitCrashCamera(const Aircraft& aircraft);
    void triggerShake(float intensity, float duration);

    // Clamped cockpit pilot head look & FOV zoom (deg)
    void addCockpitLookDelta(float yawDeltaDeg, float pitchDeltaDeg);
    void setCockpitLookAngles(float yawDeg, float pitchDeg, float fovDeg = 58.0f);
    void adjustCockpitFov(float deltaDeg);
    void resetCockpitView();
    float getCockpitYawDeg() const { return m_cockpitYawDeg; }
    float getCockpitPitchDeg() const { return m_cockpitPitchDeg; }
    float getCockpitTargetFovDeg() const { return m_cockpitTargetFovDeg; }

    CameraMode getMode() const { return m_mode; }
    const char* getModeName() const {
        if (m_mode == CameraMode::CinematicCrash) return "CRASH CAM";
        if (m_mode == CameraMode::ExternalRear) return "REAR";
        if (m_mode == CameraMode::ExteriorOrbit) return "EXTERIOR";
        return (m_mode == CameraMode::ThirdPersonChase) ? "CHASE" : "COCKPIT";
    }

    glm::mat4 getViewMatrix() const;
    glm::mat4 getProjectionMatrix(float aspectRatio, float nearPlane = 0.35f, float farPlane = 8500.0f) const;

    const glm::dvec3& getWorldPosition() const { return m_position; }
    glm::vec3 getCameraRelativeRenderPos() const {
        return glm::vec3(0.0f, static_cast<float>(m_position.y), 0.0f);
    }
    glm::vec3 getForward() const { return glm::normalize(glm::vec3(m_target - m_position)); }
    glm::vec3 getUpVector() const { return m_up; }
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
    float m_cockpitYawTargetDeg = 0.0f;
    float m_cockpitPitchTargetDeg = 0.0f;
    float m_cockpitTargetFovDeg = 58.0f;
    float m_lookBackBlend = 0.0f;
    float m_lookBackTarget = 0.0f;

    glm::dvec3 m_crashWreckPos{0.0};
    float m_crashOrbitAngle = 0.6f;
    float m_shakeIntensity = 0.0f;
    float m_shakeDuration = 0.0f;
    float m_shakeElapsed = 0.0f;
    glm::vec3 m_cockpitHeadOffset{0.0f};
    glm::vec3 m_cockpitSeatOffset{0.0f};
    float m_orbitAzimuthDeg = 180.0f;
    float m_orbitElevationDeg = 12.0f;
    float m_orbitDistanceM = 15.0f;
    glm::vec3 m_orbitTargetLocal{ 0.0f, 0.55f, 0.0f };
};
