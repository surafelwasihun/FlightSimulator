#include "Camera.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>

void Camera::addCockpitLookDelta(float yawDeltaDeg, float pitchDeltaDeg) {
    m_cockpitYawDeg = std::clamp(m_cockpitYawDeg + yawDeltaDeg, -112.0f, 112.0f);
    m_cockpitPitchDeg = std::clamp(m_cockpitPitchDeg + pitchDeltaDeg, -44.0f, 40.0f);
}

void Camera::setCockpitLookAngles(float yawDeg, float pitchDeg, float fovDeg) {
    m_cockpitYawDeg = std::clamp(yawDeg, -112.0f, 112.0f);
    m_cockpitPitchDeg = std::clamp(pitchDeg, -44.0f, 40.0f);
    m_cockpitTargetFovDeg = std::clamp(fovDeg, 34.0f, 72.0f);
}

void Camera::adjustCockpitFov(float deltaDeg) {
    m_cockpitTargetFovDeg = std::clamp(m_cockpitTargetFovDeg + deltaDeg, 34.0f, 72.0f);
}

void Camera::resetCockpitView() {
    m_cockpitYawDeg = 0.0f;
    m_cockpitPitchDeg = 0.0f;
    m_cockpitTargetFovDeg = 64.0f;
}

void Camera::snapToAircraft(const Aircraft& aircraft) {
    const glm::dvec3 fwd(aircraft.getForward());
    const glm::dvec3 upVec(aircraft.getUp());

    if (m_mode == CameraMode::ThirdPersonChase) {
        m_position = aircraft.getWorldPosition() - fwd * 18.5 + upVec * 5.0;
        m_target   = aircraft.getWorldPosition() + fwd * 14.0;
        m_up       = aircraft.getUp();
        m_fovDegrees = 58.0f;
    } else {
        const float yawR = glm::radians(-m_cockpitYawDeg);
        const float pitR = glm::radians(m_cockpitPitchDeg - 4.5f);
        const glm::quat localLook =
            glm::angleAxis(yawR, glm::vec3(0.0f, 1.0f, 0.0f)) *
            glm::angleAxis(pitR, glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 worldLookFwd = glm::normalize(aircraft.getOrientation() * (localLook * glm::vec3(0.0f, 0.0f, -1.0f)));
        const glm::vec3 worldLookUp  = glm::normalize(aircraft.getOrientation() * (localLook * glm::vec3(0.0f, 1.0f,  0.0f)));
        m_position = aircraft.getCockpitWorldPosition();
        m_target   = m_position + glm::dvec3(worldLookFwd) * 60.0;
        m_up       = worldLookUp;
        m_fovDegrees = m_cockpitTargetFovDeg;
    }
    m_initialized = true;
}

void Camera::toggleMode() {
    if (m_mode == CameraMode::CinematicCrash) {
        return; // Keep cinematic wreck camera active until Restart Flight or Crash Mode OFF
    }
    m_mode = (m_mode == CameraMode::ThirdPersonChase)
        ? CameraMode::FirstPersonCockpit
        : CameraMode::ThirdPersonChase;
    m_preCrashMode = m_mode;
}

void Camera::startCrashCamera(const glm::dvec3& wreckPos) {
    if (m_mode != CameraMode::CinematicCrash) {
        m_preCrashMode = m_mode;
    }
    m_mode = CameraMode::CinematicCrash;
    m_crashWreckPos = wreckPos;
    m_crashOrbitAngle = 0.7f;
}

void Camera::exitCrashCamera(const Aircraft& aircraft) {
    if (m_mode == CameraMode::CinematicCrash) {
        m_mode = m_preCrashMode;
    }
    m_shakeIntensity = 0.0f;
    m_shakeDuration = 0.0f;
    snapToAircraft(aircraft);
}

void Camera::triggerShake(float intensity, float duration) {
    if (intensity >= m_shakeIntensity * 0.75f || m_shakeElapsed >= m_shakeDuration) {
        m_shakeIntensity = std::max(m_shakeIntensity, intensity);
        m_shakeDuration = std::max(duration, 0.1f);
        m_shakeElapsed = 0.0f;
    }
}

void Camera::update(const Aircraft& aircraft,
                    float deltaTime,
                    float gLoad,
                    float longAccelMps2,
                    float turbulenceStrength,
                    float simTimeSec) {
    if (!m_initialized) {
        snapToAircraft(aircraft);
        return;
    }

    const float dt = std::clamp(deltaTime, 0.0f, 0.05f);
    const glm::dvec3 fwd(aircraft.getForward());
    const glm::dvec3 upVec(aircraft.getUp());

    if (m_mode == CameraMode::CinematicCrash) {
        m_crashOrbitAngle += 0.28f * dt;
        m_crashWreckPos = glm::mix(m_crashWreckPos, aircraft.getWorldPosition(), static_cast<double>(std::min(1.0f, 4.0f * dt)));
        const double orbitR = 30.0;
        const double camX = m_crashWreckPos.x + std::sin(static_cast<double>(m_crashOrbitAngle)) * orbitR;
        const double camZ = m_crashWreckPos.z + std::cos(static_cast<double>(m_crashOrbitAngle)) * orbitR;
        const double camY = m_crashWreckPos.y + 11.5;

        const glm::dvec3 desiredPos(camX, camY, camZ);
        const glm::dvec3 desiredTarget = m_crashWreckPos + glm::dvec3(0.0, 2.0, 0.0);
        const float orbitAlpha = 1.0f - std::exp(-3.2f * dt);
        m_position = glm::mix(m_position, desiredPos, static_cast<double>(orbitAlpha));
        m_target   = glm::mix(m_target, desiredTarget, static_cast<double>(orbitAlpha));
        m_up       = glm::normalize(glm::mix(m_up, glm::vec3(0.0f, 1.0f, 0.0f), orbitAlpha));
        m_fovDegrees += (54.0f - m_fovDegrees) * orbitAlpha;
    } else if (m_mode == CameraMode::ThirdPersonChase) {
        const float speedNorm = glm::clamp(std::abs(aircraft.getSpeed()) / aircraft.getMaxSpeed(), 0.0f, 1.0f);
        const double followDist   = 17.5 + static_cast<double>(speedNorm) * 3.5;
        const double followHeight = 4.6  + static_cast<double>(speedNorm) * 0.8;

        const glm::dvec3 desiredPos    = aircraft.getWorldPosition() - fwd * followDist + upVec * followHeight;
        const glm::dvec3 desiredTarget = aircraft.getWorldPosition() + fwd * 16.0 + upVec * 0.6;

        const glm::vec3 desiredUp = glm::normalize(glm::mix(glm::vec3(0.0f, 1.0f, 0.0f), aircraft.getUp(), 0.72f));
        const float desiredFov = 56.0f + speedNorm * 8.0f;

        const float posAlpha = 1.0f - std::exp(-7.5f * dt);
        const float tgtAlpha = 1.0f - std::exp(-11.0f * dt);
        const float upAlpha  = 1.0f - std::exp(-6.0f * dt);

        m_position = glm::mix(m_position, desiredPos, static_cast<double>(posAlpha));
        m_target   = glm::mix(m_target, desiredTarget, static_cast<double>(tgtAlpha));
        m_up       = glm::normalize(glm::mix(m_up, desiredUp, upAlpha));
        m_fovDegrees += (desiredFov - m_fovDegrees) * posAlpha;
    } else {
        const float yawR = glm::radians(-m_cockpitYawDeg);
        const float pitR = glm::radians(m_cockpitPitchDeg - 4.5f);
        const glm::quat localLook =
            glm::angleAxis(yawR, glm::vec3(0.0f, 1.0f, 0.0f)) *
            glm::angleAxis(pitR, glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 worldLookFwd = glm::normalize(aircraft.getOrientation() * (localLook * glm::vec3(0.0f, 0.0f, -1.0f)));
        const glm::vec3 worldLookUp  = glm::normalize(aircraft.getOrientation() * (localLook * glm::vec3(0.0f, 1.0f,  0.0f)));

        const glm::dvec3 desiredPos    = aircraft.getCockpitWorldPosition();
        const float desiredFov = m_cockpitTargetFovDeg;

        // Damped pilot seat head inertia & turbulence buffeting clamped safely inside the cockpit tub
        const float accBack = std::clamp(longAccelMps2 * 0.0022f, -0.022f, +0.024f);
        const float gDrop   = std::clamp(-(gLoad - 1.0f) * 0.014f, -0.024f, +0.020f);
        const float rollSway = std::clamp(aircraft.getRollDegrees() * 0.00035f, -0.018f, +0.018f);
        const float speedFrac = std::clamp(aircraft.getSpeed() / 160.0f, 0.0f, 1.0f);
        const float vibAmp = (0.0008f + 0.0045f * std::clamp(turbulenceStrength, 0.0f, 1.0f)) * speedFrac;
        const glm::vec3 targetLocalHead(
            rollSway + std::sin(simTimeSec * 29.0f) * vibAmp,
            gDrop + std::cos(simTimeSec * 37.0f) * vibAmp * 1.15f,
            accBack + std::sin(simTimeSec * 23.0f) * vibAmp * 0.7f
        );
        const float headAlpha = 1.0f - std::exp(-9.0f * dt);
        m_cockpitHeadOffset += (targetLocalHead - m_cockpitHeadOffset) * headAlpha;
        const glm::vec3 worldHeadShift = aircraft.getOrientation() * m_cockpitHeadOffset;

        m_position = desiredPos + glm::dvec3(worldHeadShift);
        const glm::dvec3 desiredTarget = m_position + glm::dvec3(worldLookFwd) * 80.0;
        const float alpha = 1.0f - std::exp(-34.0f * dt);
        m_target   = glm::mix(m_target, desiredTarget, static_cast<double>(alpha));
        m_up       = glm::normalize(glm::mix(m_up, worldLookUp, alpha));
        m_fovDegrees += (desiredFov - m_fovDegrees) * (1.0f - std::exp(-12.0f * dt));
    }

    if (m_shakeElapsed < m_shakeDuration && m_shakeIntensity > 0.001f) {
        m_shakeElapsed += dt;
        const float decay = std::max(0.0f, 1.0f - (m_shakeElapsed / std::max(m_shakeDuration, 0.01f)));
        const float amp = m_shakeIntensity * decay * decay;
        const float ox = std::sin(m_shakeElapsed * 47.0f) * amp * 0.65f;
        const float oy = std::cos(m_shakeElapsed * 63.0f) * amp * 0.55f;
        const float oz = std::sin(m_shakeElapsed * 53.0f + 1.3f) * amp * 0.45f;
        m_position += glm::dvec3(ox, oy, oz);
        m_target   += glm::dvec3(ox * 0.45f, oy * 0.45f, oz * 0.45f);
        if (m_shakeElapsed >= m_shakeDuration) {
            m_shakeIntensity = 0.0f;
        }
    }
}

glm::mat4 Camera::getViewMatrix() const {
    // Camera-relative XZ origin avoids 32-bit float jitter after flying hundreds of kilometers
    const glm::vec3 eye(0.0f, static_cast<float>(m_position.y), 0.0f);
    const glm::vec3 relTarget(
        static_cast<float>(m_target.x - m_position.x),
        static_cast<float>(m_target.y),
        static_cast<float>(m_target.z - m_position.z)
    );
    return glm::lookAt(eye, relTarget, m_up);
}

glm::mat4 Camera::getProjectionMatrix(float aspectRatio, float nearPlane, float farPlane) const {
    const float safeAspect = (aspectRatio > 0.01f) ? aspectRatio : 16.0f / 9.0f;
    return glm::perspective(glm::radians(m_fovDegrees), safeAspect, nearPlane, farPlane);
}
