#include "Autopilot.h"

#include <algorithm>
#include <cmath>

float Autopilot::wrap360(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r < 0.0f) r += 360.0f;
    return r;
}

float Autopilot::wrapSigned180(float deg) {
    float r = wrap360(deg);
    if (r > 180.0f) r -= 360.0f;
    return r;
}

void Autopilot::reset(const Aircraft& aircraft) {
    m_state = AutopilotState{};
    m_state.targetHeadingDeg = std::round(wrap360(aircraft.getHeadingDegrees()));
    m_state.targetAltitudeFt = std::clamp(std::round((aircraft.getPosition().y * 3.28084f) / 100.0f) * 100.0f, 500.0f, 15000.0f);
    m_state.targetSpeedKts   = std::clamp(std::round((aircraft.getSpeed() * 1.94384f) / 5.0f) * 5.0f, 110.0f, 360.0f);
    m_state.targetVsFpm = 0.0f;
    m_disconnectBannerTimer = 0.0f;
    m_manualOverrideHoldSec = 0.0f;
    m_ilsLocPrevDots = 0.0f;
    m_ilsLocDotsRate = 0.0f;
}

bool Autopilot::toggleMaster(const Aircraft& aircraft, bool canEngage) {
    if (!aircraft.hasAutopilotSystem()) {
        m_state.master = false;
        return false;
    }
    if (m_state.master) {
        setMaster(false, aircraft, "PILOT DISCONNECT");
        return false;
    }
    if (!canEngage) {
        m_state.disconnectedBannerActive = true;
        m_state.disconnectReason = "AP INHIBITED (CRITICAL STATE)";
        m_disconnectBannerTimer = 2.6f;
        return false;
    }
    setMaster(true, aircraft);
    return true;
}

void Autopilot::setMaster(bool enabled, const Aircraft& aircraft, const std::string& reason) {
    if (enabled && !aircraft.hasAutopilotSystem()) {
        return;
    }
    if (enabled == m_state.master) {
        return;
    }
    m_state.master = enabled;
    if (enabled) {
        m_state.disconnectedBannerActive = false;
        m_state.disconnectReason.clear();
        m_disconnectBannerTimer = 0.0f;
        m_manualOverrideHoldSec = 0.0f;
        // Synchronize active bugs smoothly if current targets haven't been preset manually
        if (m_state.lateral == ApLateralMode::HeadingHold && m_state.targetHeadingDeg == 0.0f) {
            m_state.targetHeadingDeg = std::round(wrap360(aircraft.getHeadingDegrees()));
        }
        if (m_state.targetAltitudeFt < 100.0f) {
            m_state.targetAltitudeFt = std::clamp(std::round((aircraft.getPosition().y * 3.28084f) / 100.0f) * 100.0f, 500.0f, 15000.0f);
        }
        if (m_state.targetSpeedKts < 80.0f) {
            m_state.targetSpeedKts = std::clamp(std::round((aircraft.getSpeed() * 1.94384f) / 5.0f) * 5.0f, 110.0f, 360.0f);
        }
    } else {
        m_state.navCaptured = false;
        m_state.ilsLocCaptured = false;
        m_state.ilsGsCaptured = false;
        if (!reason.empty()) {
            m_state.disconnectedBannerActive = true;
            m_state.disconnectReason = reason;
            m_disconnectBannerTimer = 3.0f;
        }
    }
}

void Autopilot::toggleHeadingHold(const Aircraft& aircraft) {
    if (m_state.lateral == ApLateralMode::HeadingHold) {
        m_state.lateral = ApLateralMode::WingLevel;
    } else {
        m_state.lateral = ApLateralMode::HeadingHold;
        m_state.targetHeadingDeg = std::round(wrap360(aircraft.getHeadingDegrees()));
    }
}

void Autopilot::toggleAltitudeHold(const Aircraft& aircraft) {
    if (m_state.vertical == ApVerticalMode::AltitudeHold) {
        m_state.vertical = ApVerticalMode::PitchHold;
    } else {
        m_state.vertical = ApVerticalMode::AltitudeHold;
        m_state.targetAltitudeFt = std::clamp(std::round((aircraft.getPosition().y * 3.28084f) / 50.0f) * 50.0f, 400.0f, 15000.0f);
    }
}

void Autopilot::toggleVerticalSpeedHold() {
    m_state.vertical = (m_state.vertical == ApVerticalMode::VerticalSpeed)
        ? ApVerticalMode::AltitudeHold
        : ApVerticalMode::VerticalSpeed;
}

void Autopilot::toggleSpeedHold(const Aircraft& aircraft) {
    if (!aircraft.hasAutothrottleSystem()) {
        return;
    }
    m_state.speedHold = !m_state.speedHold;
    if (m_state.speedHold) {
        m_state.targetSpeedKts = std::clamp(std::round((aircraft.getSpeed() * 1.94384f) / 5.0f) * 5.0f, 100.0f, 360.0f);
    }
}

bool Autopilot::toggleNavMode(bool navSignalValid) {
    if (m_state.lateral == ApLateralMode::NavGps) {
        m_state.lateral = ApLateralMode::HeadingHold;
        m_state.navCaptured = false;
        return false;
    }
    if (!navSignalValid) {
        return false;
    }
    m_state.lateral = ApLateralMode::NavGps;
    m_state.navCaptured = true;
    return true;
}

bool Autopilot::toggleApproachMode(bool ilsSignalValid) {
    if (m_state.lateral == ApLateralMode::ApproachIls) {
        m_state.lateral = ApLateralMode::HeadingHold;
        m_state.vertical = ApVerticalMode::AltitudeHold;
        m_state.ilsLocCaptured = false;
        m_state.ilsGsCaptured = false;
        return false;
    }
    if (!ilsSignalValid) {
        return false;
    }
    m_state.lateral = ApLateralMode::ApproachIls;
    m_state.vertical = ApVerticalMode::GlideSlope;
    return true;
}

void Autopilot::cycleSelectedBug() {
    const int next = (static_cast<int>(m_state.selectedBug) + 1) % 4;
    m_state.selectedBug = static_cast<ApBugSelect>(next);
}

void Autopilot::adjustSelectedBug(int directionSign) {
    const int d = (directionSign >= 0) ? 1 : -1;
    switch (m_state.selectedBug) {
    case ApBugSelect::Heading:
        setTargetHeadingDeg(m_state.targetHeadingDeg + static_cast<float>(d) * 5.0f);
        break;
    case ApBugSelect::Altitude:
        setTargetAltitudeFt(m_state.targetAltitudeFt + static_cast<float>(d) * 200.0f);
        break;
    case ApBugSelect::VerticalSpeed:
        setTargetVsFpm(m_state.targetVsFpm + static_cast<float>(d) * 100.0f);
        break;
    case ApBugSelect::Speed:
        setTargetSpeedKts(m_state.targetSpeedKts + static_cast<float>(d) * 10.0f);
        break;
    }
}

void Autopilot::setTargetHeadingDeg(float deg) {
    m_state.targetHeadingDeg = wrap360(deg);
}

void Autopilot::setTargetAltitudeFt(float altFt) {
    m_state.targetAltitudeFt = std::clamp(altFt, 300.0f, 15000.0f);
}

void Autopilot::setTargetVsFpm(float vsFpm) {
    m_state.targetVsFpm = std::clamp(vsFpm, -2500.0f, 2500.0f);
}

void Autopilot::setTargetSpeedKts(float spdKts) {
    m_state.targetSpeedKts = std::clamp(spdKts, 90.0f, 380.0f);
}

FlightControlInput Autopilot::update(const Aircraft& aircraft,
                                     const FlightControlInput& manualInput,
                                     const DamageSystem& damageSystem,
                                     bool crashModeEnabled,
                                     bool grounded,
                                     float aglAltitudeM,
                                     const ApGuidanceSignals& guidance,
                                     float deltaTime,
                                     bool& outJustDisconnected,
                                     bool& outEmergencyDisconnect) {
    outJustDisconnected = false;
    outEmergencyDisconnect = false;

    const float dt = std::max(0.0f, deltaTime);
    if (m_disconnectBannerTimer > 0.0f) {
        m_disconnectBannerTimer = std::max(0.0f, m_disconnectBannerTimer - dt);
        if (m_disconnectBannerTimer <= 0.0f) {
            m_state.disconnectedBannerActive = false;
            m_state.disconnectReason.clear();
        }
    }

    if (!m_state.master) {
        return manualInput;
    }

    // 1. Safety disconnect conditions (crashed, severe damage, dual engine loss, fuel empty, or touchdown rollout)
    const bool criticalDamage = crashModeEnabled &&
        (damageSystem.isCrashed() || damageSystem.getSeverity() >= DamageSeverity::Severe);
    const bool noEnginesRunning = (aircraft.getRunningEngineCount() == 0);
    if (criticalDamage || noEnginesRunning || aircraft.isFuelEmpty()) {
        setMaster(false, aircraft, criticalDamage ? "AP DISC - CRITICAL DAMAGE" : "AP DISC - ENGINE OUT");
        outJustDisconnected = true;
        outEmergencyDisconnect = true;
        return manualInput;
    }
    if (grounded && aglAltitudeM < 2.5f) {
        setMaster(false, aircraft, "AP DISC - TOUCHDOWN ROLLOUT");
        outJustDisconnected = true;
        return manualInput;
    }

    // 2. Manual flight-stick override disconnects AP immediately so pilot retains full authority
    const bool stickActive = (std::abs(manualInput.pitch) > 0.35f) ||
                             (std::abs(manualInput.roll)  > 0.35f) ||
                             (std::abs(manualInput.yaw)   > 0.45f);
    if (stickActive) {
        m_manualOverrideHoldSec += dt;
        if (m_manualOverrideHoldSec >= 0.04f) {
            setMaster(false, aircraft, "AP DISC - MANUAL OVERRIDE");
            outJustDisconnected = true;
            return manualInput;
        }
    } else {
        m_manualOverrideHoldSec = 0.0f;
    }

    FlightControlInput out = manualInput;

    // 3. Lateral Control Law (Heading / GPS NAV / ILS Localizer -> smooth bank + coordinated turn yaw)
    const float curHdgDeg = aircraft.getHeadingDegrees();
    const float curRollDeg = aircraft.getRollDegrees();
    const float curRollRad = glm::radians(curRollDeg);

    float desiredHeadingDeg = m_state.targetHeadingDeg;
    float maxBankDeg = 24.0f;

    if (m_state.lateral == ApLateralMode::WingLevel) {
        desiredHeadingDeg = curHdgDeg;
        maxBankDeg = 0.0f;
    } else if (m_state.lateral == ApLateralMode::NavGps) {
        if (guidance.navValid) {
            m_state.navCaptured = true;
            // Smooth asymptotic cross-track intercept: crisp intercept far out, zero overshoot on centerline
            const float xtkIntercept = -36.0f * std::tanh(guidance.navCrossTrackKm * 3.6f);
            desiredHeadingDeg = wrap360(guidance.navDesiredTrackDeg + xtkIntercept);
            maxBankDeg = 25.0f;
        } else {
            m_state.navCaptured = false;
            m_state.lateral = ApLateralMode::HeadingHold;
            desiredHeadingDeg = m_state.targetHeadingDeg;
        }
    } else if (m_state.lateral == ApLateralMode::ApproachIls) {
        if (guidance.ilsLocValid) {
            m_state.ilsLocCaptured = (std::abs(guidance.ilsLocDevDots) <= 1.2f);
            // Localizer beam intercept: +devDots = needle right = fly right -> positive heading correction.
            // Add damped deviation-rate lead (negative when the beam error is closing) so heavier,
            // slower-rolling airframes do not overshoot and oscillate across the centreline.
            const float dotsRate = (guidance.ilsLocDevDots - m_ilsLocPrevDots) / std::max(deltaTime, 0.01f);
            m_ilsLocDotsRate += (dotsRate - m_ilsLocDotsRate) * std::min(1.0f, deltaTime * 2.5f);
            m_ilsLocPrevDots = guidance.ilsLocDevDots;
            // Slow-rolling airframes (e.g. 737-800: 42 deg/s vs A320neo: 57 deg/s) get a softer
            // heading gain and more deviation-rate lead, so they do not weave across the
            // narrow beam on short final. The A320neo reference tuning (57 deg/s) is unchanged.
            const float rollRatio = std::clamp(57.0f / std::max(20.0f, aircraft.getSpec().rollRateDegPerSec), 1.0f, 1.6f);
            const float locIntercept = std::clamp(guidance.ilsLocDevDots * (24.0f / rollRatio) +
                                                      m_ilsLocDotsRate * (9.0f * rollRatio),
                                                  -32.0f / rollRatio, 32.0f / rollRatio);
            desiredHeadingDeg = wrap360(guidance.ilsCourseDeg + locIntercept);
            maxBankDeg = (guidance.ilsDistanceM < 900.0f) ? 12.0f : 18.0f;
        } else {
            m_state.ilsLocCaptured = false;
        }
    }

    const float hdgErrDeg = (m_state.lateral == ApLateralMode::WingLevel)
        ? 0.0f
        : wrapSigned180(desiredHeadingDeg - curHdgDeg);
    const float targetRollDeg = std::clamp(hdgErrDeg * 0.95f, -maxBankDeg, maxBankDeg);
    const float rollErrDeg = targetRollDeg - curRollDeg;
    out.roll = std::clamp(rollErrDeg * 0.036f - glm::degrees(aircraft.getRollRate()) * 0.012f, -0.65f, 0.65f);

    // Coordinated yaw turn rate proportional to desired bank/heading error (+Q = left, -E = right)
    // Counteract single-engine asymmetric yaw torque (-bias cancels dead-engine drag)
    const float yawFromBank = -std::sin(curRollRad) * 0.42f;
    const float yawFromErr  = -std::clamp(hdgErrDeg * 0.012f, -0.35f, 0.35f);
    out.yaw = std::clamp(0.60f * yawFromBank + 0.40f * yawFromErr - aircraft.getEngineAsymmetryYawBias() * 0.08f,
                         -0.65f, 0.65f);

    // 4. Vertical Control Law (Altitude / VS / ILS Glideslope -> smooth pitch command)
    const float curAltM = aircraft.getPosition().y;
    const float curVsMps = aircraft.getVelocity().y;
    const float speedMps = std::max(28.0f, aircraft.getSpeed());
    // Flare height (and autothrottle retard height): an airframe with a slow pitch response
    // (e.g. 737-800: 13 deg/s vs A320neo: 17 deg/s) starts the flare higher, so the sink rate
    // is arrested before touchdown. The A320neo reference airframe keeps the 9 m flare.
    const float flareAglM = std::clamp(9.0f * (17.0f / std::max(8.0f, aircraft.getSpec().pitchRateDegPerSec)), 9.0f, 13.5f);

    float cmdVsMps = 0.0f;
    if (m_state.vertical == ApVerticalMode::AltitudeHold) {
        const float targetAltM = m_state.targetAltitudeFt * 0.3048f;
        const float altErrM = targetAltM - curAltM;
        cmdVsMps = std::clamp(altErrM * 0.42f, -16.0f, 16.0f);
    } else if (m_state.vertical == ApVerticalMode::VerticalSpeed) {
        cmdVsMps = std::clamp(m_state.targetVsFpm / 196.8504f, -16.0f, 16.0f);
    } else if (m_state.vertical == ApVerticalMode::GlideSlope) {
        if (m_state.ilsGsCaptured && aglAltitudeM < flareAglM && guidance.ilsLocValid) {
            // Smooth autoland flare transitions onto runway aimpoint with gentle ~315 fpm sink.
            // A slow-pitching airframe (737-800: 13 deg/s) gets a firmer (less negative) flare
            // sink command so the pitch law arrests the sink before touchdown; the A320neo
            // reference airframe (17 deg/s, factor 1.0) keeps the original flare law.
            const float flareSlow = std::clamp(17.0f / std::max(8.0f, aircraft.getSpec().pitchRateDegPerSec), 1.0f, 1.5f);
            cmdVsMps = std::clamp((-1.55f - 0.14f * std::max(0.0f, aglAltitudeM)) / flareSlow, -3.2f, -1.45f);
        } else if (guidance.ilsGsValid) {
            m_state.ilsGsCaptured = (std::abs(guidance.ilsGsDevDots) <= 1.2f);
            // Smooth 3-deg nominal sink rate adjusted dynamically by glideslope deviation dots
            const float nomVsMps = guidance.ilsRecommendedFpm / 196.8504f;
            const float corrVs = std::clamp(guidance.ilsGsDevDots * 3.8f, -5.5f, 5.5f);
            cmdVsMps = std::clamp(nomVsMps + corrVs, -10.0f, 4.0f);
        } else if (m_state.ilsGsCaptured && aglAltitudeM < 35.0f) {
            // Past aimpoint close to touchdown: maintain steady final landing descent instead of zooming to cruise alt
            cmdVsMps = -1.8f;
        } else {
            m_state.ilsGsCaptured = false;
            const float targetAltM = m_state.targetAltitudeFt * 0.3048f;
            cmdVsMps = std::clamp((targetAltM - curAltM) * 0.36f, -14.0f, 14.0f);
        }
    } else {
        cmdVsMps = 0.0f;
    }

    const float sinRatio = std::clamp(cmdVsMps / speedMps, -0.36f, 0.36f);
    float targetPitchDeg = glm::degrees(std::asin(sinRatio));
    targetPitchDeg = std::clamp(targetPitchDeg, -12.0f, 16.0f);

    const float pitchErrDeg = targetPitchDeg - aircraft.getPitchDegrees();
    const float vsErrMps = cmdVsMps - curVsMps;
    out.pitch = std::clamp(pitchErrDeg * 0.075f + vsErrMps * 0.024f - glm::degrees(aircraft.getPitchRate()) * 0.012f,
                           -0.65f, 0.65f);

    // 5. Autothrottle (SPD Hold)
    if (m_state.speedHold && std::abs(manualInput.throttle) < 0.05f) {
        if (m_state.lateral == ApLateralMode::ApproachIls && m_state.ilsGsCaptured && aglAltitudeM < flareAglM) {
            // Flare retard. Aircraft without a stall model use the classic idle retard.
            // Aircraft with a stall model (A320neo) bleed speed toward a safe touchdown
            // speed of at least 1.20 x stall: flight-idle with full flap bleeds speed very
            // fast on heavy aircraft, which caused a stall sink and a hard landing.
            float retardThr = 0.16f;
            const float stallMps = aircraft.getStallSpeedMps();
            if (stallMps > 0.5f) {
                const float targetSpeedMps = m_state.targetSpeedKts / 1.94384f;
                const float flapDragScale = 1.0f - 0.34f * std::clamp(aircraft.getFlapAngleDegrees() / 30.0f, 0.0f, 1.0f);
                const float gearDragScale = 1.0f - 0.05f * aircraft.getGearDeployProgress();
                const float aeroMaxMps = std::max(60.0f, aircraft.getMaxSpeed() * flapDragScale * gearDragScale);
                const float touchdownMps = std::max(stallMps * 1.20f, targetSpeedMps * 0.90f);
                retardThr = std::clamp(touchdownMps / aeroMaxMps, 0.05f, 1.0f);
            }
            out.throttle = std::clamp((retardThr - aircraft.getThrottle()) * 3.8f, -1.0f, 1.0f);
        } else {
            const float targetSpeedMps = m_state.targetSpeedKts / 1.94384f;
            const float flapDragScale = 1.0f - 0.34f * std::clamp(aircraft.getFlapAngleDegrees() / 30.0f, 0.0f, 1.0f);
            const float gearDragScale = 1.0f - 0.05f * aircraft.getGearDeployProgress();
            const float aeroMaxMps = std::max(60.0f, aircraft.getMaxSpeed() * flapDragScale * gearDragScale);
            const float spdErrMps = targetSpeedMps - aircraft.getSpeed();
            const float feedFwdThr = std::clamp(targetSpeedMps / aeroMaxMps, 0.06f, 1.0f);
            const float singleEngBoost = (aircraft.getRunningEngineCount() == 1) ? 1.55f : 1.0f;
            const float desiredThr = std::clamp(feedFwdThr * singleEngBoost + spdErrMps * 0.018f, 0.05f, 1.0f);
            out.throttle = std::clamp((desiredThr - aircraft.getThrottle()) * 3.8f, -1.0f, 1.0f);
        }
    }

    return out;
}

const char* Autopilot::getLateralModeName(ApLateralMode m) {
    switch (m) {
    case ApLateralMode::WingLevel:   return "LVL";
    case ApLateralMode::HeadingHold: return "HDG";
    case ApLateralMode::NavGps:      return "NAV";
    case ApLateralMode::ApproachIls: return "APR";
    default:                         return "HDG";
    }
}

const char* Autopilot::getVerticalModeName(ApVerticalMode m) {
    switch (m) {
    case ApVerticalMode::PitchHold:     return "PIT";
    case ApVerticalMode::AltitudeHold:  return "ALT";
    case ApVerticalMode::VerticalSpeed: return "VS";
    case ApVerticalMode::GlideSlope:    return "G/S";
    default:                            return "ALT";
    }
}

const char* Autopilot::getBugName(ApBugSelect b) {
    switch (b) {
    case ApBugSelect::Heading:       return "HDG";
    case ApBugSelect::Altitude:      return "ALT";
    case ApBugSelect::VerticalSpeed: return "VS";
    case ApBugSelect::Speed:         return "SPD";
    default:                         return "HDG";
    }
}
