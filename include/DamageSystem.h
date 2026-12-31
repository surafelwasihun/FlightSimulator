#pragma once

#include "Aircraft.h"
#include "BirdSystem.h"
#include "Collision.h"

#include <glm/glm.hpp>

#include <string>

enum class DamageSeverity : uint8_t {
    None = 0,
    Minor = 1,
    Moderate = 2,
    Severe = 3,
    Critical = 4
};

enum class EngineStatus : uint8_t {
    Nominal = 0,
    Degraded = 1,
    Critical = 2,
    Failed = 3
};

enum class GearStatus : uint8_t {
    Intact = 0,
    Damaged = 1,
    Collapsed = 2
};

enum class LandingOutcome : uint8_t {
    None = 0,
    SuccessfulRunwayLanding = 1, // "SUCCESSFUL RUNWAY LANDING"
    HardRunwayLanding = 2,       // "HARD RUNWAY LANDING"
    EmergencyGrassField = 3,     // "EMERGENCY LANDING - GRASS/FIELD"
    EmergencyRoad = 4,           // "EMERGENCY LANDING - ROAD"
    UnauthorizedTaxiway = 5,     // "UNAUTHORIZED LANDING - TAXIWAY"
    OffRunwayLanding = 6,        // "OFF-RUNWAY LANDING"
    Crashed = 7                  // "CRASHED"
};

struct DamageEventOutput {
    bool hitTriggered = false;
    bool newCrashConfirmed = false;
    bool safeLandingTriggered = false;
    bool cautionAlertActive = false;
    float damageApplied = 0.0f;
    float shakeIntensity = 0.0f;
    float shakeDuration = 0.0f;
    glm::dvec3 impactPos{ 0.0 };
    glm::vec3 impactNormal{ 0.0f, 1.0f, 0.0f };
};

// Evaluates aircraft impacts, runway/off-runway landings, progressive structural & engine
// damage, aerodynamic control degradation, and single-trigger crash lockdown.
class DamageSystem {
public:
    DamageSystem() = default;

    void reset();
    void markParkedOnGround();
    void onCrashModeChanged(bool enabled);
    void setStatusBanner(const std::string& msg, float durationSec = 3.2f);

    DamageEventOutput processFrame(const CollisionResult& col,
                                   Aircraft& aircraft,
                                   bool crashModeEnabled,
                                   float deltaTime);

    // Applies a resolved bird strike to the same health / engine / warning state.
    // A single strike never forces a crash unless the airframe is already critical.
    DamageEventOutput applyBirdStrike(const BirdStrikeEvent& strike,
                                      Aircraft& aircraft,
                                      bool crashModeEnabled);

    FlightDamageModifiers getFlightModifiers() const;

    float getHealthPercent() const { return m_health; }
    DamageSeverity getSeverity() const { return m_severity; }
    EngineStatus getEngineStatus() const { return m_engineStatus; }
    GearStatus getGearStatus() const { return m_gearStatus; }
    bool isCrashed() const { return m_crashed; }
    bool isGrounded() const { return m_grounded; }
    float getImpactSpeedAtCrashKts() const { return m_crashImpactSpeedKts; }
    const std::string& getCrashReason() const { return m_crashReason; }
    std::string getActiveStatusBanner() const;

    LandingOutcome getLandingOutcome() const { return m_landingOutcome; }
    float getTouchdownSpeedKts() const { return m_touchdownSpeedKts; }
    float getTouchdownSinkMps() const { return m_touchdownSinkMps; }
    float getTouchdownCenterlineDevM() const { return m_touchdownDevM; }
    float getTouchdownHeadingErrDeg() const { return m_touchdownHdgErrDeg; }

    static const char* getSeverityLabel(DamageSeverity sev);
    static const char* getEngineLabel(EngineStatus eng);
    static const char* getGearLabel(GearStatus gear);
    static const char* getLandingOutcomeLabel(LandingOutcome outcome);

private:
    float m_health = 100.0f;
    DamageSeverity m_severity = DamageSeverity::None;
    EngineStatus m_engineStatus = EngineStatus::Nominal;
    GearStatus m_gearStatus = GearStatus::Intact;
    LandingOutcome m_landingOutcome = LandingOutcome::None;

    bool m_crashed = false;
    bool m_grounded = false;
    bool m_announcedSafeLanding = false;
    float m_airborneTimer = 0.0f;
    float m_cooldownTimer = 0.0f;
    float m_bannerTimer = 0.0f;
    float m_crashImpactSpeedKts = 0.0f;
    float m_touchdownSpeedKts = 0.0f;
    float m_touchdownSinkMps = 0.0f;
    float m_touchdownDevM = 0.0f;
    float m_touchdownHdgErrDeg = 0.0f;
    glm::vec3 m_damageTorqueSign{ 1.0f, 0.0f, 1.0f };
    SurfaceType m_lastGroundSurface = SurfaceType::AirportRunway;
    glm::vec3 m_lastGroundNormal{ 0.0f, 1.0f, 0.0f };
    glm::vec3 m_lastForward{ 0.0f, 0.0f, -1.0f };

    std::string m_statusBanner;
    std::string m_crashReason;

    void updateDerivedStates();
};
