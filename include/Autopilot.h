#pragma once

#include "Aircraft.h"
#include "DamageSystem.h"

#include <string>

enum class ApLateralMode : uint8_t {
    WingLevel = 0,
    HeadingHold = 1,
    NavGps = 2,
    ApproachIls = 3
};

enum class ApVerticalMode : uint8_t {
    PitchHold = 0,
    AltitudeHold = 1,
    VerticalSpeed = 2,
    GlideSlope = 3
};

enum class ApBugSelect : uint8_t {
    Heading = 0,
    Altitude = 1,
    VerticalSpeed = 2,
    Speed = 3
};

// Optional navigation/ILS guidance injected by NavigationSystem (Stage 4) & IlsSystem (Stage 5)
struct ApGuidanceSignals {
    bool navValid = false;
    float navDesiredTrackDeg = 0.0f;
    float navCrossTrackKm = 0.0f; // + = right of course

    bool ilsLocValid = false;
    float ilsCourseDeg = 0.0f;
    float ilsLocDevDots = 0.0f; // + = localizer needle right (fly right)

    bool ilsGsValid = false;
    float ilsGsDevDots = 0.0f;  // + = glideslope above aircraft (pitch up / reduce sink)
    float ilsRecommendedFpm = -700.0f;
    float ilsDistanceM = 10000.0f;
};

struct AutopilotState {
    bool master = false;
    ApLateralMode lateral = ApLateralMode::HeadingHold;
    ApVerticalMode vertical = ApVerticalMode::AltitudeHold;
    bool speedHold = false;

    float targetHeadingDeg = 0.0f;    // 0..359 deg
    float targetAltitudeFt = 3000.0f; // feet MSL
    float targetVsFpm = 0.0f;         // -2500..+2500 fpm
    float targetSpeedKts = 190.0f;    // 90..380 kts

    ApBugSelect selectedBug = ApBugSelect::Heading;

    bool navCaptured = false;
    bool ilsLocCaptured = false;
    bool ilsGsCaptured = false;

    bool disconnectedBannerActive = false;
    std::string disconnectReason;
};

// Physics-coupled 6-DOF Flight Director & Autopilot controller
// (HDG, ALT, VS, SPD, GPS NAV, ILS APR, manual stick override, and safety disconnects).
class Autopilot {
public:
    Autopilot() = default;

    void reset(const Aircraft& aircraft);

    // Master & Mode Toggles
    bool toggleMaster(const Aircraft& aircraft, bool canEngage);
    void setMaster(bool enabled, const Aircraft& aircraft, const std::string& reason = "");
    void toggleHeadingHold(const Aircraft& aircraft);
    void toggleAltitudeHold(const Aircraft& aircraft);
    void toggleVerticalSpeedHold();
    void toggleSpeedHold(const Aircraft& aircraft);
    bool toggleNavMode(bool navSignalValid);
    bool toggleApproachMode(bool ilsSignalValid);

    // Parameter Selector & Adjustments ([F7] cycle, [-]/[=] step)
    void cycleSelectedBug();
    void setSelectedBug(ApBugSelect bug) { m_state.selectedBug = bug; }
    void adjustSelectedBug(int directionSign);
    void setTargetHeadingDeg(float deg);
    void setTargetAltitudeFt(float altFt);
    void setTargetVsFpm(float vsFpm);
    void setTargetSpeedKts(float spdKts);

    // Evaluates AP control laws, checks manual override & safety failures, and outputs FlightControlInput
    FlightControlInput update(const Aircraft& aircraft,
                              const FlightControlInput& manualInput,
                              const DamageSystem& damageSystem,
                              bool crashModeEnabled,
                              bool grounded,
                              float aglAltitudeM,
                              const ApGuidanceSignals& guidance,
                              float deltaTime,
                              bool& outJustDisconnected,
                              bool& outEmergencyDisconnect);

    const AutopilotState& getState() const { return m_state; }
    bool isEngaged() const { return m_state.master; }
    static const char* getLateralModeName(ApLateralMode m);
    static const char* getVerticalModeName(ApVerticalMode m);
    static const char* getBugName(ApBugSelect b);

private:
    AutopilotState m_state{};
    float m_disconnectBannerTimer = 0.0f;
    float m_manualOverrideHoldSec = 0.0f;
    // ILS localizer deviation-rate damping (prevents beam overshoot on heavy, slower-rolling aircraft)
    float m_ilsLocPrevDots = 0.0f;
    float m_ilsLocDotsRate = 0.0f;

    static float wrap360(float deg);
    static float wrapSigned180(float deg);
};
