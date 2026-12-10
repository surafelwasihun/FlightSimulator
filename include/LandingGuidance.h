#pragma once

#include "Aircraft.h"
#include "City.h"
#include "Terrain.h"

#include <string>

// Configurable activation envelope for automatic HAAB landing guidance.
struct LandingGuidanceConfig {
    float activationRadiusM = 12000.0f;      // Max distance from the selected threshold
    float maxHeightAboveRunwayM = 900.0f;    // Low-altitude gate (height above runway surface)
    float glideslopeAngleDeg = 3.0f;         // Standard ILS/approach glideslope
    float thresholdCrossingHeightM = 15.0f;  // Target threshold crossing height
    float headingAlignedToleranceDeg = 10.0f;
    float centerlineAlignedToleranceM = 12.0f;
    float directionToleranceDeg = 90.0f;     // Beyond this heading error = wrong direction
    float windSelectionMinSpeedMps = 2.0f;   // Below this, fall back to pilot alignment
    float onGlideslopeToleranceDeg = 0.35f;  // Angular half-band around the 3.0 deg path
    float minGlideslopeToleranceM = 12.0f;
};

// Read-only pilot guidance telemetry. This system never commands the aircraft or autopilot.
struct LandingGuidanceTelemetry {
    bool active = false;          // Inside the configured radius and low-altitude envelope
    bool nearHaab = false;        // Inside the horizontal activation radius
    bool lowEnough = false;       // Below the height-above-runway gate
    bool onApproachSide = false;  // Before the selected threshold on the final approach side
    bool pastThreshold = false;   // Beyond the selected threshold (behind/over the runway)
    bool directionCorrect = false;
    bool wrongDirection = false;
    bool cuesValid = false;       // Localizer/glideslope guidance is safe to display
    bool centerlineValid = false;
    bool glideslopeValid = false;
    bool headingAligned = false;
    bool centerlineAligned = false;
    bool aligned = false;
    bool tooHigh = false;
    bool tooLow = false;
    bool onGlideslope = false;
    bool windSelected = false;

    std::string statusLabel = "NO GUIDANCE";
    std::string airportCode = "HAAB";
    std::string runwayDesignator = "07R";
    std::string runwayPairDesignator = "07R/25L";
    std::string selectionReason = "AUTO";

    float runwayElevationM = 42.25f;
    float runwayHalfWidthM = 28.0f;
    float runwayHeadingDeg = 90.0f;
    float bearingToThresholdDeg = 0.0f;
    float currentHeadingDeg = 0.0f;
    float headingDifferenceDeg = 0.0f; // Signed: + = turn right, - = turn left
    float distanceToThresholdM = 0.0f; // Remaining distance before the threshold
    float centerlineDeviationM = 0.0f; // Signed: + = right of centerline
    float heightAboveRunwayM = 0.0f;   // Actual altitude minus runway elevation
    float targetGlideHeightM = 0.0f;   // Height above runway for the 3.0 deg path
    float glideDeviationM = 0.0f;      // Signed: + = above path, - = below path
    float glideToleranceM = 12.0f;
    float requiredDescentFpm = 0.0f;
    float approachRadiusM = 12000.0f;
    float maxHeightAboveRunwayM = 900.0f;
};

// Automatic HAAB landing-direction and final-approach guidance.
// Reuses City::queryNearestRunway + RunwayDescriptor data and Weather wind.
class LandingGuidanceSystem {
public:
    LandingGuidanceSystem() = default;

    void reset();
    void setConfig(const LandingGuidanceConfig& cfg) { m_config = cfg; }
    const LandingGuidanceConfig& getConfig() const { return m_config; }

    void update(const Aircraft& aircraft,
                const Terrain& terrain,
                const City& city,
                float windDirectionDeg,
                float windSpeedMps);

    const LandingGuidanceTelemetry& getTelemetry() const { return m_telemetry; }

    // Shared runway-end selector used by both this system and IlsSystem AUTO mode.
    // Returns +1 for the designator before the slash (e.g. 07R) and -1 for the other end.
    static int selectRunwayEndSign(const RunwayDescriptor& runway,
                                   const glm::dvec3& aircraftPos,
                                   const glm::vec3& aircraftForward,
                                   float windDirectionDeg,
                                   float windSpeedMps,
                                   std::string* outReason = nullptr);

    static float runwayHeadingForSign(const RunwayDescriptor& runway, int sign);
    static std::string designatorForSign(const RunwayDescriptor& runway, int sign);
    static glm::vec2 courseDirectionForSign(const RunwayDescriptor& runway, int sign);

private:
    LandingGuidanceConfig m_config;
    LandingGuidanceTelemetry m_telemetry;
};
