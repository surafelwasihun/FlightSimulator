#pragma once

#include "Aircraft.h"
#include "Autopilot.h"
#include "City.h"
#include "Terrain.h"

#include <string>

struct IlsTelemetry {
    int selectedPreset = 0; // 0=AUTO NEAREST, 1=HAAB 07R, 2=HAAB 25L, 3=HAAB 07L, 4=HAAB 25R
    std::string airportCode = "HAAB";
    std::string runwayDesignator = "07R";
    std::string statusLabel = "NO SIGNAL";

    bool hasSignal = false;
    bool locAlive = false;
    bool gsAlive = false;
    bool locCaptured = false;
    bool gsCaptured = false;
    bool signalLostWarning = false;
    bool inFlareWindow = false;

    float courseDeg = 90.0f;
    float glideslopeDeg = 3.0f;
    float locDevDots = 0.0f; // -2.5 .. +2.5 (+ = needle right / fly right)
    float gsDevDots = 0.0f;  // -2.5 .. +2.5 (+ = needle up / glideslope above aircraft)
    float centerlineErrorM = 0.0f;
    float glideHeightErrorM = 0.0f;
    float distToThresholdM = 0.0f;
    float distToAimM = 0.0f;
    float recommendedSinkFpm = -750.0f;
};

// Instrument Landing System (Localizer + 3.0 deg Glideslope) using exact City/Terrain
// HAAB Bole International Airport dual runways (07R/25L, 07L/25R) & regional strips.
class IlsSystem {
public:
    IlsSystem() = default;

    void reset();
    void cyclePreset();
    void setPreset(int idx); // 0=AUTO, 1=07R, 2=25L, 3=07L, 4=25R
    int getPreset() const { return m_presetIdx; }
    static const char* getPresetLabel(int idx);

    void update(const Aircraft& aircraft,
                const Terrain& terrain,
                const City& city,
                float aglAltitudeM,
                float windDirectionDeg = 0.0f,
                float windSpeedMps = 0.0f);

    const IlsTelemetry& getTelemetry() const { return m_telemetry; }
    ApGuidanceSignals buildIlsGuidance() const;

private:
    int m_presetIdx = 0; // 0=AUTO
    bool m_wasCaptured = false;
    IlsTelemetry m_telemetry{};

    static float wrapSigned180(float deg);
};
