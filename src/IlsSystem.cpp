#include "IlsSystem.h"
#include "LandingGuidance.h"

#include <algorithm>
#include <cmath>

float IlsSystem::wrapSigned180(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r > 180.0f) r -= 360.0f;
    if (r < -180.0f) r += 360.0f;
    return r;
}

void IlsSystem::reset() {
    m_wasCaptured = false;
    m_telemetry = IlsTelemetry{};
    m_telemetry.selectedPreset = m_presetIdx;
}

void IlsSystem::cyclePreset() {
    m_presetIdx = (m_presetIdx + 1) % 5;
    m_wasCaptured = false;
}

void IlsSystem::setPreset(int idx) {
    m_presetIdx = std::clamp(idx, 0, 4);
    m_wasCaptured = false;
}

const char* IlsSystem::getPresetLabel(int idx) {
    switch (std::clamp(idx, 0, 4)) {
    case 1:  return "HAAB 07R";
    case 2:  return "HAAB 25L";
    case 3:  return "HAAB 07L";
    case 4:  return "HAAB 25R";
    default: return "AUTO ILS";
    }
}

void IlsSystem::update(const Aircraft& aircraft,
                       const Terrain& terrain,
                       const City& city,
                       float aglAltitudeM,
                       float windDirectionDeg,
                       float windSpeedMps) {
    m_telemetry = IlsTelemetry{};
    m_telemetry.selectedPreset = m_presetIdx;

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const glm::vec3 fwd = aircraft.getForward();

    struct ApproachBeam {
        bool valid = false;
        std::string airportCode;
        std::string rwyDesig;
        double thrX = 0.0, thrZ = 0.0;
        double aimX = 0.0, aimZ = 0.0;
        float surfaceY = 42.25f;
        glm::vec2 courseDir{ 1.0f, 0.0f }; // Direction flying down final toward threshold -> rollout
        float courseDeg = 90.0f;
        float halfLength = 790.0f;
    };

    auto makeBeamFromRunway = [&](const RunwayDescriptor& rw, int endSign, const std::string& endDesig) -> ApproachBeam {
        ApproachBeam b;
        b.valid = true;
        b.airportCode = rw.airportCode;
        b.rwyDesig = endDesig;
        const glm::vec2 axis(rw.axisDir.x, rw.axisDir.z);
        const glm::vec2 dir = (endSign >= 0) ? axis : -axis;
        b.courseDir = glm::normalize(dir);
        float cDeg = glm::degrees(std::atan2(b.courseDir.x, -b.courseDir.y));
        if (cDeg < 0.0f) cDeg += 360.0f;
        b.courseDeg = cDeg;
        b.surfaceY = rw.surfaceY;
        b.halfLength = rw.halfLength;
        b.thrX = rw.centerX - static_cast<double>(b.courseDir.x * rw.halfLength);
        b.thrZ = rw.centerZ - static_cast<double>(b.courseDir.y * rw.halfLength);
        const float aimInset = std::min(300.0f, rw.halfLength * 0.40f);
        b.aimX = b.thrX + static_cast<double>(b.courseDir.x * aimInset);
        b.aimZ = b.thrZ + static_cast<double>(b.courseDir.y * aimInset);
        return b;
    };

    ApproachBeam beam;
    if (m_presetIdx >= 1 && m_presetIdx <= 4) {
        RunwayDescriptor rw;
        rw.valid = true;
        rw.airportCode = "HAAB";
        rw.axisDir = glm::vec3(1.0f, 0.0f, 0.0f);
        rw.centerX = 2000.0;
        const RunwayDescriptor nearCheck = city.queryNearestRunway(2000.0, -240.0, terrain);
        rw.surfaceY = nearCheck.valid ? nearCheck.surfaceY : (terrain.getHeightAt(2000.0, -240.0) + 0.10f);
        if (m_presetIdx == 1 || m_presetIdx == 2) {
            rw.centerZ = -240.0;
            rw.halfLength = 790.0f;
            rw.halfWidth = 28.0f;
            beam = makeBeamFromRunway(rw, (m_presetIdx == 1) ? +1 : -1, (m_presetIdx == 1) ? "07R" : "25L");
        } else {
            rw.centerZ = -140.0;
            rw.halfLength = 690.0f;
            rw.halfWidth = 22.0f;
            beam = makeBeamFromRunway(rw, (m_presetIdx == 3) ? +1 : -1, (m_presetIdx == 3) ? "07L" : "25R");
        }
    } else {
        RunwayDescriptor rw = city.queryNearestRunway(pos.x, pos.z, terrain);
        // Near HAAB, keep AUTO on the international airport even if a regional
        // strip's rectangle edge happens to be marginally closer to the aircraft.
        const RunwayDescriptor haabRw =
            city.queryNearestRunwayByAirport(pos.x, pos.z, terrain, "HAAB");
        if (haabRw.valid &&
            std::hypot(pos.x - haabRw.centerX, pos.z - haabRw.centerZ) <= 15000.0) {
            rw = haabRw;
        }
        if (rw.valid) {
            std::string desigA = rw.designator;
            std::string desigB = rw.designator;
            const size_t slash = rw.designator.find('/');
            if (slash != std::string::npos) {
                desigA = rw.designator.substr(0, slash);
                desigB = rw.designator.substr(slash + 1);
            }
            const ApproachBeam beamA = makeBeamFromRunway(rw, +1, desigA);
            const ApproachBeam beamB = makeBeamFromRunway(rw, -1, desigB);
            // AUTO follows the wind-favoured landing direction; calm winds fall back
            // to the pilot's current heading and approach side.
            const int endSign = LandingGuidanceSystem::selectRunwayEndSign(
                rw, pos, fwd, windDirectionDeg, windSpeedMps);
            beam = (endSign >= 0) ? beamA : beamB;
        }
    }

    if (!beam.valid) {
        m_wasCaptured = false;
        return;
    }

    m_telemetry.airportCode = beam.airportCode;
    m_telemetry.runwayDesignator = beam.rwyDesig;
    m_telemetry.courseDeg = beam.courseDeg;

    const glm::vec2 rightDir(-beam.courseDir.y, beam.courseDir.x);
    const glm::vec2 toAimXZ(static_cast<float>(beam.aimX - pos.x), static_cast<float>(beam.aimZ - pos.z));
    const glm::vec2 toThrXZ(static_cast<float>(beam.thrX - pos.x), static_cast<float>(beam.thrZ - pos.z));

    const float distToAimAlong = glm::dot(toAimXZ, beam.courseDir);
    const float distToThrAlong = glm::dot(toThrXZ, beam.courseDir);
    const float crossRightM = -glm::dot(toAimXZ, rightDir); // + = aircraft is RIGHT of centerline

    const float radialDistM = std::hypot(static_cast<float>(beam.thrX - pos.x), static_cast<float>(beam.thrZ - pos.z));
    const float heightAboveRw = static_cast<float>(pos.y) - beam.surfaceY;

    m_telemetry.centerlineErrorM = crossRightM;
    m_telemetry.distToThresholdM = distToThrAlong;
    m_telemetry.distToAimM = distToAimAlong;

    // Valid within 8.5 km (4.6 NM) and before roll-out midpoint
    const bool inRange = (radialDistM <= 8500.0f) && (distToAimAlong > -beam.halfLength);
    if (!inRange) {
        m_telemetry.statusLabel = "OUT OF RANGE";
        m_wasCaptured = false;
        return;
    }

    m_telemetry.hasSignal = true;
    m_telemetry.locAlive = true;
    m_telemetry.gsAlive = (distToAimAlong > -280.0f && heightAboveRw > 0.5f);

    // Localizer needle: positive = needle right (fly right, i.e., aircraft is to the left crossRightM < 0)
    const float effectiveRangeM = std::max(180.0f, distToAimAlong + 200.0f);
    const float locAngleDeg = glm::degrees(std::atan2(-crossRightM, effectiveRangeM));
    m_telemetry.locDevDots = std::clamp(locAngleDeg / 1.25f, -2.5f, 2.5f);

    // 3.0 deg Glideslope needle: positive = glideslope beam above aircraft (fly up / pitch up)
    const float gsTargetH = std::max(0.0f, distToAimAlong) * std::tan(glm::radians(3.0f)) + 0.8f;
    m_telemetry.glideHeightErrorM = heightAboveRw - gsTargetH; // + = above glideslope
    const float gsAngleErrDeg = glm::degrees(std::atan2(gsTargetH - heightAboveRw, std::max(140.0f, distToAimAlong)));
    m_telemetry.gsDevDots = std::clamp(gsAngleErrDeg / 0.35f, -2.5f, 2.5f);

    const float spdMps = std::max(30.0f, aircraft.getSpeed());
    m_telemetry.recommendedSinkFpm = -(spdMps * std::sin(glm::radians(3.0f))) * 196.8504f;

    const float hdgDiff = std::abs(wrapSigned180(beam.courseDeg - aircraft.getHeadingDegrees()));
    m_telemetry.locCaptured = (std::abs(m_telemetry.locDevDots) <= 0.75f) && (hdgDiff <= 25.0f);
    m_telemetry.gsCaptured  = m_telemetry.gsAlive && (std::abs(m_telemetry.gsDevDots) <= 0.80f);
    m_telemetry.inFlareWindow = (aglAltitudeM < 12.0f && distToThrAlong > -950.0f && distToThrAlong < 120.0f);

    if (m_telemetry.locCaptured && m_telemetry.gsCaptured) {
        m_wasCaptured = true;
        m_telemetry.statusLabel = m_telemetry.inFlareWindow ? "MINIMUMS - FLARE" : "LOC + G/S CAPTURED";
    } else if (m_telemetry.locCaptured) {
        m_wasCaptured = true;
        m_telemetry.statusLabel = "LOC CAPTURED";
    } else {
        if (m_wasCaptured && (std::abs(m_telemetry.locDevDots) > 1.8f || std::abs(m_telemetry.gsDevDots) > 1.9f)) {
            m_telemetry.signalLostWarning = true;
            m_telemetry.statusLabel = "ILS BEAM DEVIATION";
        } else {
            m_telemetry.statusLabel = "ILS ALIVE - INTERCEPT";
        }
    }
}

ApGuidanceSignals IlsSystem::buildIlsGuidance() const {
    ApGuidanceSignals g;
    g.ilsLocValid = m_telemetry.locAlive;
    g.ilsCourseDeg = m_telemetry.courseDeg;
    g.ilsLocDevDots = m_telemetry.locDevDots;
    g.ilsGsValid = m_telemetry.gsAlive;
    g.ilsGsDevDots = m_telemetry.gsDevDots;
    g.ilsRecommendedFpm = m_telemetry.recommendedSinkFpm;
    g.ilsDistanceM = std::max(0.0f, m_telemetry.distToThresholdM);
    return g;
}
