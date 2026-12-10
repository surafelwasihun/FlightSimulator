#include "LandingGuidance.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

float wrapSigned180(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r > 180.0f) r -= 360.0f;
    if (r < -180.0f) r += 360.0f;
    return r;
}

float wrap360(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r < 0.0f) r += 360.0f;
    return r;
}

float headingFromDirection(const glm::vec2& dir) {
    return wrap360(glm::degrees(std::atan2(dir.x, -dir.y)));
}

std::string splitDesignatorPart(const std::string& designator, int sign) {
    const size_t slash = designator.find('/');
    if (slash == std::string::npos) {
        return designator;
    }
    return (sign >= 0) ? designator.substr(0, slash) : designator.substr(slash + 1);
}

} // namespace

void LandingGuidanceSystem::reset() {
    m_telemetry = LandingGuidanceTelemetry{};
    m_telemetry.approachRadiusM = m_config.activationRadiusM;
    m_telemetry.maxHeightAboveRunwayM = m_config.maxHeightAboveRunwayM;
}

glm::vec2 LandingGuidanceSystem::courseDirectionForSign(const RunwayDescriptor& runway, int sign) {
    glm::vec2 axis(runway.axisDir.x, runway.axisDir.z);
    const float len = glm::length(axis);
    if (len < 1e-5f) {
        axis = glm::vec2(1.0f, 0.0f);
    } else {
        axis /= len;
    }
    return (sign >= 0) ? axis : -axis;
}

float LandingGuidanceSystem::runwayHeadingForSign(const RunwayDescriptor& runway, int sign) {
    return headingFromDirection(courseDirectionForSign(runway, sign));
}

std::string LandingGuidanceSystem::designatorForSign(const RunwayDescriptor& runway, int sign) {
    return splitDesignatorPart(runway.designator, sign);
}

int LandingGuidanceSystem::selectRunwayEndSign(const RunwayDescriptor& runway,
                                               const glm::dvec3& aircraftPos,
                                               const glm::vec3& aircraftForward,
                                               float windDirectionDeg,
                                               float windSpeedMps,
                                               std::string* outReason) {
    const glm::vec2 dirA = courseDirectionForSign(runway, +1);
    const glm::vec2 dirB = courseDirectionForSign(runway, -1);

    // Aviation wind direction is where the wind comes FROM. A runway end is
    // favoured when its landing course points into that wind (positive headwind).
    const float windRad = glm::radians(wrap360(windDirectionDeg));
    const glm::vec2 windFrom(std::sin(windRad), -std::cos(windRad));
    const float headwindA = glm::dot(dirA, windFrom) * windSpeedMps;
    const float headwindB = glm::dot(dirB, windFrom) * windSpeedMps;
    const float windDelta = headwindA - headwindB;

    if (windSpeedMps >= 2.0f && std::abs(windDelta) >= 0.25f) {
        const int sign = (headwindA >= headwindB) ? +1 : -1;
        if (outReason != nullptr) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "WIND %03.0f/%02.0fKT",
                          wrap360(windDirectionDeg), windSpeedMps * 1.94384f);
            *outReason = buf;
        }
        return sign;
    }

    // Calm/light wind fallback: use the pilot's current heading and whether the
    // aircraft is already established on one end's final approach side.
    glm::vec2 fwdXZ(aircraftForward.x, aircraftForward.z);
    const float fwdLen = glm::length(fwdXZ);
    if (fwdLen < 1e-5f) {
        fwdXZ = glm::vec2(0.0f, -1.0f);
    } else {
        fwdXZ /= fwdLen;
    }

    auto scoreEnd = [&](const glm::vec2& courseDir) {
        const glm::vec2 threshold(runway.centerX - static_cast<double>(courseDir.x) * runway.halfLength,
                                  runway.centerZ - static_cast<double>(courseDir.y) * runway.halfLength);
        const glm::vec2 rel(static_cast<float>(aircraftPos.x) - threshold.x,
                            static_cast<float>(aircraftPos.z) - threshold.y);
        const float beforeThresholdM = -glm::dot(rel, courseDir);
        const float approachScore = glm::clamp(beforeThresholdM / 6000.0f, -1.0f, 1.0f);
        const float headingScore = glm::dot(fwdXZ, courseDir);
        return headingScore * 0.65f + approachScore * 0.35f;
    };

    const int sign = (scoreEnd(dirA) >= scoreEnd(dirB)) ? +1 : -1;
    if (outReason != nullptr) {
        *outReason = (windSpeedMps < 0.5f) ? "CALM WIND - PILOT ALIGNMENT"
                                           : "LIGHT WIND - PILOT ALIGNMENT";
    }
    return sign;
}

void LandingGuidanceSystem::update(const Aircraft& aircraft,
                                   const Terrain& terrain,
                                   const City& city,
                                   float windDirectionDeg,
                                   float windSpeedMps) {
    m_telemetry = LandingGuidanceTelemetry{};
    m_telemetry.approachRadiusM = m_config.activationRadiusM;
    m_telemetry.maxHeightAboveRunwayM = m_config.maxHeightAboveRunwayM;
    m_telemetry.currentHeadingDeg = aircraft.getHeadingDegrees();

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const RunwayDescriptor runway = city.queryNearestRunwayByAirport(pos.x, pos.z, terrain, "HAAB");
    if (!runway.valid || runway.airportCode != "HAAB") {
        m_telemetry.airportCode = runway.airportCode;
        m_telemetry.statusLabel = runway.valid ? "NOT HAAB" : "NO RUNWAY";
        return;
    }

    m_telemetry.airportCode = runway.airportCode;
    m_telemetry.runwayPairDesignator = runway.designator;
    m_telemetry.runwayElevationM = runway.surfaceY;
    m_telemetry.runwayHalfWidthM = runway.halfWidth;

    const int endSign = selectRunwayEndSign(runway, pos, aircraft.getForward(),
                                            windDirectionDeg, windSpeedMps,
                                            &m_telemetry.selectionReason);
    m_telemetry.windSelected = (windSpeedMps >= m_config.windSelectionMinSpeedMps) &&
                               m_telemetry.selectionReason.rfind("WIND", 0) == 0;
    m_telemetry.runwayDesignator = designatorForSign(runway, endSign);

    const glm::vec2 courseDir = courseDirectionForSign(runway, endSign);
    const glm::vec2 rightDir(-courseDir.y, courseDir.x);
    const float runwayHeading = headingFromDirection(courseDir);
    m_telemetry.runwayHeadingDeg = runwayHeading;

    const glm::vec2 threshold(
        runway.centerX - static_cast<double>(courseDir.x) * runway.halfLength,
        runway.centerZ - static_cast<double>(courseDir.y) * runway.halfLength);
    const glm::vec2 rel(static_cast<float>(pos.x) - threshold.x,
                        static_cast<float>(pos.z) - threshold.y);

    const float distanceAlongM = -glm::dot(rel, courseDir); // + = before threshold
    const float radialDistanceM = glm::length(rel);
    const float heightAboveRunwayM = static_cast<float>(pos.y) - runway.surfaceY;

    m_telemetry.heightAboveRunwayM = heightAboveRunwayM;
    m_telemetry.nearHaab = radialDistanceM <= m_config.activationRadiusM;
    m_telemetry.lowEnough = (heightAboveRunwayM >= -5.0f) &&
                            (heightAboveRunwayM <= m_config.maxHeightAboveRunwayM);
    m_telemetry.active = m_telemetry.nearHaab && m_telemetry.lowEnough;

    if (!m_telemetry.active) {
        m_telemetry.statusLabel = m_telemetry.nearHaab ? "HIGH ALTITUDE" : "OUT OF RANGE";
        return;
    }

    if (radialDistanceM > 1.0f) {
        const glm::vec2 toThreshold(-rel.x, -rel.y);
        m_telemetry.bearingToThresholdDeg = headingFromDirection(glm::normalize(toThreshold));
    }

    m_telemetry.onApproachSide = (distanceAlongM > 0.0f);
    m_telemetry.pastThreshold = !m_telemetry.onApproachSide;
    m_telemetry.distanceToThresholdM = std::max(0.0f, distanceAlongM);
    m_telemetry.centerlineDeviationM = glm::dot(rel, rightDir);
    m_telemetry.headingDifferenceDeg = wrapSigned180(runwayHeading - m_telemetry.currentHeadingDeg);
    m_telemetry.directionCorrect = m_telemetry.onApproachSide &&
                                   (std::abs(m_telemetry.headingDifferenceDeg) <=
                                    m_config.directionToleranceDeg);
    m_telemetry.wrongDirection = m_telemetry.onApproachSide && !m_telemetry.directionCorrect;
    m_telemetry.cuesValid = m_telemetry.directionCorrect;
    m_telemetry.centerlineValid = m_telemetry.cuesValid;
    m_telemetry.glideslopeValid = m_telemetry.cuesValid;

    if (!m_telemetry.cuesValid) {
        if (m_telemetry.pastThreshold) {
            m_telemetry.statusLabel = "PAST THRESHOLD - NO APPROACH CUES";
        } else {
            char buf[80];
            std::snprintf(buf, sizeof(buf), "WRONG DIRECTION - TURN TO %03.0f",
                          wrap360(runwayHeading));
            m_telemetry.statusLabel = buf;
        }
        return;
    }

    // Actual altitude above the runway surface, compared with the 3.0 deg path.
    const float dist = m_telemetry.distanceToThresholdM;
    m_telemetry.targetGlideHeightM = m_config.thresholdCrossingHeightM +
                                     dist * std::tan(glm::radians(m_config.glideslopeAngleDeg));
    m_telemetry.glideDeviationM = heightAboveRunwayM - m_telemetry.targetGlideHeightM;
    m_telemetry.glideToleranceM = std::max(
        m_config.minGlideslopeToleranceM,
        dist * std::tan(glm::radians(m_config.onGlideslopeToleranceDeg)));

    m_telemetry.headingAligned =
        std::abs(m_telemetry.headingDifferenceDeg) <= m_config.headingAlignedToleranceDeg;
    m_telemetry.centerlineAligned =
        std::abs(m_telemetry.centerlineDeviationM) <= m_config.centerlineAlignedToleranceM;
    m_telemetry.aligned = m_telemetry.headingAligned && m_telemetry.centerlineAligned;

    m_telemetry.tooHigh = m_telemetry.glideDeviationM > m_telemetry.glideToleranceM;
    m_telemetry.tooLow = m_telemetry.glideDeviationM < -m_telemetry.glideToleranceM;
    m_telemetry.onGlideslope = !m_telemetry.tooHigh && !m_telemetry.tooLow;

    const float groundSpeedMps = std::max(30.0f, aircraft.getSpeed());
    m_telemetry.requiredDescentFpm =
        -groundSpeedMps * std::tan(glm::radians(m_config.glideslopeAngleDeg)) * 196.8504f;

    if (m_telemetry.aligned && m_telemetry.onGlideslope) {
        m_telemetry.statusLabel = "FINAL - ALIGNED ON GLIDESLOPE";
    } else if (m_telemetry.aligned) {
        m_telemetry.statusLabel = m_telemetry.tooHigh ? "FINAL - TOO HIGH"
                                                      : "FINAL - TOO LOW";
    } else {
        m_telemetry.statusLabel = "FINAL - CORRECT DIRECTION";
    }
}
