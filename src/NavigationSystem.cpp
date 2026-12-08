#include "NavigationSystem.h"
#include "MacroRegionPlan.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

float NavigationSystem::computeBearingDeg(double fromX, double fromZ, double toX, double toZ) {
    const double dx = toX - fromX;
    const double dz = toZ - fromZ;
    if (dx * dx + dz * dz < 1e-6) {
        return 0.0f;
    }
    float deg = glm::degrees(std::atan2(static_cast<float>(dx), static_cast<float>(-dz)));
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

float NavigationSystem::wrapSigned180(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r > 180.0f) r -= 360.0f;
    if (r < -180.0f) r += 360.0f;
    return r;
}

void NavigationSystem::initializeDefaultRoute(const Terrain& terrain, const City& city) {
    m_waypoints.clear();
    m_customCounter = 1;

    // 1. Central Addis Ababa & Entoto flight plan transitioning cleanly onto HAAB RWY 07R approach
    auto pushWp = [&](const std::string& id, const std::string& name, WaypointKind kind, double x, double z) {
        NavWaypoint wp;
        wp.id = id;
        wp.name = name;
        wp.kind = kind;
        wp.worldX = x;
        wp.worldZ = z;
        wp.elevationM = terrain.getHeightAt(x, z);
        m_waypoints.push_back(wp);
    };

    pushWp("MESKL", "Meskel Square",          WaypointKind::Landmark, -480.0,  -800.0);
    pushWp("ENTOT", "Entoto Ridge VOR",       WaypointKind::Landmark, -480.0, -1350.0);
    pushWp("FAF07", "HAAB 07R Final Fix",     WaypointKind::Runway,   -650.0,  -240.0);
    pushWp("RW07R", "HAAB RWY 07R Threshold", WaypointKind::Runway,   1210.0,  -240.0);
    pushWp("HAAB",  "Bole Intl Airport",      WaypointKind::Airport,  1950.0,  -240.0);

    // Also include nearest outer regional airport from Addis NE corridor as optional divert leg
    syncRegionalAirports(0.0, 0.0, terrain, city);

    m_activeIndex = 0;
    m_legOriginX = 0.0;
    m_legOriginZ = 220.0;
    m_hasLegOrigin = true;
}

void NavigationSystem::syncRegionalAirports(double aircraftX, double aircraftZ, const Terrain& terrain, const City& city) {
    // Ensure nearest non-HAAB satellite regional hub appears at end of waypoint catalog if not present
    const double chunkSize = static_cast<double>(terrain.getChunkWorldSize());
    const int64_t cx = static_cast<int64_t>(std::floor(aircraftX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(aircraftZ / chunkSize));
    const int64_t rx = MacroRegionMath::floorDiv(cx, 4);
    const int64_t rz = MacroRegionMath::floorDiv(cz, 4);

    for (int64_t drz = -2; drz <= 2; ++drz) {
        for (int64_t drx = -2; drx <= 2; ++drx) {
            const MacroRegionMath::MacroRegionSeedInfo info =
                MacroRegionMath::computeMacroRegionSeedInfo(city.getSeed(), rx + drx, rz + drz);
            if (!info.hasSatelliteHub) continue;

            const double aptX = static_cast<double>(info.airportCx) * chunkSize + 500.0;
            const double aptZ = static_cast<double>(info.airportCz) * chunkSize + 682.0;
            const double d = std::hypot(aptX - aircraftX, aptZ - aircraftZ);
            if (d > 14000.0) continue; // Keep local regional waypoints within ~7.5 NM

            bool exists = false;
            for (const NavWaypoint& existing : m_waypoints) {
                if (std::hypot(existing.worldX - aptX, existing.worldZ - aptZ) < 350.0) {
                    exists = true;
                    break;
                }
            }
            if (!exists && m_waypoints.size() < 12u) {
                const CityRegionTelemetry rTel = city.queryTelemetryAt(aptX, aptZ, terrain);
                NavWaypoint aptWp;
                aptWp.id = rTel.nearestAirport.found ? rTel.nearestAirport.code : "HAREG";
                aptWp.name = rTel.regionName;
                aptWp.kind = WaypointKind::Airport;
                aptWp.worldX = aptX;
                aptWp.worldZ = aptZ;
                aptWp.elevationM = terrain.getHeightAt(aptX, aptZ);
                m_waypoints.push_back(aptWp);
            }
        }
    }
}

void NavigationSystem::setZoomIndex(int idx) {
    m_zoomIndex = std::clamp(idx, 0, 2);
}

void NavigationSystem::cycleZoom() {
    m_zoomIndex = (m_zoomIndex + 1) % 3;
}

float NavigationSystem::getMapRangeMeters() const {
    static constexpr float kRanges[3] = { 6000.0f, 3000.0f, 1500.0f };
    return kRanges[std::clamp(m_zoomIndex, 0, 2)];
}

void NavigationSystem::nextWaypoint() {
    if (m_waypoints.empty()) return;
    const NavWaypoint& prev = m_waypoints[m_activeIndex];
    m_legOriginX = prev.worldX;
    m_legOriginZ = prev.worldZ;
    m_hasLegOrigin = true;
    m_activeIndex = (m_activeIndex + 1) % m_waypoints.size();
}

void NavigationSystem::prevWaypoint() {
    if (m_waypoints.empty()) return;
    m_activeIndex = (m_activeIndex == 0) ? (m_waypoints.size() - 1) : (m_activeIndex - 1);
    const size_t prevIdx = (m_activeIndex == 0) ? (m_waypoints.size() - 1) : (m_activeIndex - 1);
    m_legOriginX = m_waypoints[prevIdx].worldX;
    m_legOriginZ = m_waypoints[prevIdx].worldZ;
    m_hasLegOrigin = true;
}

void NavigationSystem::selectWaypoint(size_t idx) {
    if (idx >= m_waypoints.size()) return;
    if (idx != m_activeIndex) {
        m_legOriginX = m_waypoints[m_activeIndex].worldX;
        m_legOriginZ = m_waypoints[m_activeIndex].worldZ;
        m_hasLegOrigin = true;
    }
    m_activeIndex = idx;
}

void NavigationSystem::addCustomWaypointAhead(const Aircraft& aircraft, const Terrain& terrain, float distanceM) {
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const glm::vec3 fwd = aircraft.getForward();
    glm::vec2 dirXZ(fwd.x, fwd.z);
    const float len = glm::length(dirXZ);
    dirXZ = (len > 1e-4f) ? (dirXZ / len) : glm::vec2(0.0f, -1.0f);

    const double tx = pos.x + static_cast<double>(dirXZ.x) * static_cast<double>(distanceM);
    const double tz = pos.z + static_cast<double>(dirXZ.y) * static_cast<double>(distanceM);

    char idBuf[16];
    std::snprintf(idBuf, sizeof(idBuf), "USR%02d", m_customCounter++);
    NavWaypoint wp;
    wp.id = idBuf;
    wp.name = std::string("User Fix ") + idBuf;
    wp.kind = WaypointKind::Custom;
    wp.worldX = tx;
    wp.worldZ = tz;
    wp.elevationM = terrain.getHeightAt(tx, tz);

    m_legOriginX = pos.x;
    m_legOriginZ = pos.z;
    m_hasLegOrigin = true;
    m_waypoints.push_back(wp);
    m_activeIndex = m_waypoints.size() - 1;
}

void NavigationSystem::addWaypoint(const NavWaypoint& wp, bool makeActive) {
    m_waypoints.push_back(wp);
    if (makeActive) {
        m_activeIndex = m_waypoints.size() - 1;
    }
}

bool NavigationSystem::editWaypointCoords(size_t idx, double worldX, double worldZ, const Terrain& terrain) {
    if (idx >= m_waypoints.size()) return false;
    m_waypoints[idx].worldX = worldX;
    m_waypoints[idx].worldZ = worldZ;
    m_waypoints[idx].elevationM = terrain.getHeightAt(worldX, worldZ);
    return true;
}

bool NavigationSystem::removeActiveCustomWaypoint() {
    if (m_waypoints.size() <= 1 || m_activeIndex >= m_waypoints.size()) return false;
    if (m_waypoints[m_activeIndex].kind != WaypointKind::Custom) {
        return false; // Protect core airport/runway/VOR fixes while removing user waypoints cleanly
    }
    m_waypoints.erase(m_waypoints.begin() + static_cast<ptrdiff_t>(m_activeIndex));
    if (m_activeIndex >= m_waypoints.size()) {
        m_activeIndex = m_waypoints.size() - 1;
    }
    return true;
}

void NavigationSystem::update(const Aircraft& aircraft, const Terrain& terrain, const City& city, float /*deltaTime*/) {
    m_telemetry = GpsTelemetry{};
    m_telemetry.trackUp = m_trackUp;
    m_telemetry.zoomIndex = m_zoomIndex;
    m_telemetry.mapRangeMeters = getMapRangeMeters();

    if (m_waypoints.empty()) {
        return;
    }

    syncRegionalAirports(aircraft.getWorldPosition().x, aircraft.getWorldPosition().z, terrain, city);
    if (m_activeIndex >= m_waypoints.size()) {
        m_activeIndex = 0;
    }

    const glm::dvec3 pos = aircraft.getWorldPosition();
    if (!m_hasLegOrigin) {
        m_legOriginX = pos.x;
        m_legOriginZ = pos.z;
        m_hasLegOrigin = true;
    }

    // Auto-sequence to next waypoint when capturing within 240 m (0.13 NM)
    double distToActiveM = std::hypot(m_waypoints[m_activeIndex].worldX - pos.x,
                                      m_waypoints[m_activeIndex].worldZ - pos.z);
    if (distToActiveM < 240.0 && m_activeIndex + 1 < m_waypoints.size()) {
        m_legOriginX = m_waypoints[m_activeIndex].worldX;
        m_legOriginZ = m_waypoints[m_activeIndex].worldZ;
        ++m_activeIndex;
        m_telemetry.autoSequenced = true;
        m_telemetry.sequencedToId = m_waypoints[m_activeIndex].id;
        distToActiveM = std::hypot(m_waypoints[m_activeIndex].worldX - pos.x,
                                   m_waypoints[m_activeIndex].worldZ - pos.z);
    }

    const NavWaypoint& wp = m_waypoints[m_activeIndex];
    m_telemetry.hasActiveWaypoint = true;
    m_telemetry.activeIndex = m_activeIndex;
    m_telemetry.waypointCount = m_waypoints.size();
    m_telemetry.activeId = wp.id;
    m_telemetry.activeName = wp.name;
    if (m_activeIndex + 1 < m_waypoints.size()) {
        m_telemetry.nextId = m_waypoints[m_activeIndex + 1].id;
    }

    m_telemetry.distanceKm = static_cast<float>(distToActiveM / 1000.0);
    m_telemetry.distanceNm = static_cast<float>(distToActiveM / kMetersPerNm);
    m_telemetry.bearingDeg = computeBearingDeg(pos.x, pos.z, wp.worldX, wp.worldZ);

    // Desired leg track & Cross-Track Error relative to leg (legOrigin -> wp)
    const double legDx = wp.worldX - m_legOriginX;
    const double legDz = wp.worldZ - m_legOriginZ;
    const double legLen = std::hypot(legDx, legDz);
    if (legLen > 10.0) {
        m_telemetry.desiredTrackDeg = computeBearingDeg(m_legOriginX, m_legOriginZ, wp.worldX, wp.worldZ);
        const double ux = legDx / legLen;
        const double uz = legDz / legLen;
        // Right normal of horizontal course vector (ux, uz) is (-uz, ux)
        const double rightX = -uz;
        const double rightZ =  ux;
        const double xtkM = (pos.x - m_legOriginX) * rightX + (pos.z - m_legOriginZ) * rightZ;
        m_telemetry.crossTrackErrorKm = static_cast<float>(xtkM / 1000.0);
    } else {
        m_telemetry.desiredTrackDeg = m_telemetry.bearingDeg;
        m_telemetry.crossTrackErrorKm = 0.0f;
    }

    const glm::vec3 vel = aircraft.getVelocity();
    const float gsMps = std::hypot(vel.x, vel.z);
    m_telemetry.groundSpeedKts = gsMps * 1.94384f;
    const float etaSec = static_cast<float>(distToActiveM) / std::max(gsMps, 12.0f);
    m_telemetry.eteSeconds = static_cast<int>(std::clamp(std::round(etaSec), 0.0f, 35999.0f));
}

ApGuidanceSignals NavigationSystem::buildNavGuidance() const {
    ApGuidanceSignals g;
    g.navValid = m_telemetry.hasActiveWaypoint;
    g.navDesiredTrackDeg = m_telemetry.desiredTrackDeg;
    g.navCrossTrackKm = m_telemetry.crossTrackErrorKm;
    return g;
}

void NavigationSystem::rasterizeMovingMapRGBA(const Aircraft& aircraft,
                                              const Terrain& terrain,
                                              const City& /*city*/,
                                              int texSize,
                                              std::vector<uint8_t>& outRgba) const {
    const int N = std::clamp(texSize, 32, 128);
    outRgba.resize(static_cast<size_t>(N) * static_cast<size_t>(N) * 4u);

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const float rangeM = getMapRangeMeters();
    const float invHalf = 1.0f / (static_cast<float>(N) * 0.5f);
    const float hdgRad = m_trackUp ? glm::radians(aircraft.getHeadingDegrees()) : 0.0f;
    const float cosH = std::cos(hdgRad);
    const float sinH = std::sin(hdgRad);
    const float waterLvl = terrain.getWaterLevel();
    const float chunkSize = terrain.getChunkWorldSize();

    for (int py = 0; py < N; ++py) {
        // Screen Y down -> North/Forward (+up on map) corresponds to negative v
        const float mapUp = (static_cast<float>(N - 1 - py) * invHalf) - 1.0f;
        for (int px = 0; px < N; ++px) {
            const float mapRight = (static_cast<float>(px) * invHalf) - 1.0f;
            // Rotate from map-screen frame (right, up) to world (East +X, South +Z = -North)
            const float worldOffEast  = (mapRight * cosH + mapUp * sinH) * rangeM;
            const float worldOffNorth = (-mapRight * sinH + mapUp * cosH) * rangeM;
            const double wx = pos.x + static_cast<double>(worldOffEast);
            const double wz = pos.z - static_cast<double>(worldOffNorth);

            uint8_t r = 18, g = 46, b = 26;
            const float h = terrain.getHeightAt(wx, wz);

            if (h <= waterLvl + 1.0f) {
                r = 16; g = 58; b = 112; // River / lake
            } else if (h > 220.0f) {
                r = 158; g = 162; b = 168; // High alpine peaks / Entoto summit snow/rock
            } else if (h > 135.0f) {
                r = 88; g = 74; b = 52;    // Mountain ridge brown
            } else if (wz < -1040.0 && std::hypot(wx - 400.0, wz + 550.0) < 4400.0) {
                r = 22; g = 68; b = 34;    // Entoto eucalyptus forest
            } else {
                // Addis urban basin vs countryside
                const double dCore = std::hypot((wx + 80.0) / 1550.0, (wz + 380.0) / 960.0);
                const bool inAddisBasin = (std::hypot(wx - 400.0, wz + 550.0) < 4200.0) && (wz >= -1040.0);
                if (inAddisBasin && dCore < 1.15) {
                    r = 66; g = 68; b = 74; // Urban city footprint
                }
            }

            // Highlight main procedural road grid arteries (160m major avenues inside urban basins)
            const double lx = std::fmod(wx, static_cast<double>(chunkSize));
            const double normLx = (lx < 0.0) ? (lx + chunkSize) : lx;
            const double lz = std::fmod(wz, static_cast<double>(chunkSize));
            const double normLz = (lz < 0.0) ? (lz + chunkSize) : lz;
            const double modX = std::abs(std::fmod(normLx, 160.0) - 80.0);
            const double modZ = std::abs(std::fmod(normLz, 160.0) - 80.0);
            if ((modX < 18.0 || modZ < 18.0) && h > waterLvl + 1.0f && wz >= -1040.0) {
                r = static_cast<uint8_t>(std::min(255, static_cast<int>(r) + 22));
                g = static_cast<uint8_t>(std::min(255, static_cast<int>(g) + 22));
                b = static_cast<uint8_t>(std::min(255, static_cast<int>(b) + 16));
            }

            // HAAB Bole Airport Apron & Dual Runways (exact world footprints!)
            if (wx >= 1180.0 && wx <= 2840.0 && wz >= -800.0 && wz <= -95.0) {
                r = 46; g = 52; b = 60; // Airport plateau pad
                const bool rw07R = (wx >= 1210.0 && wx <= 2790.0 && wz >= -276.0 && wz <= -204.0);
                const bool rw07L = (wx >= 1310.0 && wx <= 2690.0 && wz >= -170.0 && wz <= -110.0);
                if (rw07R || rw07L) {
                    r = 210; g = 216; b = 224; // Crisp runway strip on map
                }
            }

            const size_t idx = (static_cast<size_t>(py) * static_cast<size_t>(N) + static_cast<size_t>(px)) * 4u;
            outRgba[idx + 0] = r;
            outRgba[idx + 1] = g;
            outRgba[idx + 2] = b;
            outRgba[idx + 3] = 255;
        }
    }
}
