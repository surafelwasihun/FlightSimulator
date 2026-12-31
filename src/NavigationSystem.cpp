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
    const int N = std::clamp(texSize, 32, 256);
    outRgba.resize(static_cast<size_t>(N) * static_cast<size_t>(N) * 4u);

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const float rangeM = getMapRangeMeters();
    const float invHalf = 1.0f / (static_cast<float>(N) * 0.5f);
    const float hdgRad = m_trackUp ? glm::radians(aircraft.getHeadingDegrees()) : 0.0f;
    const float cosH = std::cos(hdgRad);
    const float sinH = std::sin(hdgRad);
    const float waterLvl = terrain.getWaterLevel();
    const float stepM = rangeM * invHalf; // world metres per map pixel

    auto sstep = [](float e0, float e1, float x) {
        const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    };
    auto hashCell = [](double vx, double vz) {
        const double v = std::sin(vx * 12.9898 + vz * 78.233) * 43758.5453;
        return static_cast<float>(v - std::floor(v));
    };
    auto lineDist = [](double v, double spacing, double offset) {
        double m = std::fmod(v - offset, spacing);
        if (m < 0.0) m += spacing;
        return std::min(m, spacing - m);
    };

    // Rotate from map-screen frame (right, up) to world (East +X, South +Z = -North)
    auto mapPoint = [&](int px, int py, double& wx, double& wz) {
        const float mapRight = (static_cast<float>(px) * invHalf) - 1.0f;
        const float mapUp = (static_cast<float>(N - 1 - py) * invHalf) - 1.0f;
        const float worldOffEast  = (mapRight * cosH + mapUp * sinH) * rangeM;
        const float worldOffNorth = (-mapRight * sinH + mapUp * cosH) * rangeM;
        wx = pos.x + static_cast<double>(worldOffEast);
        wz = pos.z - static_cast<double>(worldOffNorth);
    };

    // 1. Sample a height grid with a one-pixel border so relief shading and contour
    //    lines can be derived without extra terrain queries.
    const int G = N + 2;
    std::vector<float> hgrid(static_cast<size_t>(G) * static_cast<size_t>(G));
    for (int gy = 0; gy < G; ++gy) {
        for (int gx = 0; gx < G; ++gx) {
            double wx = 0.0, wz = 0.0;
            mapPoint(gx - 1, gy - 1, wx, wz);
            hgrid[static_cast<size_t>(gy) * static_cast<size_t>(G) + static_cast<size_t>(gx)] = terrain.getHeightAt(wx, wz);
        }
    }
    auto hAt = [&](int gx, int gy) {
        return hgrid[static_cast<size_t>(gy) * static_cast<size_t>(G) + static_cast<size_t>(gx)];
    };

    // 2. Hypsometric terrain tint ramp (sRGB): lush lowlands -> olive highlands ->
    //    ochre hills -> brown ridges -> alpine rock -> snow caps.
    struct RampStop { float h, r, g, b; };
    static constexpr RampStop kStops[] = {
        {   6.0f,  54.0f, 102.0f,  68.0f },
        {  28.0f,  72.0f, 114.0f,  70.0f },
        {  95.0f,  98.0f, 124.0f,  74.0f },
        { 175.0f, 132.0f, 128.0f,  80.0f },
        { 265.0f, 142.0f, 114.0f,  78.0f },
        { 365.0f, 134.0f, 112.0f,  98.0f },
        { 470.0f, 156.0f, 152.0f, 150.0f },
        { 560.0f, 222.0f, 226.0f, 232.0f },
    };
    const int stopCount = static_cast<int>(sizeof(kStops) / sizeof(kStops[0]));

    const float contourInterval = (rangeM > 4500.0f) ? 100.0f : ((rangeM > 2500.0f) ? 50.0f : 25.0f);
    const float minorRoadZoom = sstep(46.0f, 30.0f, stepM); // 160 m street grid only when it resolves cleanly
    const float majorHalfW = std::max(11.0f, stepM * 0.62f);
    const float minorHalfW = std::max(5.0f, stepM * 0.52f);

    for (int py = 0; py < N; ++py) {
        for (int px = 0; px < N; ++px) {
            double wx = 0.0, wz = 0.0;
            mapPoint(px, py, wx, wz);
            const int gx = px + 1;
            const int gy = py + 1;
            const float h = hAt(gx, gy);
            const float hW = hAt(gx - 1, gy);
            const float hE = hAt(gx + 1, gy);
            const float hUp = hAt(gx, gy - 1); // one pixel up on the map
            const float hDn = hAt(gx, gy + 1);

            float r = 0.0f, g = 0.0f, b = 0.0f;

            if (h <= waterLvl + 1.0f) {
                // Lake / river water: deep blue with a brighter shallow rim near the shore
                const float shallow = sstep(waterLvl + 4.0f, waterLvl + 1.0f, h);
                r = 20.0f + 22.0f * shallow;
                g = 66.0f + 40.0f * shallow;
                b = 118.0f + 34.0f * shallow;
            } else {
                // 3. Smooth elevation tint
                int si = 0;
                while (si + 2 < stopCount && h > kStops[si + 1].h) ++si;
                const RampStop& a = kStops[si];
                const RampStop& c = kStops[si + 1];
                const float t = std::clamp((h - a.h) / (c.h - a.h), 0.0f, 1.0f);
                r = a.r + (c.r - a.r) * t;
                g = a.g + (c.g - a.g) * t;
                b = a.b + (c.b - a.b) * t;

                // 4. North-west relief shading from the world-space height gradient
                const float dRight = (hE - hW) / (2.0f * stepM);
                const float dUp = (hUp - hDn) / (2.0f * stepM);
                const float gradE = dRight * cosH + dUp * sinH;
                const float gradN = -dRight * sinH + dUp * cosH;
                const float invLen = 1.0f / std::sqrt(gradE * gradE + gradN * gradN + 1.0f);
                const float shade = std::clamp((0.60f * gradE - 0.60f * gradN + 0.70f) * invLen / 0.70f, 0.52f, 1.30f);
                r *= shade; g *= shade; b *= shade;

                // 5. Contour lines between elevation bands
                const float c0 = std::floor((h - waterLvl) / contourInterval);
                const float cE = std::floor((hE - waterLvl) / contourInterval);
                const float cD = std::floor((hDn - waterLvl) / contourInterval);
                if (c0 != cE || c0 != cD) {
                    r *= 0.80f; g *= 0.80f; b *= 0.80f;
                }

                // 6. Entoto eucalyptus forest belt (north mountain range)
                if (wz < -1030.0) {
                    const float forest = sstep(-1040.0f, -1130.0f, static_cast<float>(wz)) *
                                         sstep(4400.0f, 3850.0f, static_cast<float>(std::hypot(wx - 400.0, wz + 550.0)));
                    if (forest > 0.001f) {
                        const float dapple = (hashCell(std::floor(wx / 120.0), std::floor(wz / 120.0)) - 0.5f) * 26.0f;
                        const float fa = forest * 0.66f;
                        r += (34.0f + dapple - r) * fa;
                        g += (82.0f + dapple - g) * fa;
                        b += (50.0f + dapple * 0.6f - b) * fa;
                    }
                }

                // 7. Addis Ababa urban basin footprint
                float urban = 0.0f;
                if (wz >= -1040.0) {
                    const double dCore = std::hypot((wx + 80.0) / 1550.0, (wz + 380.0) / 960.0);
                    urban = sstep(1.26f, 0.92f, static_cast<float>(dCore));
                }
                if (urban > 0.001f) {
                    const float block = (hashCell(std::floor(wx / 160.0 + 0.5), std::floor(wz / 160.0 + 0.5)) - 0.5f) * 22.0f;
                    const float ua = urban * 0.80f;
                    r += (100.0f + block - r) * ua;
                    g += (98.0f + block - g) * ua;
                    b += (98.0f + block * 0.9f - b) * ua;
                }

                // 8. Road network (inside the Addis basin only): 640 m avenues at every zoom,
                //    160 m street grid only once it resolves cleanly above pixel size.
                if (wz >= -1040.0 && std::hypot(wx - 400.0, wz + 550.0) < 4400.0) {
                    const float md = static_cast<float>(std::min(lineDist(wx, 640.0, 80.0), lineDist(wz, 640.0, 80.0)));
                    const float aMaj = sstep(majorHalfW, majorHalfW * 0.35f, md) * (0.34f + 0.42f * urban);
                    if (aMaj > 0.001f) {
                        r += (214.0f - r) * aMaj;
                        g += (188.0f - g) * aMaj;
                        b += (128.0f - b) * aMaj;
                    }
                    if (minorRoadZoom > 0.01f && urban > 0.05f) {
                        const float mn = static_cast<float>(std::min(lineDist(wx, 160.0, 80.0), lineDist(wz, 160.0, 80.0)));
                        const float aMin = sstep(minorHalfW, minorHalfW * 0.35f, mn) * minorRoadZoom * urban * 0.62f;
                        if (aMin > 0.001f) {
                            r += (176.0f - r) * aMin;
                            g += (166.0f - g) * aMin;
                            b += (140.0f - b) * aMin;
                        }
                    }
                }

                // 9. HAAB Bole International Airport apron and dual runways (exact world footprints)
                if (wx >= 1180.0 && wx <= 2840.0 && wz >= -800.0 && wz <= -95.0) {
                    r = 56.0f; g = 62.0f; b = 72.0f;
                    const bool rw07R = (wx >= 1210.0 && wx <= 2790.0 && wz >= -276.0 && wz <= -204.0);
                    const bool rw07L = (wx >= 1310.0 && wx <= 2690.0 && wz >= -170.0 && wz <= -110.0);
                    if (rw07R || rw07L) {
                        r = 218.0f; g = 224.0f; b = 232.0f;
                    }
                }
            }

            const size_t idx = (static_cast<size_t>(py) * static_cast<size_t>(N) + static_cast<size_t>(px)) * 4u;
            outRgba[idx + 0] = static_cast<uint8_t>(std::clamp(r, 0.0f, 255.0f));
            outRgba[idx + 1] = static_cast<uint8_t>(std::clamp(g, 0.0f, 255.0f));
            outRgba[idx + 2] = static_cast<uint8_t>(std::clamp(b, 0.0f, 255.0f));
            outRgba[idx + 3] = 255;
        }
    }
}
