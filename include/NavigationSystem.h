#pragma once

#include "Aircraft.h"
#include "Autopilot.h"
#include "City.h"
#include "Terrain.h"

#include <cstdint>
#include <string>
#include <vector>

enum class WaypointKind : uint8_t {
    Airport = 0,
    Runway = 1,
    Landmark = 2,
    Custom = 3
};

struct NavWaypoint {
    std::string id;
    std::string name;
    WaypointKind kind = WaypointKind::Landmark;
    double worldX = 0.0;
    double worldZ = 0.0;
    float elevationM = 0.0f;
};

struct GpsTelemetry {
    bool hasActiveWaypoint = false;
    size_t activeIndex = 0;
    size_t waypointCount = 0;
    std::string activeId = "NONE";
    std::string activeName = "NO ROUTE";
    std::string nextId = "---";

    float distanceNm = 0.0f;       // Nautical miles (1 NM = 1852 m)
    float distanceKm = 0.0f;
    float bearingDeg = 0.0f;       // True bearing 0..359
    float desiredTrackDeg = 0.0f;  // Active leg course
    float crossTrackErrorKm = 0.0f;// + = right of course
    float groundSpeedKts = 0.0f;
    int eteSeconds = 0;            // Estimated Time Enroute (seconds)
    bool autoSequenced = false;
    std::string sequencedToId;

    bool trackUp = true;
    int zoomIndex = 1;             // 0=6.0km, 1=3.0km, 2=1.5km
    float mapRangeMeters = 3000.0f;
};

// Procedural world GPS navigator & moving-map rasterizer supporting Addis Ababa / regional airports,
// custom waypoint insertion/removal, NM/kts/ETE/XTK computation, and Autopilot NAV coupling.
class NavigationSystem {
public:
    static constexpr double kMetersPerNm = 1852.0;

    NavigationSystem() = default;

    void initializeDefaultRoute(const Terrain& terrain, const City& city);
    void update(const Aircraft& aircraft, const Terrain& terrain, const City& city, float deltaTime);

    // Waypoint management
    void nextWaypoint();
    void prevWaypoint();
    void selectWaypoint(size_t idx);
    void addCustomWaypointAhead(const Aircraft& aircraft, const Terrain& terrain, float distanceM = 1800.0f);
    void addWaypoint(const NavWaypoint& wp, bool makeActive = false);
    bool editWaypointCoords(size_t idx, double worldX, double worldZ, const Terrain& terrain);
    bool removeActiveCustomWaypoint();
    void syncRegionalAirports(double aircraftX, double aircraftZ, const Terrain& terrain, const City& city);

    // Moving-map view configuration
    void setTrackUp(bool trackUp) { m_trackUp = trackUp; }
    void toggleTrackUp() { m_trackUp = !m_trackUp; }
    void setZoomIndex(int idx);
    void cycleZoom();
    bool isTrackUp() const { return m_trackUp; }
    int getZoomIndex() const { return m_zoomIndex; }
    float getMapRangeMeters() const;

    const std::vector<NavWaypoint>& getWaypoints() const { return m_waypoints; }
    const GpsTelemetry& getTelemetry() const { return m_telemetry; }
    ApGuidanceSignals buildNavGuidance() const;

    // Generates an RGBA top-down procedural moving-map image centered on the aircraft
    // showing terrain contours, water, Entoto forest, Addis urban districts, roads & runways.
    void rasterizeMovingMapRGBA(const Aircraft& aircraft,
                                const Terrain& terrain,
                                const City& city,
                                int texSize,
                                std::vector<uint8_t>& outRgba) const;

private:
    std::vector<NavWaypoint> m_waypoints;
    size_t m_activeIndex = 0;
    double m_legOriginX = 0.0;
    double m_legOriginZ = 0.0;
    bool m_hasLegOrigin = false;

    bool m_trackUp = true;
    int m_zoomIndex = 1; // 0=6000m, 1=3000m, 2=1500m
    int m_customCounter = 1;
    GpsTelemetry m_telemetry{};

    static float computeBearingDeg(double fromX, double fromZ, double toX, double toZ);
    static float wrapSigned180(float deg);
};
