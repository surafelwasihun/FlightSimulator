#pragma once

#include "Aircraft.h"
#include "Autopilot.h"
#include "DamageSystem.h"
#include "GpwsTypes.h"
#include "IlsSystem.h"
#include "NavigationSystem.h"
#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>
#include <string>
#include <vector>

struct Cockpit2DVertex {
    glm::vec2 pos;
    glm::vec2 uv;
    glm::vec4 color;
    float useTexture;
};

struct CockpitFontGlyph {
    unsigned short x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    float xoff = 0.0f, yoff = 0.0f, xadvance = 0.0f;
};

struct CockpitTelemetry {
    float speedMps = 0.0f;
    float maxSpeedMps = 240.0f;
    float stallSpeedKts = 52.0f;
    float altitudeM = 0.0f;
    float aglAltitudeM = 0.0f;
    float headingDeg = 0.0f;
    float pitchDeg = 0.0f;
    float rollDeg = 0.0f;
    float verticalSpeedMps = 0.0f;
    float turnRateDegPerSec = 0.0f;
    float slipFactor = 0.0f;
    float accelMps2 = 0.0f;
    float gLoad = 1.0f;
    float turbulenceStrength = 0.0f;

    float throttle = 0.42f;
    float enginePower = 0.42f;
    std::array<EngineLifecycleState, 2> engineStates{ EngineLifecycleState::Running, EngineLifecycleState::Running };
    std::array<float, 2> engineSpool{ 0.42f, 0.42f };
    std::array<float, 2> engineEgtC{ 520.0f, 520.0f };
    float engineRpm = 0.0f;       // piston propeller RPM (0 for jet aircraft)
    bool pistonProp = false;      // true for single piston-prop airframes (C172)
    float fuelKg = 2400.0f;
    float maxFuelKg = 2400.0f;
    float fuelPercent = 100.0f;
    float fuelFlowKgPerHr = 0.0f;
    bool lowFuelWarning = false;
    bool fuelEmpty = false;
    bool canRefuelHere = false;
    int mfdPage = 0; // 0=ENG/FUEL, 1=GPS MAP, 2=AP/ILS
    AutopilotState apState{};
    GpsTelemetry gpsTel{};
    IlsTelemetry ilsTel{};
    const std::vector<NavWaypoint>* gpsWaypoints = nullptr;
    double aircraftWorldX = 0.0;
    double aircraftWorldZ = 0.0;

    float pitchInput = 0.0f;
    float rollInput = 0.0f;
    float yawInput = 0.0f;

    int flapNotch = 0;
    float flapAngleDeg = 0.0f;
    bool flapOverspeedBlocked = false;

    bool gearCommandedDown = true;
    float gearDeployProgress = 1.0f;
    GearDeploymentState gearDeployState = GearDeploymentState::Down;
    GearStatus gearStatus = GearStatus::Intact;

    float healthPercent = 100.0f;
    DamageSeverity damageSeverity = DamageSeverity::None;
    EngineStatus engineStatus = EngineStatus::Nominal;
    bool crashed = false;
    bool crashMode = true;

    bool lowAltitudeWarning = false;
    bool gearUpWarning = false;
    GpwsWarningType gpwsAlert = GpwsWarningType::None;

    float nightFactor = 0.0f;
    float panelBacklight = 0.75f; // 0..1 effective instrument illumination
    bool backlightAuto = true;

    // Flight-deck style selected from the active airframe spec
    CockpitStyle cockpitStyle = CockpitStyle::BusinessJet;
    int engineCount = 2;

    // Exterior lighting & ground braking telemetry
    AircraftExteriorLights extLights{};
    bool parkingBrake = false;
    float brakePressure01 = 0.0f;
    bool groundStopped = false;

    // 737 spoiler / speed brake state
    float spoilerDeg = 0.0f;
    bool speedBrakeArmed = false;

    // Windshield wipers: 0..1 sweep progress per front pane (0 = parked) and
    // switch mode (0 = OFF, 1 = SLOW, 2 = FAST).
    float wiperAngleL = 0.0f;
    float wiperAngleR = 0.0f;
    int wiperMode = 0;
};

struct CockpitWarningState {
    bool stall = false;
    bool overspeed = false;
    bool lowEnginePower = false;
    bool engineDamage = false;
    bool gearUp = false;
    bool flapOverspeed = false;
    bool highSinkRate = false;
    bool lowAltitude = false;
    bool lowFuel = false;
    bool engineOut = false;

    bool anyMasterWarning() const {
        return stall || overspeed || engineDamage || gearUp || highSinkRate || lowAltitude;
    }
    bool anyActive() const {
        return anyMasterWarning() || lowEnginePower || flapOverspeed;
    }
};

enum class CockpitControlId : uint8_t {
    None = 0,
    ThrottleLever = 1,
    FlapLever = 2,
    GearLever = 3,
    LightingDimmer = 4,
    MfdModeButton = 5,
    MfdTab0 = 6,
    MfdTab1 = 7,
    MfdTab2 = 8,
    MfdTab3 = 9,
    ExtLightLanding = 10,
    ExtLightTaxi = 11,
    ExtLightParking = 12,
    ExtLightNav = 13,
    ExtLightStrobe = 14,
    ExtLightBeacon = 15,
    MfdParkingBrake = 16,
    ParkingBrakeLever = 17,
    Engine1Switch = 18,
    Engine2Switch = 19,
    McpAp = 20,
    McpHdg = 21,
    McpAlt = 22,
    McpVs = 23,
    McpNav = 24,
    McpApr = 25,
    SpeedBrakeLever = 26,
    WiperSwitch = 27,
    // Airbus FCU readout interactions (4 value windows x decrease/increase + A/THR cell)
    FcuSpdDown = 28,
    FcuSpdUp = 29,
    FcuHdgDown = 30,
    FcuHdgUp = 31,
    FcuAltDown = 32,
    FcuAltUp = 33,
    FcuVsDown = 34,
    FcuVsUp = 35,
    FcuAthr = 36
};

struct CockpitRayHit {
    CockpitControlId control = CockpitControlId::None;
    float distance = 0.0f;
    float suggestedThrottle01 = -1.0f;
    std::string label;
};

// Lightweight 3D aircraft cockpit interior, animated physical controls, and dynamic instrument avionics.
class Cockpit {
public:
    Cockpit() = default;
    ~Cockpit();

    Cockpit(const Cockpit&) = delete;
    Cockpit& operator=(const Cockpit&) = delete;

    bool initialize(const std::string& fontPath = "fonts/HudFont.ttf");
    void releaseGL();

    // Selects the flight-deck style and aligns the interior frame with the airframe's
    // cockpit eye point. Can be called before or after initialize(); an initialized
    // cockpit rebuilds its interior and avionics quads in place on the next GL call.
    void setStyle(CockpitStyle style, const glm::vec3& eyeLocal);
    CockpitStyle getStyle() const { return m_style; }
    bool isInitialized() const { return m_initialized; }

    // Computes synchronized instrument/warning states from live physics telemetry
    static CockpitWarningState evaluateWarnings(const CockpitTelemetry& tel);
    static CockpitTelemetry buildTelemetry(const Aircraft& aircraft,
                                           const FlightControlInput& input,
                                           const DamageSystem& damageSystem,
                                           float aglAltitudeM,
                                           bool lowAltWarning,
                                           bool gearUpApproachWarning,
                                           bool crashModeEnabled,
                                           float nightFactor,
                                           float turnRateDegPerSec,
                                           float slipFactor,
                                           float effectiveBacklight,
                                           bool autoBacklight);

    void adjustBacklightPreset();
    void setBacklightPreset(int levelIndex); // 0=Auto, 1=25%, 2=55%, 3=85%, 4=100%
    int getBacklightPresetIndex() const { return m_backlightPresetIdx; }
    float getEffectiveBacklight(float nightFactor) const;
    bool isBacklightAuto() const { return m_backlightPresetIdx == 0; }

    void cycleMfdPage() { m_mfdPage = (m_mfdPage + 1) % 4; }
    void setMfdPage(int pageIdx) { m_mfdPage = ((pageIdx % 4) + 4) % 4; }
    int getMfdPage() const { return m_mfdPage; }

    // Updates dynamic 1024x512 avionics atlas texture & moving-map raster before main scene pass
    void updateGpsMovingMapTexture(const NavigationSystem& nav,
                                   const Aircraft& aircraft,
                                   const Terrain& terrain,
                                   const City& city);
    void updateDisplayTexture(const CockpitTelemetry& tel, float timeSeconds);

    // Renders opaque cockpit structure, moving controls, and illuminated instruments in aircraft local space
    void render(const Shader& aircraftShader,
                const glm::mat4& aircraftModelMtx,
                const glm::mat4& viewMtx,
                const glm::mat4& projMtx,
                const glm::vec3& cameraRelPos,
                const glm::vec3& sunDir,
                const glm::vec3& lightColor,
                const glm::vec3& ambientColor,
                const CockpitTelemetry& tel,
                CockpitControlId hoveredControl = CockpitControlId::None) const;

    // Intersects cursor screen coordinates with 3D cockpit controls in aircraft local space
    CockpitRayHit pickControlAtScreenPos(double mouseX,
                                         double mouseY,
                                         int screenWidth,
                                         int screenHeight,
                                         const glm::mat4& aircraftModelMtx,
                                         const glm::mat4& viewMtx,
                                         const glm::mat4& projMtx) const;

    size_t getVertexCount() const { return m_totalVertexCount; }
    size_t getTriangleCount() const { return m_totalTriangleCount; }

private:
    struct CockpitPartMesh {
        GLuint vao = 0;
        GLuint vbo = 0;
        GLuint ebo = 0;
        uint32_t indexCount = 0;
        glm::vec3 diffuse{ 0.15f };
        glm::vec3 specular{ 0.25f };
        glm::vec3 emissive{ 0.0f };
        float shininess = 32.0f;
        int matKind = 8;
        bool cabinOnly = false; // passenger-cabin geometry, drawn only when the camera is inside the cabin
    };

    std::vector<CockpitPartMesh> m_staticParts;
    CockpitPartMesh m_yokeColumnMesh;
    CockpitPartMesh m_yokeWheelMesh;
    CockpitPartMesh m_pedalMesh;
    CockpitPartMesh m_throttleKnobMesh;
    CockpitPartMesh m_flapKnobMesh;
    CockpitPartMesh m_gearKnobMesh;
    CockpitPartMesh m_dimmerKnobMesh;
    CockpitPartMesh m_parkingBrakeMesh;
    CockpitPartMesh m_speedBrakeMesh;
    CockpitPartMesh m_engineSwitchMesh;
    CockpitPartMesh m_mcpButtonMesh;
    CockpitPartMesh m_switchEmissiveMesh;
    CockpitPartMesh m_sidestickMesh; // Airbus sidestick / fighter centre stick
    CockpitPartMesh m_wiperArmMesh;    // 737 windshield wiper arm + pivot hub
    CockpitPartMesh m_wiperBladeMesh;  // 737 windshield wiper rubber blade
    CockpitPartMesh m_wiperSwitchMesh; // 737 overhead wiper switch lever

    CockpitStyle m_style = CockpitStyle::BusinessJet;
    glm::vec3 m_origin{ 0.0f }; // cockpit-local frame offset (0, eyeY - baseEyeY, eyeZ - baseEyeZ)
    bool m_initialized = false;
    GLuint m_hudVao = 0;
    GLuint m_hudVbo = 0;
    GLuint m_hudEbo = 0;
    uint32_t m_hudIndexCount = 0;

    // Stage 2+: dynamic avionics FBO, display shader & baked instrument font atlas
    static constexpr int kDisplayWidth = 1024;
    static constexpr int kDisplayHeight = 512;
    static constexpr int kFontAtlasSize = 512;
    static constexpr int kFontFirstChar = 32;
    static constexpr int kFontCharCount = 96;

    Shader m_display2DShader;
    Shader m_panel3DShader;
    GLuint m_displayFbo = 0;
    GLuint m_displayTex = 0;
    GLuint m_display2DVao[2] = { 0, 0 };
    GLuint m_display2DVbo[2] = { 0, 0 };
    size_t m_display2DVboBytes[2] = { 0, 0 };
    int m_display2DParity = 0;
    std::vector<Cockpit2DVertex> m_2dVertices;

    GLuint m_fontTex = 0;
    GLuint m_gpsMapTex = 0;
    std::vector<uint8_t> m_gpsMapBuffer;
    double m_lastMapX = 1e12;
    double m_lastMapZ = 1e12;
    float m_lastMapHeadingDeg = -999.0f;
    int m_lastMapZoom = -1;
    bool m_lastMapTrackUp = true;
    bool m_drawGpsBgQuad = false;
    float m_fontPixelHeight = 20.0f;
    std::array<CockpitFontGlyph, kFontCharCount> m_fontGlyphs{};

    GLuint m_screenVao = 0;
    GLuint m_screenVbo = 0;
    GLuint m_screenEbo = 0;
    uint32_t m_screenIndexCount = 0;

    size_t m_totalVertexCount = 0;
    size_t m_totalTriangleCount = 0;
    int m_backlightPresetIdx = 0; // 0 = Auto day/night curve
    int m_mfdPage = 0;            // 0 = ENG/FUEL, 1 = GPS MAP, 2 = AP/ILS

    bool initializeAvionicsFBO(const std::string& fontPath);
    void buildInteriorGeometry();
    void buildBusinessJetInterior();
    void buildBoeing737Interior();
    void buildAirbusA320Interior();
    void buildAirlineInterior(bool boeing);
    void buildFighterInterior();
    void buildCessna172Interior();
    void buildInteractiveControlMeshes();
    void buildDisplayScreenQuads();
    void buildHudQuad();
    void rebuildInterior();
    void addStaticPart(const std::vector<AircraftVertex>& verts,
                       const std::vector<uint32_t>& inds,
                       const glm::vec3& diffuse,
                       const glm::vec3& specular,
                       float shininess,
                       const glm::vec3& emissive = glm::vec3(0.0f),
                       int matKind = 8,
                       bool cabinOnly = false);

    // 2D vector drawing helpers into 1024x512 dynamic avionics texture
    void add2DRect(float x, float y, float w, float h, const glm::vec4& col);
    void add2DRectOutline(float x, float y, float w, float h, float t, const glm::vec4& col);
    void add2DLine(float x0, float y0, float x1, float y1, float thick, const glm::vec4& col);
    void add2DTri(const glm::vec2& a, const glm::vec2& b, const glm::vec2& c, const glm::vec4& col);
    void add2DCircle(float cx, float cy, float r, const glm::vec4& col, int segs = 36);
    void add2DCircleOutline(float cx, float cy, float r, float thick, const glm::vec4& col, int segs = 40);
    void add2DArc(float cx, float cy, float r, float startCwDeg, float endCwDeg, float thick, const glm::vec4& col, int segs = 24);
    float measure2DText(const std::string& txt, float scale) const;
    void add2DText(const std::string& txt, float x, float y, float scale, const glm::vec4& col);
    void add2DTextCentered(const std::string& txt, float cx, float y, float scale, const glm::vec4& col);
    void flush2DBatch(int fboW, int fboH);

    // Individual instrument renderers into the 1024x512 avionics atlas
    void drawAirspeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn);
    void drawArtificialHorizon(float cx, float cy, float r, const CockpitTelemetry& tel);
    void drawAltimeter(float cx, float cy, float r, const CockpitTelemetry& tel);
    void drawTurnCoordinator(float cx, float cy, float r, const CockpitTelemetry& tel);
    void drawHeadingIndicator(float cx, float cy, float r, const CockpitTelemetry& tel);
    void drawVerticalSpeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn);
    void drawMfdHeaderTabs(float x, float y, float w, int activePage, const char* rightTag, const glm::vec4& rightCol);
    void drawEngineAndSystemsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn);
    void drawGpsMovingMapMFD(float x, float y, float w, float h, const CockpitTelemetry& tel);
    void drawAutopilotAndIlsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel);
    void drawExteriorLightsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel);
    void drawMasterAnnunciators(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, float timeSec);

    // Glass-cockpit suites for Boeing, Airbus and fighter flight decks (1024x512 atlas)
    void drawGlassPFD(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, bool airbus);
    void drawGlassND(float x, float y, float w, float h, const CockpitTelemetry& tel, bool airbus);
    void drawGlassEICAS(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, bool airbus, bool lowerPage);
    void drawBoeingStandby(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn);
    void drawBoeingMcp(float x, float y, float w, float h, const CockpitTelemetry& tel);
    void drawAirbusFcu(float x, float y, float w, float h, const CockpitTelemetry& tel);
    void drawFighterHud(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn);
    // Authentic general-aviation analog panel + GNS-style navigator (Cessna 172, 1024x512 atlas)
    void drawCessnaPanel(const CockpitTelemetry& tel, const CockpitWarningState& warn);
};
