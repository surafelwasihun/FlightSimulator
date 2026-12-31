#pragma once

#include "Aircraft.h"
#include "Autopilot.h"
#include "Camera.h"
#include "IlsSystem.h"
#include "NavigationSystem.h"
#include "Collision.h"
#include "DamageSystem.h"
#include "GraphicsSettings.h"
#include "Lighting.h"
#include "Shader.h"
#include "Weather.h"

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <stb_truetype.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

struct HudVertex {
    glm::vec2 pos;
    glm::vec2 uv;
    glm::vec4 color;
    float useTexture;
};

struct HudTelemetry {
    float speedMps = 0.0f;
    float altitudeM = 0.0f;
    float aglAltitudeM = 0.0f;
    float headingDeg = 0.0f;
    float pitchDeg = 0.0f;
    float rollDeg = 0.0f;
    float fps = 0.0f;
    float sunElevationDeg = 0.0f;
    std::string timeFormatted = "10:30 DAY";
    bool autoTimeCycle = true;
    const char* cameraMode = "CHASE";
    WeatherType weatherType = WeatherType::Sunny;
    bool autoWeather = false;
    float windSpeedMps = 5.0f;
    float windDirectionDeg = 225.0f;
    float visibilityMeters = 4200.0f;
    size_t loadedChunks = 0;
    bool lowAltitudeWarning = false;
    bool collisionDetected = false;
    bool buildingCollision = false;
    bool approachingObstacleWarning = false;
    GpwsWarningType gpwsAlert = GpwsWarningType::None;
    ObstacleType obstacleType = ObstacleType::None;
    ObstacleType warningObstacle = ObstacleType::None;

    bool crashMode = true;
    bool gearDown = true;
    GearDeploymentState gearDeployState = GearDeploymentState::Down;
    float gearProgress = 1.0f;
    float throttlePercent = 42.0f;
    float enginePowerPercent = 42.0f;
    EngineLifecycleState leftEngineState = EngineLifecycleState::Running;
    EngineLifecycleState rightEngineState = EngineLifecycleState::Running;
    float fuelKg = 2400.0f;
    float maxFuelKg = 2400.0f;
    float fuelPercent = 100.0f;
    float fuelFlowKgPerHr = 0.0f;
    bool lowFuelWarning = false;
    bool fuelEmpty = false;
    bool canRefuelHere = false;
    int flapNotch = 0;
    float flapAngleDeg = 0.0f;
    bool flapOverspeedBlocked = false;
    float verticalSpeedMps = 0.0f;
    float healthPercent = 100.0f;
    DamageSeverity damageSeverity = DamageSeverity::None;
    EngineStatus engineStatus = EngineStatus::Nominal;
    GearStatus gearStatus = GearStatus::Intact;
    bool crashed = false;
    std::string crashReason;
    float crashImpactSpeedKts = 0.0f;
    std::string damageStatusBanner;

    RunwayApproachState approach;
    LandingOutcome landingOutcome = LandingOutcome::None;
    float landingSpeedKts = 0.0f;
    float landingSinkMps = 0.0f;
    float landingCenterlineDevM = 0.0f;
    float landingHeadingErrDeg = 0.0f;

    std::string cityRegionName = "ADDIS ABABA METRO";
    std::string cityZoneName = "DOWNTOWN CBD";
    int nearbyBuildings = 0;
    bool hasNearestAirport = false;
    std::string nearestAirportCode = "NONE";
    float nearestAirportDistKm = 0.0f;
    float nearestAirportBearingDeg = 0.0f;
    uint32_t citySeed = 1337u;

    GraphicsSettings graphics;
    bool settingsMenuOpen = false;
    int settingsTab = 0; // 0=GRAPHICS, 1=AUDIO
    bool cockpitView = false;
    bool showCockpitHudOverlay = false;
    std::string cockpitHoverHint;
    AutopilotState apState{};
    GpsTelemetry gpsTel{};
    IlsTelemetry ilsTel{};
    AircraftExteriorLights extLights{};
    bool parkingBrake = false;
    float brakePressure01 = 0.0f;
    bool groundStopped = false;
    bool f16CannonActive = false;
    int f16CannonAmmo = 500;
    int f16FlareAmmo = 24;
    int f16ChaffAmmo = 48;
    int f16FlareCapacity = 24;
    int f16ChaffCapacity = 48;
    int f16MissileAmmo = 6;
    int f16MissileCapacity = 6;
    std::string f16MissileStatus = "NO TARGET";
    bool f16ThreatTraining = false;
    bool f16ThreatActive = false;
    bool f16ThreatRadarGuided = false;
    bool pauseMenuOpen = false;
    int pauseMenuSelection = 0; // 0=resume, 1=restart flight, 2=exit
    int crashMenuHover = 0; // 0=none, 1=restart, 2=main menu, 3=exit
};

struct HudSettingsAction {
    enum class Type {
        None = 0,
        ToggleMenu,
        SetPreset,
        StepOption,
        ResetDefaults,
        ToggleCrashMode,
        SetSettingsTab
    };
    Type type = Type::None;
    int index = 0;  // Preset 0..3, option row 0..8 (Graphics) / 10..16 (Audio), or tab 0..1
    int delta = 0;  // -1 / +1 for StepOption
};

enum class HudCrashAction {
    None = 0,
    Restart = 1,
    MainMenu = 2,
    Exit = 3
};

// Renders the 2D aviation Head-Up Display (HUD), weather selector bar, and interactive graphics settings menu
// using OpenGL 3.3 Core quads and an anti-aliased stb_truetype font texture atlas.
class HUD {
public:
    HUD() = default;
    ~HUD();

    HUD(const HUD&) = delete;
    HUD& operator=(const HUD&) = delete;

    bool initialize(const std::string& fontPath = "fonts/ShareTechMono-Regular.ttf");
    void render(int screenWidth, int screenHeight, const HudTelemetry& data, float timeSeconds);

    // Hit-tests the on-screen weather selector bar: returns 0..5 for WeatherType, 6 for AUTO toggle, -1 if missed
    int hitTestWeatherSelector(double mouseX, double mouseY, int screenWidth, int screenHeight) const;

    // Hit-tests the [F1] GFX pill, [F2] CRASH pill, and (when open) the Settings Menu controls
    HudSettingsAction hitTestGraphicsMenu(double mouseX, double mouseY, int screenWidth, int screenHeight, bool menuOpen, int settingsTab = 0) const;

    // Hit-tests the CRASHED modal overlay [RESTART FLIGHT] / [EXIT] buttons
    HudCrashAction hitTestCrashOverlay(double mouseX, double mouseY, int screenWidth, int screenHeight, bool crashed) const;

private:
    static constexpr int kAtlasSize = 512;
    static constexpr int kFirstChar = 32;
    static constexpr int kCharCount = 96;

    Shader m_hudShader;
    GLuint m_vao[2] = { 0, 0 };
    GLuint m_vbo[2] = { 0, 0 };
    GLuint m_fontTex = 0;
    size_t m_vboCapacityBytes[2] = { 0, 0 };
    int m_vboParity = 0;
    float m_fontPixelHeight = 20.0f;
    std::array<stbtt_bakedchar, kCharCount> m_bakedChars{};
    std::vector<HudVertex> m_vertices;

    bool loadFontAtlas(const std::string& fontPath);

    void addRect(float x, float y, float w, float h, const glm::vec4& color);
    void addRectOutline(float x, float y, float w, float h, float thickness, const glm::vec4& color);
    void addLine(float x0, float y0, float x1, float y1, float thickness, const glm::vec4& color);
    float measureTextWidth(const std::string& text, float scale) const;
    void addText(const std::string& text, float x, float y, float scale, const glm::vec4& color);
    void addTextCentered(const std::string& text, float cx, float y, float scale, const glm::vec4& color);

    static void getWeatherBarLayout(int screenWidth, int screenHeight,
                                    float& outStartX, float& outY, float& outBtnW, float& outBtnH, float& outGap);
    static void getSettingsButtonLayout(int screenWidth, int screenHeight,
                                        float& outX, float& outY, float& outW, float& outH);
    static void getCrashPillLayout(int screenWidth, int screenHeight,
                                   float& outX, float& outY, float& outW, float& outH);
    static void getSettingsPanelLayout(int screenWidth, int screenHeight,
                                       float& outX, float& outY, float& outW, float& outH);
    static void getCrashOverlayLayout(int screenWidth, int screenHeight,
                                      float& outX, float& outY, float& outW, float& outH);
};
