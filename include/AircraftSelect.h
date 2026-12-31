#pragma once

#include "Aircraft.h"
#include "AircraftSpec.h"
#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <stb_truetype.h>

#include <array>
#include <string>
#include <vector>

struct GLFWwindow;

// Modal pre-flight hangar screen: aircraft list, large live 3D preview with
// smooth mouse orbit/zoom and inspection presets, full specifications and a
// START FLIGHT button. The preview renders into a small multisampled offscreen
// target with a studio light rig so all five airframes read clearly and are
// framed the same way.
class AircraftSelect {
public:
    AircraftSelect() = default;
    ~AircraftSelect();

    AircraftSelect(const AircraftSelect&) = delete;
    AircraftSelect& operator=(const AircraftSelect&) = delete;

    bool initialize(const std::string& fontPath = "fonts/ShareTechMono-Regular.ttf");
    void release();

    // Blocks until the player presses START FLIGHT. Returns the chosen aircraft id.
    std::string run(GLFWwindow* window,
                    Aircraft& aircraft,
                    const Shader& aircraftShader,
                    const std::string& initialId,
                    float startTimeSeconds,
                    int initialStartMode = 0,
                    float airborneAltitudeM = 3000.0f,
                    float airborneSpeedKts = 180.0f);
    int getStartMode() const { return m_startMode; }
    float getAirborneAltitudeM() const { return m_airborneAltitudeM; }
    float getAirborneSpeedKts() const { return m_airborneSpeedKts; }

    // Smooth zoom step (mouse wheel). Positive = zoom in.
    void adjustPreviewZoom(float delta);
    bool isActive() const { return m_active; }

    // Draws one menu frame without entering the modal loop (used for screenshots/tests).
    void renderFrame(GLFWwindow* window,
                     Aircraft& aircraft,
                     const Shader& aircraftShader,
                     const std::string& aircraftId,
                     float timeSeconds);

    // Camera presets 0..5: three-quarter, front, side, rear, top, underside.
    static int previewPresetCount() { return 6; }
    static const char* previewPresetName(int preset);
    // Returns the preset index for a CLI name, or -1 when unknown.
    static int previewPresetFromName(const std::string& name);
    // Camera state used by --menu-shot screenshots (preset + zoom multiplier).
    void setPreviewShotCamera(int preset, float zoom);

    // Automated verification of the menu loop (rotation, zoom, limits, reset,
    // aircraft switching, camera reset per airframe and START FLIGHT).
    void enableSelfTest(const std::string& targetId) { m_selfTest = true; m_selfTestTargetId = targetId; }
    bool selfTestPassed() const { return m_selfTestPassed; }
    const std::string& getSelfTestSummary() const { return m_selfTestSummary; }

private:
    struct UiVertex {
        glm::vec2 pos;
        glm::vec2 uv;
        glm::vec4 color;
        float useTexture = 0.0f;
    };

    struct Layout {
        float W = 1280.0f;
        float H = 720.0f;
        float s = 1.0f;
        float headerH = 68.0f;
        float pad = 18.0f;
        float leftX = 18.0f;
        float leftY = 84.0f;
        float leftW = 280.0f;
        float leftH = 540.0f;
        float rightX = 926.0f;
        float rightY = 84.0f;
        float rightW = 336.0f;
        float rightH = 540.0f;
        float previewX = 316.0f;
        float previewY = 84.0f;
        float previewW = 592.0f;
        float previewH = 540.0f;
        float startX = 490.0f;
        float startY = 636.0f;
        float startW = 300.0f;
        float startH = 50.0f;
        float cardTop = 118.0f;
        float cardH = 86.0f;
        float cardGap = 8.0f;
    };

    struct ToolButton {
        int preset = 0;       // 0..5 = view preset, 6 = reset camera
        std::string label;
        float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
    };

    static constexpr int kAtlasSize = 512;
    static constexpr int kFirstChar = 32;
    static constexpr int kCharCount = 96;

    // Preview camera limits and feel.
    static constexpr float kMaxPitch = 1.42f;    // radians (~81 deg above/below)
    static constexpr float kMinZoom = 0.62f;
    static constexpr float kMaxZoom = 2.40f;
    static constexpr float kFovDeg = 30.0f;
    static constexpr float kDragYaw = 0.0075f;
    static constexpr float kDragPitch = 0.0045f;

    Shader m_shader;
    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    GLuint m_fontTex = 0;
    std::array<stbtt_bakedchar, kCharCount> m_bakedChars{};
    std::vector<UiVertex> m_vertices;
    float m_fontPixelHeight = 22.0f;

    // Offscreen multisampled preview target (anti-aliased edges).
    GLuint m_previewFbo = 0;
    GLuint m_previewColorRbo = 0;
    GLuint m_previewDepthRbo = 0;
    int m_previewW = 0;
    int m_previewH = 0;
    int m_previewSamples = 0;

    // Soft contact shadow shader for the preview floor.
    Shader m_shadowShader;
    GLuint m_shadowVao = 0;
    GLuint m_shadowVbo = 0;

    bool m_active = false;
    int m_selected = 0;
    int m_startMode = 0; // 0=Parked, 1=Runway, 2=Airborne; Parked is the pre-flight default.
    float m_airborneAltitudeM = 3000.0f;
    float m_airborneSpeedKts = 180.0f;
    int m_previewLoadedIndex = -1;
    float m_time = 0.0f;

    // Smoothed preview camera state (current) and targets.
    float m_yaw = -0.66f;
    float m_pitch = 0.24f;
    float m_zoom = 1.0f;
    float m_yawTarget = -0.66f;
    float m_pitchTarget = 0.24f;
    float m_zoomTarget = 1.0f;
    float m_yawVel = 0.0f;
    double m_lastInteract = 0.0;
    bool m_dragging = false;
    int m_activePreset = 0;
    int m_shotPreset = -1;      // --menu-view screenshot override (-1 = default view)
    float m_shotZoom = -1.0f;   // --menu-zoom screenshot override (<= 0 = fit zoom)

    // Mouse position in framebuffer pixels (top-left origin) for hover states.
    float m_mouseX = -1.0f;
    float m_mouseY = -1.0f;
    int m_hoverCard = -1;
    int m_hoverTool = -1;
    bool m_hoverStart = false;

    // Automation for --menu-selftest (drives the same handlers as real input).
    bool m_selfTest = false;
    bool m_selfTestPassed = true;
    std::string m_selfTestTargetId;
    std::string m_selfTestSummary;
    int m_selfTestPhase = 0;
    double m_selfTestTimer = 0.0;
    float m_testYawBefore = 0.0f;
    float m_testPitchBefore = 0.0f;
    float m_testYawTargetBefore = 0.0f;
    float m_testZoomTargetBefore = 1.0f;
    float m_testYawTargetDrag = 0.0f;
    int m_testVisited = 0;

    bool loadFontAtlas(const std::string& fontPath);
    void applyPreview(Aircraft& aircraft, int index);
    Layout computeLayout(int fbWidth, int fbHeight) const;
    void buildPreviewToolbar(const Layout& L, std::vector<ToolButton>& out) const;

    // Preview rendering.
    bool ensurePreviewTarget(int w, int h);
    void releasePreviewTarget();
    void drawPreviewBackdrop(int pw, int ph);
    void renderPreview(const Aircraft& aircraft, const Shader& aircraftShader, const Layout& L, int fbWidth, int fbHeight);
    void flushVertices(const glm::mat4& ortho);
    void flushUi(const Layout& L, int fbHeight);
    void renderUi(const Layout& L, int fbWidth, int fbHeight, const AircraftEntry& entry);
    void updateHover(const Layout& L, float px, float py);

    // Camera controls (shared by real input and the automated self test).
    void handlePreviewDrag(float dxPixels, float dyPixels, float dt);
    void applyPreset(int preset);
    void resetPreviewCamera();
    void selectAircraft(Aircraft& aircraft, int index);
    void stepSelection(Aircraft& aircraft, int step);
    void updatePreviewCamera(float dt, double now);
    void runSelfTestStep(Aircraft& aircraft, float dt, double now, bool& started);

    // Drawing helpers.
    void addRect(float x, float y, float w, float h, const glm::vec4& color);
    void addRectGradientV(float x, float y, float w, float h, const glm::vec4& top, const glm::vec4& bottom);
    void addRectGradientH(float x, float y, float w, float h, const glm::vec4& left, const glm::vec4& right);
    void addSoftEllipse(float cx, float cy, float rx, float ry, const glm::vec4& color, int segments = 28);
    void addRectOutline(float x, float y, float w, float h, float t, const glm::vec4& color);
    float measureTextWidth(const std::string& text, float scale) const;
    void addText(const std::string& text, float x, float y, float scale, const glm::vec4& color);
    void addTextCentered(const std::string& text, float cx, float y, float scale, const glm::vec4& color);
    void addTextRight(const std::string& text, float rightX, float y, float scale, const glm::vec4& color);
    void addTextFit(const std::string& text, float x, float y, float maxWidth, float scale, const glm::vec4& color);
    void addWrappedText(const std::string& text, float x, float y, float maxWidth, float lineHeight,
                        float scale, const glm::vec4& color, int maxLines);
};
