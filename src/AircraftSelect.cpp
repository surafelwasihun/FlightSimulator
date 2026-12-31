#include "AircraftSelect.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {

constexpr glm::vec4 kPanel(0.031f, 0.043f, 0.060f, 0.98f);
constexpr glm::vec4 kPanelSoft(0.048f, 0.066f, 0.088f, 0.97f);
constexpr glm::vec4 kPanelHover(0.066f, 0.094f, 0.124f, 0.98f);
constexpr glm::vec4 kAccent(0.27f, 0.80f, 0.95f, 1.0f);
constexpr glm::vec4 kAccentDim(0.14f, 0.40f, 0.51f, 1.0f);
constexpr glm::vec4 kText(0.91f, 0.95f, 0.98f, 1.0f);
constexpr glm::vec4 kDim(0.56f, 0.65f, 0.74f, 1.0f);
constexpr glm::vec4 kFaint(0.36f, 0.44f, 0.53f, 1.0f);
constexpr glm::vec4 kReady(0.40f, 0.90f, 0.58f, 1.0f);
constexpr glm::vec4 kWarn(0.96f, 0.50f, 0.38f, 1.0f);
constexpr glm::vec4 kLine(0.15f, 0.22f, 0.29f, 1.0f);

struct ViewPresetDef {
    const char* button;
    const char* name;
    float yaw;
    float pitch;
};

// Preset camera angles: yaw = 0 looks at the nose from straight ahead, negative yaw
// swings around to the left side; pitch > 0 lifts the camera above the airframe.
constexpr ViewPresetDef kViewPresets[6] = {
    { "3/4",   "THREE-QUARTER VIEW", -0.66f,    0.24f },
    { "FRONT", "FRONT VIEW",          0.00f,    0.08f },
    { "SIDE",  "LEFT SIDE VIEW",     -1.5708f,  0.05f },
    { "REAR",  "REAR VIEW",           3.1416f,  0.22f },
    { "TOP",   "TOP VIEW",           -1.5708f,  1.36f },
    { "UNDER", "UNDERSIDE VIEW",     -1.5708f, -1.34f },
};
constexpr int kToolReset = 6;
constexpr int kToolCount = 7;

bool pointIn(float px, float py, float x, float y, float w, float h) {
    return px >= x && px <= x + w && py >= y && py <= y + h;
}

std::string fmt(const char* format, double a, double b = 0.0, double c = 0.0) {
    char buffer[160];
    std::snprintf(buffer, sizeof(buffer), format, a, b, c);
    return std::string(buffer);
}

const char* engineLabel(const AircraftSpec& s) {
    if (s.engineCount == 1) {
        if (s.engineKind == EngineKind::PistonProp) return "1 x PISTON PROP";
        if (s.engineKind == EngineKind::Turbojet) return "1 x TURBOJET";
        return "1 x TURBOFAN";
    }
    return (s.engineKind == EngineKind::PistonProp) ? "2 x PISTON PROP" : "2 x TURBOFAN";
}

float wrapAnglePi(float a) {
    const float twoPi = 6.28318530718f;
    while (a > 3.14159265f) a -= twoPi;
    while (a < -3.14159265f) a += twoPi;
    return a;
}

} // namespace

AircraftSelect::~AircraftSelect() {
    release();
}

void AircraftSelect::release() {
    releasePreviewTarget();
    if (m_shadowVbo != 0) { glDeleteBuffers(1, &m_shadowVbo); m_shadowVbo = 0; }
    if (m_shadowVao != 0) { glDeleteVertexArrays(1, &m_shadowVao); m_shadowVao = 0; }
    if (m_fontTex != 0) { glDeleteTextures(1, &m_fontTex); m_fontTex = 0; }
    if (m_vbo != 0) { glDeleteBuffers(1, &m_vbo); m_vbo = 0; }
    if (m_vao != 0) { glDeleteVertexArrays(1, &m_vao); m_vao = 0; }
}

bool AircraftSelect::initialize(const std::string& fontPath) {
    if (!m_shader.loadFromFiles("shaders/hud.vert", "shaders/hud.frag")) {
        std::cerr << "[AircraftSelect Error] Failed to load selection shaders.\n";
        return false;
    }
    if (!loadFontAtlas(fontPath)) {
        std::cerr << "[AircraftSelect Error] Failed to load selection font.\n";
        return false;
    }

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(16384 * sizeof(UiVertex)), nullptr, GL_STREAM_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(UiVertex),
                          reinterpret_cast<void*>(offsetof(UiVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(UiVertex),
                          reinterpret_cast<void*>(offsetof(UiVertex, uv)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(UiVertex),
                          reinterpret_cast<void*>(offsetof(UiVertex, color)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(UiVertex),
                          reinterpret_cast<void*>(offsetof(UiVertex, useTexture)));
    glBindVertexArray(0);

    // Soft contact-shadow pass for the preview floor (optional; preview still works without it).
    if (m_shadowShader.loadFromFiles("shaders/preview_shadow.vert", "shaders/preview_shadow.frag")) {
        const float quad[8] = { -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f };
        glGenVertexArrays(1, &m_shadowVao);
        glGenBuffers(1, &m_shadowVbo);
        glBindVertexArray(m_shadowVao);
        glBindBuffer(GL_ARRAY_BUFFER, m_shadowVbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
        glBindVertexArray(0);
    } else {
        std::cerr << "[AircraftSelect Warning] Preview shadow shader failed to load; preview runs without a floor shadow.\n";
    }

    m_vertices.reserve(16384);
    return true;
}

bool AircraftSelect::loadFontAtlas(const std::string& fontPath) {
    std::string resolved = AssetPath::resolve(fontPath);
    if (!std::filesystem::exists(resolved)) {
        const std::string fallback = "C:/Windows/Fonts/consola.ttf";
        if (std::filesystem::exists(fallback)) {
            resolved = fallback;
        }
    }

    std::ifstream file(resolved, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        return false;
    }
    const std::streamsize size = file.tellg();
    if (size <= 0) {
        return false;
    }
    file.seekg(0, std::ios::beg);
    std::vector<unsigned char> ttf(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(ttf.data()), size)) {
        return false;
    }

    std::vector<unsigned char> bitmap(static_cast<size_t>(kAtlasSize) * kAtlasSize);
    m_fontPixelHeight = 22.0f;
    if (stbtt_BakeFontBitmap(ttf.data(), 0, m_fontPixelHeight, bitmap.data(),
                             kAtlasSize, kAtlasSize, kFirstChar, kCharCount,
                             m_bakedChars.data()) <= 0) {
        return false;
    }

    glGenTextures(1, &m_fontTex);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, kAtlasSize, kAtlasSize, 0, GL_RED,
                 GL_UNSIGNED_BYTE, bitmap.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    return true;
}

// ---------------------------------------------------------------------------
// Preset helpers / camera state
// ---------------------------------------------------------------------------

const char* AircraftSelect::previewPresetName(int preset) {
    if (preset < 0 || preset >= 6) return "FREE ORBIT VIEW";
    return kViewPresets[preset].name;
}

int AircraftSelect::previewPresetFromName(const std::string& name) {
    std::string n;
    for (char ch : name) n.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    if (n.empty()) return -1;
    if (n == "threequarter" || n == "3/4" || n == "default" || n == "hero") return 0;
    if (n == "front" || n == "nose") return 1;
    if (n == "side" || n == "left") return 2;
    if (n == "rear" || n == "back") return 3;
    if (n == "top" || n == "above") return 4;
    if (n == "under" || n == "underside" || n == "below" || n == "bottom") return 5;
    return -1;
}

void AircraftSelect::setPreviewShotCamera(int preset, float zoom) {
    m_shotPreset = (preset >= 0 && preset < 6) ? preset : -1;
    m_shotZoom = zoom;
}

void AircraftSelect::adjustPreviewZoom(float delta) {
    if (!m_active) return;
    m_zoomTarget = std::clamp(m_zoomTarget * std::pow(1.12f, delta), kMinZoom, kMaxZoom);
    m_lastInteract = m_time;
}

void AircraftSelect::applyPreview(Aircraft& aircraft, int index) {
    const auto& all = AircraftCatalog::entries();
    if (index < 0 || index >= static_cast<int>(all.size())) {
        return;
    }
    const AircraftEntry& entry = all[static_cast<size_t>(index)];
    if (!entry.modelAvailable) {
        if (aircraft.hasModel()) {
            aircraft.unloadModel();
        }
        m_previewLoadedIndex = -1;
        return;
    }

    if (m_previewLoadedIndex != index || !aircraft.hasModel()) {
        // Apply the airframe first so model loading uses this aircraft's cockpit cutout
        // and geometry rules. A failed or empty load marks the entry unavailable.
        aircraft.applySpec(entry.spec, true);
        if (!aircraft.loadModel(entry.spec.modelPath) || !aircraft.hasModel() ||
            aircraft.getTriangleCount() == 0) {
            AircraftCatalog::markModelUnavailable(entry.spec.id);
            m_previewLoadedIndex = -1;
            return;
        }
        m_previewLoadedIndex = index;
    }
    aircraft.applySpec(entry.spec, true);
    aircraft.setGearDown(true, true);
    aircraft.setSpeed(0.0f, false);
    aircraft.setThrottle(0.0f);
    aircraft.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    aircraft.setPosition(glm::dvec3(0.0));
    aircraft.setDamageVisualState(0.0f, 1.0f, false);
}

void AircraftSelect::handlePreviewDrag(float dxPixels, float dyPixels, float dt) {
    const float dyaw = dxPixels * kDragYaw;
    m_yawTarget += dyaw;
    m_pitchTarget = std::clamp(m_pitchTarget + dyPixels * kDragPitch, -kMaxPitch, kMaxPitch);
    if (dt > 1e-4f) {
        const float vel = std::clamp(dyaw / dt, -6.0f, 6.0f);
        m_yawVel = m_yawVel * 0.55f + vel * 0.45f; // short, smooth release inertia
    }
    m_activePreset = -1;
    m_lastInteract = m_time;
}

void AircraftSelect::applyPreset(int preset) {
    preset = std::clamp(preset, 0, 5);
    const float targetYaw = kViewPresets[preset].yaw;
    // Turn the short way from the current heading to the requested angle.
    const float twoPi = 6.28318530718f;
    m_yawTarget = targetYaw + twoPi * std::round((m_yaw - targetYaw) / twoPi);
    m_pitchTarget = kViewPresets[preset].pitch;
    m_zoomTarget = 1.0f;
    m_yawVel = 0.0f;
    m_activePreset = preset;
    m_lastInteract = m_time;
}

void AircraftSelect::resetPreviewCamera() {
    applyPreset(0);
}

void AircraftSelect::selectAircraft(Aircraft& aircraft, int index) {
    const auto& all = AircraftCatalog::entries();
    const int n = std::max(1, static_cast<int>(all.size()));
    m_selected = ((index % n) + n) % n;
    applyPreview(aircraft, m_selected);
    // Every airframe opens with the same default three-quarter fit framing.
    m_yawVel = 0.0f;
    m_yaw = m_yawTarget = kViewPresets[0].yaw;
    m_pitch = m_pitchTarget = kViewPresets[0].pitch;
    m_zoom = m_zoomTarget = 1.0f;
    m_activePreset = 0;
    m_lastInteract = m_time;
}

void AircraftSelect::stepSelection(Aircraft& aircraft, int step) {
    selectAircraft(aircraft, m_selected + step);
}

void AircraftSelect::updatePreviewCamera(float dt, double /*now*/) {
    if (!m_dragging) {
        if (std::abs(m_yawVel) > 0.003f) {
            m_yawTarget += m_yawVel * dt;
            m_yawVel *= std::exp(-3.6f * dt);
        } else {
            m_yawVel = 0.0f;
        }
        // Slow idle turntable after five seconds without input keeps the model alive.
        if (!m_selfTest && m_time - m_lastInteract > 5.0f) {
            m_yawTarget += 0.085f * dt;
        }
    }
    m_pitchTarget = std::clamp(m_pitchTarget, -kMaxPitch, kMaxPitch);

    const float a = 1.0f - std::exp(-13.0f * dt);
    m_yaw += (m_yawTarget - m_yaw) * a;
    m_pitch += (m_pitchTarget - m_pitch) * a;
    const float az = 1.0f - std::exp(-9.0f * dt);
    m_zoom += (m_zoomTarget - m_zoom) * az;
}

// ---------------------------------------------------------------------------
// Layout
// ---------------------------------------------------------------------------

AircraftSelect::Layout AircraftSelect::computeLayout(int fbWidth, int fbHeight) const {
    // Layout is expressed in framebuffer pixels: the framebuffer is the physical
    // pixel grid, so this fills the window exactly at any Windows DPI scale and
    // keeps text the same physical size on 100%, 125%, 150% and 200% displays.
    // Scale follows the smaller of width/1280 and height/720 so 1280x720 and
    // 1920x1080 both lay out identically and narrower windows never clip.
    Layout L;
    L.W = std::max(640.0f, static_cast<float>(fbWidth));
    L.H = std::max(480.0f, static_cast<float>(fbHeight));
    L.s = std::clamp(std::min(L.W / 1280.0f, L.H / 720.0f), 0.40f, 4.0f);
    const float s = L.s;
    const auto& all = AircraftCatalog::entries();
    const int count = std::max(1, static_cast<int>(all.size()));

    L.headerH = 68.0f * s;
    L.pad = 18.0f * s;
    L.startH = 50.0f * s;
    L.startW = 300.0f * s;
    const float belowPanel = L.startH + 118.0f * s;

    L.leftX = L.pad;
    L.leftY = L.headerH + 16.0f * s;
    L.leftW = std::clamp(280.0f * s, 210.0f, L.W * 0.25f);
    L.rightW = std::clamp(336.0f * s, 240.0f, L.W * 0.30f);
    L.rightX = L.W - L.pad - L.rightW;
    L.rightY = L.leftY;

    L.previewX = L.leftX + L.leftW + L.pad;
    L.previewY = L.leftY;
    L.previewW = std::max(160.0f, L.rightX - L.pad - L.previewX);
    L.leftH = std::max(160.0f, L.H - L.leftY - belowPanel);
    L.rightH = L.leftH;
    L.previewH = L.leftH;

    L.cardGap = 8.0f * s;
    L.cardTop = L.leftY + 34.0f * s;
    const float hintSpace = 28.0f * s;
    const float avail = L.leftH - 34.0f * s - hintSpace - 10.0f * s;
    const float ch = (avail - L.cardGap * static_cast<float>(count - 1)) / static_cast<float>(count);
    L.cardH = std::clamp(ch, 44.0f * s, 86.0f * s);

    L.startX = (L.W - L.startW) * 0.5f;
    L.startY = L.leftY + L.leftH + 42.0f * s;
    return L;
}

void AircraftSelect::buildPreviewToolbar(const Layout& L, std::vector<ToolButton>& out) const {
    out.clear();
    const float s = L.s;
    float sc = 0.46f * s;
    float padX = 9.0f * s;
    const float gap = 5.0f * s;
    const float btnH = 24.0f * s;
    const char* labels[kToolCount] = {
        kViewPresets[0].button, kViewPresets[1].button, kViewPresets[2].button,
        kViewPresets[3].button, kViewPresets[4].button, kViewPresets[5].button, "RESET"
    };
    auto totalWidth = [&]() {
        float total = 0.0f;
        for (int i = 0; i < kToolCount; ++i) total += measureTextWidth(labels[i], sc) + 2.0f * padX;
        return total + gap * static_cast<float>(kToolCount - 1);
    };
    if (totalWidth() > L.previewW - 24.0f * s) {
        padX = 5.0f * s;
        sc = 0.40f * s;
    }
    float x = L.previewX + (L.previewW - totalWidth()) * 0.5f;
    const float y = L.previewY + L.previewH - btnH - 48.0f * s;
    for (int i = 0; i < kToolCount; ++i) {
        ToolButton b;
        b.preset = i;
        b.label = labels[i];
        b.w = measureTextWidth(labels[i], sc) + 2.0f * padX;
        b.h = btnH;
        b.x = x;
        b.y = y;
        out.push_back(b);
        x += b.w + gap;
    }
}

void AircraftSelect::updateHover(const Layout& L, float px, float py) {
    m_hoverCard = -1;
    m_hoverTool = -1;
    m_hoverStart = false;
    const auto& all = AircraftCatalog::entries();
    for (size_t i = 0; i < all.size(); ++i) {
        const float cy = L.cardTop + static_cast<float>(i) * (L.cardH + L.cardGap);
        if (pointIn(px, py, L.leftX + 8.0f * L.s, cy, L.leftW - 16.0f * L.s, L.cardH)) {
            m_hoverCard = static_cast<int>(i);
            break;
        }
    }
    std::vector<ToolButton> tools;
    buildPreviewToolbar(L, tools);
    for (size_t i = 0; i < tools.size(); ++i) {
        if (pointIn(px, py, tools[i].x, tools[i].y, tools[i].w, tools[i].h)) {
            m_hoverTool = static_cast<int>(i);
            break;
        }
    }
    m_hoverStart = pointIn(px, py, L.startX, L.startY, L.startW, L.startH);
}

// ---------------------------------------------------------------------------
// Preview rendering
// ---------------------------------------------------------------------------

bool AircraftSelect::ensurePreviewTarget(int w, int h) {
    if (m_previewFbo != 0 && m_previewW == w && m_previewH == h) {
        return true;
    }
    releasePreviewTarget();
    if (w <= 0 || h <= 0) return false;

    GLint maxSamples = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
    const int samples = std::clamp(static_cast<int>(maxSamples), 0, 4);

    glGenFramebuffers(1, &m_previewFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_previewFbo);

    glGenRenderbuffers(1, &m_previewColorRbo);
    glBindRenderbuffer(GL_RENDERBUFFER, m_previewColorRbo);
    if (samples > 0) {
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, w, h);
    } else {
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, w, h);
    }
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, m_previewColorRbo);

    glGenRenderbuffers(1, &m_previewDepthRbo);
    glBindRenderbuffer(GL_RENDERBUFFER, m_previewDepthRbo);
    if (samples > 0) {
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, w, h);
    } else {
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    }
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, m_previewDepthRbo);

    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) {
        releasePreviewTarget();
        return false;
    }
    m_previewW = w;
    m_previewH = h;
    m_previewSamples = samples;
    return true;
}

void AircraftSelect::releasePreviewTarget() {
    if (m_previewDepthRbo != 0) { glDeleteRenderbuffers(1, &m_previewDepthRbo); m_previewDepthRbo = 0; }
    if (m_previewColorRbo != 0) { glDeleteRenderbuffers(1, &m_previewColorRbo); m_previewColorRbo = 0; }
    if (m_previewFbo != 0) { glDeleteFramebuffers(1, &m_previewFbo); m_previewFbo = 0; }
    m_previewW = 0;
    m_previewH = 0;
    m_previewSamples = 0;
}

void AircraftSelect::flushVertices(const glm::mat4& ortho) {
    if (m_vertices.empty()) return;
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    m_shader.use();
    m_shader.setMat4("uProjection", ortho);
    m_shader.setInt("uFontAtlas", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(m_vertices.size() * sizeof(UiVertex)),
                 m_vertices.data(), GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_vertices.size()));
    glBindVertexArray(0);

    glDisable(GL_BLEND);
    m_vertices.clear();
}

void AircraftSelect::drawPreviewBackdrop(int pw, int ph) {
    const float w = static_cast<float>(pw);
    const float h = static_cast<float>(ph);
    m_vertices.clear();

    // Deep blue-grey studio gradient behind the airframe.
    addRectGradientV(0.0f, 0.0f, w, h, glm::vec4(0.070f, 0.096f, 0.132f, 1.0f),
                     glm::vec4(0.014f, 0.020f, 0.030f, 1.0f));
    // Darker studio floor with a soft upper edge.
    addRectGradientV(0.0f, h * 0.58f, w, h * 0.42f, glm::vec4(0.020f, 0.028f, 0.040f, 0.0f),
                     glm::vec4(0.010f, 0.014f, 0.022f, 0.92f));
    // Overhead key-light pool behind the aircraft.
    addSoftEllipse(w * 0.50f, h * 0.44f, w * 0.54f, h * 0.48f, glm::vec4(0.30f, 0.44f, 0.60f, 0.34f), 32);
    addSoftEllipse(w * 0.50f, h * 0.46f, w * 0.36f, h * 0.32f, glm::vec4(0.42f, 0.58f, 0.76f, 0.26f), 28);
    // Floor light pool under the airframe.
    addSoftEllipse(w * 0.50f, h * 0.72f, w * 0.36f, h * 0.17f, glm::vec4(0.28f, 0.40f, 0.54f, 0.24f), 28);
    // Corner vignette to focus the eye on the aircraft.
    addSoftEllipse(w * 0.00f, h * 0.00f, w * 0.55f, h * 0.55f, glm::vec4(0.0f, 0.0f, 0.0f, 0.34f), 20);
    addSoftEllipse(w * 1.00f, h * 0.00f, w * 0.55f, h * 0.55f, glm::vec4(0.0f, 0.0f, 0.0f, 0.34f), 20);
    addSoftEllipse(w * 0.00f, h * 1.00f, w * 0.55f, h * 0.55f, glm::vec4(0.0f, 0.0f, 0.0f, 0.40f), 20);
    addSoftEllipse(w * 1.00f, h * 1.00f, w * 0.55f, h * 0.55f, glm::vec4(0.0f, 0.0f, 0.0f, 0.40f), 20);

    flushVertices(glm::ortho(0.0f, w, h, 0.0f, -1.0f, 1.0f));
}

void AircraftSelect::renderPreview(const Aircraft& aircraft, const Shader& aircraftShader,
                                   const Layout& L, int /*fbWidth*/, int fbHeight) {
    const int px = static_cast<int>(std::round(L.previewX));
    const int py = static_cast<int>(std::round(L.previewY));
    const int pw = std::max(1, static_cast<int>(std::round(L.previewW)));
    const int ph = std::max(1, static_cast<int>(std::round(L.previewH)));
    const int glY = fbHeight - (py + ph);

    // Render into the multisampled offscreen target (anti-aliased edges), then
    // resolve with a single blit into the preview rectangle of the window.
    const bool offscreen = ensurePreviewTarget(pw, ph);
    if (offscreen) {
        glBindFramebuffer(GL_FRAMEBUFFER, m_previewFbo);
        glViewport(0, 0, pw, ph);
        glDisable(GL_SCISSOR_TEST);
    } else {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(px, glY, pw, ph);
        glEnable(GL_SCISSOR_TEST);
        glScissor(px, glY, pw, ph);
    }
    glDepthMask(GL_TRUE);
    glClearColor(0.018f, 0.026f, 0.038f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    drawPreviewBackdrop(pw, ph);

    if (!aircraft.hasModel()) {
        if (offscreen) {
            glBindFramebuffer(GL_READ_FRAMEBUFFER, m_previewFbo);
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
            glBlitFramebuffer(0, 0, pw, ph, px, glY, px + pw, glY + ph, GL_COLOR_BUFFER_BIT, GL_NEAREST);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
        }
        glDisable(GL_SCISSOR_TEST);
        return;
    }

    const AircraftSpec& previewSpec = aircraft.getSpec();
    // Compact high-wing trainer: frame slightly tighter and tame the cool fill/rim wash
    // so the blue and navy livery, glazing and surface detail stay readable in the hangar.
    const bool c172Preview = (previewSpec.id == "c172");
    const float aspect = static_cast<float>(pw) / static_cast<float>(std::max(1, ph));
    const float yaw = m_yaw;
    const float pitch = std::clamp(m_pitch, -kMaxPitch, kMaxPitch);

    // Frame the airframe from its real mesh bounds so every catalog aircraft is
    // presented at the same visual size regardless of its physical dimensions.
    glm::vec3 bmin = aircraft.getLocalBoundsMin();
    glm::vec3 bmax = aircraft.getLocalBoundsMax();
    // Procedural landing gear is attached after the OBJ is loaded, so its tire
    // bottoms are not included in the mesh bounds. Include the lowest gear
    // contact point when framing the studio floor; otherwise light aircraft
    // appear to float below the shadow plane in the selector preview.
    for (const glm::vec3& gearPoint : previewSpec.gearContactLocal) {
        bmin.y = std::min(bmin.y, gearPoint.y);
    }
    const AircraftSpec& spec = previewSpec;
    glm::vec3 ext = 0.5f * (bmax - bmin);
    if (ext.x + ext.y + ext.z < 0.01f) {
        bmin = glm::vec3(-spec.wingspanM * 0.5f, -spec.heightM * 0.25f, -spec.lengthM * 0.5f);
        bmax = glm::vec3(spec.wingspanM * 0.5f, spec.heightM * 0.75f, spec.lengthM * 0.5f);
        ext = 0.5f * (bmax - bmin);
    }
    const glm::vec3 center = 0.5f * (bmin + bmax);
    const float radius = glm::length(ext);

    const float cp = std::cos(pitch);
    const glm::vec3 toEye = glm::normalize(glm::vec3(std::sin(yaw) * cp, std::sin(pitch), -std::cos(yaw) * cp));
    const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);
    const glm::mat3 rot(glm::lookAt(toEye, glm::vec3(0.0f), worldUp)); // target -> camera rotation
    const glm::vec3 camRight(rot[0][0], rot[1][0], rot[2][0]);
    const glm::vec3 camUp(rot[0][1], rot[1][1], rot[2][1]);
    const glm::vec3 camBack(rot[0][2], rot[1][2], rot[2][2]); // = toEye

    const float fovY = glm::radians(kFovDeg);
    const float tanV = std::tan(fovY * 0.5f);
    const float tanH = tanV * aspect;
    float need = 0.0f;
    for (int i = 0; i < 8; ++i) {
        const glm::vec3 corner((i & 1) ? bmax.x : bmin.x, (i & 2) ? bmax.y : bmin.y, (i & 4) ? bmax.z : bmin.z);
        const glm::vec3 q = rot * (corner - center);
        need = std::max(need, q.z + std::max(std::abs(q.x) / tanH, std::abs(q.y) / tanV));
    }
    const float zoom = std::clamp(m_zoom, kMinZoom, kMaxZoom);
    const float frameGain = c172Preview ? 1.13f : 1.0f;
    const float dist = std::max(need * 1.05f / (zoom * frameGain), radius * 0.35f);
    const glm::vec3 eye = center + toEye * dist;
    const glm::mat4 view = glm::lookAt(eye, center, worldUp);
    const float nearPlane = std::clamp(dist * 0.02f, 0.05f, 0.5f);
    const float farPlane = dist + radius * 10.0f + 50.0f;
    const glm::mat4 proj = glm::perspective(fovY, aspect, nearPlane, farPlane);
    // Soft contact shadow on the studio floor (skipped when looking from below).
    const float pitchBlend = glm::smoothstep(-0.45f, 0.10f, pitch);
    if (m_shadowShader.isValid() && m_shadowVao != 0 && pitchBlend > 0.01f) {
        const glm::vec3 floorCenter(center.x, bmin.y + 0.012f, center.z);
        const float heightAbove = std::max(0.05f, center.y - bmin.y);
        const float rx = ext.x * 1.18f + radius * 0.05f;
        const float rz = ext.z * 1.14f + radius * 0.05f;
        glm::mat4 model(1.0f);
        model = glm::translate(model, floorCenter);
        model = glm::scale(model, glm::vec3(rx, 1.0f, rz));
        m_shadowShader.use();
        m_shadowShader.setMat4("uMVP", proj * view * model);
        m_shadowShader.setFloat("uShadowAlpha", 0.60f * pitchBlend);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisable(GL_CULL_FACE);
        glBindVertexArray(m_shadowVao);
        glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
        glBindVertexArray(0);
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }

    // Studio light rig: warm key (sun), cool fill from camera-left, warm rim from
    // behind the airframe, soft floor bounce and sky reflections on the hull.
    aircraftShader.use();
    aircraftShader.setMat4("uProjection", proj);
    aircraftShader.setMat4("uView", view);
    aircraftShader.setVec3("uCameraPos", eye);
    aircraftShader.setVec3("uSunDir", glm::normalize(glm::vec3(0.45f, 0.78f, 0.42f)));
    aircraftShader.setVec3("uSunColor", glm::vec3(1.14f, 1.08f, 1.00f));
    aircraftShader.setVec3("uAmbientColor", glm::vec3(0.42f, 0.48f, 0.58f));
    aircraftShader.setVec3("uSkyHorizonColor", glm::vec3(0.44f, 0.55f, 0.70f));
    aircraftShader.setVec3("uSkyZenithColor", glm::vec3(0.18f, 0.29f, 0.46f));
    aircraftShader.setFloat("uAircraftAltitude", 0.0f);
    aircraftShader.setFloat("uVisibilityMeters", 100000.0f);
    aircraftShader.setFloat("uWeatherWetness", 0.0f);
    aircraftShader.setFloat("uWeatherSnowCover", 0.0f);
    aircraftShader.setFloat("uNightFactor", 0.0f);
    aircraftShader.setInt("uCascadeCount", 0);
    aircraftShader.setInt("uShadowPcfTaps", 0);
    aircraftShader.setFloat("uShadowStrength", 0.0f);
    aircraftShader.setFloat("uShadowTexelSize", 1.0f / 2048.0f);
    aircraftShader.setInt("uAcLightMask", 0);
    aircraftShader.setFloat("uStudioMode", 1.0f);
    aircraftShader.setVec3("uStudioFillDir", glm::normalize(camRight * -0.72f + camUp * 0.55f + camBack * 0.62f));
    aircraftShader.setVec3("uStudioFillColor", glm::vec3(0.52f, 0.64f, 0.82f) * 0.55f);
    aircraftShader.setVec3("uStudioRimDir", glm::normalize(camRight * 0.60f + camUp * 0.62f - camBack * 0.55f));
    aircraftShader.setVec3("uStudioRimColor", glm::vec3(1.00f, 0.95f, 0.86f) * 0.85f);
    aircraftShader.setVec3("uStudioBounceColor", glm::vec3(0.56f, 0.60f, 0.67f));
    aircraftShader.setVec3("uStudioUnderDir", glm::normalize(camRight * -0.30f + camUp * -0.82f + camBack * 0.48f));
    if (c172Preview) {
        // Cessna 172 only: less cool fill/rim wash, deeper sky tones and lower bounce keep the
        // white, blue and navy paint saturated under the studio rig.
        aircraftShader.setVec3("uSunDir", glm::normalize(glm::vec3(0.50f, 0.72f, 0.48f)));
        aircraftShader.setVec3("uSunColor", glm::vec3(1.10f, 1.04f, 0.96f));
        aircraftShader.setVec3("uAmbientColor", glm::vec3(0.30f, 0.35f, 0.44f));
        aircraftShader.setVec3("uSkyHorizonColor", glm::vec3(0.36f, 0.47f, 0.64f));
        aircraftShader.setVec3("uSkyZenithColor", glm::vec3(0.15f, 0.25f, 0.42f));
        aircraftShader.setVec3("uStudioFillColor", glm::vec3(0.46f, 0.56f, 0.74f) * 0.36f);
        aircraftShader.setVec3("uStudioRimColor", glm::vec3(1.00f, 0.95f, 0.86f) * 0.52f);
        aircraftShader.setVec3("uStudioBounceColor", glm::vec3(0.42f, 0.45f, 0.50f));
    }

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    // The model matrix is camera-relative (position - cameraWorldPos), so the aircraft
    // sits at the origin; the view matrix already carries the hangar camera eye.
    aircraft.render(aircraftShader, glm::dvec3(0.0), false, m_time, 0.0f);
    glDisable(GL_DEPTH_TEST);

    // Restore the flight renderer path: the studio look applies to the hangar only.
    aircraftShader.use();
    aircraftShader.setFloat("uStudioMode", 0.0f);

    if (offscreen) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, m_previewFbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        glDisable(GL_SCISSOR_TEST);
        glBlitFramebuffer(0, 0, pw, ph, px, glY, px + pw, glY + ph, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    } else {
        glDisable(GL_SCISSOR_TEST);
    }
}

void AircraftSelect::flushUi(const Layout& L, int /*fbHeight*/) {
    if (m_vertices.empty()) return;
    // The preview pass leaves a scissored viewport behind; the UI covers the whole window.
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDisable(GL_SCISSOR_TEST);
    glViewport(0, 0, static_cast<int>(L.W), static_cast<int>(L.H));
    flushVertices(glm::ortho(0.0f, L.W, L.H, 0.0f, -1.0f, 1.0f));
    glEnable(GL_DEPTH_TEST);
}

// ---------------------------------------------------------------------------
// UI primitives
// ---------------------------------------------------------------------------

void AircraftSelect::addRect(float x, float y, float w, float h, const glm::vec4& color) {
    if (w <= 0.0f || h <= 0.0f) return;
    const UiVertex v0{ {x, y}, {0.0f, 0.0f}, color, 0.0f };
    const UiVertex v1{ {x + w, y}, {0.0f, 0.0f}, color, 0.0f };
    const UiVertex v2{ {x + w, y + h}, {0.0f, 0.0f}, color, 0.0f };
    const UiVertex v3{ {x, y + h}, {0.0f, 0.0f}, color, 0.0f };
    m_vertices.push_back(v0);
    m_vertices.push_back(v1);
    m_vertices.push_back(v2);
    m_vertices.push_back(v0);
    m_vertices.push_back(v2);
    m_vertices.push_back(v3);
}

void AircraftSelect::addRectGradientV(float x, float y, float w, float h,
                                      const glm::vec4& top, const glm::vec4& bottom) {
    if (w <= 0.0f || h <= 0.0f) return;
    const UiVertex v0{ {x, y}, {0.0f, 0.0f}, top, 0.0f };
    const UiVertex v1{ {x + w, y}, {0.0f, 0.0f}, top, 0.0f };
    const UiVertex v2{ {x + w, y + h}, {0.0f, 0.0f}, bottom, 0.0f };
    const UiVertex v3{ {x, y + h}, {0.0f, 0.0f}, bottom, 0.0f };
    m_vertices.push_back(v0);
    m_vertices.push_back(v1);
    m_vertices.push_back(v2);
    m_vertices.push_back(v0);
    m_vertices.push_back(v2);
    m_vertices.push_back(v3);
}

void AircraftSelect::addRectGradientH(float x, float y, float w, float h,
                                      const glm::vec4& left, const glm::vec4& right) {
    if (w <= 0.0f || h <= 0.0f) return;
    const UiVertex v0{ {x, y}, {0.0f, 0.0f}, left, 0.0f };
    const UiVertex v1{ {x + w, y}, {0.0f, 0.0f}, right, 0.0f };
    const UiVertex v2{ {x + w, y + h}, {0.0f, 0.0f}, right, 0.0f };
    const UiVertex v3{ {x, y + h}, {0.0f, 0.0f}, left, 0.0f };
    m_vertices.push_back(v0);
    m_vertices.push_back(v1);
    m_vertices.push_back(v2);
    m_vertices.push_back(v0);
    m_vertices.push_back(v2);
    m_vertices.push_back(v3);
}

void AircraftSelect::addSoftEllipse(float cx, float cy, float rx, float ry,
                                    const glm::vec4& color, int segments) {
    if (rx <= 0.0f || ry <= 0.0f || segments < 3) return;
    const UiVertex center{ {cx, cy}, {0.0f, 0.0f}, color, 0.0f };
    const glm::vec4 rim(color.r, color.g, color.b, 0.0f);
    const float step = 6.28318530718f / static_cast<float>(segments);
    for (int i = 0; i < segments; ++i) {
        const float a0 = step * static_cast<float>(i);
        const float a1 = step * static_cast<float>(i + 1);
        const UiVertex r0{ {cx + std::cos(a0) * rx, cy + std::sin(a0) * ry}, {0.0f, 0.0f}, rim, 0.0f };
        const UiVertex r1{ {cx + std::cos(a1) * rx, cy + std::sin(a1) * ry}, {0.0f, 0.0f}, rim, 0.0f };
        m_vertices.push_back(center);
        m_vertices.push_back(r0);
        m_vertices.push_back(r1);
    }
}

void AircraftSelect::addRectOutline(float x, float y, float w, float h, float t, const glm::vec4& color) {
    addRect(x, y, w, t, color);
    addRect(x, y + h - t, w, t, color);
    addRect(x, y + t, t, h - 2.0f * t, color);
    addRect(x + w - t, y + t, t, h - 2.0f * t, color);
}

float AircraftSelect::measureTextWidth(const std::string& text, float scale) const {
    float width = 0.0f;
    for (unsigned char ch : text) {
        if (ch >= kFirstChar && ch < kFirstChar + kCharCount) {
            width += m_bakedChars[static_cast<size_t>(ch - kFirstChar)].xadvance * scale;
        }
    }
    return width;
}

void AircraftSelect::addText(const std::string& text, float x, float y, float scale, const glm::vec4& color) {
    float penX = x;
    const float baselineY = y + m_fontPixelHeight * 0.78f * scale;
    const float inv = 1.0f / static_cast<float>(kAtlasSize);

    for (unsigned char ch : text) {
        if (ch < kFirstChar || ch >= kFirstChar + kCharCount) {
            continue;
        }
        const stbtt_bakedchar& bc = m_bakedChars[static_cast<size_t>(ch - kFirstChar)];
        const float x0 = penX + bc.xoff * scale;
        const float y0 = baselineY + bc.yoff * scale;
        const float x1 = x0 + static_cast<float>(bc.x1 - bc.x0) * scale;
        const float y1 = y0 + static_cast<float>(bc.y1 - bc.y0) * scale;
        const float s0 = static_cast<float>(bc.x0) * inv;
        const float t0 = static_cast<float>(bc.y0) * inv;
        const float s1 = static_cast<float>(bc.x1) * inv;
        const float t1 = static_cast<float>(bc.y1) * inv;

        const UiVertex v0{ {x0, y0}, {s0, t0}, color, 1.0f };
        const UiVertex v1{ {x1, y0}, {s1, t0}, color, 1.0f };
        const UiVertex v2{ {x1, y1}, {s1, t1}, color, 1.0f };
        const UiVertex v3{ {x0, y1}, {s0, t1}, color, 1.0f };
        m_vertices.push_back(v0);
        m_vertices.push_back(v1);
        m_vertices.push_back(v2);
        m_vertices.push_back(v0);
        m_vertices.push_back(v2);
        m_vertices.push_back(v3);

        penX += bc.xadvance * scale;
    }
}

void AircraftSelect::addTextCentered(const std::string& text, float cx, float y, float scale, const glm::vec4& color) {
    addText(text, cx - measureTextWidth(text, scale) * 0.5f, y, scale, color);
}

void AircraftSelect::addTextRight(const std::string& text, float rightX, float y, float scale, const glm::vec4& color) {
    addText(text, rightX - measureTextWidth(text, scale), y, scale, color);
}

void AircraftSelect::addTextFit(const std::string& text, float x, float y, float maxWidth,
                                float scale, const glm::vec4& color) {
    if (text.empty() || maxWidth <= 0.0f) return;
    float sc = scale;
    const float full = measureTextWidth(text, sc);
    if (full > maxWidth && full > 0.0f) {
        sc = scale * std::max(0.60f, maxWidth / full);
    }
    std::string out = text;
    if (measureTextWidth(out, sc) > maxWidth) {
        while (out.size() > 2 && measureTextWidth(out + "..", sc) > maxWidth) {
            out.pop_back();
        }
        out += "..";
    }
    addText(out, x, y, sc, color);
}

void AircraftSelect::addWrappedText(const std::string& text, float x, float y, float maxWidth,
                                    float lineHeight, float scale, const glm::vec4& color, int maxLines) {
    if (text.empty() || maxLines <= 0) return;
    std::vector<std::string> words;
    std::string word;
    for (char ch : text) {
        if (ch == ' ' || ch == '\n' || ch == '\r' || ch == '\t') {
            if (!word.empty()) { words.push_back(word); word.clear(); }
        } else {
            word.push_back(ch);
        }
    }
    if (!word.empty()) words.push_back(word);
    if (words.empty()) return;

    std::vector<std::string> lines;
    std::string line;
    bool truncated = false;
    for (size_t i = 0; i < words.size(); ++i) {
        const std::string candidate = line.empty() ? words[i] : line + " " + words[i];
        if (!line.empty() && measureTextWidth(candidate, scale) > maxWidth) {
            lines.push_back(line);
            line = words[i];
            if (static_cast<int>(lines.size()) >= maxLines) {
                truncated = true;
                break;
            }
        } else {
            line = candidate;
        }
    }
    if (!truncated) {
        if (!line.empty()) lines.push_back(line);
    } else if (!lines.empty()) {
        std::string& last = lines.back();
        while (last.size() > 3 && measureTextWidth(last + "...", scale) > maxWidth) {
            last.pop_back();
        }
        last += "...";
    }
    for (size_t i = 0; i < lines.size(); ++i) {
        addText(lines[i], x, y + static_cast<float>(i) * lineHeight, scale, color);
    }
}

// ---------------------------------------------------------------------------
// Selection screen UI
// ---------------------------------------------------------------------------

void AircraftSelect::renderUi(const Layout& L, int /*fbWidth*/, int /*fbHeight*/, const AircraftEntry& entry) {
    const float s = L.s;
    const auto& all = AircraftCatalog::entries();
    const AircraftSpec& sp = entry.spec;

    // ---------- Header ----------
    addRect(0.0f, 0.0f, L.W, L.headerH, kPanel);
    addRect(0.0f, L.headerH - 2.0f * s, L.W, 2.0f * s, kAccentDim);
    addRect(L.pad, 17.0f * s, 4.0f * s, 30.0f * s, kAccent);
    addText("FLIGHT SIMULATOR", L.pad + 14.0f * s, 13.0f * s, 0.86f * s, kText);
    addText("HAAB / ADDIS ABABA", L.pad + 14.0f * s, 38.0f * s, 0.48f * s, kDim);
    addTextCentered("AIRCRAFT SELECTION", L.W * 0.5f, 10.0f * s, 1.02f * s, kText);
    addTextCentered("CHOOSE AN AIRFRAME FOR YOUR NEXT FLIGHT", L.W * 0.5f, 38.0f * s, 0.44f * s, kDim);
    addTextRight("PRE-FLIGHT HANGAR", L.W - L.pad, 15.0f * s, 0.60f * s, kAccent);
    int readyCount = 0;
    for (const AircraftEntry& e : all) {
        if (e.modelAvailable) ++readyCount;
    }
    char readyBuf[64];
    std::snprintf(readyBuf, sizeof(readyBuf), "%d / %d AIRFRAMES READY", readyCount, static_cast<int>(all.size()));
    addTextRight(readyBuf, L.W - L.pad, 38.0f * s, 0.46f * s, kDim);

    // ---------- Left panel: aircraft list ----------
    addRect(L.leftX, L.leftY, L.leftW, L.leftH, kPanel);
    addRect(L.leftX, L.leftY, L.leftW, 2.0f * s, kAccentDim);
    addRectOutline(L.leftX, L.leftY, L.leftW, L.leftH, 1.0f * s, kLine);
    addText("AIRFRAMES", L.leftX + 14.0f * s, L.leftY + 11.0f * s, 0.56f * s, kDim);
    char countBuf[16];
    std::snprintf(countBuf, sizeof(countBuf), "%02d", static_cast<int>(all.size()));
    addTextRight(countBuf, L.leftX + L.leftW - 14.0f * s, L.leftY + 11.0f * s, 0.56f * s, kFaint);

    for (size_t i = 0; i < all.size(); ++i) {
        const float cy = L.cardTop + static_cast<float>(i) * (L.cardH + L.cardGap);
        const bool selected = (static_cast<int>(i) == m_selected);
        const bool hovered = (static_cast<int>(i) == m_hoverCard) && !selected;
        const AircraftEntry& item = all[i];
        const float cx = L.leftX + 8.0f * s;
        const float cw = L.leftW - 16.0f * s;

        if (selected) {
            addRectGradientH(cx, cy, cw, L.cardH, glm::vec4(0.085f, 0.205f, 0.270f, 0.99f),
                             glm::vec4(0.038f, 0.078f, 0.105f, 0.99f));
            addRect(cx, cy, 4.0f * s, L.cardH, kAccent);
            addRectOutline(cx, cy, cw, L.cardH, 1.0f * s, kAccentDim);
        } else {
            addRect(cx, cy, cw, L.cardH, hovered ? kPanelHover : kPanelSoft);
            addRectOutline(cx, cy, cw, L.cardH, 1.0f * s, glm::vec4(0.11f, 0.165f, 0.215f, 1.0f));
        }

        const float nameY = cy + L.cardH * 0.19f;
        const float subY = nameY + 24.0f * s;
        char idx[8];
        std::snprintf(idx, sizeof(idx), "%02d", static_cast<int>(i) + 1);
        addText(idx, cx + 14.0f * s, nameY + 2.0f * s, 0.54f * s, selected ? kAccent : kFaint);
        addTextFit(item.spec.displayName, cx + 42.0f * s, nameY, cw - 42.0f * s - 58.0f * s, 0.70f * s,
                   item.modelAvailable ? kText : kDim);
        addTextFit(item.spec.manufacturer + " / " + item.spec.categoryLabel,
                   cx + 42.0f * s, subY, cw - 42.0f * s - 10.0f * s, 0.46f * s, kDim);

        const bool ok = item.modelAvailable;
        const char* status = ok ? "READY" : "NO MODEL";
        const glm::vec4 statusCol = ok ? kReady : kWarn;
        const float stW = measureTextWidth(status, 0.46f * s);
        addText(status, cx + cw - 10.0f * s - stW, nameY + 3.0f * s, 0.46f * s, statusCol);
        addRect(cx + cw - 10.0f * s - stW - 10.0f * s, nameY + 5.0f * s, 5.0f * s, 5.0f * s, statusCol);
    }
    addTextCentered("UP / DOWN OR W / S TO BROWSE", L.leftX + L.leftW * 0.5f, L.leftY + L.leftH - 21.0f * s,
                    0.42f * s, kFaint);

    // ---------- Right panel: aircraft information ----------
    const float rx = L.rightX;
    const float rw = L.rightW;
    addRect(rx, L.rightY, rw, L.rightH, kPanel);
    addRect(rx, L.rightY, rw, 2.0f * s, kAccentDim);
    addRectOutline(rx, L.rightY, rw, L.rightH, 1.0f * s, kLine);
    const float inset = 16.0f * s;
    const float innerX = rx + inset;
    const float innerW = rw - 2.0f * inset;
    float y = L.rightY + 14.0f * s;
    addTextFit(sp.displayName, innerX, y, innerW, 0.92f * s, kText);
    y += 27.0f * s;
    addTextFit(sp.manufacturer + "  /  " + sp.categoryLabel, innerX, y, innerW, 0.52f * s, kAccent);
    y += 21.0f * s;
    addRect(innerX, y, innerW, 1.0f * s, kLine);
    y += 9.0f * s;

    const float lineH = 15.0f * s;
    const float descScale = 0.50f * s;
    const float perfTopGap = 9.0f * s;
    const float sectH = 20.0f * s;
    const float perfCellH = 36.0f * s;
    const float sysCellH = 34.0f * s;
    const float footH = 32.0f * s;
    const float fixedBelow = perfTopGap + 1.0f * s + 8.0f * s + sectH + 5.0f * perfCellH + 8.0f * s +
                             sectH + 2.0f * s + sysCellH + 6.0f * s + footH + 6.0f * s;
    const float descSpace = std::max(lineH * 3.0f, L.rightH - (y - L.rightY) - fixedBelow);
    const int descLines = std::clamp(static_cast<int>(std::floor(descSpace / lineH)), 3, 9);
    addWrappedText(sp.description, innerX, y, innerW, lineH, descScale, kDim, descLines);
    y += static_cast<float>(descLines) * lineH + perfTopGap;

    addRect(innerX, y, innerW, 1.0f * s, kLine);
    y += 8.0f * s;
    addText("PERFORMANCE  /  SIMULATED", innerX, y, 0.50f * s, kAccent);
    y += sectH;

    const float colGap = 14.0f * s;
    const float colW = (innerW - colGap) * 0.5f;
    auto specCell = [&](int col, int row, const char* label, const std::string& value) {
        const float x = innerX + static_cast<float>(col) * (colW + colGap);
        const float cy = y + static_cast<float>(row) * perfCellH;
        addTextFit(label, x, cy, colW, 0.44f * s, kFaint);
        addTextFit(value, x, cy + 13.0f * s, colW, 0.62f * s, kText);
    };
    specCell(0, 0, "MAX SPEED", fmt("%.0f kt", sp.maxSpeedMps * 1.94384));
    specCell(1, 0, "CRUISE SPEED", fmt("%.0f kt", sp.cruiseSpeedMps * 1.94384));
    specCell(0, 1, "STALL SPEED", sp.stallSpeedMps > 0.01f ? fmt("%.0f kt", sp.stallSpeedMps * 1.94384)
                                                           : std::string("N/A"));
    specCell(1, 1, "SERVICE CEILING", fmt("%.0f ft", sp.maxAltitudeM * 3.28084));
    specCell(0, 2, "ENGINE CONFIG", engineLabel(sp));
    specCell(1, 2, "LANDING GEAR", sp.retractableGear ? "RETRACTABLE" : "FIXED");
    specCell(0, 3, "MAX TAKEOFF MASS", fmt("%.0f kg", sp.massKg));
    specCell(1, 3, "FUEL CAPACITY", fmt("%.0f kg", sp.maxFuelKg));
    specCell(0, 4, "WINGSPAN", fmt("%.1f m", sp.wingspanM));
    specCell(1, 4, "LENGTH", fmt("%.1f m", sp.lengthM));
    y += 5.0f * perfCellH + 4.0f * s;

    addRect(innerX, y, innerW, 1.0f * s, kLine);
    y += 8.0f * s;
    addText("SYSTEMS  /  SIMULATED CAPABILITY", innerX, y, 0.50f * s, kAccent);
    y += sectH + 2.0f * s;
    const float sysGap = 8.0f * s;
    const float sysW = (innerW - 3.0f * sysGap) / 4.0f;
    const char* sysNames[4] = { "AUTOPILOT", "AUTOTHROTTLE", "ILS", "GPWS" };
    const bool sysVals[4] = { sp.autopilot, sp.autothrottle, sp.ils, sp.gpws };
    for (int i = 0; i < 4; ++i) {
        const float x = innerX + static_cast<float>(i) * (sysW + sysGap);
        addRect(x, y, sysW, sysCellH - 4.0f * s, glm::vec4(0.045f, 0.062f, 0.082f, 0.95f));
        addRect(x, y, sysW, 1.0f * s, sysVals[i] ? kReady : kLine);
        addTextFit(sysNames[i], x + 6.0f * s, y + 5.0f * s, sysW - 12.0f * s, 0.40f * s, kDim);
        addText(sysVals[i] ? "YES" : "NO", x + 6.0f * s, y + 17.0f * s, 0.56f * s,
                sysVals[i] ? kReady : kWarn);
    }
    y += sysCellH + 2.0f * s;
    addWrappedText("* PERFORMANCE AND SYSTEM DATA IS SIMULATED BY THIS SIMULATOR'S FLIGHT MODEL, NOT CERTIFIED AIRCRAFT DATA.",
                   innerX, y, innerW, 11.0f * s, 0.41f * s, kFaint, 3);

    // ---------- Preview frame overlay ----------
    const float pxl = L.previewX;
    const float pyl = L.previewY;
    const float pw = L.previewW;
    const float ph = L.previewH;
    addRectOutline(pxl, pyl, pw, ph, 1.0f * s, kLine);
    const float bl = 16.0f * s;
    const float bt = 2.0f * s;
    addRect(pxl, pyl, bl, bt, kAccent);
    addRect(pxl, pyl, bt, bl, kAccent);
    addRect(pxl + pw - bl, pyl, bl, bt, kAccent);
    addRect(pxl + pw - bt, pyl, bt, bl, kAccent);
    addRect(pxl, pyl + ph - bt, bl, bt, kAccent);
    addRect(pxl, pyl + ph - bl, bt, bl, kAccent);
    addRect(pxl + pw - bl, pyl + ph - bt, bl, bt, kAccent);
    addRect(pxl + pw - bt, pyl + ph - bl, bt, bl, kAccent);

    const float ovX = pxl + 16.0f * s;
    const float ovY = pyl + 13.0f * s;
    addRect(ovX, ovY + 4.0f * s, 6.0f * s, 6.0f * s, entry.modelAvailable ? kReady : kWarn);
    addText("LIVE 3D PREVIEW", ovX + 12.0f * s, ovY, 0.48f * s, kDim);
    addTextFit(entry.spec.displayName, ovX, ovY + 18.0f * s, pw - 200.0f * s, 0.80f * s, kText);
    addTextRight(previewPresetName(m_activePreset), pxl + pw - 16.0f * s, ovY, 0.48f * s, kAccent);
    char zoomBuf[32];
    std::snprintf(zoomBuf, sizeof(zoomBuf), "ZOOM %.2fx", std::clamp(m_zoom, kMinZoom, kMaxZoom));
    addTextRight(zoomBuf, pxl + pw - 16.0f * s, ovY + 18.0f * s, 0.44f * s, kFaint);

    if (!entry.modelAvailable) {
        addTextCentered("3D MODEL NOT INSTALLED", pxl + pw * 0.5f, pyl + ph * 0.44f, 0.90f * s, kWarn);
        addTextCentered("ADD: " + entry.spec.modelPath, pxl + pw * 0.5f, pyl + ph * 0.44f + 30.0f * s,
                        0.55f * s, kDim);
        addTextCentered("THE AIRCRAFT BECOMES AVAILABLE WHEN THE FILE EXISTS", pxl + pw * 0.5f,
                        pyl + ph * 0.44f + 54.0f * s, 0.42f * s, kDim);
    }

    std::vector<ToolButton> tools;
    buildPreviewToolbar(L, tools);
    const float toolScale = 0.46f * s;
    for (size_t i = 0; i < tools.size(); ++i) {
        const ToolButton& b = tools[i];
        const bool active = (b.preset == m_activePreset);
        const bool hovered = (static_cast<int>(i) == m_hoverTool);
        const glm::vec4 bg = active ? glm::vec4(0.10f, 0.34f, 0.44f, 0.98f)
                                    : (hovered ? glm::vec4(0.10f, 0.15f, 0.20f, 0.96f)
                                               : glm::vec4(0.045f, 0.062f, 0.082f, 0.92f));
        addRect(b.x, b.y, b.w, b.h, bg);
        addRectOutline(b.x, b.y, b.w, b.h, 1.0f * s, active ? kAccent : kLine);
        addTextCentered(b.label, b.x + b.w * 0.5f, b.y + b.h * 0.5f - 7.5f * s,
                        toolScale, active ? glm::vec4(1.0f) : kText);
    }
    if (!tools.empty()) {
        addTextCentered("DRAG TO ROTATE   -   MOUSE WHEEL TO ZOOM   -   KEYS 1-6 VIEWS   -   R / 5 RESET VIEW",
                        pxl + pw * 0.5f, tools[0].y - 17.0f * s, 0.42f * s,
                        glm::vec4(kDim.r, kDim.g, kDim.b, 0.95f));
    }

    // ---------- START POSITION ----------
    const float modeY = L.startY - 38.0f * s;
    const char* modeTitle = (m_startMode == 2) ? "AIRBORNE" : ((m_startMode == 1) ? "RUNWAY" : "PARKED");
    addTextCentered("START POSITION  /  " + std::string(modeTitle),
                    L.W * 0.5f, modeY - 19.0f * s, 0.48f * s, kDim);
    const float modeGap = 8.0f * s;
    const float modeW = std::min(190.0f * s, (L.W - 40.0f * s - 2.0f * modeGap) / 3.0f);
    const float modeH = 32.0f * s;
    const float modeX = (L.W - (3.0f * modeW + 2.0f * modeGap)) * 0.5f;
    const int modeValues[3] = { 0, 1, 2 };
    const char* modeNames[3] = { "PARKED", "RUNWAY", "AIRBORNE" };
    const char* modeInfo[3] = { "HAAB APRON / COLD", "HAAB RWY 07R / READY", "ALT / SPEED SET" };
    for (int i = 0; i < 3; ++i) {
        const float x = modeX + static_cast<float>(i) * (modeW + modeGap);
        const bool active = m_startMode == modeValues[i];
        addRect(x, modeY, modeW, modeH,
                active ? glm::vec4(0.075f, 0.29f, 0.37f, 0.98f) : glm::vec4(0.035f, 0.055f, 0.075f, 0.96f));
        addRectOutline(x, modeY, modeW, modeH, active ? 1.6f * s : 1.0f * s, active ? kAccent : kLine);
        addTextCentered(modeNames[i], x + modeW * 0.5f, modeY + 3.0f * s, 0.55f * s, active ? kText : kDim);
        addTextCentered(modeInfo[i], x + modeW * 0.5f, modeY + 18.0f * s, 0.34f * s, active ? kAccent : kFaint);
    }
    if (m_startMode == 2) {
        char airborneBuf[96];
        std::snprintf(airborneBuf, sizeof(airborneBuf), "HAAB  /  %04.0f MSL  /  %03.0f KT  -  PGUP/PGDN ALT, KP7/KP9 SPEED",
                      m_airborneAltitudeM, m_airborneSpeedKts);
        addTextCentered(airborneBuf, L.W * 0.5f, modeY - 36.0f * s, 0.40f * s, kAccent);
    }

    // ---------- START FLIGHT ----------
    const bool canStart = entry.modelAvailable;
    if (canStart) {
        const glm::vec4 top = m_hoverStart ? glm::vec4(0.19f, 0.72f, 0.88f, 1.0f) : glm::vec4(0.13f, 0.62f, 0.78f, 1.0f);
        const glm::vec4 bot = m_hoverStart ? glm::vec4(0.10f, 0.50f, 0.66f, 1.0f) : glm::vec4(0.075f, 0.42f, 0.56f, 1.0f);
        addRectGradientV(L.startX, L.startY, L.startW, L.startH, top, bot);
        addRect(L.startX, L.startY, L.startW, 2.0f * s, kAccent);
        addRectOutline(L.startX, L.startY, L.startW, L.startH, 1.5f * s, kAccent);
        addTextCentered("START FLIGHT", L.startX + L.startW * 0.5f, L.startY + L.startH * 0.5f - 9.5f * s,
                        0.86f * s, glm::vec4(1.0f));
    } else {
        addRect(L.startX, L.startY, L.startW, L.startH, glm::vec4(0.10f, 0.125f, 0.15f, 1.0f));
        addRectOutline(L.startX, L.startY, L.startW, L.startH, 1.5f * s, kLine);
        addTextCentered("MODEL NOT AVAILABLE", L.startX + L.startW * 0.5f, L.startY + L.startH * 0.5f - 8.0f * s,
                        0.72f * s, kDim);
    }
    const std::string footer = canStart
        ? "ENTER / CLICK START   -   ESC KEEPS THE SAVED AIRCRAFT   -   SELECTION IS SAVED"
        : "THIS AIRFRAME HAS NO MODEL FILE YET - CHOOSE ANOTHER AIRCRAFT";
    addTextCentered(footer, L.W * 0.5f, L.startY + L.startH + 8.0f * s, 0.44f * s, canStart ? kDim : kWarn);
}

// ---------------------------------------------------------------------------
// One-frame render (screenshots)
// ---------------------------------------------------------------------------

void AircraftSelect::renderFrame(GLFWwindow* window,
                                 Aircraft& aircraft,
                                 const Shader& aircraftShader,
                                 const std::string& aircraftId,
                                 float timeSeconds) {
    int fbWidth = 0, fbHeight = 0;
    glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
    if (fbWidth <= 0 || fbHeight <= 0) {
        return;
    }
    m_active = true;
    m_time = timeSeconds;
    m_selfTest = false;
    m_selected = std::max(0, AircraftCatalog::indexOf(aircraftId));
    m_previewLoadedIndex = -1;
    m_yaw = m_yawTarget = kViewPresets[0].yaw;
    m_pitch = m_pitchTarget = kViewPresets[0].pitch;
    m_zoom = m_zoomTarget = 1.0f;
    m_activePreset = 0;
    m_hoverCard = -1;
    m_hoverTool = -1;
    m_hoverStart = false;
    applyPreview(aircraft, m_selected);
    if (m_shotPreset >= 0 && m_shotPreset < 6) {
        m_activePreset = m_shotPreset;
        m_yaw = m_yawTarget = kViewPresets[m_shotPreset].yaw;
        m_pitch = m_pitchTarget = kViewPresets[m_shotPreset].pitch;
    }
    if (m_shotZoom > 0.0f) {
        m_zoom = m_zoomTarget = std::clamp(m_shotZoom, kMinZoom, kMaxZoom);
    }

    const Layout L = computeLayout(fbWidth, fbHeight);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDisable(GL_SCISSOR_TEST);
    glViewport(0, 0, fbWidth, fbHeight);
    glClearColor(0.020f, 0.026f, 0.034f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    renderPreview(aircraft, aircraftShader, L, fbWidth, fbHeight);
    m_vertices.clear();
    renderUi(L, fbWidth, fbHeight, AircraftCatalog::entries()[static_cast<size_t>(m_selected)]);
    flushUi(L, fbHeight);
    glFinish();
    m_active = false;
}

// ---------------------------------------------------------------------------
// Automated self test for the menu loop (--menu-selftest)
// ---------------------------------------------------------------------------

void AircraftSelect::runSelfTestStep(Aircraft& aircraft, float /*dt*/, double /*now*/, bool& started) {
    if (m_time < m_selfTestTimer) return;
    auto nextPhase = [&](double seconds, int phase) {
        m_selfTestTimer = m_time + seconds;
        m_selfTestPhase = phase;
    };
    auto check = [&](bool ok, const char* what) {
        if (!ok) m_selfTestPassed = false;
        std::cout << "[MenuSelfTest] " << (ok ? "pass: " : "FAIL: ") << what << "\n";
    };
    const auto& all = AircraftCatalog::entries();
    const int n = static_cast<int>(all.size());

    switch (m_selfTestPhase) {
    case 0: {
        int avail = 0;
        for (const AircraftEntry& e : all) {
            if (e.modelAvailable) ++avail;
        }
        check(n == 5 && avail == 5, "selection screen lists five airframes and all five models load");
        check(aircraft.hasModel() && aircraft.getSpec().id == all[static_cast<size_t>(m_selected)].spec.id,
              "initial preview aircraft is loaded in the hangar");
        const glm::vec3 bmin = aircraft.getLocalBoundsMin();
        const glm::vec3 bmax = aircraft.getLocalBoundsMax();
        check(bmax.x > bmin.x && bmax.y > bmin.y && bmax.z > bmin.z,
              "preview camera bounds come from the real mesh");
        // Simulated mouse drag: rotate the preview.
        m_testYawBefore = m_yaw;
        m_testPitchBefore = m_pitch;
        m_testYawTargetBefore = m_yawTarget;
        handlePreviewDrag(140.0f, -36.0f, 0.016f);
        m_dragging = false;
        m_yawVel = 0.0f; // isolate the drag rotation from release inertia for the check
        nextPhase(0.45, 1);
        break;
    }
    case 1: {
        check(std::abs((m_yawTarget - m_testYawTargetBefore) - 140.0f * kDragYaw) < 1e-3f,
              "mouse drag rotates the preview (yaw target changed)");
        check(m_pitchTarget < m_testPitchBefore + 1e-4f, "mouse drag tilts the preview (pitch target changed)");
        check(std::abs(m_yaw - m_testYawBefore) > 0.02f && std::abs(m_yaw - m_yawTarget) < std::abs(m_testYawBefore - m_yawTarget),
              "camera eases smoothly toward the drag target");
        check(m_previewFbo != 0 && m_previewW > 0 && m_previewH > 0, "multisampled preview target is active");

        // Pitch clamp: dragging far up or down must stay inside the orbit limits.
        handlePreviewDrag(0.0f, 40000.0f, 0.016f);
        m_dragging = false;
        const bool pitchHighOk = std::abs(m_pitchTarget - kMaxPitch) < 1e-4f;
        handlePreviewDrag(0.0f, -80000.0f, 0.016f);
        m_dragging = false;
        const bool pitchLowOk = std::abs(m_pitchTarget + kMaxPitch) < 1e-4f;
        check(pitchHighOk && pitchLowOk, "pitch orbit is clamped above and below (no clipping)");

        // Mouse wheel zoom: smooth target change and zoom limits.
        resetPreviewCamera();
        m_testZoomTargetBefore = m_zoomTarget;
        adjustPreviewZoom(3.0f);
        check(m_zoomTarget > m_testZoomTargetBefore + 0.05f, "mouse wheel zooms the preview");
        adjustPreviewZoom(80.0f);
        const bool maxOk = std::abs(m_zoomTarget - kMaxZoom) < 1e-4f;
        adjustPreviewZoom(-160.0f);
        const bool minOk = std::abs(m_zoomTarget - kMinZoom) < 1e-4f;
        check(maxOk && minOk, "zoom limits clamp near and far");
        resetPreviewCamera();
        nextPhase(0.55, 2);
        break;
    }
    case 2: {
        check(std::abs(wrapAnglePi(m_yawTarget - kViewPresets[0].yaw)) < 1e-4f &&
              std::abs(m_pitchTarget - kViewPresets[0].pitch) < 1e-4f, "camera reset returns to the default three-quarter angle");
        check(std::abs(m_zoomTarget - 1.0f) < 1e-4f, "camera reset returns to the fitted zoom");
        check(std::abs(wrapAnglePi(m_yaw - m_yawTarget)) < 0.06f &&
              std::abs(m_pitch - m_pitchTarget) < 0.03f &&
              std::abs(m_zoom - m_zoomTarget) < 0.03f, "smoothed camera settles on the default view");

        // Every inspection preset must aim the camera where its name says.
        bool presetsOk = true;
        for (int p = 0; p < 6; ++p) {
            applyPreset(p);
            presetsOk = presetsOk &&
                        std::abs(wrapAnglePi(m_yawTarget - kViewPresets[p].yaw)) < 1e-3f &&
                        std::abs(m_pitchTarget - kViewPresets[p].pitch) < 1e-4f &&
                        std::abs(m_zoomTarget - 1.0f) < 1e-4f;
        }
        check(presetsOk, "six camera presets (3/4, front, side, rear, top, underside) set their angles");
        check(kViewPresets[4].pitch > 1.0f && kViewPresets[5].pitch < -1.0f, "top and underside presets inspect both sides");
        resetPreviewCamera();

        // Switch through every catalog airframe and check framing resets each time.
        const std::string startId = aircraft.getSpec().id;
        int verified = 0;
        for (int i = 1; i <= n; ++i) {
            stepSelection(aircraft, 1);
            const AircraftEntry& e = all[static_cast<size_t>(m_selected)];
            const glm::vec3 bmin = aircraft.getLocalBoundsMin();
            const glm::vec3 bmax = aircraft.getLocalBoundsMax();
            const bool placed = aircraft.hasModel() && aircraft.getTriangleCount() > 0 &&
                                aircraft.getSpec().id == e.spec.id &&
                                bmax.x > bmin.x && bmax.z > bmin.z;
            const bool framing = m_activePreset == 0 &&
                                 std::abs(m_yawTarget - kViewPresets[0].yaw) < 1e-4f &&
                                 std::abs(m_pitchTarget - kViewPresets[0].pitch) < 1e-4f &&
                                 std::abs(m_zoomTarget - 1.0f) < 1e-4f &&
                                 std::abs(m_yaw - m_yawTarget) < 1e-4f;
            if (placed && framing) ++verified;
            std::cout << "[MenuSelfTest] switched to " << e.spec.id << " (" << e.spec.displayName
                      << "): model=" << (aircraft.hasModel() ? "loaded" : "missing")
                      << " tris=" << aircraft.getTriangleCount()
                      << " framing=" << (framing ? "reset" : "BAD") << "\n";
        }
        m_testVisited = verified;
        check(verified == n, "all five aircraft switch cleanly and each opens with the same framing");
        check(aircraft.getSpec().id == startId, "browsing wraps around the full aircraft list");

        // Move to the requested aircraft (or the next one) and press START FLIGHT.
        int targetIndex = m_selfTestTargetId.empty() ? m_selected : AircraftCatalog::indexOf(m_selfTestTargetId);
        if (targetIndex < 0) targetIndex = m_selected;
        selectAircraft(aircraft, targetIndex);
        check(aircraft.getSpec().id == all[static_cast<size_t>(m_selected)].spec.id && aircraft.hasModel(),
              "requested aircraft selected before start");
        nextPhase(0.35, 3);
        break;
    }
    case 3: {
        const AircraftEntry& e = all[static_cast<size_t>(m_selected)];
        if (e.modelAvailable) {
            started = true; // same condition as the START FLIGHT button and Enter key
        }
        std::cout << "[MenuSelfTest] START FLIGHT pressed for " << e.spec.id << "\n";
        nextPhase(0.1, 4);
        break;
    }
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Modal hangar loop
// ---------------------------------------------------------------------------

std::string AircraftSelect::run(GLFWwindow* window,
                                Aircraft& aircraft,
                                const Shader& aircraftShader,
                                const std::string& initialId,
                                float startTimeSeconds,
                                int initialStartMode,
                                float airborneAltitudeM,
                                float airborneSpeedKts) {
    m_active = true;
    m_selected = std::max(0, AircraftCatalog::indexOf(initialId));
    m_startMode = (initialStartMode == 2) ? 2 : ((initialStartMode == 1) ? 1 : 0);
    m_airborneAltitudeM = std::clamp(airborneAltitudeM, 500.0f, 12000.0f);
    m_airborneSpeedKts = std::clamp(airborneSpeedKts, 80.0f, 600.0f);
    m_previewLoadedIndex = -1;
    m_selfTestPhase = 0;
    m_selfTestPassed = true;
    m_testVisited = 0;
    m_selfTestSummary.clear();
    applyPreview(aircraft, m_selected);

    double lastTime = glfwGetTime();
    double lastMouseX = 0.0;
    double lastMouseY = 0.0;
    glfwGetCursorPos(window, &lastMouseX, &lastMouseY);

    bool prevMouseDown = false;
    bool dragging = false;
    bool keyUp = false, keyW = false, keyDown = false, keyS = false;
    bool keyEnter = false, keyKpEnter = false, keySpace = false, keyEsc = false;
    bool keyR = false, keyHome = false, keyKp5 = false;
    bool keyPreset[6] = { false, false, false, false, false, false };
    std::string resultId;
    bool started = false;

    m_time = startTimeSeconds;
    m_yaw = m_yawTarget = kViewPresets[0].yaw;
    m_pitch = m_pitchTarget = kViewPresets[0].pitch;
    m_zoom = m_zoomTarget = 1.0f;
    m_yawVel = 0.0f;
    m_activePreset = 0;
    m_lastInteract = m_time;
    m_dragging = false;
    m_hoverCard = -1;
    m_hoverTool = -1;
    m_hoverStart = false;
    m_selfTestTimer = m_time;
    dragging = false;

    while (!glfwWindowShouldClose(window) && !started) {
        glfwPollEvents();

        int fbWidth = 0, fbHeight = 0;
        glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
        if (fbWidth <= 0 || fbHeight <= 0) {
            continue;
        }

        const double now = glfwGetTime();
        const float dt = static_cast<float>(std::clamp(now - lastTime, 0.0, 0.1));
        lastTime = now;
        m_time += dt;

        const Layout L = computeLayout(fbWidth, fbHeight);

        double mouseX = 0.0, mouseY = 0.0;
        glfwGetCursorPos(window, &mouseX, &mouseY);
        // GLFW reports the cursor in window coordinates (which shrink as the DPI
        // scale grows); convert once into framebuffer pixels, the same space the
        // layout and hit tests use.
        int winW = 1, winH = 1;
        glfwGetWindowSize(window, &winW, &winH);
        const float sx = static_cast<float>(fbWidth) / static_cast<float>(std::max(1, winW));
        const float sy = static_cast<float>(fbHeight) / static_cast<float>(std::max(1, winH));
        const float px = static_cast<float>(mouseX) * sx;
        const float py = static_cast<float>(mouseY) * sy;
        const float dmx = static_cast<float>(mouseX - lastMouseX) * sx;
        const float dmy = static_cast<float>(mouseY - lastMouseY) * sy;
        lastMouseX = mouseX;
        lastMouseY = mouseY;
        m_mouseX = px;
        m_mouseY = py;

        if (m_selfTest) {
            runSelfTestStep(aircraft, dt, now, started);
        } else {
            // Keyboard browse / rotate / zoom / presets / start
            auto pressed = [&](int key, bool& latch) {
                const bool down = glfwGetKey(window, key) == GLFW_PRESS;
                const bool hit = down && !latch;
                latch = down;
                return hit;
            };
            const bool browsePrev = pressed(GLFW_KEY_UP, keyUp) || pressed(GLFW_KEY_W, keyW);
            const bool browseNext = pressed(GLFW_KEY_DOWN, keyDown) || pressed(GLFW_KEY_S, keyS);
            if (browsePrev || browseNext) {
                stepSelection(aircraft, browseNext ? 1 : -1);
            }

            // Arrow keys / A-D orbit the camera around the aircraft.
            const bool leftDown = glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS;
            const bool rightDown = glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS;
            if (leftDown != rightDown) {
                m_yawTarget += (rightDown ? 1.0f : -1.0f) * 1.5f * dt;
                m_activePreset = -1;
                m_lastInteract = m_time;
            }
            // Keypad: [4]/[6] orbit, [8]/[2] tilt, [-] [+] zoom.
            const bool kp4 = glfwGetKey(window, GLFW_KEY_KP_4) == GLFW_PRESS;
            const bool kp6 = glfwGetKey(window, GLFW_KEY_KP_6) == GLFW_PRESS;
            const bool kp8 = glfwGetKey(window, GLFW_KEY_KP_8) == GLFW_PRESS;
            const bool kp2 = glfwGetKey(window, GLFW_KEY_KP_2) == GLFW_PRESS;
            if (kp4 != kp6) {
                m_yawTarget += (kp6 ? 1.0f : -1.0f) * 1.5f * dt;
                m_activePreset = -1;
                m_lastInteract = m_time;
            }
            if (kp8 != kp2) {
                m_pitchTarget = std::clamp(m_pitchTarget + (kp8 ? 1.0f : -1.0f) * 1.0f * dt, -kMaxPitch, kMaxPitch);
                m_activePreset = -1;
                m_lastInteract = m_time;
            }
            const bool zoomIn = glfwGetKey(window, GLFW_KEY_EQUAL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_KP_ADD) == GLFW_PRESS;
            const bool zoomOut = glfwGetKey(window, GLFW_KEY_MINUS) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_KP_SUBTRACT) == GLFW_PRESS;
            if (zoomIn) adjustPreviewZoom(5.0f * dt);
            if (zoomOut) adjustPreviewZoom(-5.0f * dt);

            if (m_startMode == 2) {
                if (glfwGetKey(window, GLFW_KEY_PAGE_UP) == GLFW_PRESS) m_airborneAltitudeM = std::min(12000.0f, m_airborneAltitudeM + 700.0f * dt);
                if (glfwGetKey(window, GLFW_KEY_PAGE_DOWN) == GLFW_PRESS) m_airborneAltitudeM = std::max(500.0f, m_airborneAltitudeM - 700.0f * dt);
                if (glfwGetKey(window, GLFW_KEY_KP_9) == GLFW_PRESS) m_airborneSpeedKts = std::min(600.0f, m_airborneSpeedKts + 45.0f * dt);
                if (glfwGetKey(window, GLFW_KEY_KP_7) == GLFW_PRESS) m_airborneSpeedKts = std::max(80.0f, m_airborneSpeedKts - 45.0f * dt);
            }

            // Reset camera: R, Home or keypad 5.
            if (pressed(GLFW_KEY_R, keyR) || pressed(GLFW_KEY_HOME, keyHome) || pressed(GLFW_KEY_KP_5, keyKp5)) {
                resetPreviewCamera();
            }
            // View presets: number keys 1..6.
            for (int i = 0; i < 6; ++i) {
                if (pressed(GLFW_KEY_1 + i, keyPreset[i])) {
                    applyPreset(i);
                }
            }

            // ESC leaves the hangar with the airframe that is already saved. It never
            // closes the simulator and never starts a flight with a missing model.
            if (pressed(GLFW_KEY_ESCAPE, keyEsc)) {
                const int savedIndex = AircraftCatalog::indexOf(initialId);
                const auto& entriesNow = AircraftCatalog::entries();
                const bool savedOk = savedIndex >= 0 && entriesNow[static_cast<size_t>(savedIndex)].modelAvailable;
                resultId = savedOk ? initialId : entriesNow[static_cast<size_t>(m_selected)].spec.id;
                break;
            }

            const bool startKey = pressed(GLFW_KEY_ENTER, keyEnter) ||
                                  pressed(GLFW_KEY_KP_ENTER, keyKpEnter) ||
                                  pressed(GLFW_KEY_SPACE, keySpace);
            if (startKey) {
                const auto& entriesNow = AircraftCatalog::entries();
                if (entriesNow[static_cast<size_t>(m_selected)].modelAvailable) {
                    started = true;
                }
            }

            // Mouse press: cards, start mode, camera toolbar, start button, or preview drag.
            const bool mouseDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
            if (mouseDown && !prevMouseDown) {
                const auto& catalog = AircraftCatalog::entries();
                bool handled = false;
                for (size_t i = 0; i < catalog.size(); ++i) {
                    const float cy = L.cardTop + static_cast<float>(i) * (L.cardH + L.cardGap);
                    if (pointIn(px, py, L.leftX + 8.0f * L.s, cy, L.leftW - 16.0f * L.s, L.cardH)) {
                        if (m_selected != static_cast<int>(i)) {
                            selectAircraft(aircraft, static_cast<int>(i));
                        }
                        handled = true;
                        break;
                    }
                }
                if (!handled) {
                    const float modeY = L.startY - 38.0f * L.s;
                    const float modeGap = 8.0f * L.s;
                    const float modeW = std::min(190.0f * L.s, (L.W - 40.0f * L.s - 2.0f * modeGap) / 3.0f);
                    const float modeX = (L.W - (3.0f * modeW + 2.0f * modeGap)) * 0.5f;
                    const int modeValues[3] = { 0, 1, 2 };
                    for (int i = 0; i < 3; ++i) {
                        const float x = modeX + static_cast<float>(i) * (modeW + modeGap);
                        if (pointIn(px, py, x, modeY, modeW, 32.0f * L.s)) {
                            m_startMode = modeValues[i];
                            handled = true;
                            break;
                        }
                    }
                }
                if (!handled) {
                    std::vector<ToolButton> tools;
                    buildPreviewToolbar(L, tools);
                    for (const ToolButton& b : tools) {
                        if (pointIn(px, py, b.x, b.y, b.w, b.h)) {
                            if (b.preset == kToolReset) {
                                resetPreviewCamera();
                            } else {
                                applyPreset(b.preset);
                            }
                            handled = true;
                            break;
                        }
                    }
                }
                if (!handled && pointIn(px, py, L.startX, L.startY, L.startW, L.startH)) {
                    const auto& catalogNow = AircraftCatalog::entries();
                    if (catalogNow[static_cast<size_t>(m_selected)].modelAvailable) {
                        started = true;
                    }
                    handled = true;
                }
                if (!handled && pointIn(px, py, L.previewX, L.previewY, L.previewW, L.previewH)) {
                    dragging = true;
                    m_dragging = true;
                    m_yawVel = 0.0f;
                    m_lastInteract = m_time;
                }
            }
            if (!mouseDown) {
                dragging = false;
                m_dragging = false;
            }
            if (mouseDown && dragging) {
                if (dmx != 0.0f || dmy != 0.0f) {
                    handlePreviewDrag(dmx, dmy, dt);
                } else {
                    m_yawVel *= std::exp(-12.0f * dt);
                }
            }
            prevMouseDown = mouseDown;
            updateHover(L, px, py);
        }

        updatePreviewCamera(dt, now);

        // Draw
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, fbWidth, fbHeight);
        glClearColor(0.020f, 0.026f, 0.034f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        renderPreview(aircraft, aircraftShader, L, fbWidth, fbHeight);
        m_vertices.clear();
        renderUi(L, fbWidth, fbHeight, AircraftCatalog::entries()[static_cast<size_t>(m_selected)]);
        flushUi(L, fbHeight);

        glfwSwapBuffers(window);
        if (started) {
            const auto& catalogNow = AircraftCatalog::entries();
            if (catalogNow[static_cast<size_t>(m_selected)].modelAvailable) {
                resultId = catalogNow[static_cast<size_t>(m_selected)].spec.id;
            } else {
                started = false;
            }
        }
    }

    m_active = false;
    if (resultId.empty()) {
        const auto& all = AircraftCatalog::entries();
        resultId = all[static_cast<size_t>(m_selected)].spec.id;
    }
    if (m_selfTest) {
        std::cout << "[MenuSelfTest] " << (m_selfTestPassed ? "PASS" : "FAIL")
                  << " - rotation, zoom, reset, presets, switching, framing and START FLIGHT ("
                  << m_testVisited << "/" << AircraftCatalog::entries().size()
                  << " aircraft visited); result=" << resultId << "\n";
    }
    return resultId;
}
