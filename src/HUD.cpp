#include "HUD.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>

#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>

HUD::~HUD() {
    if (m_fontTex != 0) glDeleteTextures(1, &m_fontTex);
    glDeleteBuffers(2, m_vbo);
    glDeleteVertexArrays(2, m_vao);
}

bool HUD::initialize(const std::string& fontPath) {
    if (!m_hudShader.loadFromFiles("shaders/hud.vert", "shaders/hud.frag")) {
        std::cerr << "[HUD Error] Failed to load HUD shaders.\n";
        return false;
    }

    if (!loadFontAtlas(fontPath)) {
        std::cerr << "[HUD Error] Failed to initialize HUD font atlas.\n";
        return false;
    }

    glGenVertexArrays(2, m_vao);
    glGenBuffers(2, m_vbo);

    const size_t initCap = 6144 * sizeof(HudVertex);
    m_vertices.reserve(6144);

    for (int b = 0; b < 2; ++b) {
        m_vboCapacityBytes[b] = initCap;
        glBindVertexArray(m_vao[b]);
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(initCap), nullptr, GL_STREAM_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                              reinterpret_cast<void*>(offsetof(HudVertex, pos)));

        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                              reinterpret_cast<void*>(offsetof(HudVertex, uv)));

        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                              reinterpret_cast<void*>(offsetof(HudVertex, color)));

        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                              reinterpret_cast<void*>(offsetof(HudVertex, useTexture)));
    }

    glBindVertexArray(0);
    return true;
}

bool HUD::loadFontAtlas(const std::string& fontPath) {
    std::string resolved = AssetPath::resolve(fontPath);
    if (!std::filesystem::exists(resolved)) {
        const std::string winFallback = "C:/Windows/Fonts/consola.ttf";
        if (std::filesystem::exists(winFallback)) {
            resolved = winFallback;
        }
    }

    std::ifstream file(resolved, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        std::cerr << "[HUD Error] Unable to open font file: " << resolved << "\n";
        return false;
    }

    const std::streamsize size = file.tellg();
    if (size <= 0) {
        std::cerr << "[HUD Error] Empty or unreadable font file: " << resolved << "\n";
        return false;
    }
    file.seekg(0, std::ios::beg);
    std::vector<unsigned char> ttfBuffer(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(ttfBuffer.data()), size)) {
        return false;
    }

    std::vector<unsigned char> alphaBitmap(static_cast<size_t>(kAtlasSize) * kAtlasSize);
    m_fontPixelHeight = 22.0f;
    const int bakeRes = stbtt_BakeFontBitmap(
        ttfBuffer.data(),
        0,
        m_fontPixelHeight,
        alphaBitmap.data(),
        kAtlasSize,
        kAtlasSize,
        kFirstChar,
        kCharCount,
        m_bakedChars.data()
    );
    if (bakeRes <= 0) {
        std::cerr << "[HUD Error] stbtt_BakeFontBitmap failed.\n";
        return false;
    }

    glGenTextures(1, &m_fontTex);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, kAtlasSize, kAtlasSize, 0, GL_RED, GL_UNSIGNED_BYTE, alphaBitmap.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    return true;
}

void HUD::addRect(float x, float y, float w, float h, const glm::vec4& color) {
    const HudVertex v0{ {x,     y    }, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v1{ {x + w, y    }, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v2{ {x + w, y + h}, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v3{ {x,     y + h}, {0.0f, 0.0f}, color, 0.0f };
    m_vertices.push_back(v0);
    m_vertices.push_back(v1);
    m_vertices.push_back(v2);
    m_vertices.push_back(v0);
    m_vertices.push_back(v2);
    m_vertices.push_back(v3);
}

void HUD::addRectOutline(float x, float y, float w, float h, float t, const glm::vec4& color) {
    addRect(x, y, w, t, color);
    addRect(x, y + h - t, w, t, color);
    addRect(x, y + t, t, h - 2.0f * t, color);
    addRect(x + w - t, y + t, t, h - 2.0f * t, color);
}

void HUD::addLine(float x0, float y0, float x1, float y1, float thickness, const glm::vec4& color) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;

    const float nx = (-dy / len) * (thickness * 0.5f);
    const float ny = ( dx / len) * (thickness * 0.5f);

    const HudVertex v0{ {x0 + nx, y0 + ny}, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v1{ {x1 + nx, y1 + ny}, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v2{ {x1 - nx, y1 - ny}, {0.0f, 0.0f}, color, 0.0f };
    const HudVertex v3{ {x0 - nx, y0 - ny}, {0.0f, 0.0f}, color, 0.0f };

    m_vertices.push_back(v0);
    m_vertices.push_back(v1);
    m_vertices.push_back(v2);
    m_vertices.push_back(v0);
    m_vertices.push_back(v2);
    m_vertices.push_back(v3);
}

float HUD::measureTextWidth(const std::string& text, float scale) const {
    float x = 0.0f;
    for (unsigned char ch : text) {
        if (ch >= kFirstChar && ch < kFirstChar + kCharCount) {
            x += m_bakedChars[static_cast<size_t>(ch - kFirstChar)].xadvance * scale;
        }
    }
    return x;
}

void HUD::addText(const std::string& text, float x, float y, float scale, const glm::vec4& color) {
    float penX = x;
    const float baselineY = y + m_fontPixelHeight * 0.78f * scale;

    for (unsigned char ch : text) {
        if (ch < kFirstChar || ch >= kFirstChar + kCharCount) {
            continue;
        }
        const stbtt_bakedchar& bc = m_bakedChars[static_cast<size_t>(ch - kFirstChar)];
        const float x0 = penX + bc.xoff * scale;
        const float y0 = baselineY + bc.yoff * scale;
        const float x1 = x0 + static_cast<float>(bc.x1 - bc.x0) * scale;
        const float y1 = y0 + static_cast<float>(bc.y1 - bc.y0) * scale;

        const float inv = 1.0f / static_cast<float>(kAtlasSize);
        const float s0 = static_cast<float>(bc.x0) * inv;
        const float t0 = static_cast<float>(bc.y0) * inv;
        const float s1 = static_cast<float>(bc.x1) * inv;
        const float t1 = static_cast<float>(bc.y1) * inv;

        const HudVertex v0{ {x0, y0}, {s0, t0}, color, 1.0f };
        const HudVertex v1{ {x1, y0}, {s1, t0}, color, 1.0f };
        const HudVertex v2{ {x1, y1}, {s1, t1}, color, 1.0f };
        const HudVertex v3{ {x0, y1}, {s0, t1}, color, 1.0f };

        m_vertices.push_back(v0);
        m_vertices.push_back(v1);
        m_vertices.push_back(v2);
        m_vertices.push_back(v0);
        m_vertices.push_back(v2);
        m_vertices.push_back(v3);

        penX += bc.xadvance * scale;
    }
}

void HUD::addTextCentered(const std::string& text, float cx, float y, float scale, const glm::vec4& color) {
    const float w = measureTextWidth(text, scale);
    addText(text, cx - w * 0.5f, y, scale, color);
}

void HUD::getWeatherBarLayout(int screenWidth, int screenHeight,
                              float& outStartX, float& outY, float& outBtnW, float& outBtnH, float& outGap) {
    const float W = static_cast<float>(screenWidth);
    const float H = static_cast<float>(screenHeight);
    const float scale = std::min(1.0f, std::max(0.55f, (W - 40.0f) / 760.0f));
    outBtnW = 94.0f * scale;
    outBtnH = 26.0f;
    outGap  = 6.0f * scale;
    const float totalW = 7.0f * outBtnW + 6.0f * outGap;
    outStartX = (W - totalW) * 0.5f;
    outY = H - 68.0f;
}

int HUD::hitTestWeatherSelector(double mouseX, double mouseY, int screenWidth, int screenHeight) const {
    float startX = 0.0f, barY = 0.0f, btnW = 0.0f, btnH = 0.0f, gap = 0.0f;
    getWeatherBarLayout(screenWidth, screenHeight, startX, barY, btnW, btnH, gap);

    const float mx = static_cast<float>(mouseX);
    const float my = static_cast<float>(mouseY);
    if (my < barY || my > barY + btnH) return -1;

    for (int i = 0; i < 7; ++i) {
        const float bx = startX + static_cast<float>(i) * (btnW + gap);
        if (mx >= bx && mx <= bx + btnW) {
            return i;
        }
    }
    return -1;
}

void HUD::getSettingsButtonLayout(int screenWidth, int /*screenHeight*/,
                                  float& outX, float& outY, float& outW, float& outH) {
    const float W = static_cast<float>(screenWidth);
    outW = 148.0f;
    outH = 26.0f;
    outX = W - 170.0f;
    outY = 54.0f;
}

void HUD::getCrashPillLayout(int screenWidth, int /*screenHeight*/,
                             float& outX, float& outY, float& outW, float& outH) {
    const float W = static_cast<float>(screenWidth);
    outW = 148.0f;
    outH = 24.0f;
    outX = W - 170.0f;
    outY = 84.0f;
}

void HUD::getSettingsPanelLayout(int screenWidth, int screenHeight,
                                 float& outX, float& outY, float& outW, float& outH) {
    const float W = static_cast<float>(screenWidth);
    const float H = static_cast<float>(screenHeight);
    outW = std::min(560.0f, std::max(380.0f, W - 80.0f));
    outH = std::min(448.0f, std::max(368.0f, H - 140.0f));
    outX = (W - outW) * 0.5f;
    outY = (H - outH) * 0.5f - 10.0f;
}

void HUD::getCrashOverlayLayout(int screenWidth, int screenHeight,
                                float& outX, float& outY, float& outW, float& outH) {
    const float W = static_cast<float>(screenWidth);
    const float H = static_cast<float>(screenHeight);
    outW = std::min(480.0f, std::max(340.0f, W - 80.0f));
    outH = 192.0f;
    outX = (W - outW) * 0.5f;
    outY = std::min(H - outH - 96.0f, H * 0.54f);
}

HudSettingsAction HUD::hitTestGraphicsMenu(double mouseX, double mouseY, int screenWidth, int screenHeight, bool menuOpen, int settingsTab) const {
    const float mx = static_cast<float>(mouseX);
    const float my = static_cast<float>(mouseY);

    float btnX = 0.0f, btnY = 0.0f, btnW = 0.0f, btnH = 0.0f;
    getSettingsButtonLayout(screenWidth, screenHeight, btnX, btnY, btnW, btnH);
    if (mx >= btnX && mx <= btnX + btnW && my >= btnY && my <= btnY + btnH) {
        return { HudSettingsAction::Type::ToggleMenu, 0, 0 };
    }

    float cpx = 0.0f, cpy = 0.0f, cpw = 0.0f, cph = 0.0f;
    getCrashPillLayout(screenWidth, screenHeight, cpx, cpy, cpw, cph);
    if (mx >= cpx && mx <= cpx + cpw && my >= cpy && my <= cpy + cph) {
        return { HudSettingsAction::Type::ToggleCrashMode, 0, 0 };
    }

    if (!menuOpen) {
        return {};
    }

    float px = 0.0f, py = 0.0f, pw = 0.0f, ph = 0.0f;
    getSettingsPanelLayout(screenWidth, screenHeight, px, py, pw, ph);
    if (mx < px || mx > px + pw || my < py || my > py + ph) {
        return {};
    }

    // Settings Header Tabs: [GRAPHICS] | [AUDIO]
    {
        const float tabW = 92.0f;
        const float tabH = 22.0f;
        const float tabY = py + 10.0f;
        const float tab1X = px + pw - 214.0f;
        const float tab2X = px + pw - 114.0f;
        if (my >= tabY && my <= tabY + tabH) {
            if (mx >= tab1X && mx <= tab1X + tabW) {
                return { HudSettingsAction::Type::SetSettingsTab, 0, 0 };
            }
            if (mx >= tab2X && mx <= tab2X + tabW) {
                return { HudSettingsAction::Type::SetSettingsTab, 1, 0 };
            }
        }
    }

    if (settingsTab == 0) {
        // Preset row: 4 preset pills (LOW / MED / HIGH / ULTRA)
        const float presetY = py + 44.0f;
        const float presetH = 26.0f;
        const float presetGap = 8.0f;
        const float presetStartX = px + 185.0f;
        const float presetW = (pw - 205.0f - 3.0f * presetGap) * 0.25f;
        if (my >= presetY && my <= presetY + presetH) {
            for (int i = 0; i < 4; ++i) {
                const float rx = presetStartX + static_cast<float>(i) * (presetW + presetGap);
                if (mx >= rx && mx <= rx + presetW) {
                    return { HudSettingsAction::Type::SetPreset, i, 0 };
                }
            }
        }

        // 9 Graphics/Gameplay option rows with [<] and [>] stepper buttons (row 8 = CRASH MODE)
        const float rowStartY = py + 86.0f;
        const float rowStepY = 32.0f;
        const float leftArrowX = px + pw - 216.0f;
        const float rightArrowX = px + pw - 50.0f;
        const float arrowW = 30.0f;
        const float arrowH = 24.0f;
        for (int r = 0; r < 9; ++r) {
            const float ry = rowStartY + static_cast<float>(r) * rowStepY;
            if (my >= ry && my <= ry + arrowH) {
                if (mx >= leftArrowX && mx <= leftArrowX + arrowW) {
                    return { HudSettingsAction::Type::StepOption, r, -1 };
                }
                if (mx >= rightArrowX && mx <= rightArrowX + arrowW) {
                    return { HudSettingsAction::Type::StepOption, r, +1 };
                }
            }
        }
    } else {
        // 7 Audio option rows with [<] and [>] stepper buttons -> option indices 10..16
        const float rowStartY = py + 56.0f;
        const float rowStepY = 38.0f;
        const float leftArrowX = px + pw - 216.0f;
        const float rightArrowX = px + pw - 50.0f;
        const float arrowW = 30.0f;
        const float arrowH = 26.0f;
        for (int r = 0; r < 7; ++r) {
            const float ry = rowStartY + static_cast<float>(r) * rowStepY;
            if (my >= ry && my <= ry + arrowH) {
                if (mx >= leftArrowX && mx <= leftArrowX + arrowW) {
                    return { HudSettingsAction::Type::StepOption, 10 + r, -1 };
                }
                if (mx >= rightArrowX && mx <= rightArrowX + arrowW) {
                    return { HudSettingsAction::Type::StepOption, 10 + r, +1 };
                }
            }
        }
    }

    // Bottom buttons: [RESET DEFAULTS] & [CLOSE (F1)]
    const float footY = py + ph - 40.0f;
    const float footH = 26.0f;
    if (my >= footY && my <= footY + footH) {
        if (mx >= px + 24.0f && mx <= px + 210.0f) {
            return { HudSettingsAction::Type::ResetDefaults, settingsTab, 0 };
        }
        if (mx >= px + pw - 166.0f && mx <= px + pw - 24.0f) {
            return { HudSettingsAction::Type::ToggleMenu, 0, 0 };
        }
    }
    return {};
}

HudCrashAction HUD::hitTestCrashOverlay(double mouseX, double mouseY, int screenWidth, int screenHeight, bool crashed) const {
    if (!crashed) return HudCrashAction::None;
    const float mx = static_cast<float>(mouseX);
    const float my = static_cast<float>(mouseY);

    float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
    getCrashOverlayLayout(screenWidth, screenHeight, x, y, w, h);

    const float btnY = y + h - 46.0f;
    const float btnH = 30.0f;
    const float btnW = (w - 60.0f) * 0.5f;
    const float rX = x + 22.0f;
    const float eX = x + w - 22.0f - btnW;
    if (my >= btnY && my <= btnY + btnH) {
        if (mx >= rX && mx <= rX + btnW) return HudCrashAction::Restart;
        if (mx >= eX && mx <= eX + btnW) return HudCrashAction::Exit;
    }
    return HudCrashAction::None;
}

void HUD::renderLandingGuidancePanel(const LandingGuidanceTelemetry& g,
                                     int screenWidth, int screenHeight, bool placeTop) {
    if (!g.active || screenWidth <= 0 || screenHeight <= 0) {
        return;
    }

    const float W = static_cast<float>(screenWidth);
    const float H = static_cast<float>(screenHeight);
    const float cx = W * 0.5f;
    const float panelW = std::min(660.0f, W - 40.0f);
    const float panelH = 174.0f;
    const float x = cx - panelW * 0.5f;
    const float y = placeTop ? 130.0f : std::max(118.0f, H - panelH - 84.0f);

    const glm::vec4 hudGreen(0.32f, 0.98f, 0.56f, 0.95f);
    const glm::vec4 hudDim(0.32f, 0.98f, 0.56f, 0.58f);
    const glm::vec4 hudCyan(0.45f, 0.88f, 1.00f, 0.96f);
    const glm::vec4 panelBg(0.02f, 0.07f, 0.11f, 0.84f);
    const glm::vec4 warnAmber(1.00f, 0.72f, 0.18f, 0.96f);
    const glm::vec4 alertRed(1.00f, 0.24f, 0.22f, 0.98f);

    const bool cuesInhibited = !g.cuesValid;
    glm::vec4 borderCol = hudCyan;
    if (g.wrongDirection || g.pastThreshold || cuesInhibited) {
        borderCol = alertRed;
    } else if (g.aligned && g.onGlideslope) {
        borderCol = hudGreen;
    } else {
        borderCol = warnAmber;
    }

    addRect(x, y, panelW, panelH, panelBg);
    addRectOutline(x, y, panelW, panelH, 1.8f, borderCol);

    char buf[160];
    addText("LANDING GUIDANCE", x + 16.0f, y + 8.0f, 0.66f, hudCyan);

    std::string selection = "AUTO " + g.runwayDesignator;
    if (!g.selectionReason.empty()) {
        selection += " | " + g.selectionReason;
    }
    const float selScale = 0.56f;
    const float selW = measureTextWidth(selection, selScale);
    addText(selection, x + panelW - selW - 16.0f, y + 10.0f, selScale,
            g.windSelected ? hudGreen : hudCyan);

    std::snprintf(buf, sizeof(buf), "HAAB  RWY %s", g.runwayDesignator.c_str());
    addText(buf, x + 16.0f, y + 25.0f, 0.94f, hudCyan);

    const glm::vec4 statusCol = (g.wrongDirection || g.pastThreshold || cuesInhibited)
        ? alertRed
        : ((g.aligned && g.onGlideslope) ? hudGreen : warnAmber);
    addText(g.statusLabel, x + 16.0f, y + 50.0f, 0.74f, statusCol);

    addLine(x + 12.0f, y + 74.0f, x + panelW - 12.0f, y + 74.0f, 1.0f, hudDim);

    // Direction arrow: points toward the recommended correction, not a control command.
    const float arrowBoxX = x + 14.0f;
    const float arrowBoxY = y + 84.0f;
    const float arrowBoxW = 52.0f;
    const float arrowBoxH = 64.0f;
    addRect(arrowBoxX, arrowBoxY, arrowBoxW, arrowBoxH, glm::vec4(0.04f, 0.11f, 0.16f, 0.58f));
    addRectOutline(arrowBoxX, arrowBoxY, arrowBoxW, arrowBoxH, 1.0f, hudDim);

    const float ax = arrowBoxX + arrowBoxW * 0.5f;
    const float ay = arrowBoxY + 27.0f;
    auto drawArrow = [&](float angleDeg, float length, const glm::vec4& color) {
        const float a = glm::radians(angleDeg);
        const float dx = std::sin(a);
        const float dy = -std::cos(a);
        const float tipX = ax + dx * length;
        const float tipY = ay + dy * length;
        const float tailX = ax - dx * length * 0.62f;
        const float tailY = ay - dy * length * 0.62f;
        addLine(tailX, tailY, tipX, tipY, 2.2f, color);
        for (float side : { -1.0f, 1.0f }) {
            const float headA = a + glm::radians(150.0f * side);
            addLine(tipX, tipY,
                    tipX + std::sin(headA) * 8.0f,
                    tipY - std::cos(headA) * 8.0f,
                    2.2f, color);
        }
    };

    std::string arrowLabel;
    if (cuesInhibited) {
        addLine(ax - 10.0f, ay - 10.0f, ax + 10.0f, ay + 10.0f, 2.2f, alertRed);
        addLine(ax - 10.0f, ay + 10.0f, ax + 10.0f, ay - 10.0f, 2.2f, alertRed);
        arrowLabel = "NO CUES";
    } else {
        float turnHint = g.headingDifferenceDeg;
        if (std::abs(turnHint) < 3.0f && !g.centerlineAligned) {
            turnHint = (g.centerlineDeviationM > 0.0f) ? -24.0f : 24.0f;
        }
        const float angle = std::clamp(turnHint, -60.0f, 60.0f);
        drawArrow(angle, 16.0f, g.centerlineAligned && std::abs(turnHint) <= 5.0f ? hudGreen : warnAmber);
        if (turnHint < -5.0f) arrowLabel = "TURN L";
        else if (turnHint > 5.0f) arrowLabel = "TURN R";
        else arrowLabel = "HOLD";
    }
    addTextCentered(arrowLabel, ax, arrowBoxY + 48.0f, 0.52f,
                    cuesInhibited ? alertRed : hudCyan);

    const int deltaDeg = static_cast<int>(std::round(g.headingDifferenceDeg));
    const char deltaSide = (std::abs(g.headingDifferenceDeg) < 0.5f)
        ? ' '
        : ((g.headingDifferenceDeg > 0.0f) ? 'R' : 'L');
    std::snprintf(buf, sizeof(buf),
                  "BRG %03.0f | THR %4.1f KM | REQ %03.0f | CUR %03.0f | DELTA %+03d%c",
                  g.bearingToThresholdDeg,
                  g.distanceToThresholdM / 1000.0f,
                  g.runwayHeadingDeg,
                  g.currentHeadingDeg,
                  deltaDeg,
                  deltaSide);
    addText(buf, x + 76.0f, y + 82.0f, 0.60f, hudCyan);

    if (cuesInhibited) {
        std::snprintf(buf, sizeof(buf),
                      "RWY ELEV %3.0f M | HGT %4.0f M | REQ VS --",
                      g.runwayElevationM,
                      g.heightAboveRunwayM);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "RWY ELEV %3.0f M | HGT %4.0f M | REQ VS %+4.0f FPM",
                      g.runwayElevationM,
                      g.heightAboveRunwayM,
                      g.requiredDescentFpm);
    }
    addText(buf, x + 76.0f, y + 103.0f, 0.57f, hudDim);

    if (cuesInhibited) {
        addText("APPROACH CUES INHIBITED - NO LOCALIZER / GLIDESLOPE", x + 76.0f, y + 126.0f,
                0.68f, alertRed);
        addText(g.pastThreshold ? "BEHIND SELECTED THRESHOLD" : "TURN TO THE REQUIRED HEADING",
                x + 76.0f, y + 147.0f, 0.58f, warnAmber);
        return;
    }

    // Localizer scale
    const float barX = x + 118.0f;
    const float barW = std::max(160.0f, std::min(280.0f, panelW - 390.0f));
    const float barY = y + 133.0f;
    const float barCenter = barX + barW * 0.5f;
    const float rangeM = std::max(60.0f, g.runwayHalfWidthM * 2.5f);

    addText("CL", x + 76.0f, y + 124.0f, 0.56f, hudDim);
    addLine(barX, barY, barX + barW, barY, 1.2f, hudDim);
    addLine(barCenter, barY - 5.0f, barCenter, barY + 5.0f, 1.6f, hudCyan);
    addLine(barX, barY - 3.0f, barX, barY + 3.0f, 1.2f, hudDim);
    addLine(barX + barW, barY - 3.0f, barX + barW, barY + 3.0f, 1.2f, hudDim);
    addText("L", barX - 10.0f, barY - 7.0f, 0.50f, hudDim);
    addText("R", barX + barW + 4.0f, barY - 7.0f, 0.50f, hudDim);

    const float markerNorm = glm::clamp(g.centerlineDeviationM / rangeM, -1.0f, 1.0f);
    const float markerX = barCenter + markerNorm * barW * 0.5f;
    const glm::vec4 clCol = g.centerlineAligned ? hudGreen
        : (std::abs(g.centerlineDeviationM) > g.runwayHalfWidthM ? alertRed : warnAmber);
    addRect(markerX - 2.0f, barY - 9.0f, 4.0f, 18.0f, clCol);
    addLine(markerX, barY - 12.0f, markerX, barY - 9.0f, 2.0f, clCol);

    if (std::abs(g.centerlineDeviationM) < 1.0f) {
        std::snprintf(buf, sizeof(buf), "ON CL");
    } else {
        std::snprintf(buf, sizeof(buf), "%c%3.0f M",
                      (g.centerlineDeviationM >= 0.0f) ? 'R' : 'L',
                      std::abs(g.centerlineDeviationM));
    }
    addText(buf, barX + barW + 18.0f, y + 124.0f, 0.58f, clCol);

    // Vertical glideslope scale
    const float gsX = x + panelW - 74.0f;
    const float gsW = 10.0f;
    const float gsTop = y + 104.0f;
    const float gsH = 48.0f;
    const float gsCenterY = gsTop + gsH * 0.5f;
    addText("G/S", gsX - 2.0f, y + 88.0f, 0.56f, hudDim);
    addRect(gsX, gsTop, gsW, gsH, glm::vec4(0.04f, 0.11f, 0.16f, 0.62f));
    addRectOutline(gsX, gsTop, gsW, gsH, 1.0f, hudDim);
    addLine(gsX - 4.0f, gsCenterY, gsX + gsW + 4.0f, gsCenterY, 1.2f, hudCyan);
    addText("HI", gsX + 15.0f, gsTop - 2.0f, 0.48f, hudDim);
    addText("LO", gsX + 15.0f, gsTop + gsH - 7.0f, 0.48f, hudDim);

    const float gsTol = std::max(1.0f, g.glideToleranceM);
    const float gsNorm = glm::clamp(g.glideDeviationM / (gsTol * 2.0f), -1.0f, 1.0f);
    const float gsMarkerY = gsCenterY - gsNorm * gsH * 0.5f;
    const glm::vec4 gsCol = g.onGlideslope ? hudGreen : warnAmber;
    addRect(gsX - 3.0f, gsMarkerY - 2.0f, gsW + 6.0f, 4.0f, gsCol);

    std::string alignText;
    if (g.centerlineAligned) {
        alignText = "ON CENTERLINE";
    } else {
        std::snprintf(buf, sizeof(buf), "%s OF CENTERLINE %3.0f M",
                      (g.centerlineDeviationM >= 0.0f) ? "RIGHT" : "LEFT",
                      std::abs(g.centerlineDeviationM));
        alignText = buf;
    }

    std::string gsText = g.onGlideslope ? "ON GLIDESLOPE"
        : (g.tooHigh ? "TOO HIGH" : "TOO LOW");
    std::snprintf(buf, sizeof(buf), "%s  |  %s  |  %s",
                  alignText.c_str(),
                  gsText.c_str(),
                  g.directionCorrect ? "CORRECT APPROACH DIRECTION" : "WRONG APPROACH DIRECTION");
    const glm::vec4 footerCol = (g.aligned && g.onGlideslope) ? hudGreen
        : ((g.tooLow || !g.directionCorrect) ? alertRed : warnAmber);
    addText(buf, x + 76.0f, y + 154.0f, 0.58f, footerCol);
}

void HUD::render(int screenWidth, int screenHeight, const HudTelemetry& data, float timeSeconds) {
    if (m_vao == 0 || !m_hudShader.isValid() || screenWidth <= 0 || screenHeight <= 0) {
        return;
    }

    m_vertices.clear();

    const float W = static_cast<float>(screenWidth);
    const float H = static_cast<float>(screenHeight);
    const float cx = W * 0.5f;
    const float cy = H * 0.5f;

    const glm::vec4 hudGreen(0.32f, 0.98f, 0.56f, 0.94f);
    const glm::vec4 hudDim(0.32f, 0.98f, 0.56f, 0.62f);
    const glm::vec4 hudCyan(0.45f, 0.88f, 1.00f, 0.95f);
    const glm::vec4 panelBg(0.03f, 0.08f, 0.11f, 0.58f);
    const glm::vec4 activePillBg(0.10f, 0.34f, 0.42f, 0.82f);
    const glm::vec4 warnAmber(1.00f, 0.72f, 0.18f, 0.96f);
    const glm::vec4 alertRed(1.00f, 0.24f, 0.22f, 0.98f);

    char buf[128];
    const bool fullHud = (!data.cockpitView) || data.showCockpitHudOverlay;

    if (fullHud) {
    // ------------------------------------------------------------------------
    // 1. Top Sliding Heading Compass Tape
    // ------------------------------------------------------------------------
    const float tapeW = 360.0f;
    const float tapeX = cx - tapeW * 0.5f;
    const float tapeY = 14.0f;
    addRect(tapeX, tapeY, tapeW, 44.0f, panelBg);
    addRectOutline(tapeX, tapeY, tapeW, 44.0f, 1.5f, hudDim);

    const float pxPerDeg = 3.2f;
    const int baseDeg = static_cast<int>(std::floor(data.headingDeg / 5.0f)) * 5;
    for (int offset = -50; offset <= 55; offset += 5) {
        const int tickDeg = ((baseDeg + offset) % 360 + 360) % 360;
        float wrappedDiff = static_cast<float>(tickDeg) - data.headingDeg;
        if (wrappedDiff > 180.0f) wrappedDiff -= 360.0f;
        if (wrappedDiff < -180.0f) wrappedDiff += 360.0f;
        const float sx = cx + wrappedDiff * pxPerDeg;
        if (sx < tapeX + 10.0f || sx > tapeX + tapeW - 10.0f) continue;

        const bool major = (tickDeg % 15 == 0);
        const float tickLen = major ? 10.0f : 5.0f;
        addLine(sx, tapeY + 42.0f - tickLen, sx, tapeY + 42.0f, major ? 1.8f : 1.1f, hudGreen);

        if (tickDeg % 30 == 0) {
            const char* label = nullptr;
            if (tickDeg == 0) label = "N";
            else if (tickDeg == 90) label = "E";
            else if (tickDeg == 180) label = "S";
            else if (tickDeg == 270) label = "W";
            if (label) {
                addTextCentered(label, sx, tapeY + 6.0f, 0.85f, hudCyan);
            } else {
                std::snprintf(buf, sizeof(buf), "%03d", tickDeg);
                addTextCentered(buf, sx, tapeY + 6.0f, 0.72f, hudGreen);
            }
        }
    }

    addLine(cx, tapeY + 44.0f, cx, tapeY + 52.0f, 2.2f, hudCyan);
    addRect(cx - 46.0f, tapeY + 52.0f, 92.0f, 24.0f, panelBg);
    addRectOutline(cx - 46.0f, tapeY + 52.0f, 92.0f, 24.0f, 1.5f, hudCyan);
    std::snprintf(buf, sizeof(buf), "HDG %03d", ((static_cast<int>(std::round(data.headingDeg)) % 360) + 360) % 360);
    addTextCentered(buf, cx, tapeY + 54.0f, 0.82f, hudCyan);

    // ------------------------------------------------------------------------
    // 2. Center Artificial Horizon & Pitch Ladder
    // ------------------------------------------------------------------------
    const float rollRad = glm::radians(-data.rollDeg);
    const float cosR = std::cos(rollRad);
    const float sinR = std::sin(rollRad);
    const float pitchPxPerDeg = 5.0f;

    auto rotPoint = [&](float lx, float ly) -> glm::vec2 {
        return { cx + lx * cosR - ly * sinR, cy + lx * sinR + ly * cosR };
    };

    for (int deg = -40; deg <= 40; deg += 10) {
        const float yOff = (data.pitchDeg - static_cast<float>(deg)) * pitchPxPerDeg;
        if (std::abs(yOff) > 135.0f) continue;

        if (deg == 0) {
            const glm::vec2 l0 = rotPoint(-115.0f, yOff);
            const glm::vec2 l1 = rotPoint(-34.0f,  yOff);
            const glm::vec2 r0 = rotPoint( 34.0f,  yOff);
            const glm::vec2 r1 = rotPoint( 115.0f, yOff);
            addLine(l0.x, l0.y, l1.x, l1.y, 2.0f, hudGreen);
            addLine(r0.x, r0.y, r1.x, r1.y, 2.0f, hudGreen);
        } else {
            const float halfBar = 56.0f;
            const float gap = 26.0f;
            const float tickDir = (deg > 0) ? 7.0f : -7.0f;
            const glm::vec2 l0 = rotPoint(-halfBar, yOff);
            const glm::vec2 l1 = rotPoint(-gap,     yOff);
            const glm::vec2 lt = rotPoint(-halfBar, yOff + tickDir);
            const glm::vec2 r0 = rotPoint( gap,     yOff);
            const glm::vec2 r1 = rotPoint( halfBar, yOff);
            const glm::vec2 rt = rotPoint( halfBar, yOff + tickDir);
            addLine(l0.x, l0.y, l1.x, l1.y, 1.5f, hudDim);
            addLine(l0.x, l0.y, lt.x, lt.y, 1.5f, hudDim);
            addLine(r0.x, r0.y, r1.x, r1.y, 1.5f, hudDim);
            addLine(r1.x, r1.y, rt.x, rt.y, 1.5f, hudDim);
        }
    }

    addLine(cx - 22.0f, cy, cx - 8.0f, cy, 2.2f, hudCyan);
    addLine(cx - 8.0f,  cy, cx,        cy + 7.0f, 2.2f, hudCyan);
    addLine(cx,         cy + 7.0f, cx + 8.0f, cy, 2.2f, hudCyan);
    addLine(cx + 8.0f,  cy, cx + 22.0f, cy, 2.2f, hudCyan);

    // ------------------------------------------------------------------------
    // 3. Left Panel: Airspeed, Throttle, Flaps, Pitch/Roll, Wind & Systems
    // ------------------------------------------------------------------------
    const float leftX = 22.0f;
    const float leftW = 220.0f;
    const float midY  = cy - 170.0f;
    addRect(leftX, midY, leftW, 396.0f, panelBg);
    addRectOutline(leftX, midY, leftW, 396.0f, 1.5f, hudDim);

    const float knots = data.speedMps * 1.94384f;
    std::snprintf(buf, sizeof(buf), "SPD   %5.1f m/s", data.speedMps);
    addText(buf, leftX + 12.0f, midY + 9.0f, 0.82f, hudCyan);

    std::snprintf(buf, sizeof(buf), "IAS   %5.0f kts", knots);
    addText(buf, leftX + 12.0f, midY + 32.0f, 0.74f, hudGreen);

    const float thrPct = std::clamp(data.throttlePercent, 0.0f, 100.0f);
    const float engPwrPct = std::clamp(data.enginePowerPercent, 0.0f, 100.0f);
    std::snprintf(buf, sizeof(buf), "THR   %3.0f%%  PWR %3.0f%%", thrPct, engPwrPct);
    addText(buf, leftX + 12.0f, midY + 55.0f, 0.70f, (thrPct > 85.0f) ? warnAmber : hudCyan);

    // Throttle / spooled power bar
    addRect(leftX + 12.0f, midY + 75.0f, leftW - 24.0f, 7.0f, glm::vec4(0.05f, 0.09f, 0.12f, 0.85f));
    addRectOutline(leftX + 12.0f, midY + 75.0f, leftW - 24.0f, 7.0f, 1.0f, hudDim);
    if (engPwrPct > 0.5f) {
        addRect(leftX + 13.0f, midY + 76.0f, (leftW - 26.0f) * (engPwrPct / 100.0f), 5.0f,
                (engPwrPct > 85.0f) ? warnAmber : hudGreen);
    }
    const float thrMarkX = leftX + 13.0f + (leftW - 26.0f) * (thrPct / 100.0f);
    addLine(thrMarkX, midY + 74.0f, thrMarkX, midY + 83.0f, 2.0f, hudCyan);

    addLine(leftX + 10.0f, midY + 89.0f, leftX + leftW - 10.0f, midY + 89.0f, 1.0f, hudDim);

    std::snprintf(buf, sizeof(buf), "PITCH %+6.1f deg", data.pitchDeg);
    addText(buf, leftX + 12.0f, midY + 97.0f, 0.76f, hudGreen);

    std::snprintf(buf, sizeof(buf), "ROLL  %+6.1f deg", data.rollDeg);
    addText(buf, leftX + 12.0f, midY + 119.0f, 0.76f, hudGreen);

    static const char* kFlapTags[4] = { "RET", "T/O", "APP", "LDG" };
    const char* flapTag = kFlapTags[std::clamp(data.flapNotch, 0, 3)];
    const glm::vec4 flapCol = data.flapOverspeedBlocked
        ? alertRed
        : ((data.flapNotch > 0) ? hudCyan : hudGreen);
    if (data.flapOverspeedBlocked) {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [VFE]", data.flapAngleDeg);
    } else {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [%s]", data.flapAngleDeg, flapTag);
    }
    addText(buf, leftX + 12.0f, midY + 142.0f, 0.72f, flapCol);

    addLine(leftX + 10.0f, midY + 165.0f, leftX + leftW - 10.0f, midY + 165.0f, 1.0f, hudDim);

    std::snprintf(buf, sizeof(buf), "WIND  %03d@%2.0fm/s",
                  ((static_cast<int>(std::round(data.windDirectionDeg)) % 360) + 360) % 360,
                  data.windSpeedMps);
    addText(buf, leftX + 12.0f, midY + 173.0f, 0.74f, hudCyan);

    addLine(leftX + 10.0f, midY + 196.0f, leftX + leftW - 10.0f, midY + 196.0f, 1.0f, hudDim);

    const float hpPct = std::clamp(data.healthPercent, 0.0f, 100.0f);
    const glm::vec4 hpCol = (hpPct < 35.0f) ? alertRed : ((hpPct < 70.0f) ? warnAmber : hudGreen);
    std::snprintf(buf, sizeof(buf), "HLTH  %3.0f%% [%s]", hpPct, DamageSystem::getSeverityLabel(data.damageSeverity));
    addText(buf, leftX + 12.0f, midY + 204.0f, 0.70f, hpCol);

    // Health bar fill
    addRect(leftX + 12.0f, midY + 226.0f, leftW - 24.0f, 7.0f, glm::vec4(0.05f, 0.09f, 0.12f, 0.85f));
    addRectOutline(leftX + 12.0f, midY + 226.0f, leftW - 24.0f, 7.0f, 1.0f, hudDim);
    if (hpPct > 0.5f) {
        addRect(leftX + 13.0f, midY + 227.0f, (leftW - 26.0f) * (hpPct / 100.0f), 5.0f, hpCol);
    }

    const bool engOut = (data.leftEngineState == EngineLifecycleState::Failed || data.rightEngineState == EngineLifecycleState::Failed ||
                         data.leftEngineState == EngineLifecycleState::Off    || data.rightEngineState == EngineLifecycleState::Off);
    const glm::vec4 engCol = (data.engineStatus == EngineStatus::Critical || data.engineStatus == EngineStatus::Failed || engOut)
        ? alertRed
        : ((data.engineStatus == EngineStatus::Degraded) ? warnAmber : hudGreen);
    std::snprintf(buf, sizeof(buf), "ENG  L:%s  R:%s",
                  Aircraft::getEngineStateName(data.leftEngineState),
                  Aircraft::getEngineStateName(data.rightEngineState));
    addText(buf, leftX + 12.0f, midY + 240.0f, 0.66f, engCol);

    const float fuelPct = std::clamp(data.fuelPercent, 0.0f, 100.0f);
    const glm::vec4 fuelCol = (data.fuelEmpty || data.lowFuelWarning)
        ? alertRed
        : ((fuelPct < 26.0f) ? warnAmber : hudGreen);
    std::snprintf(buf, sizeof(buf), "FUEL %3.0f%% (%4.0f kg)", fuelPct, data.fuelKg);
    addText(buf, leftX + 12.0f, midY + 260.0f, 0.66f, fuelCol);
    addRect(leftX + 12.0f, midY + 280.0f, leftW - 24.0f, 6.0f, glm::vec4(0.05f, 0.09f, 0.12f, 0.85f));
    addRectOutline(leftX + 12.0f, midY + 280.0f, leftW - 24.0f, 6.0f, 1.0f, hudDim);
    if (fuelPct > 0.4f) {
        addRect(leftX + 13.0f, midY + 281.0f, (leftW - 26.0f) * (fuelPct / 100.0f), 4.0f, fuelCol);
    }
    if (data.canRefuelHere) {
        addText("[F8] REFUEL ON APRON/RWY", leftX + 12.0f, midY + 291.0f, 0.56f, hudCyan);
    } else {
        std::snprintf(buf, sizeof(buf), "FF   %4.0f kg/hr", data.fuelFlowKgPerHr);
        addText(buf, leftX + 12.0f, midY + 291.0f, 0.60f, hudDim);
    }

    const char* gearStateStr = "GEAR DOWN";
    glm::vec4 gearCol = hudGreen;
    if (data.gearStatus == GearStatus::Collapsed) {
        gearStateStr = "GEAR COLLAPSED";
        gearCol = alertRed;
    } else if (data.gearStatus == GearStatus::Damaged) {
        gearStateStr = "GEAR DAMAGED";
        gearCol = warnAmber;
    } else if (data.gearDeployState == GearDeploymentState::Moving) {
        gearStateStr = "GEAR MOVING";
        gearCol = warnAmber;
    } else if (data.gearDeployState == GearDeploymentState::Up) {
        gearStateStr = "GEAR UP";
        gearCol = data.approach.gearUpWarning ? alertRed : warnAmber;
    }
    std::snprintf(buf, sizeof(buf), "%s", gearStateStr);
    addText(buf, leftX + 12.0f, midY + 311.0f, 0.70f, gearCol);

    std::snprintf(buf, sizeof(buf), "CRASH MODE: %s", data.crashMode ? "ON" : "OFF");
    addText(buf, leftX + 12.0f, midY + 333.0f, 0.68f, data.crashMode ? hudCyan : warnAmber);

    const char* brkHud = data.parkingBrake
        ? "PRK BRK: SET [\\]"
        : (data.brakePressure01 > 0.05f ? "BRK: APPLYING [SPC]" : (data.groundStopped ? "STOPPED  [\\]:PRK BRK" : "BRK: REL  [SPC]/\\"));
    const glm::vec4 brkHudCol = data.parkingBrake ? warnAmber : (data.brakePressure01 > 0.05f ? hudCyan : hudGreen);
    addText(brkHud, leftX + 12.0f, midY + 353.0f, 0.62f, brkHudCol);

    std::snprintf(buf, sizeof(buf), "LTS:%s%s%s%s%s%s",
                  data.extLights.landingLights ? " LDG" : "",
                  data.extLights.taxiLights    ? " TAX" : "",
                  data.extLights.parkingLights ? " PRK" : "",
                  data.extLights.navLights     ? " NAV" : "",
                  data.extLights.strobeLights  ? " STB" : "",
                  data.extLights.beaconLight   ? " BCN" : "");
    if (std::strlen(buf) <= 4) std::snprintf(buf, sizeof(buf), "LTS: ALL OFF");
    addText(buf, leftX + 12.0f, midY + 373.0f, 0.54f, hudCyan);

    // ------------------------------------------------------------------------
    // 4. Right Panel: Altitude (MSL/AGL/VS), Visibility, City Stats & Weather
    // ------------------------------------------------------------------------
    const float rightW = 216.0f;
    const float rightX = W - rightW - 22.0f;
    const float rightY = cy - 118.0f;
    addRect(rightX, rightY, rightW, 238.0f, panelBg);
    addRectOutline(rightX, rightY, rightW, 238.0f, 1.5f, hudDim);

    std::snprintf(buf, sizeof(buf), "ALT   %5.0f m", data.altitudeM);
    addText(buf, rightX + 12.0f, rightY + 10.0f, 0.84f, hudCyan);

    const glm::vec4 aglColor = data.lowAltitudeWarning ? warnAmber : hudGreen;
    std::snprintf(buf, sizeof(buf), "AGL   %5.0f m", std::max(0.0f, data.aglAltitudeM));
    addText(buf, rightX + 12.0f, rightY + 34.0f, 0.80f, aglColor);

    const glm::vec4 vsCol = (data.verticalSpeedMps < -8.0f) ? warnAmber : hudGreen;
    std::snprintf(buf, sizeof(buf), "VS   %+5.1f m/s", data.verticalSpeedMps);
    addText(buf, rightX + 12.0f, rightY + 58.0f, 0.78f, vsCol);

    addLine(rightX + 10.0f, rightY + 84.0f, rightX + rightW - 10.0f, rightY + 84.0f, 1.0f, hudDim);

    if (data.visibilityMeters >= 1000.0f) {
        std::snprintf(buf, sizeof(buf), "VIS   %4.1f km", data.visibilityMeters / 1000.0f);
    } else {
        std::snprintf(buf, sizeof(buf), "VIS   %4.0f m", data.visibilityMeters);
    }
    addText(buf, rightX + 12.0f, rightY + 94.0f, 0.78f, hudGreen);

    std::snprintf(buf, sizeof(buf), "WX    %s%s",
                  Weather::getWeatherName(data.weatherType),
                  data.autoWeather ? " [A]" : "");
    addText(buf, rightX + 12.0f, rightY + 118.0f, 0.78f, hudCyan);

    addLine(rightX + 10.0f, rightY + 144.0f, rightX + rightW - 10.0f, rightY + 144.0f, 1.0f, hudDim);

    std::snprintf(buf, sizeof(buf), "BLDG  %4d NEAR", data.nearbyBuildings);
    addText(buf, rightX + 12.0f, rightY + 154.0f, 0.76f, hudGreen);

    if (data.hasNearestAirport) {
        std::snprintf(buf, sizeof(buf), "APT   %4.1f km %03d",
                      data.nearestAirportDistKm,
                      ((static_cast<int>(std::round(data.nearestAirportBearingDeg)) % 360) + 360) % 360);
    } else {
        std::snprintf(buf, sizeof(buf), "APT   SCANNING");
    }
    addText(buf, rightX + 12.0f, rightY + 178.0f, 0.76f, hudCyan);

    std::snprintf(buf, sizeof(buf), "CHUNKS %3zu SUN %+2.0f", data.loadedChunks, data.sunElevationDeg);
    addText(buf, rightX + 12.0f, rightY + 204.0f, 0.72f, hudDim);
    } // end fullHud core flight telemetry & compass/ladder

    // ------------------------------------------------------------------------
    // 5. Top-Left (Camera, Time, City Region/Airport) & Top-Right (FPS) Badges
    // ------------------------------------------------------------------------
    addRect(22.0f, 14.0f, fullHud ? 226.0f : 264.0f, 54.0f, panelBg);
    addRectOutline(22.0f, 14.0f, fullHud ? 226.0f : 264.0f, 54.0f, 1.5f, hudDim);
    if (data.cockpitView && !data.showCockpitHudOverlay) {
        std::snprintf(buf, sizeof(buf), "CAM : %s [H:HUD]", data.cameraMode);
    } else {
        std::snprintf(buf, sizeof(buf), "CAM : %s", data.cameraMode);
    }
    addText(buf, 34.0f, 18.0f, 0.80f, hudCyan);
    std::snprintf(buf, sizeof(buf), "TIME: %s%s",
                  data.timeFormatted.c_str(),
                  data.autoTimeCycle ? "" : " (HOLD)");
    addText(buf, 34.0f, 40.0f, 0.76f, hudGreen);

    if (fullHud) {
    // City Sector, Active District, Airport & GPS Active Waypoint Card
    const float cardH = data.gpsTel.hasActiveWaypoint ? 88.0f : 68.0f;
    addRect(22.0f, 74.0f, 294.0f, cardH, panelBg);
    addRectOutline(22.0f, 74.0f, 294.0f, cardH, 1.5f, hudDim);
    std::snprintf(buf, sizeof(buf), "CITY: %.20s", data.cityRegionName.c_str());
    addText(buf, 34.0f, 79.0f, 0.74f, hudCyan);
    std::snprintf(buf, sizeof(buf), "DIST: %.20s", data.cityZoneName.c_str());
    addText(buf, 34.0f, 100.0f, 0.70f, hudGreen);
    if (data.hasNearestAirport) {
        std::snprintf(buf, sizeof(buf), "APT : %s %4.1fkm SD:%u",
                      data.nearestAirportCode.c_str(),
                      data.nearestAirportDistKm,
                      data.citySeed);
    } else {
        std::snprintf(buf, sizeof(buf), "SEED: %u", data.citySeed);
    }
    addText(buf, 34.0f, 119.0f, 0.68f, hudDim);
    if (data.gpsTel.hasActiveWaypoint) {
        const int brgI = ((static_cast<int>(std::round(data.gpsTel.bearingDeg)) % 360) + 360) % 360;
        std::snprintf(buf, sizeof(buf), "GPS : %s %4.2fNM %03d %02d:%02d",
                      data.gpsTel.activeId.c_str(),
                      data.gpsTel.distanceNm,
                      brgI,
                      data.gpsTel.eteSeconds / 60,
                      data.gpsTel.eteSeconds % 60);
        addText(buf, 34.0f, 139.0f, 0.66f, glm::vec4(0.96f, 0.42f, 0.92f, 1.0f));
    }
    }

    addRect(W - 170.0f, 14.0f, 148.0f, 34.0f, panelBg);
    addRectOutline(W - 170.0f, 14.0f, 148.0f, 34.0f, 1.5f, hudDim);
    std::snprintf(buf, sizeof(buf), "FPS : %3.0f", data.fps);
    addText(buf, W - 156.0f, 20.0f, 0.82f, hudGreen);

    // Top-right clickable [F1] Graphics Quality & [F2] Crash Mode pills
    {
        float gbx = 0.0f, gby = 0.0f, gbw = 0.0f, gbh = 0.0f;
        getSettingsButtonLayout(screenWidth, screenHeight, gbx, gby, gbw, gbh);
        addRect(gbx, gby, gbw, gbh, data.settingsMenuOpen ? activePillBg : panelBg);
        addRectOutline(gbx, gby, gbw, gbh, data.settingsMenuOpen ? 1.8f : 1.2f, data.settingsMenuOpen ? hudCyan : hudDim);
        std::snprintf(buf, sizeof(buf), "[F1] GFX:%s", GraphicsSettings::getPresetName(data.graphics.preset));
        addTextCentered(buf, gbx + gbw * 0.5f, gby + 5.0f, 0.66f, data.settingsMenuOpen ? hudCyan : hudGreen);

        float cpx = 0.0f, cpy = 0.0f, cpw = 0.0f, cph = 0.0f;
        getCrashPillLayout(screenWidth, screenHeight, cpx, cpy, cpw, cph);
        addRect(cpx, cpy, cpw, cph, data.crashMode ? activePillBg : panelBg);
        addRectOutline(cpx, cpy, cpw, cph, 1.2f, data.crashMode ? hudGreen : warnAmber);
        std::snprintf(buf, sizeof(buf), "[F2] CRASH:%s", data.crashMode ? "ON" : "OFF");
        addTextCentered(buf, cpx + cpw * 0.5f, cpy + 4.0f, 0.64f, data.crashMode ? hudGreen : warnAmber);
    }

    // ------------------------------------------------------------------------
    // 6. Terrain, Obstacle Proximity, Runway Approach & Landing Result HUD
    // ------------------------------------------------------------------------
    if (!data.crashed) {
        // Autopilot Mode Control Annunciator Strip (below top heading tape)
        const bool hasApStrip = data.apState.master || data.apState.disconnectedBannerActive;
        if (hasApStrip && fullHud && !data.settingsMenuOpen) {
            const float apW = 468.0f;
            const float apY = 92.0f;
            const glm::vec4 apCol = data.apState.master ? hudGreen : alertRed;
            const glm::vec4 apBg = data.apState.master ? activePillBg : glm::vec4(0.18f, 0.04f, 0.04f, 0.85f);
            addRect(cx - apW * 0.5f, apY, apW, 24.0f, apBg);
            addRectOutline(cx - apW * 0.5f, apY, apW, 24.0f, 1.4f, apCol);
            if (data.apState.master) {
                const int hBug = ((static_cast<int>(std::round(data.apState.targetHeadingDeg)) % 360) + 360) % 360;
                std::snprintf(buf, sizeof(buf), "AP:ON | %s %03d | %s %.0fFT | VS %+.0f | SPD %.0fKT%s",
                              Autopilot::getLateralModeName(data.apState.lateral), hBug,
                              Autopilot::getVerticalModeName(data.apState.vertical), data.apState.targetAltitudeFt,
                              data.apState.targetVsFpm,
                              data.apState.targetSpeedKts,
                              data.apState.speedHold ? "*" : "");
            } else {
                std::snprintf(buf, sizeof(buf), "%s", data.apState.disconnectReason.c_str());
            }
            addTextCentered(buf, cx, apY + 5.0f, 0.62f, apCol);
        }

        const float alertShiftY = (hasApStrip && fullHud && !data.settingsMenuOpen) ? 28.0f : 0.0f;
        const bool hasLandingCard = (data.landingOutcome != LandingOutcome::None);
        const bool suppressLandingRedBox = hasLandingCard ||
            (data.collisionDetected &&
             (data.obstacleType == ObstacleType::Runway || data.obstacleType == ObstacleType::Road) &&
             !data.damageStatusBanner.empty());

        bool topAlertActive = false;
        if ((!suppressLandingRedBox && data.collisionDetected) ||
            data.gpwsAlert != GpwsWarningType::None ||
            data.approachingObstacleWarning ||
            data.lowAltitudeWarning ||
            data.fuelEmpty ||
            data.lowFuelWarning) {
            topAlertActive = true;
            const bool pulse = (std::sin(timeSeconds * 9.0f) > -0.25f);
            if (pulse) {
                const bool highCrit = (!suppressLandingRedBox && data.collisionDetected) ||
                                      isGpwsCriticalRed(data.gpwsAlert) ||
                                      data.approachingObstacleWarning || data.fuelEmpty;
                const glm::vec4 alertCol = highCrit ? alertRed : warnAmber;
                std::string alertMsg;
                if (!suppressLandingRedBox && data.collisionDetected) {
                    alertMsg = std::string(Collision::getObstacleName(data.obstacleType)) + " CONTACT";
                } else if (data.gpwsAlert != GpwsWarningType::None) {
                    alertMsg = getGpwsCalloutText(data.gpwsAlert);
                } else if (data.approachingObstacleWarning) {
                    alertMsg = std::string("COLLISION WARNING: ") + Collision::getObstacleName(data.warningObstacle) + " AHEAD";
                } else if (data.lowAltitudeWarning) {
                    alertMsg = "LOW ALTITUDE - PULL UP";
                } else if (data.fuelEmpty) {
                    alertMsg = "FUEL EXHAUSTED - ENGINE FLAMEOUT";
                } else {
                    alertMsg = "LOW FUEL WARNING (<15%)";
                }
                const float bw = std::max(330.0f, measureTextWidth(alertMsg, 0.80f) + 36.0f);
                addRect(cx - bw * 0.5f, 94.0f + alertShiftY, bw, 28.0f, glm::vec4(0.18f, 0.03f, 0.03f, 0.78f));
                addRectOutline(cx - bw * 0.5f, 94.0f + alertShiftY, bw, 28.0f, 2.0f, alertCol);
                addTextCentered(alertMsg, cx, 98.0f + alertShiftY, 0.80f, alertCol);
            }
        }

        if (hasLandingCard) {
            const LandingOutcome lo = data.landingOutcome;
            const char* outcomeTitle = DamageSystem::getLandingOutcomeLabel(lo);
            const bool isSuccess = (lo == LandingOutcome::SuccessfulRunwayLanding);
            const bool isUnauthorizedOrOff = (lo == LandingOutcome::UnauthorizedTaxiway || lo == LandingOutcome::OffRunwayLanding);
            const glm::vec4 outCol = isSuccess ? hudGreen : (isUnauthorizedOrOff ? alertRed : warnAmber);
            const glm::vec4 outBg  = isSuccess
                ? glm::vec4(0.02f, 0.14f, 0.09f, 0.86f)
                : glm::vec4(0.12f, 0.05f, 0.03f, 0.86f);

            const std::string headline = isSuccess
                ? "LANDING SUCCESSFUL - " + std::string(outcomeTitle)
                : std::string(outcomeTitle);

            const float devAbs = std::abs(data.landingCenterlineDevM);
            const char devSide = (data.landingCenterlineDevM >= 0.0f) ? 'R' : 'L';
            std::snprintf(buf, sizeof(buf),
                          "SPD %3.0f KTS  |  SINK %4.1f M/S  |  CL DEV %c%4.1f M  |  HDG ERR %2.0f DEG",
                          data.landingSpeedKts,
                          data.landingSinkMps,
                          devSide,
                          devAbs,
                          data.landingHeadingErrDeg);
            const float cw = std::max({ 450.0f, measureTextWidth(headline, 0.78f) + 40.0f, measureTextWidth(buf, 0.64f) + 36.0f });
            const float cyTop = (topAlertActive ? 128.0f : 94.0f) + alertShiftY;
            addRect(cx - cw * 0.5f, cyTop, cw, 52.0f, outBg);
            addRectOutline(cx - cw * 0.5f, cyTop, cw, 52.0f, 1.8f, outCol);
            addTextCentered(headline, cx, cyTop + 7.0f, 0.78f, outCol);
            addTextCentered(buf, cx, cyTop + 31.0f, 0.64f, hudCyan);
        } else {
            if (!data.damageStatusBanner.empty()) {
                const bool isSafe = (data.damageStatusBanner.find("SAFE") != std::string::npos) ||
                                    (data.damageStatusBanner.find("SUCCESS") != std::string::npos) ||
                                    (data.damageStatusBanner.find("ENABLED") != std::string::npos);
                const glm::vec4 bCol = isSafe ? hudGreen : (data.damageSeverity >= DamageSeverity::Severe ? alertRed : warnAmber);
                const float bw = std::max(340.0f, measureTextWidth(data.damageStatusBanner, 0.74f) + 34.0f);
                const float by = (topAlertActive ? 126.0f : 94.0f) + alertShiftY;
                addRect(cx - bw * 0.5f, by, bw, 26.0f, glm::vec4(0.03f, 0.08f, 0.11f, 0.82f));
                addRectOutline(cx - bw * 0.5f, by, bw, 26.0f, 1.5f, bCol);
                addTextCentered(data.damageStatusBanner, cx, by + 4.0f, 0.74f, bCol);
            }

            const bool guidanceCardMatchesRunway = data.landingGuidance.active &&
                (data.approach.airportCode == data.landingGuidance.airportCode) &&
                (data.approach.runwayDesignator == data.landingGuidance.runwayPairDesignator);
            const bool cockpitMinimalHud = data.cockpitView && !data.showCockpitHudOverlay;
            const bool suppressApproachCard = data.landingGuidance.active &&
                (cockpitMinimalHud || data.landingGuidance.wrongDirection ||
                 data.landingGuidance.pastThreshold || !guidanceCardMatchesRunway);
            if (data.approach.runwayDetected && !data.settingsMenuOpen && !suppressApproachCard) {
                const RunwayApproachState& ap = data.approach;
                const IlsTelemetry& ils = data.ilsTel;
                const bool showIls = ils.hasSignal;
                const float appY = (topAlertActive ? 156.0f : (data.damageStatusBanner.empty() ? 94.0f : 124.0f)) + alertShiftY;
                const float appW = 492.0f;
                const float appH = showIls ? 88.0f : 66.0f;
                const bool anyWarn = ap.gearUpWarning || ap.misalignedWarning || ap.offCenterlineWarning ||
                                     ap.tooHighWarning || ap.tooLowWarning || ap.excessiveSpeedWarning ||
                                     ap.highSinkWarning || ap.highBankWarning || ils.signalLostWarning;
                const glm::vec4 borderCol = ap.gearUpWarning ? alertRed : (anyWarn ? warnAmber : hudCyan);

                addRect(cx - appW * 0.5f, appY, appW, appH, glm::vec4(0.02f, 0.08f, 0.12f, 0.80f));
                addRectOutline(cx - appW * 0.5f, appY, appW, appH, 1.4f, borderCol);

                if (showIls) {
                    std::snprintf(buf, sizeof(buf), "ILS %s %s [CRS %03.0f] | %s | THR %4.0f m",
                                  ils.airportCode.c_str(),
                                  ils.runwayDesignator.c_str(),
                                  ils.courseDeg,
                                  ils.statusLabel.c_str(),
                                  std::max(0.0f, ils.distToThresholdM));
                } else {
                    std::snprintf(buf, sizeof(buf), "RUNWAY DETECTED: %s %s  [THR %4.0f m]",
                                  ap.airportCode.c_str(),
                                  ap.runwayDesignator.c_str(),
                                  std::max(0.0f, ap.distanceToThresholdM));
                }
                addTextCentered(buf, cx, appY + 5.0f, 0.66f, (ils.locCaptured && ils.gsCaptured) ? hudGreen : hudCyan);

                const char clSide = (ap.centerlineDeviationM >= 0.0f) ? 'R' : 'L';
                std::snprintf(buf, sizeof(buf), "APP SPD %3.0f KTS  |  VS %+5.1f M/S  |  CL DEV %c%4.1f M",
                              data.speedMps * 1.94384f,
                              data.verticalSpeedMps,
                              clSide,
                              std::abs(ap.centerlineDeviationM));
                addTextCentered(buf, cx, appY + 25.0f, 0.62f, hudGreen);

                std::string cue;
                glm::vec4 cueCol = hudGreen;
                auto appendCue = [&](const std::string& s) {
                    if (!cue.empty()) cue += " | ";
                    cue += s;
                };
                if (ap.gearUpWarning) {
                    appendCue("LOWER GEAR [L]");
                    cueCol = alertRed;
                }
                if (ap.misalignedWarning || ap.offCenterlineWarning) {
                    appendCue("ALIGN WITH RUNWAY");
                    if (cueCol != alertRed) cueCol = warnAmber;
                }
                if (ap.tooHighWarning) {
                    appendCue("TOO HIGH");
                    if (cueCol != alertRed) cueCol = warnAmber;
                } else if (ap.tooLowWarning) {
                    appendCue("TOO LOW");
                    cueCol = alertRed;
                }
                if (ap.excessiveSpeedWarning) {
                    appendCue("REDUCE SPD");
                    if (cueCol != alertRed) cueCol = warnAmber;
                }
                if (ap.highSinkWarning) {
                    appendCue("HIGH SINK");
                    if (cueCol != alertRed) cueCol = warnAmber;
                }
                if (cue.empty()) {
                    cue = (ils.inFlareWindow || ap.onRunwayFootprintXZ) ? "MINIMUMS - MANUAL FLARE" : "ALIGNED ON 3.0 DEG GLIDESLOPE";
                }
                addTextCentered(cue, cx, appY + 45.0f, 0.64f, cueCol);

                if (showIls) {
                    // HUD Localizer & Glideslope Deviation Indicators
                    const glm::vec4 cMag(0.96f, 0.40f, 0.92f, 1.0f);
                    std::snprintf(buf, sizeof(buf), "LOC %+.1fD | G/S %+.1fD (REC %+.0f FPM) | [F3]APR [F11]RWY",
                                  ils.locDevDots, ils.gsDevDots, ils.recommendedSinkFpm);
                    addTextCentered(buf, cx, appY + 66.0f, 0.56f, (ils.locCaptured && ils.gsCaptured) ? hudGreen : cMag);
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 7. Interactive Weather Selector Bar (Keys 1-6 / 0 or Mouse Click)
    // ------------------------------------------------------------------------
    if (fullHud) {
    float wxStartX = 0.0f, wxY = 0.0f, wxW = 0.0f, wxH = 0.0f, wxGap = 0.0f;
    getWeatherBarLayout(screenWidth, screenHeight, wxStartX, wxY, wxW, wxH, wxGap);
    const float btnLabelScale = std::min(0.68f, 0.68f * (wxW / 94.0f));

    static const char* kBtnLabels[7] = {
        "[1] SUN", "[2] CLD", "[3] RN", "[4] FOG", "[5] STM", "[6] SNW", "[0] AUTO"
    };
    for (int i = 0; i < 7; ++i) {
        const float bx = wxStartX + static_cast<float>(i) * (wxW + wxGap);
        const bool isSelected = (i < 6)
            ? (static_cast<int>(data.weatherType) == i)
            : data.autoWeather;
        addRect(bx, wxY, wxW, wxH, isSelected ? activePillBg : panelBg);
        addRectOutline(bx, wxY, wxW, wxH, isSelected ? 1.8f : 1.0f, isSelected ? hudCyan : hudDim);
        addTextCentered(kBtnLabels[i], bx + wxW * 0.5f, wxY + 5.0f, btnLabelScale, isSelected ? hudCyan : hudGreen);
    }
    }

    // ------------------------------------------------------------------------
    // 7B. Automatic HAAB Landing Guidance (available in chase and cockpit views)
    // ------------------------------------------------------------------------
    if (!data.settingsMenuOpen && !data.crashed) {
        const bool cockpitMinimalHud = data.cockpitView && !data.showCockpitHudOverlay;
        renderLandingGuidancePanel(data.landingGuidance, screenWidth, screenHeight, cockpitMinimalHud);
    }

    // ------------------------------------------------------------------------
    // 8. Interactive Graphics & Audio Settings Overlay Panel (Toggle: F1 / M / Click)
    // ------------------------------------------------------------------------
    if (data.settingsMenuOpen) {
        float px = 0.0f, py = 0.0f, pw = 0.0f, ph = 0.0f;
        getSettingsPanelLayout(screenWidth, screenHeight, px, py, pw, ph);
        const glm::vec4 modalBg(0.02f, 0.07f, 0.11f, 0.90f);
        addRect(px, py, pw, ph, modalBg);
        addRectOutline(px, py, pw, ph, 2.0f, hudCyan);

        if (data.settingsTab == 0) {
            std::snprintf(buf, sizeof(buf), "SETTINGS  [%s]",
                          GraphicsSettings::getPresetName(data.graphics.preset));
        } else {
            std::snprintf(buf, sizeof(buf), "AUDIO MIXER  [%s]",
                          data.graphics.audioMuted ? "MUTED" : "ACTIVE");
        }
        addText(buf, px + 22.0f, py + 12.0f, 0.86f, hudCyan);

        // Header Tabs: [GRAPHICS] | [AUDIO]
        {
            const float tabW = 92.0f;
            const float tabH = 22.0f;
            const float tabY = py + 10.0f;
            const float tab1X = px + pw - 214.0f;
            const float tab2X = px + pw - 114.0f;
            const bool gAct = (data.settingsTab == 0);
            const bool aAct = (data.settingsTab == 1);
            addRect(tab1X, tabY, tabW, tabH, gAct ? activePillBg : panelBg);
            addRectOutline(tab1X, tabY, tabW, tabH, gAct ? 1.6f : 1.0f, gAct ? hudCyan : hudDim);
            addTextCentered("GRAPHICS", tab1X + tabW * 0.5f, tabY + 4.0f, 0.64f, gAct ? hudCyan : hudGreen);

            addRect(tab2X, tabY, tabW, tabH, aAct ? activePillBg : panelBg);
            addRectOutline(tab2X, tabY, tabW, tabH, aAct ? 1.6f : 1.0f, aAct ? hudCyan : hudDim);
            addTextCentered("AUDIO", tab2X + tabW * 0.5f, tabY + 4.0f, 0.64f, aAct ? hudCyan : hudGreen);
        }

        addLine(px + 14.0f, py + 38.0f, px + pw - 14.0f, py + 38.0f, 1.2f, hudDim);

        if (data.settingsTab == 0) {
            // Quality Preset selector row
            addText("QUALITY PRESET", px + 22.0f, py + 48.0f, 0.72f, hudGreen);
            static const char* kPresetShort[4] = { "LOW", "MED", "HIGH", "ULTRA" };
            const float presetY = py + 44.0f;
            const float presetH = 26.0f;
            const float presetGap = 8.0f;
            const float presetStartX = px + 185.0f;
            const float presetW = (pw - 205.0f - 3.0f * presetGap) * 0.25f;
            for (int i = 0; i < 4; ++i) {
                const float rx = presetStartX + static_cast<float>(i) * (presetW + presetGap);
                const bool sel = (static_cast<int>(data.graphics.preset) == i);
                addRect(rx, presetY, presetW, presetH, sel ? activePillBg : panelBg);
                addRectOutline(rx, presetY, presetW, presetH, sel ? 1.8f : 1.0f, sel ? hudCyan : hudDim);
                addTextCentered(kPresetShort[i], rx + presetW * 0.5f, presetY + 5.0f, 0.68f, sel ? hudCyan : hudGreen);
            }

            // 9 individual option rows (0..7 Graphics, 8 = Crash Mode)
            const char* kRowNames[9] = {
                "TEXTURE QUALITY",
                "SHADOW QUALITY",
                "ANTI-ALIASING",
                "ANISOTROPIC FLT",
                "VIEW DISTANCE",
                "WEATHER EFFECTS",
                "VEGETATION DENSITY",
                "WINDOW RESOLUTION",
                "CRASH MODE"
            };
            std::string rowValues[9] = {
                std::string(GraphicsSettings::getTierLabel(data.graphics.textureQuality)) + " (" + std::to_string(data.graphics.getTextureResolution()) + ")",
                std::string(GraphicsSettings::getShadowLabel(data.graphics.shadowQuality)) +
                    (data.graphics.shadowQuality > 0 ? (" (" + std::to_string(data.graphics.getShadowMapResolution()) + "x" + std::to_string(data.graphics.getShadowCascadeCount()) + ")") : ""),
                GraphicsSettings::getMsaaLabel(data.graphics.msaaSamples),
                GraphicsSettings::getAnisoLabel(data.graphics.anisotropyLevel),
                GraphicsSettings::getTierLabel(data.graphics.viewDistanceLevel),
                GraphicsSettings::getTierLabel(data.graphics.weatherEffectsLevel),
                GraphicsSettings::getTierLabel(data.graphics.vegetationDensityLevel),
                GraphicsSettings::getResolutionLabel(data.graphics.resolutionIndex),
                data.crashMode ? "ON" : "OFF"
            };

            const float rowStartY = py + 86.0f;
            const float rowStepY = 32.0f;
            const float leftArrowX = px + pw - 216.0f;
            const float rightArrowX = px + pw - 50.0f;
            const float arrowW = 30.0f;
            const float arrowH = 24.0f;
            const float valCenterX = 0.5f * (leftArrowX + arrowW + rightArrowX);

            for (int r = 0; r < 9; ++r) {
                const float ry = rowStartY + static_cast<float>(r) * rowStepY;
                const bool isCrashRow = (r == 8);
                addRect(px + 18.0f, ry - 2.0f, pw - 36.0f, arrowH + 4.0f,
                        isCrashRow ? glm::vec4(0.06f, 0.14f, 0.16f, 0.65f) : glm::vec4(0.04f, 0.11f, 0.16f, 0.45f));
                addText(kRowNames[r], px + 26.0f, ry + 3.0f, 0.72f, isCrashRow ? hudCyan : hudGreen);

                addRect(leftArrowX, ry, arrowW, arrowH, panelBg);
                addRectOutline(leftArrowX, ry, arrowW, arrowH, 1.2f, hudDim);
                addTextCentered("<", leftArrowX + arrowW * 0.5f, ry + 4.0f, 0.74f, hudCyan);

                const glm::vec4 valCol = isCrashRow ? (data.crashMode ? hudGreen : warnAmber) : hudCyan;
                addTextCentered(rowValues[r], valCenterX, ry + 4.0f, 0.72f, valCol);

                addRect(rightArrowX, ry, arrowW, arrowH, panelBg);
                addRectOutline(rightArrowX, ry, arrowW, arrowH, 1.2f, hudDim);
                addTextCentered(">", rightArrowX + arrowW * 0.5f, ry + 4.0f, 0.74f, hudCyan);
            }
        } else {
            // Audio Mixer Controls (7 rows: Mute + Master/Engine/Env/Weather/Warning/Cockpit)
            const char* kAudioNames[7] = {
                "AUDIO OUTPUT [F6]",
                "MASTER VOLUME",
                "ENGINE VOLUME",
                "ENVIRONMENT VOL",
                "WEATHER VOLUME",
                "WARNING VOLUME",
                "COCKPIT ACOUSTICS"
            };
            const float vols[6] = {
                data.graphics.masterVolume,
                data.graphics.engineVolume,
                data.graphics.environmentVolume,
                data.graphics.weatherVolume,
                data.graphics.warningVolume,
                data.graphics.cockpitVolume
            };

            const float rowStartY = py + 56.0f;
            const float rowStepY = 38.0f;
            const float leftArrowX = px + pw - 216.0f;
            const float rightArrowX = px + pw - 50.0f;
            const float arrowW = 30.0f;
            const float arrowH = 26.0f;
            const float valCenterX = 0.5f * (leftArrowX + arrowW + rightArrowX);

            for (int r = 0; r < 7; ++r) {
                const float ry = rowStartY + static_cast<float>(r) * rowStepY;
                const bool isMuteRow = (r == 0);
                addRect(px + 18.0f, ry - 2.0f, pw - 36.0f, arrowH + 4.0f,
                        isMuteRow ? glm::vec4(0.06f, 0.14f, 0.16f, 0.65f) : glm::vec4(0.04f, 0.11f, 0.16f, 0.45f));
                addText(kAudioNames[r], px + 26.0f, ry + 4.0f, 0.72f, isMuteRow ? hudCyan : hudGreen);

                addRect(leftArrowX, ry, arrowW, arrowH, panelBg);
                addRectOutline(leftArrowX, ry, arrowW, arrowH, 1.2f, hudDim);
                addTextCentered("<", leftArrowX + arrowW * 0.5f, ry + 5.0f, 0.74f, hudCyan);

                std::string valStr;
                glm::vec4 valCol = hudCyan;
                if (isMuteRow) {
                    valStr = data.graphics.audioMuted ? "MUTED" : "ACTIVE";
                    valCol = data.graphics.audioMuted ? warnAmber : hudGreen;
                } else {
                    const int pct = static_cast<int>(std::round(vols[r - 1] * 100.0f));
                    std::snprintf(buf, sizeof(buf), "%d%%", pct);
                    valStr = buf;
                    // Draw crisp volume fill bar behind percentage
                    const float barX = leftArrowX + arrowW + 8.0f;
                    const float barW = rightArrowX - barX - 8.0f;
                    addRect(barX, ry + 18.0f, barW, 4.0f, glm::vec4(0.05f, 0.14f, 0.18f, 0.8f));
                    addRect(barX, ry + 18.0f, barW * std::clamp(vols[r - 1], 0.0f, 1.0f), 4.0f, hudCyan);
                }
                addTextCentered(valStr, valCenterX, ry + 3.0f, 0.70f, valCol);

                addRect(rightArrowX, ry, arrowW, arrowH, panelBg);
                addRectOutline(rightArrowX, ry, arrowW, arrowH, 1.2f, hudDim);
                addTextCentered(">", rightArrowX + arrowW * 0.5f, ry + 5.0f, 0.74f, hudCyan);
            }
        }

        // Footer buttons
        const float footY = py + ph - 40.0f;
        addRect(px + 24.0f, footY, 186.0f, 26.0f, panelBg);
        addRectOutline(px + 24.0f, footY, 186.0f, 26.0f, 1.2f, warnAmber);
        addTextCentered("RESET DEFAULTS", px + 117.0f, footY + 5.0f, 0.68f, warnAmber);

        addRect(px + pw - 166.0f, footY, 142.0f, 26.0f, activePillBg);
        addRectOutline(px + pw - 166.0f, footY, 142.0f, 26.0f, 1.4f, hudCyan);
        addTextCentered("CLOSE [F1]", px + pw - 95.0f, footY + 5.0f, 0.68f, hudCyan);
    }

    // ------------------------------------------------------------------------
    // 8B. Aircraft Crashed Summary Overlay (with Restart Flight & Exit)
    // ------------------------------------------------------------------------
    if (data.crashed && !data.settingsMenuOpen) {
        float ox = 0.0f, oy = 0.0f, ow = 0.0f, oh = 0.0f;
        getCrashOverlayLayout(screenWidth, screenHeight, ox, oy, ow, oh);
        addRect(ox, oy, ow, oh, glm::vec4(0.08f, 0.02f, 0.03f, 0.86f));
        addRectOutline(ox, oy, ow, oh, 2.2f, alertRed);

        addTextCentered("AIRCRAFT CRASHED", ox + ow * 0.5f, oy + 16.0f, 1.18f, alertRed);
        addLine(ox + 18.0f, oy + 48.0f, ox + ow - 18.0f, oy + 48.0f, 1.2f, alertRed);

        const std::string causeStr = std::string("CAUSE: ") + (data.crashReason.empty() ? "CRITICAL IMPACT" : data.crashReason);
        addTextCentered(causeStr, ox + ow * 0.5f, oy + 62.0f, 0.78f, warnAmber);

        std::snprintf(buf, sizeof(buf), "IMPACT SPEED: %3.0f KTS   |   HEALTH: 0%%   |   ENG: FAILED",
                      data.crashImpactSpeedKts);
        addTextCentered(buf, ox + ow * 0.5f, oy + 92.0f, 0.70f, hudCyan);

        const float btnY = oy + oh - 46.0f;
        const float btnH = 30.0f;
        const float btnW = (ow - 60.0f) * 0.5f;
        const float rX = ox + 22.0f;
        const float eX = ox + ow - 22.0f - btnW;

        addRect(rX, btnY, btnW, btnH, activePillBg);
        addRectOutline(rX, btnY, btnW, btnH, 1.6f, hudGreen);
        addTextCentered("[ENTER] RESTART FLIGHT", rX + btnW * 0.5f, btnY + 6.0f, 0.70f, hudGreen);

        addRect(eX, btnY, btnW, btnH, glm::vec4(0.22f, 0.05f, 0.05f, 0.88f));
        addRectOutline(eX, btnY, btnW, btnH, 1.6f, alertRed);
        addTextCentered("[ESC] EXIT", eX + btnW * 0.5f, btnY + 6.0f, 0.70f, alertRed);
    }

    if (data.cockpitView && !data.cockpitHoverHint.empty() && !data.settingsMenuOpen && !data.crashed) {
        const float hw = std::max(240.0f, measureTextWidth(data.cockpitHoverHint, 0.72f) + 28.0f);
        addRect(cx - hw * 0.5f, H - 68.0f, hw, 24.0f, activePillBg);
        addRectOutline(cx - hw * 0.5f, H - 68.0f, hw, 24.0f, 1.4f, hudCyan);
        addTextCentered(data.cockpitHoverHint, cx, H - 64.0f, 0.72f, hudCyan);
    }

    // ------------------------------------------------------------------------
    // 9. Bottom Controls Quick-Reference Bar
    // ------------------------------------------------------------------------
    const std::string legend = data.cockpitView
        ? "W/S/A/D/Q/E:FLY SPC:BRK \\:PRKBRK ,/.:FLAPS L:GEAR | /'7~HM/END:LTS I/O:ENG F8:FUEL U/X/F3:AP TAB:MFD F1:SET F2:CRASH"
        : "W/S/A/D/Q/E:FLY PGUP/DN:THR SPC:BRK \\:PRKBRK L:GEAR /'7:LTS C:CAM I/O:ENG U/X/F3:AP F6:MUTE F1:SET F2:CRASH ESC";
    const float barW = std::min(1180.0f, std::max(320.0f, W - 40.0f));
    const float legendScale = 0.60f * (barW / 1180.0f);
    addRect(cx - barW * 0.5f, H - 36.0f, barW, 26.0f, panelBg);
    addTextCentered(legend, cx, H - 32.0f, legendScale, hudDim);

    // ------------------------------------------------------------------------
    // Upload batched HUD geometry & draw in one pass
    // ------------------------------------------------------------------------
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    m_hudShader.use();
    const glm::mat4 ortho = glm::ortho(0.0f, W, H, 0.0f, -1.0f, 1.0f);
    m_hudShader.setMat4("uProjection", ortho);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    m_hudShader.setInt("uFontAtlas", 0);

    m_vboParity ^= 1;
    const int b = m_vboParity;
    glBindVertexArray(m_vao[b]);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo[b]);
    const size_t requiredBytes = m_vertices.size() * sizeof(HudVertex);
    if (requiredBytes > m_vboCapacityBytes[b]) {
        m_vboCapacityBytes[b] = requiredBytes * 2;
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(m_vboCapacityBytes[b]), nullptr, GL_STREAM_DRAW);
    }
    if (requiredBytes > 0) {
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(requiredBytes), m_vertices.data());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_vertices.size()));
    }

    glBindVertexArray(0);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
}
