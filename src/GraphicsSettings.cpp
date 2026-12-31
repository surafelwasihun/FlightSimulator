#include "GraphicsSettings.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>

GraphicsSettings GraphicsSettings::fromPreset(QualityPreset preset, int keepResolutionIdx) {
    GraphicsSettings s;
    s.resolutionIndex = std::clamp(keepResolutionIdx, 0, 2);
    s.applyPreset(preset);
    return s;
}

void GraphicsSettings::applyPreset(QualityPreset newPreset) {
    if (newPreset == QualityPreset::Custom) {
        preset = QualityPreset::Custom;
        return;
    }
    preset = newPreset;
    switch (newPreset) {
    case QualityPreset::Low:
        textureQuality = 0;
        shadowQuality = 0;
        msaaSamples = 0;
        anisotropyLevel = 1;
        viewDistanceLevel = 0;
        weatherEffectsLevel = 0;
        vegetationDensityLevel = 0;
        break;
    case QualityPreset::Medium:
        textureQuality = 1;
        shadowQuality = 2;
        msaaSamples = 2;
        anisotropyLevel = 4;
        viewDistanceLevel = 1;
        weatherEffectsLevel = 1;
        vegetationDensityLevel = 1;
        break;
    case QualityPreset::High:
        // Tuned defaults for NVIDIA GTX 1050 Ti Max-Q (4 GB VRAM, 8 GB RAM)
        textureQuality = 2;
        shadowQuality = 3;
        msaaSamples = 2;
        anisotropyLevel = 8;
        viewDistanceLevel = 2;
        weatherEffectsLevel = 2;
        vegetationDensityLevel = 2;
        break;
    case QualityPreset::Ultra:
        textureQuality = 3;
        shadowQuality = 4;
        msaaSamples = 4;
        anisotropyLevel = 16;
        viewDistanceLevel = 3;
        weatherEffectsLevel = 3;
        vegetationDensityLevel = 3;
        break;
    default:
        break;
    }
}

void GraphicsSettings::resetAudioDefaults() {
    audioMuted = false;
    masterVolume = 0.80f;
    engineVolume = 0.85f;
    environmentVolume = 0.75f;
    weatherVolume = 0.80f;
    warningVolume = 0.90f;
    cockpitVolume = 0.70f;
}

void GraphicsSettings::markCustomIfModified() {
    for (int i = 0; i < 4; ++i) {
        const QualityPreset candidate = static_cast<QualityPreset>(i);
        const GraphicsSettings ref = fromPreset(candidate, resolutionIndex);
        if (textureQuality == ref.textureQuality &&
            shadowQuality == ref.shadowQuality &&
            msaaSamples == ref.msaaSamples &&
            anisotropyLevel == ref.anisotropyLevel &&
            viewDistanceLevel == ref.viewDistanceLevel &&
            weatherEffectsLevel == ref.weatherEffectsLevel &&
            vegetationDensityLevel == ref.vegetationDensityLevel) {
            preset = candidate;
            return;
        }
    }
    preset = QualityPreset::Custom;
}

int GraphicsSettings::getTargetWidth() const {
    switch (resolutionIndex) {
    case 1:  return 1600;
    case 2:  return 1920;
    default: return 1280;
    }
}

int GraphicsSettings::getTargetHeight() const {
    switch (resolutionIndex) {
    case 1:  return 900;
    case 2:  return 1080;
    default: return 720;
    }
}

int GraphicsSettings::getTextureResolution() const {
    switch (textureQuality) {
    case 0:  return 256;
    case 1:  return 512;
    default: return 1024;
    }
}

int GraphicsSettings::getShadowMapResolution() const {
    switch (shadowQuality) {
    case 1:
    case 2:  return 1024;
    case 3:
    case 4:  return 2048;
    default: return 0;
    }
}

int GraphicsSettings::getShadowCascadeCount() const {
    switch (shadowQuality) {
    case 0:  return 0;
    case 1:  return 1;
    case 2:
    case 3:  return 2;
    default: return 3;
    }
}

int GraphicsSettings::getShadowPcfTaps() const {
    switch (shadowQuality) {
    case 0:  return 0;
    case 1:  return 1;
    case 2:  return 3;
    case 3:  return 4;
    default: return 6;
    }
}

int GraphicsSettings::getLoadRadius() const {
    switch (viewDistanceLevel) {
    case 0:  return 3; // 7x7 grid (~3.3 km)
    case 1:  return 4; // 9x9 grid (~4.3 km)
    case 2:  return 4; // 9x9+1 lookahead grid with extended LOD & fog range
    default: return 5; // 11x11 grid (~5.3 km)
    }
}

int GraphicsSettings::getUnloadRadius() const {
    return (viewDistanceLevel >= 3) ? 6 : (getLoadRadius() + 2);
}

float GraphicsSettings::getFarPlaneMeters() const {
    switch (viewDistanceLevel) {
    case 0:  return 6200.0f;
    case 1:  return 8000.0f;
    case 2:  return 9200.0f;
    default: return 11200.0f;
    }
}

float GraphicsSettings::getLodDistanceScale() const {
    switch (viewDistanceLevel) {
    case 0:  return 0.72f;
    case 1:  return 0.92f;
    case 2:  return 1.12f;
    default: return 1.38f;
    }
}

float GraphicsSettings::getVegetationScale() const {
    switch (vegetationDensityLevel) {
    case 0:  return 0.40f;
    case 1:  return 0.72f;
    case 2:  return 1.00f;
    default: return 1.35f;
    }
}

float GraphicsSettings::getWeatherParticleScale() const {
    switch (weatherEffectsLevel) {
    case 0:  return 0.35f;
    case 1:  return 0.68f;
    case 2:  return 1.00f;
    default: return 1.45f;
    }
}

int GraphicsSettings::getCloudOctaves() const {
    switch (weatherEffectsLevel) {
    case 0:  return 2;
    case 1:  return 3;
    case 2:  return 4;
    default: return 5;
    }
}

const char* GraphicsSettings::getPresetName(QualityPreset p) {
    switch (p) {
    case QualityPreset::Low:    return "LOW";
    case QualityPreset::Medium: return "MEDIUM";
    case QualityPreset::High:   return "HIGH";
    case QualityPreset::Ultra:  return "ULTRA";
    case QualityPreset::Custom: return "CUSTOM";
    default:                    return "HIGH";
    }
}

const char* GraphicsSettings::getTierLabel(int level) {
    switch (std::clamp(level, 0, 3)) {
    case 0:  return "LOW";
    case 1:  return "MEDIUM";
    case 2:  return "HIGH";
    default: return "ULTRA";
    }
}

const char* GraphicsSettings::getShadowLabel(int shadowQ) {
    switch (std::clamp(shadowQ, 0, 4)) {
    case 0:  return "OFF";
    case 1:  return "LOW";
    case 2:  return "MEDIUM";
    case 3:  return "HIGH";
    default: return "ULTRA";
    }
}

const char* GraphicsSettings::getMsaaLabel(int samples) {
    if (samples >= 4) return "4X MSAA";
    if (samples >= 2) return "2X MSAA";
    return "OFF";
}

const char* GraphicsSettings::getAnisoLabel(int level) {
    if (level >= 16) return "16X";
    if (level >= 8)  return "8X";
    if (level >= 4)  return "4X";
    return "OFF";
}

const char* GraphicsSettings::getResolutionLabel(int resIdx) {
    switch (resIdx) {
    case 1:  return "1600x900";
    case 2:  return "1920x1080";
    default: return "1280x720";
    }
}

std::string GraphicsSettings::getDefaultConfigPath() {
#ifdef PROJECT_SOURCE_DIR
    return (std::filesystem::path(PROJECT_SOURCE_DIR) / "flight_settings.cfg").string();
#else
    return "flight_settings.cfg";
#endif
}

bool GraphicsSettings::loadFromFile(const std::string& path) {
    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }
    std::string line;
    bool loadedAny = false;
    while (std::getline(in, line)) {
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = line.substr(0, eq);
        const std::string val = line.substr(eq + 1);
        if (key == "crashMode") {
            crashMode = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "preset") {
            const int p = std::clamp(std::atoi(val.c_str()), 0, 4);
            preset = static_cast<QualityPreset>(p);
            if (p < 4) applyPreset(preset);
            loadedAny = true;
        } else if (key == "textureQuality") {
            textureQuality = std::clamp(std::atoi(val.c_str()), 0, 3);
            loadedAny = true;
        } else if (key == "shadowQuality") {
            shadowQuality = std::clamp(std::atoi(val.c_str()), 0, 4);
            loadedAny = true;
        } else if (key == "msaaSamples") {
            const int m = std::atoi(val.c_str());
            msaaSamples = (m >= 4) ? 4 : ((m >= 2) ? 2 : 0);
            loadedAny = true;
        } else if (key == "anisotropyLevel") {
            const int a = std::atoi(val.c_str());
            anisotropyLevel = (a >= 16) ? 16 : ((a >= 8) ? 8 : ((a >= 4) ? 4 : 1));
            loadedAny = true;
        } else if (key == "viewDistanceLevel") {
            viewDistanceLevel = std::clamp(std::atoi(val.c_str()), 0, 3);
            loadedAny = true;
        } else if (key == "weatherEffectsLevel") {
            weatherEffectsLevel = std::clamp(std::atoi(val.c_str()), 0, 3);
            loadedAny = true;
        } else if (key == "vegetationDensityLevel") {
            vegetationDensityLevel = std::clamp(std::atoi(val.c_str()), 0, 3);
            loadedAny = true;
        } else if (key == "resolutionIndex") {
            resolutionIndex = std::clamp(std::atoi(val.c_str()), 0, 2);
            loadedAny = true;
        } else if (key == "glassEffectsLevel") {
            glassEffectsLevel = std::clamp(std::atoi(val.c_str()), 0, 2);
            loadedAny = true;
        } else if (key == "aeroEffectsLevel") {
            aeroEffectsLevel = std::clamp(std::atoi(val.c_str()), 0, 2);
            loadedAny = true;
        } else if (key == "audioMuted") {
            audioMuted = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "masterVolume") {
            masterVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "engineVolume") {
            engineVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "environmentVolume") {
            environmentVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "weatherVolume") {
            weatherVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "warningVolume") {
            warningVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "cockpitVolume") {
            cockpitVolume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
            loadedAny = true;
        } else if (key == "gpsTrackUp") {
            gpsTrackUp = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "gpsZoomIndex") {
            gpsZoomIndex = std::clamp(std::atoi(val.c_str()), 0, 2);
            loadedAny = true;
        } else if (key == "extLightLanding") {
            extLightLanding = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "extLightTaxi") {
            extLightTaxi = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "extLightParking") {
            extLightParking = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "extLightNav") {
            extLightNav = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "extLightStrobe") {
            extLightStrobe = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "extLightBeacon") {
            extLightBeacon = (val != "0" && val != "false" && val != "OFF" && val != "off");
            loadedAny = true;
        } else if (key == "lastAircraft") {
            lastAircraftId = val;
            loadedAny = true;
        } else if (key == "startPositionMode") {
            // 0=Parked, 1=Runway, 2=Airborne; any other value resolves to Parked.
            const int loadedMode = std::atoi(val.c_str());
            startPositionMode = (loadedMode >= 0 && loadedMode <= 2) ? loadedMode : 0;
            loadedAny = true;
        } else if (key == "airborneStartAltitudeM") {
            airborneStartAltitudeM = std::clamp(static_cast<float>(std::atof(val.c_str())), 500.0f, 12000.0f);
            loadedAny = true;
        } else if (key == "airborneStartSpeedKts") {
            airborneStartSpeedKts = std::clamp(static_cast<float>(std::atof(val.c_str())), 80.0f, 600.0f);
            loadedAny = true;
        }
    }
    markCustomIfModified();
    return loadedAny;
}

bool GraphicsSettings::saveToFile(const std::string& path) const {
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }
    out << "crashMode=" << (crashMode ? 1 : 0) << "\n";
    out << "preset=" << static_cast<int>(preset) << "\n";
    out << "textureQuality=" << textureQuality << "\n";
    out << "shadowQuality=" << shadowQuality << "\n";
    out << "msaaSamples=" << msaaSamples << "\n";
    out << "anisotropyLevel=" << anisotropyLevel << "\n";
    out << "viewDistanceLevel=" << viewDistanceLevel << "\n";
    out << "weatherEffectsLevel=" << weatherEffectsLevel << "\n";
    out << "vegetationDensityLevel=" << vegetationDensityLevel << "\n";
    out << "resolutionIndex=" << resolutionIndex << "\n";
    out << "glassEffectsLevel=" << glassEffectsLevel << "\n";
    out << "aeroEffectsLevel=" << aeroEffectsLevel << "\n";
    out << "audioMuted=" << (audioMuted ? 1 : 0) << "\n";
    out << "masterVolume=" << masterVolume << "\n";
    out << "engineVolume=" << engineVolume << "\n";
    out << "environmentVolume=" << environmentVolume << "\n";
    out << "weatherVolume=" << weatherVolume << "\n";
    out << "warningVolume=" << warningVolume << "\n";
    out << "cockpitVolume=" << cockpitVolume << "\n";
    out << "gpsTrackUp=" << (gpsTrackUp ? 1 : 0) << "\n";
    out << "gpsZoomIndex=" << gpsZoomIndex << "\n";
    out << "extLightLanding=" << (extLightLanding ? 1 : 0) << "\n";
    out << "extLightTaxi=" << (extLightTaxi ? 1 : 0) << "\n";
    out << "extLightParking=" << (extLightParking ? 1 : 0) << "\n";
    out << "extLightNav=" << (extLightNav ? 1 : 0) << "\n";
    out << "extLightStrobe=" << (extLightStrobe ? 1 : 0) << "\n";
    out << "extLightBeacon=" << (extLightBeacon ? 1 : 0) << "\n";
    out << "lastAircraft=" << lastAircraftId << "\n";
    out << "startPositionMode=" << std::clamp(startPositionMode, 0, 2) << "\n";
    out << "airborneStartAltitudeM=" << airborneStartAltitudeM << "\n";
    out << "airborneStartSpeedKts=" << airborneStartSpeedKts << "\n";
    return out.good();
}
