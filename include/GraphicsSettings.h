#pragma once

#include <string>

enum class QualityPreset : int {
    Low = 0,
    Medium = 1,
    High = 2,
    Ultra = 3,
    Custom = 4
};

struct GraphicsSettings {
    QualityPreset preset = QualityPreset::High;

    int textureQuality = 2;        // 0=Low(256), 1=Med(512), 2=High(1024), 3=Ultra(1024+)
    int shadowQuality = 3;         // 0=Off, 1=Low(1024x1), 2=Med(1024x2), 3=High(2048x2), 4=Ultra(2048x3)
    int msaaSamples = 2;           // 0=Off, 2=2x, 4=4x
    int anisotropyLevel = 8;       // 1=Off, 4=4x, 8=8x, 16=16x
    int viewDistanceLevel = 2;     // 0=Low, 1=Medium, 2=High, 3=Ultra
    int weatherEffectsLevel = 2;   // 0=Low, 1=Medium, 2=High, 3=Ultra
    int vegetationDensityLevel = 2;// 0=Low(0.4x), 1=Med(0.7x), 2=High(1.0x), 3=Ultra(1.35x)
    int resolutionIndex = 0;       // 0=1280x720, 1=1600x900, 2=1920x1080
    int glassEffectsLevel = 2;     // Windshield rain/wipers/fog/ice: 0=Off, 1=Reduced, 2=Full
    int aeroEffectsLevel = 2;      // Vortices/contrails/condensation/airflow: 0=Off, 1=Reduced, 2=Full
    bool crashMode = true;         // Gameplay collision/damage/crash simulation (default ON)

    // Persistent audio mixer settings (independent of graphics preset classification)
    bool  audioMuted = false;
    float masterVolume = 0.80f;
    float engineVolume = 0.85f;
    float environmentVolume = 0.75f;
    float weatherVolume = 0.80f;
    float warningVolume = 0.90f;
    float cockpitVolume = 0.70f;

    // Persistent GPS navigation map preferences
    bool  gpsTrackUp = true;
    int   gpsZoomIndex = 1;        // 0=6km, 1=3km, 2=1.5km

    // Persistent Aircraft Exterior Light switch preferences
    bool  extLightLanding = true;
    bool  extLightTaxi    = false;
    bool  extLightParking = false;
    bool  extLightNav     = true;
    bool  extLightStrobe  = true;
        bool  extLightBeacon = true;

    // Last airframe chosen in the pre-flight selection menu
    std::string lastAircraftId = "bizjet";
    int startPositionMode = 0; // 0=parked, 1=runway, 2=airborne
    float airborneStartAltitudeM = 3000.0f;
    float airborneStartSpeedKts = 180.0f;


    static GraphicsSettings fromPreset(QualityPreset preset, int keepResolutionIdx = 0);
    void applyPreset(QualityPreset newPreset);
    void resetAudioDefaults();
    void markCustomIfModified();
    bool loadFromFile(const std::string& path);
    bool saveToFile(const std::string& path) const;
    static std::string getDefaultConfigPath();

    int getTargetWidth() const;
    int getTargetHeight() const;
    int getTextureResolution() const;
    int getShadowMapResolution() const;
    int getShadowCascadeCount() const;
    int getShadowPcfTaps() const;
    int getLoadRadius() const;
    int getUnloadRadius() const;
    float getFarPlaneMeters() const;
    float getLodDistanceScale() const;
    float getVegetationScale() const;
    float getWeatherParticleScale() const;
    int getCloudOctaves() const;
    bool isBloomEnabled() const { return weatherEffectsLevel >= 1; }
    bool isGlassEffectsEnabled() const { return glassEffectsLevel > 0; }
    bool isAeroEffectsEnabled() const { return aeroEffectsLevel > 0; }

    static const char* getPresetName(QualityPreset p);
    static const char* getTierLabel(int level);
    static const char* getShadowLabel(int shadowQ);
    static const char* getMsaaLabel(int samples);
    static const char* getAnisoLabel(int level);
    static const char* getResolutionLabel(int resIdx);
};
