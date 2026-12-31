#pragma once

#include "GpwsTypes.h"
#include "AircraftSpec.h"

#include <glm/glm.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

enum class SoundEnginePhase : uint8_t {
    Off = 0,
    Starting = 1,
    Running = 2,
    Shutdown = 3,
    Failed = 4
};

struct SoundEngineInput {
    SoundEnginePhase phase = SoundEnginePhase::Running;
    float spool01 = 0.42f;    // 0..1 turbine N1 spool fraction
    float health01 = 1.0f;    // 0..1 structural/mechanical health
    float throttle01 = 0.42f; // 0..1 throttle command
};

struct SoundSpatialSource {
    bool active = false;
    glm::vec3 relativePos{ 0.0f }; // Listener-relative world vector (m)
    float gain = 0.0f;             // Linear amplitude scale
    float refDistanceM = 180.0f;   // Attenuation reference distance
};

struct SoundFrameState {
    std::array<SoundEngineInput, 2> engines{}; // [0] = Left engine, [1] = Right engine

    float enginePitchScale = 1.0f; // Airframe engine tone (piston props sit higher, big fans lower)
    bool pistonProp = false;       // true = single piston-prop synthesis (Cessna 172), false = turbine fan synthesis
    EngineSoundProfile soundProfile = EngineSoundProfile::BizjetTurbofan; // Per-aircraft engine sound character
    float airspeedMps = 95.0f;
    float verticalSpeedMps = 0.0f;
    float aglAltitudeM = 120.0f;
    float gLoad = 1.0f;
    bool cockpitView = false;
    bool grounded = false;
    bool braking = false;
    bool gearMoving = false;
    bool gearDown = true;
    bool flapsMoving = false;
    int flapNotch = 0;

    float rainIntensity = 0.0f;
    float snowIntensity = 0.0f;
    float mistOpacity = 0.0f;
    float windSpeedMps = 5.0f;
    float turbulenceStrength = 0.0f;
    float lightningFlash = 0.0f;

    bool stallWarning = false;
    bool lowAltWarning = false;
    GpwsWarningType gpwsAlert = GpwsWarningType::None;
    bool gearWarning = false;
    bool overspeedWarning = false;
    bool collisionWarning = false;
    bool lowFuelWarning = false;
    bool engineFailWarning = false;

    glm::vec3 listenerRight{ 1.0f, 0.0f, 0.0f };
    SoundSpatialSource nearestAirport{};
    SoundSpatialSource aiTrafficJet{};
    SoundSpatialSource cityTraffic{};
    SoundSpatialSource forestWind{};
    SoundSpatialSource riverWater{};

    bool muted = false;
    float masterVolume = 0.80f;
    float engineVolume = 0.85f;
    float environmentVolume = 0.75f;
    float weatherVolume = 0.80f;
    float warningVolume = 0.90f;
    float cockpitVolume = 0.70f;
};

struct AudioChannelSnapshot {
    float totalRmsL = 0.0f;
    float totalRmsR = 0.0f;
    float engineRms = 0.0f;
    float airWindRms = 0.0f;
    float weatherRms = 0.0f;
    float environmentRmsL = 0.0f;
    float environmentRmsR = 0.0f;
    float warningRms = 0.0f;
    float dominantEngineFreqHz = 0.0f;
};

// Real-time procedural stereo 44.1 kHz PCM flight audio engine (winmm waveOut streaming)
// with twin-engine turbine synthesis, aerodynamic wind/cockpit acoustics, hydraulic gear/flaps,
// weather & thunder audio, 3D stereo-panned world ambience, and non-spamming avionics warnings.
class SoundSystem {
public:
    static constexpr uint32_t kSampleRate = 44100u;
    static constexpr uint32_t kNumChannels = 2u;
    static constexpr size_t kBufferFrames = 1024u;
    static constexpr size_t kNumBuffers = 4u;

    SoundSystem() = default;
    ~SoundSystem();

    SoundSystem(const SoundSystem&) = delete;
    SoundSystem& operator=(const SoundSystem&) = delete;

    // suppressHardwareOutput=true skips opening Windows waveOut (used for automated headless runs/tests)
    bool initialize(bool suppressHardwareOutput = false);
    void shutdown();

    void setMuted(bool muted);
    bool isMuted() const { return m_muted.load(std::memory_order_relaxed); }

    // Continuous simulation updates
    void update(float deltaTime);
    void updateFrameState(const SoundFrameState& state, float deltaTime);

    // Discrete flight, ground, mechanical, weather & warning events
    void playCrashExplosion();
    void playImpactScrape(float intensity);
    void playCollisionWarningTone();
    void triggerTouchdown(float sinkMps, bool onRunway);
    void triggerGearLock(bool lockedDown);
    void triggerFlapNotchClick(int newNotch);
    void triggerAutopilotDisconnect(bool emergency);
    void triggerEngineStart(int engineIdx);
    void triggerEngineShutdown(int engineIdx);
    void triggerEngineFailure(int engineIdx);
    void triggerF16CannonShot();
    void triggerF16FlareRelease();
    void triggerF16ChaffRelease();
    void triggerF16MissileLaunch();
    void triggerF16MissileExplosion();
    void triggerThunder(float panMinus1ToPlus1, float strength);
    void triggerBirdStrike(float severity01, bool engineHit, float panMinus1ToPlus1 = 0.0f);
    void triggerGpwsCallout(GpwsWarningType type);

    // Deterministic synchronous PCM mixer block synthesis (used both by waveOut feeder & offline tests)
    AudioChannelSnapshot renderMixBlock(float* interleavedStereoOut, size_t frameCount);
    double getActiveEnginePitchHz(int engineIdx) const;

    bool hasGpwsVoiceAssetLoaded(GpwsWarningType type) const;
    bool hasGpwsWavFileLoaded(GpwsWarningType type) const {
        const size_t idx = static_cast<size_t>(type);
        return (idx > 0u && idx < m_gpwsWavLoadedFromDisk.size()) && m_gpwsWavLoadedFromDisk[idx];
    }
    bool isGpwsVoicePlaying() const { return m_gpwsPlayingAtomic.load(std::memory_order_acquire); }
    GpwsWarningType getLastTriggeredGpws() const {
        return static_cast<GpwsWarningType>(m_lastGpwsAtomic.load(std::memory_order_acquire));
    }
    uint32_t getGpwsTriggerCount(GpwsWarningType type) const;

private:
    enum class OneShotKind : uint8_t {
        CrashExplosion = 0,
        ImpactScrape,
        TouchdownThud,
        GearLockClunk,
        FlapClick,
        ApDisconnectChime,
        EngineStartIgnition,
        EngineCutoff,
        EngineFailBang,
        ThunderClap,
        WarningStall,
        WarningGpws,
        WarningGearHorn,
        WarningOverspeed,
        WarningLowFuel,
        WarningEngineFail,
        WarningCollision,
        BirdImpact,
        F16CannonBurst,
        F16FlareRelease,
        F16ChaffRelease,
        F16MissileLaunch,
        F16MissileExplosion,
        AfterburnerKick
    };

    struct ActiveOneShot {
        OneShotKind kind = OneShotKind::FlapClick;
        float elapsedSec = 0.0f;
        float durationSec = 0.5f;
        float gain = 1.0f;
        float pan = 0.0f;
        float pitchScale = 1.0f;
        bool isWarningChannel = false;
        bool isWeatherChannel = false;
    };

    struct EngineSynthOsc {
        double corePhase = 0.0;
        double fanPhase = 0.0;
        double compressorPhase = 0.0;
        double starterPhase = 0.0;
        double lfoPhase = 0.0;
        float smoothedSpool = 0.42f;
        float lastFreqHz = 60.0f;
    };

    struct ActiveGpwsVoice {
        bool active = false;
        GpwsWarningType type = GpwsWarningType::None;
        int priority = 99;
        size_t sampleIndex = 0;
        bool fadingOut = false;
        float fadeGain = 1.0f;
        float preToneTime = 0.0f;
        float preToneDur = 0.0f;
    };

    void loadAllGpwsVoices();
    static bool loadWavMono44100(const std::string& resolvedPath, std::vector<float>& outSamples);
    static void synthesizeFallbackGpwsVoice(GpwsWarningType type, std::vector<float>& outSamples);

    void spawnOneShot(const ActiveOneShot& shot);
    void audioThreadLoop();

    static float nextNoise(uint32_t& rngState);
    static void panStereo(float pan, float& outL, float& outR);
    static float spatialAttenuation(const SoundSpatialSource& src, float& outPan, const glm::vec3& rightVec);

    std::atomic<bool> m_initialized{ false };
    std::atomic<bool> m_suppressHardware{ false };
    std::atomic<bool> m_muted{ false };
    std::atomic<bool> m_running{ false };

    std::mutex m_stateMutex;
    SoundFrameState m_targetState{};
    SoundFrameState m_synthState{};

    std::mutex m_eventMutex;
    std::vector<ActiveOneShot> m_pendingEvents;
    std::vector<ActiveOneShot> m_activeOneShots;
    std::vector<GpwsWarningType> m_pendingGpwsRequests;
    std::array<std::vector<float>, static_cast<size_t>(GpwsWarningType::Count)> m_gpwsVoiceBuffers{};
    std::array<bool, static_cast<size_t>(GpwsWarningType::Count)> m_gpwsWavLoadedFromDisk{};
    ActiveGpwsVoice m_activeGpws{};
    GpwsWarningType m_queuedGpws = GpwsWarningType::None;
    std::array<float, static_cast<size_t>(GpwsWarningType::Count)> m_gpwsTypeCooldowns{};
    std::array<std::atomic<uint32_t>, static_cast<size_t>(GpwsWarningType::Count)> m_gpwsTriggerCounts{};
    std::atomic<bool> m_gpwsPlayingAtomic{ false };
    std::atomic<uint8_t> m_lastGpwsAtomic{ 0 };

    std::array<EngineSynthOsc, 2> m_engineOsc{};
    double m_cockpitFanPhase = 0.0;
    double m_hydraulicPhase = 0.0;
    double m_jetIdlePhase = 0.0;
    uint32_t m_rngState = 0x5A17C0DEu;

    // Biquad / one-pole smoothing filter states for natural airflow, rain, forest, water & cockpit canopy
    float m_windLp1 = 0.0f;
    float m_windLp2 = 0.0f;
    float m_turbLp = 0.0f;
    float m_rainHpPrev = 0.0f;
    float m_rainHpOut = 0.0f;
    float m_rainLp = 0.0f;
    float m_rollLp = 0.0f;
    float m_brakeBp = 0.0f;
    float m_forestLp = 0.0f;
    float m_waterLp = 0.0f;
    float m_trafficLp = 0.0f;
    float m_canopyLpL = 0.0f;
    float m_canopyLpR = 0.0f;
    float m_engRoarLp = 0.0f; // Low-passed jet roar / afterburner rumble noise state

    // Anti-spam cooldown timers (main thread & audio state)
    float m_warningCooldown = 0.0f;
    float m_scrapeCooldown = 0.0f;
    float m_thunderCooldown = 0.0f;
    float m_stallCooldown = 0.0f;
    float m_gpwsCooldown = 0.0f;
    float m_gearWarnCooldown = 0.0f;
    float m_overspeedCooldown = 0.0f;
    float m_lowFuelCooldown = 0.0f;
    float m_engFailCooldown = 0.0f;
    float m_afterburnerCooldown = 0.0f;
    float m_prevAfterburner = 0.0f;
    float m_prevLightningFlash = 0.0f;
    bool m_prevGrounded = false;
    int m_prevFlapNotch = 0;

    // Opaque WinMM waveOut handles stored as void* to keep Windows headers out of SoundSystem.h
    void* m_waveOut = nullptr;
    void* m_waveEvent = nullptr;
    std::thread m_audioThread;
};
