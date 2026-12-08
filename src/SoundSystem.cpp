#include "SoundSystem.h"
#include "AssetPath.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr float kPiF = 3.14159265358979323846f;

inline float fastSoftClip(float x) {
    return std::tanh(x * 0.85f);
}

inline double wrapPhase(double p) {
    if (p >= kTwoPi) {
        p = std::fmod(p, kTwoPi);
    }
    return p;
}

} // namespace

SoundSystem::~SoundSystem() {
    shutdown();
}

float SoundSystem::nextNoise(uint32_t& rngState) {
    // Fast xorshift32 white noise in [-1, 1]
    rngState ^= rngState << 13;
    rngState ^= rngState >> 17;
    rngState ^= rngState << 5;
    const float u = static_cast<float>(rngState & 0x00FFFFFFu) / static_cast<float>(0x00FFFFFFu);
    return u * 2.0f - 1.0f;
}

void SoundSystem::panStereo(float pan, float& outL, float& outR) {
    const float p = std::clamp(pan, -1.0f, 1.0f);
    const float theta = (p + 1.0f) * (kPiF * 0.25f);
    outL = std::cos(theta);
    outR = std::sin(theta);
}

float SoundSystem::spatialAttenuation(const SoundSpatialSource& src, float& outPan, const glm::vec3& rightVec) {
    if (!src.active || src.gain <= 1e-4f) {
        outPan = 0.0f;
        return 0.0f;
    }
    const float dist = glm::length(src.relativePos);
    if (dist < 1e-3f) {
        outPan = 0.0f;
        return std::clamp(src.gain, 0.0f, 1.0f);
    }
    const glm::vec3 dir = src.relativePos / dist;
    outPan = std::clamp(glm::dot(dir, rightVec), -1.0f, 1.0f);
    const float rRef = std::max(25.0f, src.refDistanceM);
    const float normD = dist / rRef;
    const float atten = 1.0f / (1.0f + 0.55f * normD + 0.35f * normD * normD);
    return std::clamp(src.gain * atten, 0.0f, 1.0f);
}

bool SoundSystem::initialize(bool suppressHardwareOutput) {
    if (m_initialized.load(std::memory_order_acquire)) {
        return true;
    }

    loadAllGpwsVoices();
    m_suppressHardware.store(suppressHardwareOutput, std::memory_order_release);
    m_initialized.store(true, std::memory_order_release);

    if (suppressHardwareOutput) {
        return true;
    }

    HANDLE ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (!ev) {
        return false;
    }

    WAVEFORMATEX wfx{};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = static_cast<WORD>(kNumChannels);
    wfx.nSamplesPerSec = static_cast<DWORD>(kSampleRate);
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = static_cast<WORD>((wfx.nChannels * wfx.wBitsPerSample) / 8);
    wfx.nAvgBytesPerSec = wfx.nSamplesPerSec * wfx.nBlockAlign;
    wfx.cbSize = 0;

    HWAVEOUT hOut = nullptr;
    const MMRESULT openRes = waveOutOpen(
        &hOut,
        WAVE_MAPPER,
        &wfx,
        reinterpret_cast<DWORD_PTR>(ev),
        0,
        CALLBACK_EVENT
    );
    if (openRes != MMSYSERR_NOERROR || !hOut) {
        CloseHandle(ev);
        // Keep m_initialized=true so DSP offline rendering never crashes even on headless VMs without speakers
        return true;
    }

    m_waveEvent = ev;
    m_waveOut = hOut;
    m_running.store(true, std::memory_order_release);
    m_audioThread = std::thread(&SoundSystem::audioThreadLoop, this);
    return true;
}

void SoundSystem::shutdown() {
    m_running.store(false, std::memory_order_release);
    if (m_waveEvent) {
        SetEvent(reinterpret_cast<HANDLE>(m_waveEvent));
    }
    if (m_audioThread.joinable()) {
        m_audioThread.join();
    }
    if (m_waveOut) {
        HWAVEOUT hOut = reinterpret_cast<HWAVEOUT>(m_waveOut);
        waveOutReset(hOut);
        waveOutClose(hOut);
        m_waveOut = nullptr;
    }
    if (m_waveEvent) {
        CloseHandle(reinterpret_cast<HANDLE>(m_waveEvent));
        m_waveEvent = nullptr;
    }
    m_initialized.store(false, std::memory_order_release);
}

void SoundSystem::setMuted(bool muted) {
    m_muted.store(muted, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(m_stateMutex);
    m_targetState.muted = muted;
}

void SoundSystem::update(float deltaTime) {
    const float dt = std::max(0.0f, deltaTime);
    m_warningCooldown = std::max(0.0f, m_warningCooldown - dt);
    m_scrapeCooldown = std::max(0.0f, m_scrapeCooldown - dt);
    m_thunderCooldown = std::max(0.0f, m_thunderCooldown - dt);
    m_stallCooldown = std::max(0.0f, m_stallCooldown - dt);
    m_gpwsCooldown = std::max(0.0f, m_gpwsCooldown - dt);
    m_gearWarnCooldown = std::max(0.0f, m_gearWarnCooldown - dt);
    m_overspeedCooldown = std::max(0.0f, m_overspeedCooldown - dt);
    m_lowFuelCooldown = std::max(0.0f, m_lowFuelCooldown - dt);
    m_engFailCooldown = std::max(0.0f, m_engFailCooldown - dt);
    for (float& cd : m_gpwsTypeCooldowns) {
        cd = std::max(0.0f, cd - dt);
    }
}

void SoundSystem::updateFrameState(const SoundFrameState& state, float deltaTime) {
    update(deltaTime);

    // Edge-trigger thunder whenever a new lightning flash occurs during stormy weather
    if (state.lightningFlash > 0.78f && m_prevLightningFlash <= 0.78f && m_thunderCooldown <= 0.0f) {
        const float pan = std::clamp(std::sin(state.airspeedMps * 0.37f + state.lightningFlash * 3.1f) * 0.72f, -0.85f, 0.85f);
        triggerThunder(pan, std::clamp(0.70f + state.turbulenceStrength * 0.45f, 0.55f, 1.15f));
        m_thunderCooldown = 2.6f;
    }
    m_prevLightningFlash = state.lightningFlash;

    // Non-spamming prioritized flight warnings with explicit per-alert cadence
    if (!state.muted && !m_muted.load(std::memory_order_relaxed)) {
        GpwsWarningType gpwsReq = state.gpwsAlert;
        if (gpwsReq == GpwsWarningType::None && state.lowAltWarning) {
            gpwsReq = GpwsWarningType::PullUp;
        }
        if (gpwsReq != GpwsWarningType::None) {
            const size_t gi = static_cast<size_t>(gpwsReq);
            if (gi < m_gpwsTypeCooldowns.size() && m_gpwsTypeCooldowns[gi] <= 0.0f) {
                triggerGpwsCallout(gpwsReq);
                m_gpwsTypeCooldowns[gi] = (getGpwsPriority(gpwsReq) <= 3) ? 2.50f : 3.40f;
            }
        }

        if (state.stallWarning && m_stallCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningStall;
            s.durationSec = 0.44f;
            s.gain = 0.78f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_stallCooldown = 1.15f;
        } else if (state.gearWarning && gpwsReq != GpwsWarningType::TooLowGear && m_gearWarnCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningGearHorn;
            s.durationSec = 0.52f;
            s.gain = 0.72f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_gearWarnCooldown = 2.15f;
        } else if (state.overspeedWarning && m_overspeedCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningOverspeed;
            s.durationSec = 0.38f;
            s.gain = 0.70f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_overspeedCooldown = 1.35f;
        } else if (state.engineFailWarning && m_engFailCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningEngineFail;
            s.durationSec = 0.50f;
            s.gain = 0.76f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_engFailCooldown = 2.60f;
        } else if (state.lowFuelWarning && m_lowFuelCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningLowFuel;
            s.durationSec = 0.42f;
            s.gain = 0.65f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_lowFuelCooldown = 2.80f;
        } else if (state.collisionWarning && gpwsReq == GpwsWarningType::None && m_warningCooldown <= 0.0f) {
            ActiveOneShot s;
            s.kind = OneShotKind::WarningCollision;
            s.durationSec = 0.42f;
            s.gain = 0.72f;
            s.isWarningChannel = true;
            spawnOneShot(s);
            m_warningCooldown = 1.55f;
        }
    }

    if (state.flapNotch != m_prevFlapNotch) {
        triggerFlapNotchClick(state.flapNotch);
        m_prevFlapNotch = state.flapNotch;
    }

    {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        m_targetState = state;
        m_targetState.muted = state.muted || m_muted.load(std::memory_order_relaxed);
    }
}

void SoundSystem::spawnOneShot(const ActiveOneShot& shot) {
    if (!m_initialized.load(std::memory_order_relaxed)) {
        return;
    }
    std::lock_guard<std::mutex> lock(m_eventMutex);
    if (m_pendingEvents.size() < 48u) {
        m_pendingEvents.push_back(shot);
    }
}

void SoundSystem::playCrashExplosion() {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::CrashExplosion;
    s.durationSec = 1.45f;
    s.gain = 1.00f;
    s.isWarningChannel = true;
    spawnOneShot(s);
}

void SoundSystem::playImpactScrape(float intensity) {
    if (m_muted.load(std::memory_order_relaxed) || m_scrapeCooldown > 0.0f) return;
    ActiveOneShot s;
    s.kind = OneShotKind::ImpactScrape;
    s.durationSec = 0.48f;
    s.gain = std::clamp(intensity, 0.25f, 1.00f);
    s.isWarningChannel = true;
    spawnOneShot(s);
    m_scrapeCooldown = 0.24f;
}

void SoundSystem::playCollisionWarningTone() {
    if (m_muted.load(std::memory_order_relaxed) || m_warningCooldown > 0.0f) return;
    ActiveOneShot s;
    s.kind = OneShotKind::WarningCollision;
    s.durationSec = 0.42f;
    s.gain = 0.74f;
    s.isWarningChannel = true;
    spawnOneShot(s);
    m_warningCooldown = 1.60f;
}

void SoundSystem::triggerTouchdown(float sinkMps, bool onRunway) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::TouchdownThud;
    s.durationSec = onRunway ? 0.38f : 0.54f;
    s.gain = std::clamp(0.42f + std::abs(sinkMps) * 0.10f, 0.40f, 1.00f);
    s.pitchScale = onRunway ? 1.0f : 0.82f;
    s.isWarningChannel = false;
    spawnOneShot(s);
}

void SoundSystem::triggerGearLock(bool lockedDown) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::GearLockClunk;
    s.durationSec = 0.26f;
    s.gain = 0.65f;
    s.pitchScale = lockedDown ? 1.0f : 1.18f;
    spawnOneShot(s);
}

void SoundSystem::triggerFlapNotchClick(int newNotch) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::FlapClick;
    s.durationSec = 0.14f;
    s.gain = 0.48f;
    s.pitchScale = 0.85f + static_cast<float>(std::clamp(newNotch, 0, 3)) * 0.12f;
    spawnOneShot(s);
}

void SoundSystem::triggerAutopilotDisconnect(bool emergency) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::ApDisconnectChime;
    s.durationSec = emergency ? 0.65f : 0.42f;
    s.gain = emergency ? 0.88f : 0.70f;
    s.pitchScale = emergency ? 1.12f : 1.0f;
    s.isWarningChannel = true;
    spawnOneShot(s);
}

void SoundSystem::triggerEngineStart(int engineIdx) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::EngineStartIgnition;
    s.durationSec = 1.60f;
    s.gain = 0.72f;
    s.pan = (engineIdx == 0) ? -0.25f : 0.25f;
    spawnOneShot(s);
}

void SoundSystem::triggerEngineShutdown(int engineIdx) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::EngineCutoff;
    s.durationSec = 0.75f;
    s.gain = 0.58f;
    s.pan = (engineIdx == 0) ? -0.25f : 0.25f;
    spawnOneShot(s);
}

void SoundSystem::triggerEngineFailure(int engineIdx) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::EngineFailBang;
    s.durationSec = 0.92f;
    s.gain = 0.92f;
    s.pan = (engineIdx == 0) ? -0.32f : 0.32f;
    s.isWarningChannel = true;
    spawnOneShot(s);
}

void SoundSystem::triggerThunder(float panMinus1ToPlus1, float strength) {
    if (m_muted.load(std::memory_order_relaxed)) return;
    ActiveOneShot s;
    s.kind = OneShotKind::ThunderClap;
    s.durationSec = 2.65f;
    s.gain = std::clamp(strength, 0.35f, 1.25f);
    s.pan = std::clamp(panMinus1ToPlus1, -1.0f, 1.0f);
    s.isWeatherChannel = true;
    spawnOneShot(s);
}

void SoundSystem::triggerGpwsCallout(GpwsWarningType type) {
    if (type == GpwsWarningType::None || type == GpwsWarningType::Count) return;
    if (!m_initialized.load(std::memory_order_relaxed) || m_muted.load(std::memory_order_relaxed)) return;
    std::lock_guard<std::mutex> lock(m_eventMutex);
    if (m_pendingGpwsRequests.size() < 16u) {
        m_pendingGpwsRequests.push_back(type);
    }
}

bool SoundSystem::hasGpwsVoiceAssetLoaded(GpwsWarningType type) const {
    const size_t idx = static_cast<size_t>(type);
    if (idx == 0u || idx >= m_gpwsVoiceBuffers.size()) return false;
    return !m_gpwsVoiceBuffers[idx].empty();
}

uint32_t SoundSystem::getGpwsTriggerCount(GpwsWarningType type) const {
    const size_t idx = static_cast<size_t>(type);
    if (idx >= m_gpwsTriggerCounts.size()) return 0u;
    return m_gpwsTriggerCounts[idx].load(std::memory_order_relaxed);
}

bool SoundSystem::loadWavMono44100(const std::string& resolvedPath, std::vector<float>& outSamples) {
    std::ifstream in(resolvedPath, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;
    const std::streamsize fileSize = in.tellg();
    if (fileSize < 44) return false;
    in.seekg(0, std::ios::beg);
    std::vector<uint8_t> raw(static_cast<size_t>(fileSize));
    if (!in.read(reinterpret_cast<char*>(raw.data()), fileSize)) return false;

    if (std::memcmp(raw.data(), "RIFF", 4) != 0 || std::memcmp(raw.data() + 8, "WAVE", 4) != 0) {
        return false;
    }

    auto readU16 = [&](size_t off) -> uint16_t {
        return static_cast<uint16_t>(raw[off] | (raw[off + 1] << 8));
    };
    auto readU32 = [&](size_t off) -> uint32_t {
        return static_cast<uint32_t>(raw[off]) |
               (static_cast<uint32_t>(raw[off + 1]) << 8) |
               (static_cast<uint32_t>(raw[off + 2]) << 16) |
               (static_cast<uint32_t>(raw[off + 3]) << 24);
    };

    uint16_t audioFmt = 0, numChannels = 0, bitsPerSample = 0;
    uint32_t sampleRate = 0;
    size_t dataOffset = 0;
    uint32_t dataSize = 0;

    size_t pos = 12;
    while (pos + 8 <= raw.size()) {
        const char* tag = reinterpret_cast<const char*>(raw.data() + pos);
        const uint32_t chunkLen = readU32(pos + 4);
        const size_t body = pos + 8;
        if (body + chunkLen > raw.size()) break;

        if (std::memcmp(tag, "fmt ", 4) == 0 && chunkLen >= 16) {
            audioFmt = readU16(body + 0);
            numChannels = readU16(body + 2);
            sampleRate = readU32(body + 4);
            bitsPerSample = readU16(body + 14);
        } else if (std::memcmp(tag, "data", 4) == 0) {
            dataOffset = body;
            dataSize = chunkLen;
        }
        pos = body + chunkLen + (chunkLen & 1u);
    }

    if ((audioFmt != 1 && audioFmt != 3) || (numChannels < 1 || numChannels > 2) ||
        sampleRate == 0 || dataOffset == 0 || dataSize == 0) {
        return false;
    }

    const size_t bytesPerFrame = static_cast<size_t>(numChannels) * (bitsPerSample / 8u);
    if (bytesPerFrame == 0) return false;
    const size_t srcFrames = dataSize / bytesPerFrame;
    if (srcFrames == 0) return false;

    std::vector<float> monoSrc(srcFrames, 0.0f);
    for (size_t i = 0; i < srcFrames; ++i) {
        float acc = 0.0f;
        for (uint16_t ch = 0; ch < numChannels; ++ch) {
            const size_t off = dataOffset + i * bytesPerFrame + static_cast<size_t>(ch) * (bitsPerSample / 8u);
            if (audioFmt == 1 && bitsPerSample == 16) {
                const int16_t s = static_cast<int16_t>(readU16(off));
                acc += static_cast<float>(s) / 32768.0f;
            } else if (audioFmt == 1 && bitsPerSample == 8) {
                acc += (static_cast<float>(raw[off]) - 128.0f) / 128.0f;
            } else if (audioFmt == 3 && bitsPerSample == 32) {
                float f = 0.0f;
                std::memcpy(&f, raw.data() + off, sizeof(float));
                acc += f;
            }
        }
        monoSrc[i] = acc / static_cast<float>(numChannels);
    }

    // Trim leading/trailing near-silence so spoken calls trigger with immediate crisp attack
    size_t startTrim = 0;
    while (startTrim + 1 < srcFrames && std::abs(monoSrc[startTrim]) < 0.008f) ++startTrim;
    size_t endTrim = srcFrames;
    while (endTrim > startTrim + 256 && std::abs(monoSrc[endTrim - 1]) < 0.005f) --endTrim;
    startTrim = (startTrim > 220) ? (startTrim - 220) : 0;
    endTrim = std::min(srcFrames, endTrim + 440);

    const size_t trimmedLen = endTrim - startTrim;
    if (sampleRate == kSampleRate) {
        outSamples.assign(monoSrc.begin() + startTrim, monoSrc.begin() + endTrim);
    } else {
        const double ratio = static_cast<double>(sampleRate) / static_cast<double>(kSampleRate);
        const size_t outLen = std::max<size_t>(1, static_cast<size_t>(std::ceil(trimmedLen / ratio)));
        outSamples.resize(outLen);
        for (size_t i = 0; i < outLen; ++i) {
            const double srcPos = static_cast<double>(i) * ratio + static_cast<double>(startTrim);
            const size_t i0 = std::min(srcFrames - 1, static_cast<size_t>(srcPos));
            const size_t i1 = std::min(srcFrames - 1, i0 + 1);
            const float frac = static_cast<float>(srcPos - std::floor(srcPos));
            outSamples[i] = monoSrc[i0] + frac * (monoSrc[i1] - monoSrc[i0]);
        }
    }

    // Peak-normalize to 0.92f so flight deck voice sits clearly over engines & rain
    float peak = 0.01f;
    for (float v : outSamples) peak = std::max(peak, std::abs(v));
    const float normScale = std::min(2.8f, 0.92f / peak);
    for (float& v : outSamples) v *= normScale;
    return !outSamples.empty();
}

void SoundSystem::synthesizeFallbackGpwsVoice(GpwsWarningType type, std::vector<float>& outSamples) {
    // Deterministic formant speech-cadence backup if external WAV asset is ever unavailable
    const float durationSec = (type == GpwsWarningType::ObstaclePullUp || type == GpwsWarningType::PullUp) ? 1.15f : 0.95f;
    const size_t total = static_cast<size_t>(durationSec * static_cast<float>(kSampleRate));
    outSamples.resize(total);
    const float baseF0 = 132.0f + static_cast<float>(static_cast<int>(type)) * 7.0f;
    for (size_t i = 0; i < total; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
        const float syll = std::sin(kPiF * std::fmod(t * 2.4f, 1.0f));
        const float f1 = 480.0f + 180.0f * std::sin(t * 14.0f + static_cast<float>(type));
        const float f2 = 1280.0f + 350.0f * std::cos(t * 11.0f);
        const float twoPiF = 2.0f * kPiF;
        const float v = (0.50f * std::sin(twoPiF * baseF0 * t) +
                         0.32f * std::sin(twoPiF * f1 * t) +
                         0.18f * std::sin(twoPiF * f2 * t)) * syll;
        outSamples[i] = v * 0.72f;
    }
}

void SoundSystem::loadAllGpwsVoices() {
    for (size_t i = 1; i < static_cast<size_t>(GpwsWarningType::Count); ++i) {
        const GpwsWarningType gt = static_cast<GpwsWarningType>(i);
        const char* rel = getGpwsWavRelativePath(gt);
        const std::string resolved = AssetPath::resolve(rel);
        std::vector<float> pcm;
        const bool ok = loadWavMono44100(resolved, pcm);
        m_gpwsWavLoadedFromDisk[i] = ok;
        if (!ok) {
            synthesizeFallbackGpwsVoice(gt, pcm);
        }
        m_gpwsVoiceBuffers[i] = std::move(pcm);
    }
}

double SoundSystem::getActiveEnginePitchHz(int engineIdx) const {
    const int idx = std::clamp(engineIdx, 0, 1);
    return static_cast<double>(m_engineOsc[static_cast<size_t>(idx)].lastFreqHz);
}

AudioChannelSnapshot SoundSystem::renderMixBlock(float* interleavedStereoOut, size_t frameCount) {
    AudioChannelSnapshot snap;
    if (!interleavedStereoOut || frameCount == 0) {
        return snap;
    }

    SoundFrameState targetSnapshot;
    {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        targetSnapshot = m_targetState;
    }
    {
        std::lock_guard<std::mutex> evLock(m_eventMutex);
        for (const ActiveOneShot& e : m_pendingEvents) {
            if (m_activeOneShots.size() < 48u) {
                m_activeOneShots.push_back(e);
            }
        }
        m_pendingEvents.clear();

        auto startVoice = [&](GpwsWarningType req) {
            const size_t idx = static_cast<size_t>(req);
            if (idx == 0u || idx >= m_gpwsVoiceBuffers.size() || m_gpwsVoiceBuffers[idx].empty()) return;
            m_activeGpws.active = true;
            m_activeGpws.type = req;
            m_activeGpws.priority = getGpwsPriority(req);
            m_activeGpws.sampleIndex = 0u;
            m_activeGpws.fadingOut = false;
            m_activeGpws.fadeGain = 1.0f;
            m_activeGpws.preToneTime = 0.0f;
            m_activeGpws.preToneDur = (req == GpwsWarningType::ObstaclePullUp || req == GpwsWarningType::PullUp) ? 0.14f : 0.0f;
            m_gpwsTriggerCounts[idx].fetch_add(1u, std::memory_order_relaxed);
            m_lastGpwsAtomic.store(static_cast<uint8_t>(req), std::memory_order_release);
            m_gpwsPlayingAtomic.store(true, std::memory_order_release);
        };

        for (GpwsWarningType req : m_pendingGpwsRequests) {
            if (req == GpwsWarningType::None || req == GpwsWarningType::Count) continue;
            const int reqPrio = getGpwsPriority(req);
            if (!m_activeGpws.active) {
                startVoice(req);
            } else if (reqPrio < m_activeGpws.priority) {
                // Critical Mode 1/2 pull-up crossfades out low-priority advisories cleanly; equal/near priorities queue after current phrase finishes (zero word cutoff!)
                if (reqPrio <= 2 && m_activeGpws.priority >= 4 && m_activeGpws.sampleIndex > kSampleRate / 4u) {
                    m_activeGpws.fadingOut = true;
                }
                if (m_queuedGpws == GpwsWarningType::None || reqPrio < getGpwsPriority(m_queuedGpws)) {
                    m_queuedGpws = req;
                }
            }
        }
        m_pendingGpwsRequests.clear();
    }

    const bool hardwareMute = m_muted.load(std::memory_order_relaxed) || targetSnapshot.muted;
    const float masterGain = hardwareMute ? 0.0f : std::clamp(targetSnapshot.masterVolume, 0.0f, 1.0f);
    const float engineGain = std::clamp(targetSnapshot.engineVolume, 0.0f, 1.0f);
    const float envGain    = std::clamp(targetSnapshot.environmentVolume, 0.0f, 1.0f);
    const float wxGain     = std::clamp(targetSnapshot.weatherVolume, 0.0f, 1.0f);
    const float warnGain   = std::clamp(targetSnapshot.warningVolume, 0.0f, 1.0f);
    const float ckpGain    = std::clamp(targetSnapshot.cockpitVolume, 0.0f, 1.0f);

    const float dt = 1.0f / static_cast<float>(kSampleRate);
    const float blockSmooth = 1.0f - std::exp(-static_cast<float>(frameCount) * dt * 14.0f);
    m_synthState.airspeedMps        += (targetSnapshot.airspeedMps - m_synthState.airspeedMps) * blockSmooth;
    m_synthState.verticalSpeedMps   += (targetSnapshot.verticalSpeedMps - m_synthState.verticalSpeedMps) * blockSmooth;
    m_synthState.aglAltitudeM       += (targetSnapshot.aglAltitudeM - m_synthState.aglAltitudeM) * blockSmooth;
    m_synthState.rainIntensity      += (targetSnapshot.rainIntensity - m_synthState.rainIntensity) * blockSmooth;
    m_synthState.snowIntensity      += (targetSnapshot.snowIntensity - m_synthState.snowIntensity) * blockSmooth;
    m_synthState.windSpeedMps       += (targetSnapshot.windSpeedMps - m_synthState.windSpeedMps) * blockSmooth;
    m_synthState.turbulenceStrength += (targetSnapshot.turbulenceStrength - m_synthState.turbulenceStrength) * blockSmooth;
    m_synthState.cockpitView        = targetSnapshot.cockpitView;
    m_synthState.grounded           = targetSnapshot.grounded;
    m_synthState.braking            = targetSnapshot.braking;
    m_synthState.gearMoving         = targetSnapshot.gearMoving;
    m_synthState.flapsMoving        = targetSnapshot.flapsMoving;
    m_synthState.listenerRight      = targetSnapshot.listenerRight;

    for (size_t e = 0; e < 2u; ++e) {
        m_synthState.engines[e].phase      = targetSnapshot.engines[e].phase;
        m_synthState.engines[e].health01   = targetSnapshot.engines[e].health01;
        m_synthState.engines[e].throttle01 = targetSnapshot.engines[e].throttle01;
        m_synthState.engines[e].spool01   += (targetSnapshot.engines[e].spool01 - m_synthState.engines[e].spool01) * blockSmooth;
    }

    // Spatial pans & attenuations computed once per block (smooth 23ms audio blocks)
    float aptPan = 0.0f, aiPan = 0.0f, cityPan = 0.0f, forestPan = 0.0f, riverPan = 0.0f;
    const float aptAtten    = SoundSystem::spatialAttenuation(targetSnapshot.nearestAirport, aptPan, m_synthState.listenerRight);
    const float aiAtten     = SoundSystem::spatialAttenuation(targetSnapshot.aiTrafficJet,   aiPan, m_synthState.listenerRight);
    const float cityAtten   = SoundSystem::spatialAttenuation(targetSnapshot.cityTraffic,    cityPan, m_synthState.listenerRight);
    const float forestAtten = SoundSystem::spatialAttenuation(targetSnapshot.forestWind,     forestPan, m_synthState.listenerRight);
    const float riverAtten  = SoundSystem::spatialAttenuation(targetSnapshot.riverWater,     riverPan, m_synthState.listenerRight);

    float aptL = 0.0f, aptR = 0.0f, aiL = 0.0f, aiR = 0.0f, ctyL = 0.0f, ctyR = 0.0f;
    float forL = 0.0f, forR = 0.0f, rivL = 0.0f, rivR = 0.0f;
    panStereo(aptPan,    aptL, aptR);
    panStereo(aiPan,     aiL,  aiR);
    panStereo(cityPan,   ctyL, ctyR);
    panStereo(forestPan, forL, forR);
    panStereo(riverPan,  rivL, rivR);

    double sumSqL = 0.0, sumSqR = 0.0;
    double sumSqEng = 0.0, sumSqWind = 0.0, sumSqWx = 0.0, sumSqEnvL = 0.0, sumSqEnvR = 0.0, sumSqWarn = 0.0;

    // Speed norm [0..1+] & filter alphas
    const float spdNorm = std::clamp(m_synthState.airspeedMps / 195.0f, 0.0f, 1.35f);
    const float windAlpha = std::clamp(0.025f + spdNorm * 0.22f + (m_synthState.windSpeedMps / 45.0f) * 0.06f, 0.025f, 0.34f);
    const float canopyAlpha = m_synthState.cockpitView ? 0.16f : 0.86f;
    const float externalScale = m_synthState.cockpitView ? 0.56f : 1.00f;

    for (size_t i = 0; i < frameCount; ++i) {
        const float wNoise1 = nextNoise(m_rngState);
        const float wNoise2 = nextNoise(m_rngState);

        // 1. Twin-Engine Synthesis ([0] Left, [1] Right)
        float engL = 0.0f;
        float engR = 0.0f;
        float engMonoEnergy = 0.0f;
        for (size_t idx = 0; idx < 2u; ++idx) {
            EngineSynthOsc& osc = m_engineOsc[idx];
            const SoundEngineInput& ein = m_synthState.engines[idx];
            const float targetSp = (ein.phase == SoundEnginePhase::Off)
                ? 0.0f
                : ((ein.phase == SoundEnginePhase::Failed) ? std::min(0.18f, spdNorm * 0.18f) : std::clamp(ein.spool01, 0.0f, 1.0f));
            osc.smoothedSpool += (targetSp - osc.smoothedSpool) * 0.0012f;

            const float sp = osc.smoothedSpool;
            const float coreHz = 46.0f + sp * 88.0f;
            const float fanHz  = 112.0f + sp * 275.0f;
            const float compHz = 490.0f + sp * 1380.0f;
            osc.lastFreqHz = coreHz + fanHz * 0.35f;

            osc.corePhase       = wrapPhase(osc.corePhase       + kTwoPi * static_cast<double>(coreHz) / static_cast<double>(kSampleRate));
            osc.fanPhase        = wrapPhase(osc.fanPhase        + kTwoPi * static_cast<double>(fanHz)  / static_cast<double>(kSampleRate));
            osc.compressorPhase = wrapPhase(osc.compressorPhase + kTwoPi * static_cast<double>(compHz) / static_cast<double>(kSampleRate));
            osc.starterPhase    = wrapPhase(osc.starterPhase    + kTwoPi * static_cast<double>(260.0f + sp * 420.0f) / static_cast<double>(kSampleRate));

            float eSample = 0.0f;
            if (ein.phase == SoundEnginePhase::Running || ein.phase == SoundEnginePhase::Starting || ein.phase == SoundEnginePhase::Shutdown) {
                const float coreWave = static_cast<float>(std::sin(osc.corePhase) + 0.42 * std::sin(osc.corePhase * 2.0) + 0.22 * std::sin(osc.corePhase * 3.0));
                const float fanWave  = static_cast<float>(std::sin(osc.fanPhase) + 0.35 * std::sin(osc.fanPhase * 2.0));
                const float n2Whine  = static_cast<float>(std::sin(osc.compressorPhase)) * (0.04f + 0.08f * sp);
                const float jetBlast = wNoise1 * (0.08f + 0.26f * sp * sp);

                float runLevel = 0.14f + 0.48f * sp;
                if (ein.phase == SoundEnginePhase::Starting) {
                    const float starterSwirl = static_cast<float>(std::sin(osc.starterPhase)) * 0.14f;
                    eSample += starterSwirl;
                    runLevel *= 0.65f + 0.35f * sp;
                } else if (ein.phase == SoundEnginePhase::Shutdown) {
                    runLevel *= std::max(0.05f, sp);
                }

                // Engine health sputter modulation if degraded (<0.65)
                float rough = 1.0f;
                if (ein.health01 < 0.72f) {
                    const float stutter = 0.62f + 0.38f * static_cast<float>(std::sin(osc.corePhase * 0.25));
                    rough = stutter + 0.25f * wNoise2 * (1.0f - ein.health01);
                }

                eSample += (coreWave * 0.18f + fanWave * (0.08f + 0.18f * sp) + n2Whine + jetBlast) * runLevel * rough;
            } else if (ein.phase == SoundEnginePhase::Failed && m_synthState.airspeedMps > 20.0f) {
                // Aerodynamic windmilling fan rattle
                const float wm = static_cast<float>(std::sin(osc.fanPhase * 0.55)) * 0.06f * std::min(1.0f, spdNorm);
                eSample += (wm + wNoise1 * 0.04f * spdNorm);
            }

            const float pan = (idx == 0u) ? (m_synthState.cockpitView ? -0.14f : -0.26f)
                                          : (m_synthState.cockpitView ?  0.14f :  0.26f);
            float pL = 0.0f, pR = 0.0f;
            panStereo(pan, pL, pR);
            const float scaled = eSample * engineGain;
            engL += scaled * pL;
            engR += scaled * pR;
            engMonoEnergy += std::abs(scaled) * 0.5f;
        }

        // 2. Wind, Turbulence, Hydraulic Gear/Flaps, Ground Rolling & Brakes
        m_windLp1 += (wNoise2 - m_windLp1) * windAlpha;
        m_windLp2 += (m_windLp1 - m_windLp2) * (windAlpha * 0.75f);
        const float airWindBase = m_windLp2 * (0.04f + 0.42f * std::pow(spdNorm, 1.35f) + 0.008f * m_synthState.windSpeedMps);

        m_turbLp += (wNoise1 - m_turbLp) * 0.015f;
        const float turbRumble = m_turbLp * (0.28f * m_synthState.turbulenceStrength * (0.4f + 0.7f * spdNorm));

        float mechSound = 0.0f;
        if (m_synthState.gearMoving || m_synthState.flapsMoving) {
            const float hFreq = m_synthState.gearMoving ? 192.0f : 268.0f;
            m_hydraulicPhase = wrapPhase(m_hydraulicPhase + kTwoPi * static_cast<double>(hFreq) / static_cast<double>(kSampleRate));
            const float whine = static_cast<float>(std::sin(m_hydraulicPhase) + 0.35 * std::sin(m_hydraulicPhase * 2.0));
            mechSound += whine * 0.14f + wNoise1 * 0.06f;
        }

        float groundSound = 0.0f;
        if (m_synthState.grounded && m_synthState.airspeedMps > 1.5f) {
            m_rollLp += (wNoise2 - m_rollLp) * 0.025f;
            const float rollFactor = std::clamp(m_synthState.airspeedMps / 75.0f, 0.0f, 1.2f);
            groundSound += m_rollLp * (0.38f * rollFactor);
            if (m_synthState.braking) {
                const float highNoise = wNoise1 - m_brakeBp;
                m_brakeBp += highNoise * 0.18f;
                groundSound += m_brakeBp * 0.15f * std::min(1.0f, rollFactor);
            }
        }

        // Internal cockpit avionics/ECS airflow fan
        m_cockpitFanPhase = wrapPhase(m_cockpitFanPhase + kTwoPi * 118.0 / static_cast<double>(kSampleRate));
        const float cockpitInternal = m_synthState.cockpitView
            ? ((static_cast<float>(std::sin(m_cockpitFanPhase)) * 0.018f + m_windLp2 * (0.04f + 0.12f * spdNorm)) * ckpGain + mechSound * (0.7f + 0.3f * ckpGain))
            : (mechSound * 0.45f);

        const float flightAirL = (airWindBase + turbRumble + groundSound) * envGain;
        const float flightAirR = (airWindBase * 0.96f + m_windLp1 * 0.03f * spdNorm + turbRumble + groundSound) * envGain;

        // 3. Weather Audio (Rain shimmer + heavy downpour + storm wind + snow air whisper)
        const float hpIn = wNoise1;
        m_rainHpOut = 0.86f * (m_rainHpOut + hpIn - m_rainHpPrev);
        m_rainHpPrev = hpIn;
        m_rainLp += (wNoise2 - m_rainLp) * 0.09f;
        const float rainSample = (m_rainHpOut * 0.28f + m_rainLp * 0.44f) * m_synthState.rainIntensity;
        const float snowSample = m_rainLp * 0.20f * m_synthState.snowIntensity;
        const float stormGust = m_turbLp * 0.42f * std::max(0.0f, m_synthState.turbulenceStrength - 0.15f);
        float wxL = (rainSample + snowSample + stormGust) * wxGain;
        float wxR = ((rainSample * 0.92f + m_rainHpOut * 0.08f * m_synthState.rainIntensity) + snowSample + stormGust) * wxGain;

        // 4. 3D Spatial World Audio Sources (Airport jets, AI traffic, city traffic, forest wind, river rushing)
        m_jetIdlePhase   = wrapPhase(m_jetIdlePhase + kTwoPi * 138.0 / static_cast<double>(kSampleRate));
        m_forestLp      += (wNoise2 - m_forestLp) * 0.06f;
        m_waterLp       += ((wNoise1 - m_forestLp * 0.5f) - m_waterLp) * 0.14f;
        m_trafficLp     += (wNoise1 - m_trafficLp) * 0.022f;

        const float aptBuzz  = static_cast<float>(std::sin(m_jetIdlePhase)) * 0.08f + m_windLp1 * 0.16f;
        const float aiBuzz   = static_cast<float>(std::sin(m_jetIdlePhase * 1.18)) * 0.11f + wNoise2 * 0.12f;
        const float ctyBuzz  = m_trafficLp * 0.28f;
        const float forBuzz  = (m_forestLp - m_turbLp * 0.5f) * 0.24f;
        const float rivBuzz  = m_waterLp * 0.22f;

        const float envSpatialL = (aptBuzz * aptAtten * aptL + aiBuzz * aiAtten * aiL +
                                   ctyBuzz * cityAtten * ctyL + forBuzz * forestAtten * forL +
                                   rivBuzz * riverAtten * rivL) * envGain;
        const float envSpatialR = (aptBuzz * aptAtten * aptR + aiBuzz * aiAtten * aiR +
                                   ctyBuzz * cityAtten * ctyR + forBuzz * forestAtten * forR +
                                   rivBuzz * riverAtten * rivR) * envGain;

        // 5. Active One-Shot Sounds (Warnings, Explosion, Scrape, Touchdown, Thunder, Start/Fail)
        float oneShotExtL = 0.0f, oneShotExtR = 0.0f;
        float oneShotWxL = 0.0f, oneShotWxR = 0.0f;
        float oneShotWarnL = 0.0f, oneShotWarnR = 0.0f;

        for (size_t sIdx = 0; sIdx < m_activeOneShots.size();) {
            ActiveOneShot& s = m_activeOneShots[sIdx];
            const float t = s.elapsedSec;
            const float u = std::clamp(t / std::max(s.durationSec, 1e-4f), 0.0f, 1.0f);
            float sampleVal = 0.0f;

            switch (s.kind) {
            case OneShotKind::CrashExplosion: {
                const float boom = static_cast<float>(std::sin(kTwoPi * (56.0f - 28.0f * u) * t)) * std::exp(-t * 2.8f);
                const float blastNoise = (m_turbLp * 0.65f + wNoise1 * 0.55f) * std::exp(-t * 2.4f);
                sampleVal = (boom * 0.55f + blastNoise * 0.72f) * s.gain;
                break;
            }
            case OneShotKind::ImpactScrape: {
                const float env = std::sin(kPiF * u) * std::exp(-t * 3.5f);
                sampleVal = (wNoise1 * 0.45f + static_cast<float>(std::sin(kTwoPi * (210.0f + wNoise2 * 90.0f) * t)) * 0.30f) * env * s.gain;
                break;
            }
            case OneShotKind::TouchdownThud: {
                const float env = std::exp(-t * 14.0f);
                const float thump = static_cast<float>(std::sin(kTwoPi * (74.0f * s.pitchScale) * t));
                sampleVal = (thump * 0.62f + m_rollLp * 0.48f) * env * s.gain;
                break;
            }
            case OneShotKind::GearLockClunk: {
                const float env = std::exp(-t * 22.0f);
                sampleVal = (static_cast<float>(std::sin(kTwoPi * (145.0f * s.pitchScale) * t)) * 0.55f + wNoise2 * 0.25f) * env * s.gain;
                break;
            }
            case OneShotKind::FlapClick: {
                const float env = std::exp(-t * 42.0f);
                sampleVal = static_cast<float>(std::sin(kTwoPi * (420.0f * s.pitchScale) * t)) * 0.42f * env * s.gain;
                break;
            }
            case OneShotKind::ApDisconnectChime: {
                // Crisp dual descending aviation cavalry/chime alert
                const float freq = (u < 0.5f) ? 880.0f : 659.25f;
                const float env = std::sin(kPiF * std::fmod(u * 2.0f, 1.0f));
                sampleVal = static_cast<float>(std::sin(kTwoPi * freq * s.pitchScale * t)) * 0.34f * env * s.gain;
                break;
            }
            case OneShotKind::EngineStartIgnition: {
                const float ign = (u < 0.25f) ? wNoise1 * 0.18f : 0.0f;
                const float spoolSweep = static_cast<float>(std::sin(kTwoPi * (220.0f + 420.0f * u) * t)) * std::sin(kPiF * u);
                sampleVal = (ign + spoolSweep * 0.24f) * s.gain;
                break;
            }
            case OneShotKind::EngineCutoff: {
                const float env = 1.0f - u;
                sampleVal = (static_cast<float>(std::sin(kTwoPi * (360.0f * (1.0f - 0.65f * u)) * t)) * 0.20f + wNoise2 * 0.08f) * env * s.gain;
                break;
            }
            case OneShotKind::EngineFailBang: {
                const float bang = wNoise1 * std::exp(-t * 8.5f) * 0.68f +
                                   static_cast<float>(std::sin(kTwoPi * 72.0f * t)) * std::exp(-t * 6.0f) * 0.55f;
                sampleVal = bang * s.gain;
                break;
            }
            case OneShotKind::ThunderClap: {
                const float crack = (t < 0.14f) ? wNoise1 * std::exp(-t * 18.0f) * 0.58f : 0.0f;
                const float roll  = m_turbLp * std::sin(kPiF * u) * (0.95f * std::exp(-t * 0.85f));
                sampleVal = (crack + roll) * s.gain * wxGain;
                break;
            }
            case OneShotKind::WarningStall: {
                // Rapid shaker/warble pulse
                const float gate = (std::fmod(t, 0.11f) < 0.06f) ? 1.0f : 0.15f;
                const float f = (std::fmod(t, 0.22f) < 0.11f) ? 540.0f : 720.0f;
                sampleVal = static_cast<float>(std::sin(kTwoPi * f * t)) * 0.28f * gate * s.gain;
                break;
            }
            case OneShotKind::WarningGpws: {
                // Upward sweep "whoop-whoop"
                const float sweepPhase = std::fmod(t, 0.24f) / 0.24f;
                const float freq = 460.0f + 420.0f * sweepPhase;
                sampleVal = static_cast<float>(std::sin(kTwoPi * freq * t)) * 0.34f * std::sin(kPiF * sweepPhase) * s.gain;
                break;
            }
            case OneShotKind::WarningGearHorn: {
                const float env = std::sin(kPiF * u);
                const float horn = static_cast<float>(std::sin(kTwoPi * 365.0f * t) + 0.4 * std::sin(kTwoPi * 730.0f * t));
                sampleVal = horn * 0.20f * env * s.gain;
                break;
            }
            case OneShotKind::WarningOverspeed: {
                // Crisp overspeed clacker ticks
                const float tickEnv = std::exp(-std::fmod(t, 0.09f) * 48.0f);
                sampleVal = (static_cast<float>(std::sin(kTwoPi * 960.0f * t)) * 0.32f + wNoise2 * 0.14f) * tickEnv * s.gain;
                break;
            }
            case OneShotKind::WarningLowFuel: {
                const float gate = (u < 0.40f || u > 0.60f) ? 1.0f : 0.0f;
                sampleVal = static_cast<float>(std::sin(kTwoPi * 620.0f * t)) * 0.24f * gate * std::sin(kPiF * u) * s.gain;
                break;
            }
            case OneShotKind::WarningEngineFail: {
                const float f = (u < 0.5f) ? 520.0f : 440.0f;
                sampleVal = static_cast<float>(std::sin(kTwoPi * f * t)) * 0.30f * std::sin(kPiF * u) * s.gain;
                break;
            }
            case OneShotKind::WarningCollision: {
                const float gate = (u < 0.42f || u > 0.58f) ? 1.0f : 0.0f;
                sampleVal = static_cast<float>(std::sin(kTwoPi * 785.0f * t)) * 0.26f * gate * std::sin(kPiF * u) * s.gain;
                break;
            }
            }

            float spL = 0.0f, spR = 0.0f;
            panStereo(s.pan, spL, spR);
            if (s.isWarningChannel) {
                oneShotWarnL += sampleVal * spL * warnGain;
                oneShotWarnR += sampleVal * spR * warnGain;
            } else if (s.isWeatherChannel) {
                oneShotWxL += sampleVal * spL;
                oneShotWxR += sampleVal * spR;
            } else {
                oneShotExtL += sampleVal * spL;
                oneShotExtR += sampleVal * spR;
            }

            s.elapsedSec += dt;
            if (s.elapsedSec >= s.durationSec) {
                m_activeOneShots[sIdx] = m_activeOneShots.back();
                m_activeOneShots.pop_back();
            } else {
                ++sIdx;
            }
        }

        // 5B. Dedicated Non-Overlapping EGPWS Voice Callout Playback + Priority Queue
        if (m_activeGpws.active) {
            float vSample = 0.0f;
            if (m_activeGpws.preToneTime < m_activeGpws.preToneDur) {
                const float ptU = m_activeGpws.preToneTime / std::max(m_activeGpws.preToneDur, 1e-4f);
                const float sweepFreq = 490.0f + 430.0f * ptU;
                vSample = static_cast<float>(std::sin(kTwoPi * sweepFreq * m_activeGpws.preToneTime)) *
                          0.38f * std::sin(kPiF * ptU);
                m_activeGpws.preToneTime += dt;
            } else {
                const size_t bufIdx = static_cast<size_t>(m_activeGpws.type);
                const auto& vBuf = m_gpwsVoiceBuffers[bufIdx];
                if (m_activeGpws.sampleIndex < vBuf.size()) {
                    vSample = vBuf[m_activeGpws.sampleIndex] * 0.94f;
                    ++m_activeGpws.sampleIndex;
                } else {
                    m_activeGpws.active = false;
                }
            }

            if (m_activeGpws.fadingOut) {
                m_activeGpws.fadeGain = std::max(0.0f, m_activeGpws.fadeGain - dt * 36.0f);
                vSample *= m_activeGpws.fadeGain;
                if (m_activeGpws.fadeGain <= 0.001f) {
                    m_activeGpws.active = false;
                }
            }

            oneShotWarnL += vSample * warnGain;
            oneShotWarnR += vSample * warnGain;

            if (!m_activeGpws.active) {
                if (m_queuedGpws != GpwsWarningType::None) {
                    const GpwsWarningType nxt = m_queuedGpws;
                    m_queuedGpws = GpwsWarningType::None;
                    const size_t nIdx = static_cast<size_t>(nxt);
                    if (nIdx > 0u && nIdx < m_gpwsVoiceBuffers.size() && !m_gpwsVoiceBuffers[nIdx].empty()) {
                        m_activeGpws.active = true;
                        m_activeGpws.type = nxt;
                        m_activeGpws.priority = getGpwsPriority(nxt);
                        m_activeGpws.sampleIndex = 0u;
                        m_activeGpws.fadingOut = false;
                        m_activeGpws.fadeGain = 1.0f;
                        m_activeGpws.preToneTime = 0.0f;
                        m_activeGpws.preToneDur = (nxt == GpwsWarningType::ObstaclePullUp || nxt == GpwsWarningType::PullUp) ? 0.14f : 0.0f;
                        m_gpwsTriggerCounts[nIdx].fetch_add(1u, std::memory_order_relaxed);
                        m_lastGpwsAtomic.store(static_cast<uint8_t>(nxt), std::memory_order_release);
                        m_gpwsPlayingAtomic.store(true, std::memory_order_release);
                    } else {
                        m_gpwsPlayingAtomic.store(false, std::memory_order_release);
                    }
                } else {
                    m_gpwsPlayingAtomic.store(false, std::memory_order_release);
                }
            }
        }

        // 6. Combine External Channels -> Cockpit Canopy Filtering + Internal Cockpit + Crisp Warnings
        const float rawExtL = (engL + flightAirL + wxL + oneShotWxL + envSpatialL + oneShotExtL) * externalScale;
        const float rawExtR = (engR + flightAirR + wxR + oneShotWxR + envSpatialR + oneShotExtR) * externalScale;

        m_canopyLpL += (rawExtL - m_canopyLpL) * canopyAlpha;
        m_canopyLpR += (rawExtR - m_canopyLpR) * canopyAlpha;

        const float finalL = fastSoftClip((m_canopyLpL + cockpitInternal + oneShotWarnL) * masterGain);
        const float finalR = fastSoftClip((m_canopyLpR + cockpitInternal + oneShotWarnR) * masterGain);

        interleavedStereoOut[i * 2u + 0u] = finalL;
        interleavedStereoOut[i * 2u + 1u] = finalR;

        sumSqL += static_cast<double>(finalL) * static_cast<double>(finalL);
        sumSqR += static_cast<double>(finalR) * static_cast<double>(finalR);
        sumSqEng += static_cast<double>(engMonoEnergy) * static_cast<double>(engMonoEnergy);
        const float wMean = 0.5f * (flightAirL + flightAirR);
        sumSqWind += static_cast<double>(wMean) * static_cast<double>(wMean);
        const float wxMean = 0.5f * (wxL + oneShotWxL + wxR + oneShotWxR);
        sumSqWx += static_cast<double>(wxMean) * static_cast<double>(wxMean);
        sumSqEnvL += static_cast<double>(envSpatialL) * static_cast<double>(envSpatialL);
        sumSqEnvR += static_cast<double>(envSpatialR) * static_cast<double>(envSpatialR);
        const float warnMean = 0.5f * (oneShotWarnL + oneShotWarnR);
        sumSqWarn += static_cast<double>(warnMean) * static_cast<double>(warnMean);
    }

    const double invN = 1.0 / static_cast<double>(frameCount);
    snap.totalRmsL       = static_cast<float>(std::sqrt(sumSqL * invN));
    snap.totalRmsR       = static_cast<float>(std::sqrt(sumSqR * invN));
    snap.engineRms       = static_cast<float>(std::sqrt(sumSqEng * invN));
    snap.airWindRms      = static_cast<float>(std::sqrt(sumSqWind * invN));
    snap.weatherRms      = static_cast<float>(std::sqrt(sumSqWx * invN));
    snap.environmentRmsL = static_cast<float>(std::sqrt(sumSqEnvL * invN));
    snap.environmentRmsR = static_cast<float>(std::sqrt(sumSqEnvR * invN));
    snap.warningRms      = static_cast<float>(std::sqrt(sumSqWarn * invN));
    snap.dominantEngineFreqHz = 0.5f * (m_engineOsc[0].lastFreqHz + m_engineOsc[1].lastFreqHz);
    return snap;
}

void SoundSystem::audioThreadLoop() {
    HWAVEOUT hOut = reinterpret_cast<HWAVEOUT>(m_waveOut);
    HANDLE ev = reinterpret_cast<HANDLE>(m_waveEvent);
    if (!hOut || !ev) {
        return;
    }

    std::vector<std::vector<int16_t>> pcmBuffers(
        kNumBuffers, std::vector<int16_t>(kBufferFrames * kNumChannels, 0));
    std::array<WAVEHDR, kNumBuffers> headers{};
    std::vector<float> floatMix(kBufferFrames * kNumChannels, 0.0f);

    for (size_t b = 0; b < kNumBuffers; ++b) {
        WAVEHDR& hdr = headers[b];
        hdr.lpData = reinterpret_cast<LPSTR>(pcmBuffers[b].data());
        hdr.dwBufferLength = static_cast<DWORD>(pcmBuffers[b].size() * sizeof(int16_t));
        hdr.dwFlags = 0;
        waveOutPrepareHeader(hOut, &hdr, sizeof(WAVEHDR));

        renderMixBlock(floatMix.data(), kBufferFrames);
        for (size_t k = 0; k < floatMix.size(); ++k) {
            const float s = std::clamp(floatMix[k], -1.0f, 1.0f);
            pcmBuffers[b][k] = static_cast<int16_t>(std::lrint(s * 32760.0f));
        }
        waveOutWrite(hOut, &hdr, sizeof(WAVEHDR));
    }

    while (m_running.load(std::memory_order_acquire)) {
        WaitForSingleObject(ev, 45);
        if (!m_running.load(std::memory_order_acquire)) {
            break;
        }
        for (size_t b = 0; b < kNumBuffers; ++b) {
            WAVEHDR& hdr = headers[b];
            if ((hdr.dwFlags & WHDR_DONE) != 0) {
                renderMixBlock(floatMix.data(), kBufferFrames);
                for (size_t k = 0; k < floatMix.size(); ++k) {
                    const float s = std::clamp(floatMix[k], -1.0f, 1.0f);
                    pcmBuffers[b][k] = static_cast<int16_t>(std::lrint(s * 32760.0f));
                }
                waveOutWrite(hOut, &hdr, sizeof(WAVEHDR));
            }
        }
    }

    waveOutReset(hOut);
    for (size_t b = 0; b < kNumBuffers; ++b) {
        if ((headers[b].dwFlags & WHDR_PREPARED) != 0) {
            waveOutUnprepareHeader(hOut, &headers[b], sizeof(WAVEHDR));
        }
    }
}
