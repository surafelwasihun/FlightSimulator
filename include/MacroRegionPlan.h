#pragma once

#include <algorithm>
#include <cstdint>

namespace MacroRegionMath {

inline int64_t floorDiv(int64_t a, int64_t b) {
    int64_t d = a / b;
    const int64_t r = a % b;
    if (r != 0 && ((r < 0) != (b < 0))) {
        --d;
    }
    return d;
}

inline uint32_t hashCombine(uint32_t h, uint64_t val) {
    h ^= static_cast<uint32_t>(val & 0xFFFFFFFFULL) + 0x9e3779b9u + (h << 6) + (h >> 2);
    h ^= static_cast<uint32_t>((val >> 32) & 0xFFFFFFFFULL) + 0x9e3779b9u + (h << 6) + (h >> 2);
    h *= 0x85ebca6bu;
    h ^= (h >> 13);
    h *= 0xc2b2ae35u;
    h ^= (h >> 16);
    return h;
}

inline uint32_t hashCoord(uint32_t seed, int64_t x, int64_t z, uint32_t salt = 0u) {
    uint32_t h = seed ^ 0xA511E9B3u;
    h = hashCombine(h, static_cast<uint64_t>(x));
    h = hashCombine(h, static_cast<uint64_t>(z));
    h = hashCombine(h, static_cast<uint64_t>(salt));
    return h;
}

inline float hashToUnitFloat(uint32_t& state) {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return static_cast<float>(state & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
}

struct MacroRegionSeedInfo {
    int64_t rx = 0;
    int64_t rz = 0;
    int64_t hubCx = 0;
    int64_t hubCz = 0;
    int64_t airportCx = 0;
    int64_t airportCz = 0;
    uint32_t cityIndex = 0;
    uint32_t suffixIndex = 0;
    char icaoSuffix = 'A';
    bool isAddisCapital = false;
    bool hasSatelliteHub = false;
};

// Shared deterministic 4x4 chunk macro-region planner used by BOTH Terrain (plateau grading) and City.
// Ensures satellite city hubs and regional airports always remain strictly inside their own 4x4 region
// and never overlap with Greater Addis Ababa or with each other.
inline MacroRegionSeedInfo computeMacroRegionSeedInfo(uint32_t seed, int64_t rx, int64_t rz) {
    MacroRegionSeedInfo info;
    info.rx = rx;
    info.rz = rz;

    if (rx == 0 && rz == -1) {
        info.isAddisCapital = true;
        info.hasSatelliteHub = false;
        info.hubCx = 0;
        info.hubCz = -1;
        info.airportCx = 1;
        info.airportCz = -1;
        return info;
    }

    uint32_t rng = hashCoord(seed, rx, rz, 777u);
    info.cityIndex   = static_cast<uint32_t>(hashToUnitFloat(rng) * 12.0f) % 12u;
    info.suffixIndex = static_cast<uint32_t>(hashToUnitFloat(rng) * 4.0f) % 4u;
    info.icaoSuffix  = static_cast<char>('A' + (hashCoord(seed, rx, rz, 91u) % 26u));

    // Keep the 3 macro-regions touching Greater Addis (-1..0, -1..0) as surrounding Entoto forest & rural countryside
    // so no colliding secondary metropolis spawns only 3.5 km from Addis Ababa; link them to HAAB.
    if (rx >= -1 && rx <= 0 && rz >= -1 && rz <= 0) {
        info.hubCx = 0;
        info.hubCz = -1;
        info.airportCx = 1;
        info.airportCz = -1;
        info.hasSatelliteHub = false;
        return info;
    }

    info.hasSatelliteHub = true;
    const int64_t hubOffX = static_cast<int64_t>(hashToUnitFloat(rng) * 2.0f) + 1; // 1 or 2 inside 4x4 region
    const int64_t hubOffZ = static_cast<int64_t>(hashToUnitFloat(rng) * 2.0f) + 1;
    info.hubCx = rx * 4 + hubOffX;
    info.hubCz = rz * 4 + hubOffZ;

    static constexpr int64_t kAptOffsets[4][2] = {
        { 1, 0 }, { -1, 0 }, { 0, -1 }, { 1, -1 }
    };
    const uint32_t aptPick = hashCoord(seed, rx, rz, 333u) % 4u;
    info.airportCx = std::clamp(info.hubCx + kAptOffsets[aptPick][0], rx * 4, rx * 4 + 3);
    info.airportCz = std::clamp(info.hubCz + kAptOffsets[aptPick][1], rz * 4, rz * 4 + 3);
    if (info.airportCx == info.hubCx && info.airportCz == info.hubCz) {
        info.airportCx = rx * 4 + ((hubOffX + 1) % 4);
    }

    return info;
}

} // namespace MacroRegionMath
