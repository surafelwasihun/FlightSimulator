#pragma once

#include <cstdint>

enum class GpwsWarningType : uint8_t {
    None = 0,
    ObstaclePullUp = 1,
    PullUp = 2,
    TerrainTerrain = 3,
    TooLowGear = 4,
    TooLowTerrain = 5,
    SinkRate = 6,
    DontSink = 7,
    Count = 8
};

inline int getGpwsPriority(GpwsWarningType type) {
    switch (type) {
    case GpwsWarningType::ObstaclePullUp: return 1;
    case GpwsWarningType::PullUp:         return 2;
    case GpwsWarningType::TerrainTerrain: return 3;
    case GpwsWarningType::TooLowGear:     return 4;
    case GpwsWarningType::TooLowTerrain:  return 5;
    case GpwsWarningType::SinkRate:       return 6;
    case GpwsWarningType::DontSink:       return 7;
    default:                              return 99;
    }
}

inline bool isGpwsCriticalRed(GpwsWarningType type) {
    return type == GpwsWarningType::ObstaclePullUp ||
           type == GpwsWarningType::PullUp ||
           type == GpwsWarningType::TerrainTerrain;
}

inline const char* getGpwsCalloutText(GpwsWarningType type) {
    switch (type) {
    case GpwsWarningType::ObstaclePullUp: return "OBSTACLE! PULL UP!";
    case GpwsWarningType::PullUp:         return "PULL UP! PULL UP!";
    case GpwsWarningType::TerrainTerrain: return "TERRAIN! TERRAIN!";
    case GpwsWarningType::TooLowGear:     return "TOO LOW, GEAR!";
    case GpwsWarningType::TooLowTerrain:  return "TOO LOW, TERRAIN!";
    case GpwsWarningType::SinkRate:       return "SINK RATE!";
    case GpwsWarningType::DontSink:       return "DON'T SINK!";
    default:                              return "";
    }
}

inline const char* getGpwsShortLabel(GpwsWarningType type) {
    switch (type) {
    case GpwsWarningType::ObstaclePullUp: return "OBSTACLE";
    case GpwsWarningType::PullUp:         return "PULL UP";
    case GpwsWarningType::TerrainTerrain: return "TERRAIN";
    case GpwsWarningType::TooLowGear:     return "TOO LOW GR";
    case GpwsWarningType::TooLowTerrain:  return "TOO LOW";
    case GpwsWarningType::SinkRate:       return "SINK RATE";
    case GpwsWarningType::DontSink:       return "DONT SINK";
    default:                              return "LOW ALT";
    }
}

inline const char* getGpwsWavRelativePath(GpwsWarningType type) {
    switch (type) {
    case GpwsWarningType::ObstaclePullUp: return "sounds/gpws/obstacle_pull_up.wav";
    case GpwsWarningType::PullUp:         return "sounds/gpws/pull_up.wav";
    case GpwsWarningType::TerrainTerrain: return "sounds/gpws/terrain_terrain.wav";
    case GpwsWarningType::TooLowGear:     return "sounds/gpws/too_low_gear.wav";
    case GpwsWarningType::TooLowTerrain:  return "sounds/gpws/too_low_terrain.wav";
    case GpwsWarningType::SinkRate:       return "sounds/gpws/sink_rate.wav";
    case GpwsWarningType::DontSink:       return "sounds/gpws/dont_sink.wav";
    default:                              return "";
    }
}
