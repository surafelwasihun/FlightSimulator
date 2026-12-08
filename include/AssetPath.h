#pragma once

#include <filesystem>
#include <string>

namespace AssetPath {

// Resolves a relative asset path (e.g., "shaders/terrain.vert") whether the
// executable is launched from the project root, build/, or Visual Studio Code.
inline std::string resolve(const std::string& relativePath) {
    namespace fs = std::filesystem;

    const fs::path rel(relativePath);
    if (fs::exists(rel)) {
        return rel.string();
    }

    const fs::path parentRel = fs::path("..") / rel;
    if (fs::exists(parentRel)) {
        return parentRel.string();
    }

#ifdef PROJECT_SOURCE_DIR
    const fs::path sourceRel = fs::path(PROJECT_SOURCE_DIR) / rel;
    if (fs::exists(sourceRel)) {
        return sourceRel.string();
    }
#endif

    return relativePath;
}

} // namespace AssetPath
