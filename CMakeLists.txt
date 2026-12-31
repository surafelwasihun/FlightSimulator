cmake_minimum_required(VERSION 3.16)

# Automatically locate vcpkg toolchain if the user did not specify -DCMAKE_TOOLCHAIN_FILE=...
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    if(DEFINED ENV{VCPKG_ROOT} AND EXISTS "$ENV{VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake")
        set(CMAKE_TOOLCHAIN_FILE "$ENV{VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake"
            CACHE STRING "vcpkg toolchain file")
    elseif(EXISTS "C:/vcpkg/scripts/buildsystems/vcpkg.cmake")
        set(CMAKE_TOOLCHAIN_FILE "C:/vcpkg/scripts/buildsystems/vcpkg.cmake"
            CACHE STRING "vcpkg toolchain file")
    elseif(DEFINED ENV{USERPROFILE} AND EXISTS "$ENV{USERPROFILE}/vcpkg/scripts/buildsystems/vcpkg.cmake")
        set(CMAKE_TOOLCHAIN_FILE "$ENV{USERPROFILE}/vcpkg/scripts/buildsystems/vcpkg.cmake"
            CACHE STRING "vcpkg toolchain file")
    endif()
endif()

project(FlightSimulator VERSION 1.0.0 LANGUAGES CXX)

# Require modern C++17 without compiler-specific extensions
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export compile_commands.json for VS Code IntelliSense
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Support local vcpkg_installed tree directly if configuring without vcpkg toolchain
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vcpkg_installed/x64-windows")
    list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/vcpkg_installed/x64-windows")
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/vcpkg_installed/x64-windows/share/stb")
endif()

# Locate system OpenGL and vcpkg-managed libraries
find_package(OpenGL REQUIRED)
find_package(glfw3 CONFIG REQUIRED)
find_package(glad CONFIG REQUIRED)
find_package(glm CONFIG REQUIRED)
find_package(Stb REQUIRED)

# Project source files (expanded cleanly as each milestone is built)
set(SOURCES
    src/main.cpp
    src/Shader.cpp
    src/GraphicsSettings.cpp
    src/PostProcess.cpp
    src/ShadowMap.cpp
    src/Terrain.cpp
    src/City.cpp
    src/Aircraft.cpp
    src/AircraftCatalog.cpp
    src/AircraftSelect.cpp
    src/Cockpit.cpp
    src/Camera.cpp
    src/Lighting.cpp
    src/Skybox.cpp
    src/Weather.cpp
    src/Collision.cpp
    src/DamageSystem.cpp
    src/CrashEffects.cpp
    src/SoundSystem.cpp
    src/Autopilot.cpp
    src/NavigationSystem.cpp
    src/IlsSystem.cpp
    src/BirdSystem.cpp
    src/GlassEffects.cpp
    src/AeroEffects.cpp
    src/FlightAudit.cpp
    src/HUD.cpp
)

add_executable(${PROJECT_NAME} ${SOURCES})

# Header search paths: project headers and stb headers
target_include_directories(${PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${Stb_INCLUDE_DIR}"
)

# Pass project root so assets load reliably regardless of launch working directory
target_compile_definitions(${PROJECT_NAME} PRIVATE
    PROJECT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    GLM_ENABLE_EXPERIMENTAL
)

# Link OpenGL, GLFW, GLAD, and GLM
target_link_libraries(${PROJECT_NAME} PRIVATE
    OpenGL::GL
    glfw
    glad::glad
    glm::glm
    $<$<PLATFORM_ID:Windows>:winmm>
)

# Enable helpful compiler warnings without blocking builds
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /W4 /EHsc /utf-8)
    # Suppress MSVC deprecation warnings for standard C I/O inside single-header stb libraries
    target_compile_definitions(${PROJECT_NAME} PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
else()
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Ensure runtime DLLs (e.g. glfw3.dll) sit beside the executable for direct launches
set(_VCPKG_BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vcpkg_installed/x64-windows/bin")
if(WIN32 AND EXISTS "${_VCPKG_BIN_DIR}/glfw3.dll")
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${_VCPKG_BIN_DIR}/glfw3.dll"
            "$<TARGET_FILE_DIR:${PROJECT_NAME}>/glfw3.dll"
        COMMENT "Copying glfw3.dll alongside executable"
    )
endif()

# Always keep runtime asset folders synchronized beside the executable
add_custom_target(CopyAssets ALL)
foreach(_ASSET_DIR shaders models textures fonts sounds)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_ASSET_DIR}")
        add_custom_command(TARGET CopyAssets POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${CMAKE_CURRENT_SOURCE_DIR}/${_ASSET_DIR}"
                "$<TARGET_FILE_DIR:${PROJECT_NAME}>/${_ASSET_DIR}"
            COMMENT "Syncing ${_ASSET_DIR} to output directory"
        )
    endif()
endforeach()
