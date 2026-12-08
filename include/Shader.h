#pragma once

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <deque>
#include <string>
#include <string_view>
#include <unordered_map>

// Manages compiling, linking, and uniform binding for an OpenGL GLSL shader program.
class Shader {
public:
    Shader() = default;
    Shader(const std::string& vertexPath, const std::string& fragmentPath);
    ~Shader();

    // Disable copying so an OpenGL program handle is owned uniquely (RAII).
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    // Allow moving ownership cleanly.
    Shader(Shader&& other) noexcept;
    Shader& operator=(Shader&& other) noexcept;

    bool loadFromFiles(const std::string& vertexPath, const std::string& fragmentPath);
    void use() const;
    GLuint id() const { return m_programId; }
    bool isValid() const { return m_programId != 0; }

    void setBool(std::string_view name, bool value) const;
    void setInt(std::string_view name, int value) const;
    void setFloat(std::string_view name, float value) const;
    void setVec2(std::string_view name, const glm::vec2& value) const;
    void setVec3(std::string_view name, const glm::vec3& value) const;
    void setVec4(std::string_view name, const glm::vec4& value) const;
    void setMat3(std::string_view name, const glm::mat3& value) const;
    void setMat4(std::string_view name, const glm::mat4& value) const;

private:
    GLuint m_programId = 0;
    mutable std::deque<std::string> m_uniformNames;
    mutable std::unordered_map<std::string_view, GLint> m_uniformCache;

    GLint getUniformLocation(std::string_view name) const;
    static std::string readFileText(const std::string& path);
    static GLuint compileStage(GLenum shaderType, const std::string& source, const std::string& label);
};
