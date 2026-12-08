#include "Shader.h"
#include "AssetPath.h"

#include <glm/gtc/type_ptr.hpp>

#include <fstream>
#include <iostream>
#include <sstream>

Shader::Shader(const std::string& vertexPath, const std::string& fragmentPath) {
    loadFromFiles(vertexPath, fragmentPath);
}

Shader::~Shader() {
    if (m_programId != 0) {
        glDeleteProgram(m_programId);
        m_programId = 0;
    }
}

Shader::Shader(Shader&& other) noexcept
    : m_programId(other.m_programId) {
    other.m_programId = 0;
    other.m_uniformCache.clear();
    other.m_uniformNames.clear();
}

Shader& Shader::operator=(Shader&& other) noexcept {
    if (this != &other) {
        if (m_programId != 0) {
            glDeleteProgram(m_programId);
        }
        m_programId = other.m_programId;
        m_uniformCache.clear();
        m_uniformNames.clear();
        other.m_programId = 0;
        other.m_uniformCache.clear();
        other.m_uniformNames.clear();
    }
    return *this;
}

std::string Shader::readFileText(const std::string& path) {
    const std::string resolved = AssetPath::resolve(path);
    std::ifstream file(resolved, std::ios::in);
    if (!file.is_open()) {
        std::cerr << "[Shader Error] Unable to open file: " << resolved << "\n";
        return {};
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

GLuint Shader::compileStage(GLenum shaderType, const std::string& source, const std::string& label) {
    const GLuint shader = glCreateShader(shaderType);
    const char* srcPtr = source.c_str();
    glShaderSource(shader, 1, &srcPtr, nullptr);
    glCompileShader(shader);

    GLint success = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        GLint logLen = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &logLen);
        std::string infoLog(static_cast<size_t>(logLen > 0 ? logLen : 1), '\0');
        glGetShaderInfoLog(shader, logLen, nullptr, infoLog.data());
        std::cerr << "[Shader Compile Error] (" << label << "):\n" << infoLog << "\n";
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

bool Shader::loadFromFiles(const std::string& vertexPath, const std::string& fragmentPath) {
    const std::string vertexSource = readFileText(vertexPath);
    const std::string fragmentSource = readFileText(fragmentPath);
    if (vertexSource.empty() || fragmentSource.empty()) {
        return false;
    }

    const GLuint vertShader = compileStage(GL_VERTEX_SHADER, vertexSource, vertexPath);
    if (vertShader == 0) {
        return false;
    }

    const GLuint fragShader = compileStage(GL_FRAGMENT_SHADER, fragmentSource, fragmentPath);
    if (fragShader == 0) {
        glDeleteShader(vertShader);
        return false;
    }

    const GLuint program = glCreateProgram();
    glAttachShader(program, vertShader);
    glAttachShader(program, fragShader);
    glLinkProgram(program);

    GLint linked = GL_FALSE;
    glGetProgramiv(program, GL_LINK_STATUS, &linked);
    if (!linked) {
        GLint logLen = 0;
        glGetProgramiv(program, GL_INFO_LOG_LENGTH, &logLen);
        std::string infoLog(static_cast<size_t>(logLen > 0 ? logLen : 1), '\0');
        glGetProgramInfoLog(program, logLen, nullptr, infoLog.data());
        std::cerr << "[Shader Link Error] (" << vertexPath << " + " << fragmentPath << "):\n"
                  << infoLog << "\n";
        glDeleteProgram(program);
        glDeleteShader(vertShader);
        glDeleteShader(fragShader);
        return false;
    }

    glDeleteShader(vertShader);
    glDeleteShader(fragShader);

    if (m_programId != 0) {
        glDeleteProgram(m_programId);
    }
    m_programId = program;
    m_uniformCache.clear();
    m_uniformNames.clear();
    return true;
}

void Shader::use() const {
    glUseProgram(m_programId);
}

GLint Shader::getUniformLocation(std::string_view name) const {
    if (m_programId == 0) {
        return -1;
    }
    auto it = m_uniformCache.find(name);
    if (it != m_uniformCache.end()) {
        return it->second;
    }
    const std::string& stored = m_uniformNames.emplace_back(name);
    const GLint location = glGetUniformLocation(m_programId, stored.c_str());
    m_uniformCache.emplace(std::string_view(stored), location);
    return location;
}

void Shader::setBool(std::string_view name, bool value) const {
    glUniform1i(getUniformLocation(name), value ? 1 : 0);
}

void Shader::setInt(std::string_view name, int value) const {
    glUniform1i(getUniformLocation(name), value);
}

void Shader::setFloat(std::string_view name, float value) const {
    glUniform1f(getUniformLocation(name), value);
}

void Shader::setVec2(std::string_view name, const glm::vec2& value) const {
    glUniform2fv(getUniformLocation(name), 1, glm::value_ptr(value));
}

void Shader::setVec3(std::string_view name, const glm::vec3& value) const {
    glUniform3fv(getUniformLocation(name), 1, glm::value_ptr(value));
}

void Shader::setVec4(std::string_view name, const glm::vec4& value) const {
    glUniform4fv(getUniformLocation(name), 1, glm::value_ptr(value));
}

void Shader::setMat3(std::string_view name, const glm::mat3& value) const {
    glUniformMatrix3fv(getUniformLocation(name), 1, GL_FALSE, glm::value_ptr(value));
}

void Shader::setMat4(std::string_view name, const glm::mat4& value) const {
    glUniformMatrix4fv(getUniformLocation(name), 1, GL_FALSE, glm::value_ptr(value));
}
