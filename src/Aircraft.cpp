#include "Aircraft.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

namespace {

struct ObjFaceCorner {
    int vIdx = -1;
    int vtIdx = -1;
    int vnIdx = -1;
};

ObjFaceCorner parseFaceToken(const std::string& token, int numV, int numVt, int numVn) {
    ObjFaceCorner c;
    const size_t firstSlash = token.find('/');
    const auto resolveIndex = [](const std::string& s, int total) -> int {
        if (s.empty()) return -1;
        const int raw = std::stoi(s);
        if (raw > 0) return raw - 1;
        if (raw < 0) return total + raw;
        return -1;
    };

    if (firstSlash == std::string::npos) {
        c.vIdx = resolveIndex(token, numV);
        return c;
    }

    c.vIdx = resolveIndex(token.substr(0, firstSlash), numV);
    const size_t secondSlash = token.find('/', firstSlash + 1);
    if (secondSlash == std::string::npos) {
        c.vtIdx = resolveIndex(token.substr(firstSlash + 1), numVt);
    } else {
        c.vtIdx = resolveIndex(token.substr(firstSlash + 1, secondSlash - firstSlash - 1), numVt);
        c.vnIdx = resolveIndex(token.substr(secondSlash + 1), numVn);
    }
    return c;
}

void pushFlatTriangle(std::vector<AircraftVertex>& verts,
                      std::vector<uint32_t>& inds,
                      const glm::vec3& a,
                      const glm::vec3& b,
                      const glm::vec3& c) {
    glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);
    const uint32_t base = static_cast<uint32_t>(verts.size());
    verts.push_back({ a, n, glm::vec2(0.0f) });
    verts.push_back({ b, n, glm::vec2(1.0f, 0.0f) });
    verts.push_back({ c, n, glm::vec2(0.5f, 1.0f) });
    inds.push_back(base + 0);
    inds.push_back(base + 1);
    inds.push_back(base + 2);
}

void pushQuad(std::vector<AircraftVertex>& verts,
              std::vector<uint32_t>& inds,
              const glm::vec3& a,
              const glm::vec3& b,
              const glm::vec3& c,
              const glm::vec3& d) {
    pushFlatTriangle(verts, inds, a, b, c);
    pushFlatTriangle(verts, inds, a, c, d);
}

AircraftAttachMesh uploadAttachMesh(const std::vector<AircraftVertex>& verts,
                                    const std::vector<uint32_t>& inds) {
    AircraftAttachMesh mesh;
    if (verts.empty() || inds.empty()) return mesh;
    mesh.indexCount = static_cast<uint32_t>(inds.size());

    glGenVertexArrays(1, &mesh.vao);
    glGenBuffers(1, &mesh.vbo);
    glGenBuffers(1, &mesh.ebo);

    glBindVertexArray(mesh.vao);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(AircraftVertex)),
                 verts.data(),
                 GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(inds.size() * sizeof(uint32_t)),
                 inds.data(),
                 GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, texCoord)));
    glBindVertexArray(0);
    return mesh;
}

void destroyAttachMesh(AircraftAttachMesh& mesh) {
    if (mesh.ebo != 0) { glDeleteBuffers(1, &mesh.ebo); mesh.ebo = 0; }
    if (mesh.vbo != 0) { glDeleteBuffers(1, &mesh.vbo); mesh.vbo = 0; }
    if (mesh.vao != 0) { glDeleteVertexArrays(1, &mesh.vao); mesh.vao = 0; }
    mesh.indexCount = 0;
}

// Tapered airfoil control surface hinged along Z=0 (spanning -halfSpanX..+halfSpanX, extending to Z=chordZ)
AircraftAttachMesh createBeveledSurfaceMesh(float halfSpanX, float chordZ, float halfThickLE, float halfThickTE) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const glm::vec3 ltLE(-halfSpanX, +halfThickLE, 0.0f);
    const glm::vec3 rtLE(+halfSpanX, +halfThickLE, 0.0f);
    const glm::vec3 rtTE(+halfSpanX, +halfThickTE, chordZ);
    const glm::vec3 ltTE(-halfSpanX, +halfThickTE, chordZ);
    const glm::vec3 lbLE(-halfSpanX, -halfThickLE, 0.0f);
    const glm::vec3 rbLE(+halfSpanX, -halfThickLE, 0.0f);
    const glm::vec3 rbTE(+halfSpanX, -halfThickTE, chordZ);
    const glm::vec3 lbTE(-halfSpanX, -halfThickTE, chordZ);

    pushQuad(v, i, ltLE, ltTE, rtTE, rtLE); // Top (+Y)
    pushQuad(v, i, lbLE, rbLE, rbTE, lbTE); // Bottom (-Y)
    pushQuad(v, i, ltLE, rtLE, rbLE, lbLE); // Leading hinge edge (-Z)
    pushQuad(v, i, rtTE, ltTE, lbTE, rbTE); // Trailing edge (+Z)
    pushQuad(v, i, ltTE, ltLE, lbLE, lbTE); // Left cap (-X)
    pushQuad(v, i, rtLE, rtTE, rbTE, rbLE); // Right cap (+X)
    return uploadAttachMesh(v, i);
}

// Airfoil-section control surface (flap, aileron, slat, spoiler or elevator).
// Hinged along Z = 0 at the leading edge, extending to Z = chordZ, with a rounded
// leading edge and a thin trailing edge, smooth-shaded around the section and
// closed with flat end caps. Same local frame as createBeveledSurfaceMesh.
AircraftAttachMesh createAirfoilSurfaceMesh(float halfSpanX, float chordZ, float hLE, float hTE) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const int N = 9;                 // chordwise samples per side (cosine spaced)
    const int R = 2 * N - 2;         // closed ring points
    std::vector<glm::vec3> ring(R), nr(R);
    std::vector<glm::vec3> upper(N);
    for (int k = 0; k < N; ++k) {
        const float u = 0.5f * (1.0f - std::cos(3.14159265f * static_cast<float>(k) / static_cast<float>(N - 1)));
        const float bulge = std::sqrt(std::max(0.0f, 1.0f - 0.86f * u * u));
        upper[k] = glm::vec3(0.0f, hTE + (hLE - hTE) * bulge, chordZ * u);
    }
    int idx = 0;
    for (int k = 0; k < N; ++k) ring[idx++] = upper[k];
    for (int k = N - 2; k >= 1; --k) ring[idx++] = glm::vec3(0.0f, -upper[k].y, upper[k].z);
    for (int r = 0; r < R; ++r) {
        const glm::vec3& p0 = ring[(r + R - 1) % R];
        const glm::vec3& p1 = ring[(r + 1) % R];
        glm::vec3 t = p1 - p0;
        t.x = 0.0f;
        const float l = glm::length(t);
        t = (l > 1e-6f) ? (t / l) : glm::vec3(0.0f, 0.0f, 1.0f);
        nr[r] = glm::normalize(glm::vec3(0.0f, t.z, -t.y));
    }
    const float xs[3] = { -halfSpanX, 0.0f, +halfSpanX };
    const uint32_t base = static_cast<uint32_t>(v.size());
    for (int s = 0; s < 3; ++s) {
        for (int r = 0; r < R; ++r) {
            v.push_back({ glm::vec3(xs[s], ring[r].y, ring[r].z), nr[r], glm::vec2(0.0f) });
        }
    }
    const glm::vec3 q0 = v[base + 0].position, q1 = v[base + 1].position, q2 = v[base + R + 1].position;
    const bool flip = glm::dot(glm::cross(q1 - q0, q2 - q0), nr[0]) < 0.0f;
    for (int s = 0; s < 2; ++s) {
        for (int r = 0; r < R; ++r) {
            const int r1 = (r + 1) % R;
            const uint32_t a = base + static_cast<uint32_t>(s * R + r);
            const uint32_t b = base + static_cast<uint32_t>(s * R + r1);
            const uint32_t c = base + static_cast<uint32_t>((s + 1) * R + r1);
            const uint32_t d = base + static_cast<uint32_t>((s + 1) * R + r);
            if (!flip) { i.push_back(a); i.push_back(b); i.push_back(c); i.push_back(a); i.push_back(c); i.push_back(d); }
            else { i.push_back(a); i.push_back(c); i.push_back(b); i.push_back(a); i.push_back(d); i.push_back(c); }
        }
    }
    for (int end = 0; end < 2; ++end) {
        const float x = (end == 0) ? -halfSpanX : +halfSpanX;
        const glm::vec3 nrm(end == 0 ? -1.0f : 1.0f, 0.0f, 0.0f);
        const uint32_t cBase = static_cast<uint32_t>(v.size());
        v.push_back({ glm::vec3(x, 0.0f, chordZ * 0.42f), nrm, glm::vec2(0.5f) });
        for (int r = 0; r < R; ++r) v.push_back({ glm::vec3(x, ring[r].y, ring[r].z), nrm, glm::vec2(0.0f) });
        for (int r = 0; r < R; ++r) {
            const int r1 = (r + 1) % R;
            const uint32_t a = cBase, b = cBase + 1 + static_cast<uint32_t>(r), c = cBase + 1 + static_cast<uint32_t>(r1);
            const bool capFlip = glm::dot(glm::cross(v[b].position - v[a].position, v[c].position - v[a].position), nrm) < 0.0f;
            if (!capFlip) { i.push_back(a); i.push_back(b); i.push_back(c); }
            else { i.push_back(a); i.push_back(c); i.push_back(b); }
        }
    }
    return uploadAttachMesh(v, i);
}

// Airfoil-section swept rudder with rounded leading edge, thin trailing edge and
// tapered chord/thickness. Hinged along the swept line through (0, 0, 0).
AircraftAttachMesh createAirfoilRudderMesh(float heightY, float baseChordZ, float topChordZ, float halfThick, float sweepDeg) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const int N = 9;
    const int R = 2 * N - 2;
    const float tanSweep = std::tan(glm::radians(sweepDeg));
    std::vector<glm::vec2> ring(R), nr(R);   // (x, zLocal)
    std::vector<float> upperX(N), upperZ(N);
    for (int k = 0; k < N; ++k) {
        const float u = 0.5f * (1.0f - std::cos(3.14159265f * static_cast<float>(k) / static_cast<float>(N - 1)));
        const float bulge = std::sqrt(std::max(0.0f, 1.0f - 0.86f * u * u));
        upperX[k] = halfThick * 0.42f + (halfThick - halfThick * 0.42f) * bulge;
        upperZ[k] = u;
    }
    int idx = 0;
    for (int k = 0; k < N; ++k) ring[idx++] = glm::vec2(+upperX[k], upperZ[k]);
    for (int k = N - 2; k >= 1; --k) ring[idx++] = glm::vec2(-upperX[k], upperZ[k]);
    for (int r = 0; r < R; ++r) {
        const glm::vec2 p0 = ring[(r + R - 1) % R];
        const glm::vec2 p1 = ring[(r + 1) % R];
        glm::vec2 t = p1 - p0;
        const float l = glm::length(t);
        t = (l > 1e-6f) ? (t / l) : glm::vec2(0.0f, 1.0f);
        nr[r] = glm::normalize(glm::vec2(t.y, -t.x));
    }
    const int S = 4;
    const auto chordAt = [&](float t) { return baseChordZ + (topChordZ - baseChordZ) * t; };
    const auto thickAt = [&](float t) { return 1.0f + (0.62f - 1.0f) * t; };
    const uint32_t base = static_cast<uint32_t>(v.size());
    for (int s = 0; s < S; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(S - 1);
        const float y = heightY * t;
        const float z0 = y * tanSweep;
        const glm::vec3 n3(nr[0].x, 0.0f, nr[0].y);
        (void)n3;
        for (int r = 0; r < R; ++r) {
            const glm::vec3 p(ring[r].x * thickAt(t), y, z0 + ring[r].y * chordAt(t));
            const glm::vec3 n = glm::normalize(glm::vec3(nr[r].x, 0.0f, nr[r].y));
            v.push_back({ p, n, glm::vec2(0.0f) });
        }
    }
    const glm::vec3 q0 = v[base + 0].position, q1 = v[base + 1].position, q2 = v[base + R + 1].position;
    const bool flip = glm::dot(glm::cross(q1 - q0, q2 - q0), v[base].normal) < 0.0f;
    for (int s = 0; s < S - 1; ++s) {
        for (int r = 0; r < R; ++r) {
            const int r1 = (r + 1) % R;
            const uint32_t a = base + static_cast<uint32_t>(s * R + r);
            const uint32_t b = base + static_cast<uint32_t>(s * R + r1);
            const uint32_t c = base + static_cast<uint32_t>((s + 1) * R + r1);
            const uint32_t d = base + static_cast<uint32_t>((s + 1) * R + r);
            if (!flip) { i.push_back(a); i.push_back(b); i.push_back(c); i.push_back(a); i.push_back(c); i.push_back(d); }
            else { i.push_back(a); i.push_back(c); i.push_back(b); i.push_back(a); i.push_back(d); i.push_back(c); }
        }
    }
    for (int end = 0; end < 2; ++end) {
        const float t = (end == 0) ? 0.0f : 1.0f;
        const float y = heightY * t, z0 = y * tanSweep, ch = chordAt(t), th = thickAt(t);
        const glm::vec3 nrm(0.0f, end == 0 ? -1.0f : 1.0f, 0.0f);
        const uint32_t cBase = static_cast<uint32_t>(v.size());
        v.push_back({ glm::vec3(0.0f, y, z0 + ch * 0.42f), nrm, glm::vec2(0.5f) });
        for (int r = 0; r < R; ++r) v.push_back({ glm::vec3(ring[r].x * th, y, z0 + ring[r].y * ch), nrm, glm::vec2(0.0f) });
        for (int r = 0; r < R; ++r) {
            const int r1 = (r + 1) % R;
            const uint32_t a = cBase, b = cBase + 1 + static_cast<uint32_t>(r), c = cBase + 1 + static_cast<uint32_t>(r1);
            const bool capFlip = glm::dot(glm::cross(v[b].position - v[a].position, v[c].position - v[a].position), nrm) < 0.0f;
            if (!capFlip) { i.push_back(a); i.push_back(b); i.push_back(c); }
            else { i.push_back(a); i.push_back(c); i.push_back(b); }
        }
    }
    return uploadAttachMesh(v, i);
}

// Swept vertical rudder panel hinged along the 16 deg tail fin trailing line through (0, 0, 0)
AircraftAttachMesh createVerticalRudderMesh(float heightY, float baseChordZ, float topChordZ, float halfThick, float sweepDeg) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float tanSweep = std::tan(glm::radians(sweepDeg));
    const float teTop = heightY * tanSweep + topChordZ;
    const float teBot = baseChordZ;
    const float leTop = heightY * tanSweep;
    const float leBot = 0.0f;
    const float htTop = halfThick * 0.65f;

    const glm::vec3 lBL(-halfThick, 0.0f, leBot), rBL(+halfThick, 0.0f, leBot);
    const glm::vec3 lBT(-halfThick * 0.45f, 0.0f, teBot), rBT(+halfThick * 0.45f, 0.0f, teBot);
    const glm::vec3 lTL(-htTop, heightY, leTop), rTL(+htTop, heightY, leTop);
    const glm::vec3 lTT(-htTop * 0.45f, heightY, teTop), rTT(+htTop * 0.45f, heightY, teTop);

    pushQuad(v, i, lBL, lTL, lTT, lBT); // Left side (-X)
    pushQuad(v, i, rTL, rBL, rBT, rTT); // Right side (+X)
    pushQuad(v, i, rBL, lBL, lTL, rTL); // Leading hinge edge
    pushQuad(v, i, lBT, lTT, rTT, rBT); // Trailing edge
    pushQuad(v, i, lTL, rTL, rTT, lTT); // Top cap
    pushQuad(v, i, rBL, lBL, lBT, rBT); // Bottom cap
    return uploadAttachMesh(v, i);
}

void appendBox(std::vector<AircraftVertex>& v,
               std::vector<uint32_t>& i,
               const glm::vec3& c,
               const glm::vec3& h) {
    const glm::vec3 p000 = c + glm::vec3(-h.x, -h.y, -h.z);
    const glm::vec3 p100 = c + glm::vec3(+h.x, -h.y, -h.z);
    const glm::vec3 p110 = c + glm::vec3(+h.x, +h.y, -h.z);
    const glm::vec3 p010 = c + glm::vec3(-h.x, +h.y, -h.z);
    const glm::vec3 p001 = c + glm::vec3(-h.x, -h.y, +h.z);
    const glm::vec3 p101 = c + glm::vec3(+h.x, -h.y, +h.z);
    const glm::vec3 p111 = c + glm::vec3(+h.x, +h.y, +h.z);
    const glm::vec3 p011 = c + glm::vec3(-h.x, +h.y, +h.z);
    pushQuad(v, i, p010, p110, p111, p011);
    pushQuad(v, i, p000, p001, p101, p100);
    pushQuad(v, i, p000, p100, p110, p010);
    pushQuad(v, i, p101, p001, p011, p111);
    pushQuad(v, i, p001, p000, p010, p011);
    pushQuad(v, i, p100, p101, p111, p110);
}

void appendCylinderX(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& i,
                     float xCenter,
                     float width,
                     float radius,
                     int segs) {
    const float xL = xCenter - width * 0.5f;
    const float xR = xCenter + width * 0.5f;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float y0 = std::cos(a0) * radius, z0 = std::sin(a0) * radius;
        const float y1 = std::cos(a1) * radius, z1 = std::sin(a1) * radius;
        const glm::vec3 pL0(xL, y0, z0), pL1(xL, y1, z1);
        const glm::vec3 pR0(xR, y0, z0), pR1(xR, y1, z1);
        pushQuad(v, i, pL0, pL1, pR1, pR0);
        pushFlatTriangle(v, i, glm::vec3(xL, 0.0f, 0.0f), pL1, pL0);
        pushFlatTriangle(v, i, glm::vec3(xR, 0.0f, 0.0f), pR0, pR1);
    }
}

void appendCylinderY(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& i,
                     float yTop,
                     float yBot,
                     float radius,
                     int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float x0 = std::cos(a0) * radius, z0 = std::sin(a0) * radius;
        const float x1 = std::cos(a1) * radius, z1 = std::sin(a1) * radius;
        pushQuad(v, i, glm::vec3(x0, yTop, z0), glm::vec3(x0, yBot, z0),
                 glm::vec3(x1, yBot, z1), glm::vec3(x1, yTop, z1));
    }
}

AircraftAttachMesh createStrutMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendCylinderY(v, i, 0.0f, -0.74f, 0.062f, 12);     // Outer painted oleo housing barrel
    appendCylinderY(v, i, -0.14f, -0.26f, 0.078f, 12);   // Upper actuator steering collar
    appendCylinderY(v, i, -0.58f, -1.0f, 0.044f, 12);    // Polished chrome inner oleo shock piston
    appendCylinderX(v, i, 0.0f, 0.34f, 0.042f, 10);      // Pivot trunnion pin
    // Dual articulated scissor torque links (upper + lower trailing arms)
    appendBox(v, i, glm::vec3(0.0f, -0.34f, 0.105f), glm::vec3(0.024f, 0.18f, 0.028f));
    appendBox(v, i, glm::vec3(0.0f, -0.58f, 0.118f), glm::vec3(0.024f, 0.19f, 0.028f));
    appendBox(v, i, glm::vec3(0.0f, -0.46f, 0.135f), glm::vec3(0.032f, 0.028f, 0.032f)); // Apex hinge pin
    appendCylinderX(v, i, 0.0f, 0.42f, 0.040f, 10);      // Lower bogie axle fork
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createTireMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Dual rounded/chamfered tires flanking the center oleo fork, plus axle bar
    appendCylinderX(v, i, -0.56f, 0.44f, 1.0f, 18);
    appendCylinderX(v, i, +0.56f, 0.44f, 1.0f, 18);
    appendCylinderX(v, i, -0.56f, 0.50f, 0.88f, 18);
    appendCylinderX(v, i, +0.56f, 0.50f, 0.88f, 18);
    appendCylinderX(v, i, 0.0f, 1.56f, 0.28f, 10);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createWheelRimMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Machined aluminum wheel hubs & brake drums centered inside the dual tires
    appendCylinderX(v, i, -0.56f, 0.54f, 0.52f, 14);
    appendCylinderX(v, i, +0.56f, 0.54f, 0.52f, 14);
    return uploadAttachMesh(v, i);
}

// Revolved profile around the X axis at xCenter. prof = (dx, radius) pairs, ordered by dx.
void appendRevolveX(std::vector<AircraftVertex>& v,
                    std::vector<uint32_t>& i,
                    float xCenter,
                    const std::vector<std::pair<float, float>>& prof,
                    int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (size_t k = 0; k + 1 < prof.size(); ++k) {
        const float xA = xCenter + prof[k].first, rA = prof[k].second;
        const float xB = xCenter + prof[k + 1].first, rB = prof[k + 1].second;
        for (int s = 0; s < segs; ++s) {
            const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
            const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
            const glm::vec3 pA0(xA, std::cos(a0) * rA, std::sin(a0) * rA);
            const glm::vec3 pA1(xA, std::cos(a1) * rA, std::sin(a1) * rA);
            const glm::vec3 pB0(xB, std::cos(a0) * rB, std::sin(a0) * rB);
            const glm::vec3 pB1(xB, std::cos(a1) * rB, std::sin(a1) * rB);
            pushQuad(v, i, pA0, pA1, pB1, pB0);
        }
    }
}

// Premium 737-style landing gear parts (normalised like the standard set: strut along -Y,
// wheel radius 1.0, half tyre width 0.25, then scaled per leg by the attach draw list).
AircraftAttachMesh createStrutMeshDetailed() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendCylinderY(v, i, 0.03f, -0.56f, 0.072f, 16);    // painted oleo housing barrel
    appendCylinderY(v, i, 0.06f, -0.10f, 0.050f, 12);    // upper mount trunnion neck
    appendCylinderY(v, i, -0.08f, -0.20f, 0.092f, 16);   // steering / actuator collar
    appendCylinderY(v, i, -0.54f, -0.97f, 0.050f, 14);   // polished chrome shock piston
    appendCylinderY(v, i, -0.69f, -0.76f, 0.066f, 14);   // lower gland nut
    appendCylinderX(v, i, 0.0f, 0.42f, 0.048f, 12);      // pivot trunnion pin
    // Dual articulated scissor torque links ahead of the strut
    appendBox(v, i, glm::vec3(0.0f, -0.30f, 0.125f), glm::vec3(0.028f, 0.17f, 0.030f));
    appendBox(v, i, glm::vec3(0.0f, -0.56f, 0.150f), glm::vec3(0.028f, 0.18f, 0.030f));
    appendBox(v, i, glm::vec3(0.0f, -0.43f, 0.170f), glm::vec3(0.034f, 0.030f, 0.034f));
    // Side stay / drag brace behind the strut
    appendBox(v, i, glm::vec3(0.0f, -0.30f, -0.115f), glm::vec3(0.026f, 0.20f, 0.026f));
    appendBox(v, i, glm::vec3(0.0f, -0.54f, -0.135f), glm::vec3(0.022f, 0.14f, 0.022f));
    // Brake hydraulic lines running down both sides
    appendBox(v, i, glm::vec3(+0.086f, -0.44f, 0.030f), glm::vec3(0.013f, 0.34f, 0.013f));
    appendBox(v, i, glm::vec3(-0.086f, -0.40f, 0.030f), glm::vec3(0.013f, 0.30f, 0.013f));
    // Lower bogie axle fork and brake torque plate
    appendCylinderX(v, i, 0.0f, 0.46f, 0.052f, 12);
    appendBox(v, i, glm::vec3(0.0f, -0.84f, 0.0f), glm::vec3(0.27f, 0.035f, 0.050f));
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createTireMeshDetailed() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Rounded-shoulder tire with circumferential tread grooves
    const std::vector<std::pair<float, float>> prof = {
        {-0.24f, 0.62f}, {-0.25f, 0.80f}, {-0.23f, 0.93f}, {-0.18f, 0.985f}, {-0.12f, 1.00f},
        {-0.088f, 1.00f}, {-0.078f, 0.965f}, {-0.068f, 0.965f}, {-0.058f, 1.00f},
        { 0.058f, 1.00f}, { 0.068f, 0.965f}, { 0.078f, 0.965f}, { 0.088f, 1.00f}, { 0.12f, 1.00f},
        { 0.18f, 0.985f}, { 0.23f, 0.93f}, { 0.25f, 0.80f}, { 0.24f, 0.62f},
    };
    for (float xc : { -0.56f, +0.56f }) {
        appendRevolveX(v, i, xc, prof, 24);
        appendCylinderX(v, i, xc, 0.48f, 0.62f, 16); // inner bead barrel
    }
    appendCylinderX(v, i, 0.0f, 1.56f, 0.28f, 10);   // axle bar
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createWheelRimMeshDetailed() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    constexpr float kTwoPi = 6.28318530718f;
    for (float xc : { -0.56f, +0.56f }) {
        appendCylinderX(v, i, xc, 0.46f, 0.58f, 20);   // machined alloy rim barrel
        appendCylinderX(v, i, xc, 0.52f, 0.36f, 16);   // recessed hub web
        appendCylinderX(v, i, xc, 0.62f, 0.15f, 14);   // projecting hub cap
        // Hub cap lug nuts on both wheel faces
        for (int side = -1; side <= 1; side += 2) {
            for (int b = 0; b < 8; ++b) {
                const float a = kTwoPi * static_cast<float>(b) / 8.0f;
                const glm::vec3 c(xc + side * 0.315f, std::cos(a) * 0.245f, std::sin(a) * 0.245f);
                appendBox(v, i, c, glm::vec3(0.020f, 0.030f, 0.030f));
            }
        }
    }
    // Inboard brake disc pack between the wheels
    appendCylinderX(v, i, 0.0f, 0.20f, 0.42f, 16);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createFlapTrackMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Sleek streamlined under-wing flap track fairing canoe along Z
    appendBox(v, i, glm::vec3(0.0f, -0.02f, 0.05f), glm::vec3(0.045f, 0.055f, 0.34f));
    appendBox(v, i, glm::vec3(0.0f, -0.03f, 0.42f), glm::vec3(0.030f, 0.036f, 0.16f));
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBezelRingMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Parabolic anodized light housing bucket opening along -Z
    constexpr int kSegs = 12;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(kSegs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(kSegs);
        const float x0 = std::cos(a0), y0 = std::sin(a0);
        const float x1 = std::cos(a1), y1 = std::sin(a1);
        pushQuad(v, i,
                 glm::vec3(x0 * 0.72f, y0 * 0.72f, +0.9f),
                 glm::vec3(x0 * 1.15f, y0 * 1.15f, -0.4f),
                 glm::vec3(x1 * 1.15f, y1 * 1.15f, -0.4f),
                 glm::vec3(x1 * 0.72f, y1 * 0.72f, +0.9f));
    }
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBeamConeMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Open volumetric cone extending along -Z from z=0 (radius 0.12) to z=-1 (radius 1.0)
    constexpr int kSegs = 14;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(kSegs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(kSegs);
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);
        pushQuad(v, i,
                 glm::vec3(c0 * 0.12f, s0 * 0.12f,  0.0f),
                 glm::vec3(c0 * 1.00f, s0 * 1.00f, -1.0f),
                 glm::vec3(c1 * 1.00f, s1 * 1.00f, -1.0f),
                 glm::vec3(c1 * 0.12f, s1 * 0.12f,  0.0f));
    }
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBoxMesh(const glm::vec3& halfExtents) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendBox(v, i, glm::vec3(0.0f), halfExtents);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBulbSphereMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    constexpr int kRings = 6;
    constexpr int kSectors = 10;
    constexpr float kPi = 3.14159265359f;
    for (int r = 0; r <= kRings; ++r) {
        const float phi = kPi * static_cast<float>(r) / static_cast<float>(kRings);
        const float y = std::cos(phi);
        const float sinPhi = std::sin(phi);
        for (int s = 0; s <= kSectors; ++s) {
            const float theta = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kSectors);
            const glm::vec3 p(sinPhi * std::cos(theta), y, sinPhi * std::sin(theta));
            v.push_back({ p, glm::normalize(p), glm::vec2(static_cast<float>(s) / kSectors, static_cast<float>(r) / kRings) });
        }
    }
    for (int r = 0; r < kRings; ++r) {
        for (int s = 0; s < kSectors; ++s) {
            const uint32_t a = static_cast<uint32_t>(r * (kSectors + 1) + s);
            const uint32_t b = a + static_cast<uint32_t>(kSectors + 1);
            i.push_back(a); i.push_back(b); i.push_back(a + 1);
            i.push_back(a + 1); i.push_back(b); i.push_back(b + 1);
        }
    }
    return uploadAttachMesh(v, i);
}

// Rotating turbofan fan: forward spinner cone plus twisted fan blades in the Z=0 plane.
// Drawn in a nacelle inlet, rotated about the local Z axis by the engine spool angle.
AircraftAttachMesh createFanMesh(float hubRadius, float tipRadius, int bladeCount = 16) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    if (tipRadius <= 0.01f) return uploadAttachMesh(v, i);
    constexpr float kTwoPi = 6.28318530718f;
    constexpr int kSegs = 16;

    // Spinner cone pointing forward (-Z), nose tip in front of the blade plane
    const float tipZ = -0.150f, baseZ = 0.025f;
    const float tipR = hubRadius * 0.16f;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / kSegs;
        const float a1 = kTwoPi * static_cast<float>(s + 1) / kSegs;
        const glm::vec3 b0(std::cos(a0) * hubRadius, std::sin(a0) * hubRadius, baseZ);
        const glm::vec3 b1(std::cos(a1) * hubRadius, std::sin(a1) * hubRadius, baseZ);
        const glm::vec3 t0(std::cos(a0) * tipR, std::sin(a0) * tipR, tipZ);
        const glm::vec3 t1(std::cos(a1) * tipR, std::sin(a1) * tipR, tipZ);
        pushQuad(v, i, b0, t0, t1, b1);
    }
    // Spinner tip cap
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / kSegs;
        const float a1 = kTwoPi * static_cast<float>(s + 1) / kSegs;
        pushFlatTriangle(v, i, glm::vec3(0.0f, 0.0f, tipZ - 0.012f),
                         glm::vec3(std::cos(a0) * tipR, std::sin(a0) * tipR, tipZ),
                         glm::vec3(std::cos(a1) * tipR, std::sin(a1) * tipR, tipZ));
    }

    // Fan blades: thin twisted panels from the hub to the tip
    const float r0 = hubRadius * 0.72f, r1 = tipRadius * 0.985f;
    const float chordRoot = 0.062f, chordTip = 0.105f;
    const float zRoot = -0.030f, zTip = +0.020f;
    const float halfThick = 0.0045f;
    for (int b = 0; b < bladeCount; ++b) {
        const float ang = kTwoPi * static_cast<float>(b) / bladeCount;
        const float ca = std::cos(ang), sa = std::sin(ang);
        const glm::vec3 rad(ca, sa, 0.0f);
        const glm::vec3 tan(-sa, ca, 0.0f);
        const glm::vec3 zdir(0.0f, 0.0f, 1.0f);
        const auto pt = [&](float r, float c, float z) {
            return rad * r + tan * c + zdir * z;
        };
        // root corners (leading / trailing) and tip corners, with sweep and twist
        const glm::vec3 rLE = pt(r0, +chordRoot * 0.5f, zRoot);
        const glm::vec3 rTE = pt(r0, -chordRoot * 0.5f, zRoot + 0.018f);
        const glm::vec3 tLE = pt(r1, +chordTip * 0.5f, zTip);
        const glm::vec3 tTE = pt(r1, -chordTip * 0.5f, zTip + 0.030f);
        const glm::vec3 nOff = glm::normalize(glm::cross(tLE - rLE, tTE - rLE)) * halfThick;
        // front and back faces
        pushQuad(v, i, rLE + nOff, rTE + nOff, tTE + nOff, tLE + nOff);
        pushQuad(v, i, rLE - nOff, tLE - nOff, tTE - nOff, rTE - nOff);
        // thin edge strips
        pushQuad(v, i, rLE - nOff, rLE + nOff, rTE + nOff, rTE - nOff);
        pushQuad(v, i, tLE + nOff, tLE - nOff, tTE - nOff, tTE + nOff);
        pushQuad(v, i, rLE - nOff, tLE - nOff, tLE + nOff, rLE + nOff);
        pushQuad(v, i, rTE + nOff, tTE + nOff, tTE - nOff, rTE - nOff);
    }
    return uploadAttachMesh(v, i);
}

// Fairing loft along -Y: stations of (y, halfWidthX, halfChordZ, zCenter).
void appendFairingY(std::vector<AircraftVertex>& v, std::vector<uint32_t>& i,
                    const std::vector<std::array<float, 4>>& st, int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (size_t k = 0; k + 1 < st.size(); ++k) {
        for (int s = 0; s < segs; ++s) {
            const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
            const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
            const auto pt = [&](size_t idx, float a) {
                return glm::vec3(std::cos(a) * st[idx][1], st[idx][0], st[idx][3] + std::sin(a) * st[idx][2]);
            };
            pushQuad(v, i, pt(k, a0), pt(k, a1), pt(k + 1, a1), pt(k + 1, a0));
        }
    }
}

// Light general-aviation landing gear: oleo strut with a streamlined belly-to-strut
// fairing, chrome shock piston, axle fork and single rounded tire and hub.
AircraftAttachMesh createStrutMeshLight() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendCylinderY(v, i, 0.02f, -0.52f, 0.060f, 16);    // painted oleo housing
    appendCylinderY(v, i, 0.04f, -0.08f, 0.084f, 16);    // upper attachment collar
    appendCylinderY(v, i, -0.10f, -0.20f, 0.078f, 16);   // steering / actuator collar
    appendCylinderY(v, i, -0.505f, -0.54f, 0.070f, 16);  // lower gland nut
    appendCylinderY(v, i, -0.50f, -0.94f, 0.040f, 14);   // polished chrome shock piston
    appendCylinderX(v, i, 0.0f, 0.24f, 0.040f, 12);      // pivot pin
    appendBox(v, i, glm::vec3(0.0f, -0.92f, 0.0f), glm::vec3(0.050f, 0.070f, 0.048f));  // axle fork
    // Streamlined spring-steel leg fairing: blends the belly socket into the strut.
    appendFairingY(v, i, {
        {  0.070f, 0.046f, 0.112f, 0.000f },
        { -0.010f, 0.062f, 0.140f, 0.004f },
        { -0.110f, 0.060f, 0.122f, 0.012f },
        { -0.230f, 0.052f, 0.096f, 0.016f },
        { -0.350f, 0.044f, 0.072f, 0.018f },
    }, 16);
    return uploadAttachMesh(v, i);
}

// Streamlined wheel fairing ("wheel pant") for light general-aviation gear.
// Local origin = wheel axle centre (+X lateral, +Y up, +Z aft, -Z forward).
// Smooth superellipse loft around the tire: rounded nose ahead of the tire, long
// teardrop tail behind it, and an underside high enough that the tire tread shows.
void appendWheelFairingMesh(std::vector<AircraftVertex>& v, std::vector<uint32_t>& i,
                            float tireR, float tireHalfW, float lenF, float lenA,
                            float clearance, int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    const float ts[] = { 0.0f, 0.03f, 0.08f, 0.15f, 0.24f, 0.35f, 0.48f, 0.62f, 0.76f, 0.88f, 0.96f, 1.0f };
    const int nSt = static_cast<int>(sizeof(ts) / sizeof(ts[0]));
    const float L = lenF + lenA;
    std::vector<glm::vec3> P(static_cast<size_t>(nSt * segs));
    std::vector<glm::vec3> N(static_cast<size_t>(nSt * segs), glm::vec3(0.0f));
    for (int s = 0; s < nSt; ++s) {
        const float t = ts[s];
        float k = std::pow(std::max(std::sin(3.14159265f * std::pow(t, 0.60f)), 0.0f), 0.70f);
        k = std::max(k, 0.035f);
        const float yTop = (tireR + clearance) * k;
        const float yBot = -tireR * 0.46f * k;
        const float yc = (yTop + yBot) * 0.5f + tireR * 0.05f * (1.0f - k);
        const float hh = (yTop - yBot) * 0.5f;
        const float hw = (tireHalfW + 0.056f) * (0.50f + 0.50f * k) * k;
        const float z = -lenF + t * L;
        for (int a = 0; a < segs; ++a) {
            const float ang = kTwoPi * static_cast<float>(a) / static_cast<float>(segs);
            const float c = std::cos(ang), sn = std::sin(ang);
            const float ex = (c >= 0.0f ? 1.0f : -1.0f) * std::pow(std::abs(c), 2.0f / 2.5f);
            const float ey = (sn >= 0.0f ? 1.0f : -1.0f) * std::pow(std::abs(sn), 2.0f / 2.5f);
            P[static_cast<size_t>(s * segs + a)] = glm::vec3(hw * ex, yc + hh * ey, z);
        }
    }
    for (int s = 0; s + 1 < nSt; ++s) {
        for (int a = 0; a < segs; ++a) {
            const int a1 = (a + 1) % segs;
            const size_t i00 = static_cast<size_t>(s * segs + a), i01 = static_cast<size_t>(s * segs + a1);
            const size_t i10 = static_cast<size_t>((s + 1) * segs + a), i11 = static_cast<size_t>((s + 1) * segs + a1);
            const glm::vec3 fn = glm::cross(P[i01] - P[i00], P[i10] - P[i00]) +
                                 glm::cross(P[i11] - P[i00], P[i10] - P[i00]);
            N[i00] += fn; N[i01] += fn; N[i10] += fn; N[i11] += fn;
        }
    }
    for (size_t idx = 0; idx < N.size(); ++idx) {
        N[idx] = (glm::length(N[idx]) > 1e-12f) ? glm::normalize(N[idx]) : glm::vec3(0.0f, 1.0f, 0.0f);
    }
    const auto emitTri = [&](size_t ia, size_t ib, size_t ic) {
        const glm::vec3 fn = glm::cross(P[ib] - P[ia], P[ic] - P[ia]);
        if (glm::dot(fn, fn) < 1e-16f) return;
        const glm::vec3 out = N[ia] + N[ib] + N[ic];
        const uint32_t base = static_cast<uint32_t>(v.size());
        if (glm::dot(fn, out) >= 0.0f) {
            v.push_back({ P[ia], N[ia], glm::vec2(0.0f) }); v.push_back({ P[ib], N[ib], glm::vec2(0.0f) });
            v.push_back({ P[ic], N[ic], glm::vec2(0.0f) });
        } else {
            v.push_back({ P[ia], N[ia], glm::vec2(0.0f) }); v.push_back({ P[ic], N[ic], glm::vec2(0.0f) });
            v.push_back({ P[ib], N[ib], glm::vec2(0.0f) });
        }
        i.push_back(base); i.push_back(base + 1); i.push_back(base + 2);
    };
    for (int s = 0; s + 1 < nSt; ++s) {
        for (int a = 0; a < segs; ++a) {
            const int a1 = (a + 1) % segs;
            emitTri(static_cast<size_t>(s * segs + a), static_cast<size_t>(s * segs + a1), static_cast<size_t>((s + 1) * segs + a1));
            emitTri(static_cast<size_t>(s * segs + a), static_cast<size_t>((s + 1) * segs + a1), static_cast<size_t>((s + 1) * segs + a));
        }
    }
    // Rounded tip caps (front -Z, rear +Z).
    for (int end = 0; end < 2; ++end) {
        const int s = (end == 0) ? 0 : (nSt - 1);
        glm::vec3 c(0.0f);
        for (int a = 0; a < segs; ++a) c += P[static_cast<size_t>(s * segs + a)];
        c /= static_cast<float>(segs);
        const glm::vec3 outDir(0.0f, 0.0f, end == 0 ? -1.0f : 1.0f);
        for (int a = 0; a < segs; ++a) {
            const int a1 = (a + 1) % segs;
            const glm::vec3& p0 = P[static_cast<size_t>(s * segs + a)];
            const glm::vec3& p1 = P[static_cast<size_t>(s * segs + a1)];
            if (glm::dot(glm::cross(p0 - c, p1 - c), outDir) >= 0.0f) pushFlatTriangle(v, i, c, p0, p1);
            else pushFlatTriangle(v, i, c, p1, p0);
        }
    }
}

AircraftAttachMesh createGearFairingMesh(bool nose, float tireRadius, float tireHalfWidth) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    if (nose) appendWheelFairingMesh(v, i, tireRadius, tireHalfWidth, 0.40f, 0.36f, 0.040f, 20);
    else appendWheelFairingMesh(v, i, tireRadius, tireHalfWidth, 0.50f, 0.46f, 0.056f, 22);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createTireMeshLight() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Single rounded-shoulder tire with circumferential tread grooves and rounded sidewalls
    // (normalised: radius 1.0, half tyre width 0.75, scaled per leg by the attach draw list).
    const std::vector<std::pair<float, float>> prof = {
        {-0.70f, 0.60f}, {-0.74f, 0.74f}, {-0.75f, 0.86f}, {-0.71f, 0.945f}, {-0.62f, 0.985f}, {-0.50f, 1.00f},
        {-0.38f, 1.00f}, {-0.31f, 1.00f}, {-0.28f, 0.960f}, {-0.25f, 0.960f}, {-0.22f, 1.00f},
        { 0.22f, 1.00f}, { 0.25f, 0.960f}, { 0.28f, 0.960f}, { 0.31f, 1.00f}, { 0.38f, 1.00f},
        { 0.50f, 1.00f}, { 0.62f, 0.985f}, { 0.71f, 0.945f}, { 0.75f, 0.86f}, { 0.74f, 0.74f}, { 0.70f, 0.60f},
    };
    appendRevolveX(v, i, 0.0f, prof, 28);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createWheelRimMeshLight() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    constexpr float kTwoPi = 6.28318530718f;
    appendCylinderX(v, i, 0.0f, 0.80f, 0.66f, 22);   // machined rim barrel
    appendCylinderX(v, i, 0.0f, 0.94f, 0.44f, 20);   // hub web
    appendCylinderX(v, i, 0.0f, 1.14f, 0.17f, 16);   // hub cap
    appendCylinderX(v, i, 0.0f, 0.30f, 0.50f, 18);   // brake drum
    for (int side = -1; side <= 1; side += 2) {
        for (int b = 0; b < 6; ++b) {
            const float a = kTwoPi * static_cast<float>(b) / 6.0f;
            appendBox(v, i, glm::vec3(side * 0.47f, std::cos(a) * 0.33f, std::sin(a) * 0.33f),
                      glm::vec3(0.040f, 0.040f, 0.040f));
        }
    }
    return uploadAttachMesh(v, i);
}

// Two-blade tractor propeller blades. Blades lie in the local X/Y plane, twist and
// taper along their radius and use a rounded airfoil section; the polished spinner
// and tip markings are separate meshes. The whole assembly rotates about Z at run time.
AircraftAttachMesh createPropMesh(float bladeWidth, float tipRadius) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float R = std::max(0.30f, tipRadius);
    constexpr float kTwoPi = 6.28318530718f;
    // Blades: lofted rounded sections along the radius with twist and taper.
    const int kSt = 11;
    const int kRing = 14;
    const auto addSmooth = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                               const glm::vec3& na, const glm::vec3& nb, const glm::vec3& nc,
                               const glm::vec3& outward) {
        const glm::vec3 cr = glm::cross(b - a, c - a);
        if (glm::dot(cr, cr) < 1e-14f) return;
        const uint32_t base = static_cast<uint32_t>(v.size());
        if (glm::dot(cr, outward) >= 0.0f) {
            v.push_back({ a, na, glm::vec2(0.0f) }); v.push_back({ b, nb, glm::vec2(0.0f) }); v.push_back({ c, nc, glm::vec2(0.0f) });
        } else {
            v.push_back({ a, na, glm::vec2(0.0f) }); v.push_back({ c, nc, glm::vec2(0.0f) }); v.push_back({ b, nb, glm::vec2(0.0f) });
        }
        i.push_back(base); i.push_back(base + 1); i.push_back(base + 2);
    };
    for (int b = 0; b < 2; ++b) {
        const float sgn = (b == 0) ? 1.0f : -1.0f;
        std::vector<glm::vec3> ringPts(static_cast<size_t>(kSt) * kRing);
        std::vector<glm::vec3> ringNrm(static_cast<size_t>(kSt) * kRing);
        std::vector<glm::vec3> ringCen(static_cast<size_t>(kSt));
        for (int s = 0; s < kSt; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(kSt - 1);
            const float r = glm::mix(0.135f, R * 0.997f, t);
            const float chord = bladeWidth * (0.62f + 0.70f * std::sin(3.14159f * std::min(1.0f, t * 0.86f + 0.07f)));
            const float tipFade = (s == kSt - 1) ? 0.55f : 1.0f;
            const float pitch = glm::radians(glm::mix(34.0f, 11.0f, std::pow(t, 0.85f)));
            const float thick = glm::mix(0.034f, 0.009f, std::pow(t, 0.7f)) * (bladeWidth / 0.115f) * tipFade;
            const glm::vec3 radial(0.0f, sgn, 0.0f);
            const glm::vec3 chordDir(std::sin(pitch) * sgn, 0.0f, std::cos(pitch));
            const glm::vec3 normDir(std::cos(pitch), 0.0f, -std::sin(pitch) * sgn);
            const glm::vec3 c = radial * r + glm::vec3(0.0f, 0.0f, -0.012f * t);
            ringCen[static_cast<size_t>(s)] = c;
            for (int k = 0; k < kRing; ++k) {
                const float ang = kTwoPi * static_cast<float>(k) / kRing;
                const float u = std::cos(ang);           // +1 trailing edge, -1 leading edge
                const float w = std::sin(ang);
                const float f = (u > 0.0f) ? (1.0f - 0.55f * u) : (0.75f + 0.25f * (1.0f + u));
                const glm::vec3 p = c + chordDir * (u * chord * 0.5f * tipFade) + normDir * (w * thick * 0.5f * f);
                ringPts[static_cast<size_t>(s * kRing + k)] = p;
                ringNrm[static_cast<size_t>(s * kRing + k)] = glm::normalize(p - c);
            }
        }
        for (int s = 0; s + 1 < kSt; ++s) {
            for (int k = 0; k < kRing; ++k) {
                const int k1 = (k + 1) % kRing;
                const glm::vec3& p00 = ringPts[static_cast<size_t>(s * kRing + k)];
                const glm::vec3& p01 = ringPts[static_cast<size_t>(s * kRing + k1)];
                const glm::vec3& p10 = ringPts[static_cast<size_t>((s + 1) * kRing + k)];
                const glm::vec3& p11 = ringPts[static_cast<size_t>((s + 1) * kRing + k1)];
                const glm::vec3& n00 = ringNrm[static_cast<size_t>(s * kRing + k)];
                const glm::vec3& n01 = ringNrm[static_cast<size_t>(s * kRing + k1)];
                const glm::vec3& n10 = ringNrm[static_cast<size_t>((s + 1) * kRing + k)];
                const glm::vec3& n11 = ringNrm[static_cast<size_t>((s + 1) * kRing + k1)];
                const glm::vec3 outward = glm::normalize(n00 + n01 + n10 + n11 + glm::vec3(0.0f, 0.0f, 1e-4f));
                addSmooth(p00, p01, p11, n00, n01, n11, outward);
                addSmooth(p00, p11, p10, n00, n11, n10, outward);
            }
        }
        for (int end = 0; end < 2; ++end) {
            const int s = (end == 0) ? 0 : (kSt - 1);
            const glm::vec3 c = ringCen[static_cast<size_t>(s)];
            for (int k = 0; k < kRing; ++k) {
                const int k1 = (k + 1) % kRing;
                pushFlatTriangle(v, i, c, ringPts[static_cast<size_t>(s * kRing + k)], ringPts[static_cast<size_t>(s * kRing + k1)]);
            }
        }
    }
    return uploadAttachMesh(v, i);
}

// Propeller spinner: a smooth, rounded white dome sized to the Skyhawk cowl (base at
// z = +0.095 just ahead of the nose bowl, shoulder at z = +0.030, nose tip at z = -0.280)
// with continuous normals so the paint reflects the sky cleanly instead of faceting.
AircraftAttachMesh createPropSpinnerMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    constexpr int kSegs = 36;
    constexpr float kTwoPi = 6.28318530718f;
    const float prof[][2] = {
        { 0.095f, 0.101f }, { 0.090f, 0.113f }, { 0.068f, 0.122f }, { 0.030f, 0.126f },
        { -0.020f, 0.123f }, { -0.075f, 0.113f }, { -0.130f, 0.095f }, { -0.185f, 0.072f },
        { -0.230f, 0.049f }, { -0.262f, 0.025f }, { -0.280f, 0.008f },
    };
    const int kProf = static_cast<int>(sizeof(prof) / sizeof(prof[0]));
    std::vector<glm::vec3> P(static_cast<size_t>(kProf * kSegs));
    std::vector<glm::vec3> N(static_cast<size_t>(kProf * kSegs));
    for (int k = 0; k < kProf; ++k) {
        const float z = prof[k][0], r = prof[k][1];
        const float rPrev = prof[std::max(0, k - 1)][1], zPrev = prof[std::max(0, k - 1)][0];
        const float rNext = prof[std::min(kProf - 1, k + 1)][1], zNext = prof[std::min(kProf - 1, k + 1)][0];
        const float drdz = (rNext - rPrev) / std::max(1e-5f, zNext - zPrev);
        for (int a = 0; a < kSegs; ++a) {
            const float ang = kTwoPi * static_cast<float>(a) / static_cast<float>(kSegs);
            const float c = std::cos(ang), s = std::sin(ang);
            P[static_cast<size_t>(k * kSegs + a)] = glm::vec3(r * c, r * s, z);
            N[static_cast<size_t>(k * kSegs + a)] = glm::normalize(glm::vec3(c, s, -drdz));
        }
    }
    const auto emitTri = [&](const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& p2,
                             const glm::vec3& n0, const glm::vec3& n1, const glm::vec3& n2) {
        const glm::vec3 fn = glm::cross(p1 - p0, p2 - p0);
        if (glm::dot(fn, fn) < 1e-16f) return;
        const uint32_t base = static_cast<uint32_t>(v.size());
        if (glm::dot(fn, n0 + n1 + n2) >= 0.0f) {
            v.push_back({ p0, n0, glm::vec2(0.0f) }); v.push_back({ p1, n1, glm::vec2(0.0f) }); v.push_back({ p2, n2, glm::vec2(0.0f) });
        } else {
            v.push_back({ p0, n0, glm::vec2(0.0f) }); v.push_back({ p2, n2, glm::vec2(0.0f) }); v.push_back({ p1, n1, glm::vec2(0.0f) });
        }
        i.push_back(base); i.push_back(base + 1); i.push_back(base + 2);
    };
    for (int k = 0; k + 1 < kProf; ++k) {
        for (int a = 0; a < kSegs; ++a) {
            const int a1 = (a + 1) % kSegs;
            const size_t i00 = static_cast<size_t>(k * kSegs + a), i01 = static_cast<size_t>(k * kSegs + a1);
            const size_t i10 = static_cast<size_t>((k + 1) * kSegs + a), i11 = static_cast<size_t>((k + 1) * kSegs + a1);
            emitTri(P[i00], P[i01], P[i11], N[i00], N[i01], N[i11]);
            emitTri(P[i00], P[i11], P[i10], N[i00], N[i11], N[i10]);
        }
    }
    // Nose tip cap.
    const glm::vec3 tip(0.0f, 0.0f, -0.283f);
    const glm::vec3 tipN = glm::normalize(glm::vec3(0.0f, 0.0f, -1.0f));
    for (int a = 0; a < kSegs; ++a) {
        const int a1 = (a + 1) % kSegs;
        const size_t i0 = static_cast<size_t>((kProf - 1) * kSegs + a), i1 = static_cast<size_t>((kProf - 1) * kSegs + a1);
        emitTri(tip, P[i0], P[i1], tipN, N[i0], N[i1]);
    }
    return uploadAttachMesh(v, i);
}

// Painted tip band around the outer part of each propeller blade: a thin shell that
// follows the twisted airfoil section, inflated slightly so it sits over the blade skin.
AircraftAttachMesh createPropTipMesh(float bladeWidth, float tipRadius) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float R = std::max(0.30f, tipRadius);
    constexpr int kSt = 11;
    constexpr int kRing = 14;
    constexpr float kTwoPi = 6.28318530718f;
    const int sFirst = 8, sLast = kSt - 1;
    struct Ring { std::vector<glm::vec3> p; std::vector<glm::vec3> n; glm::vec3 c; };
    const auto makeRing = [&](float sgn, int s) {
        const float t = static_cast<float>(s) / static_cast<float>(kSt - 1);
        const float r = glm::mix(0.135f, R * 0.997f, t);
        const float chord = bladeWidth * (0.62f + 0.70f * std::sin(3.14159f * std::min(1.0f, t * 0.86f + 0.07f))) * 1.075f;
        const float tipFade = (s == kSt - 1) ? 0.55f : 1.0f;
        const float pitch = glm::radians(glm::mix(34.0f, 11.0f, std::pow(t, 0.85f)));
        const float thick = glm::mix(0.034f, 0.009f, std::pow(t, 0.7f)) * (bladeWidth / 0.115f) * tipFade * 1.075f;
        const glm::vec3 chordDir(std::sin(pitch) * sgn, 0.0f, std::cos(pitch));
        const glm::vec3 normDir(std::cos(pitch), 0.0f, -std::sin(pitch) * sgn);
        const glm::vec3 c(0.0f, sgn * r, -0.012f * t);
        Ring ring; ring.c = c; ring.p.resize(kRing); ring.n.resize(kRing);
        for (int k = 0; k < kRing; ++k) {
            const float ang = kTwoPi * static_cast<float>(k) / kRing;
            const float u = std::cos(ang), w = std::sin(ang);
            const float f = (u > 0.0f) ? (1.0f - 0.55f * u) : (0.75f + 0.25f * (1.0f + u));
            ring.p[static_cast<size_t>(k)] = c + chordDir * (u * chord * 0.5f * tipFade) + normDir * (w * thick * 0.5f * f);
            ring.n[static_cast<size_t>(k)] = glm::normalize(ring.p[static_cast<size_t>(k)] - c);
        }
        return ring;
    };
    const auto addSmooth = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                               const glm::vec3& na, const glm::vec3& nb, const glm::vec3& nc, const glm::vec3& outward) {
        const glm::vec3 cr = glm::cross(b - a, c - a);
        if (glm::dot(cr, cr) < 1e-14f) return;
        const uint32_t base = static_cast<uint32_t>(v.size());
        if (glm::dot(cr, outward) >= 0.0f) {
            v.push_back({ a, na, glm::vec2(0.0f) }); v.push_back({ b, nb, glm::vec2(0.0f) }); v.push_back({ c, nc, glm::vec2(0.0f) });
        } else {
            v.push_back({ a, na, glm::vec2(0.0f) }); v.push_back({ c, nc, glm::vec2(0.0f) }); v.push_back({ b, nb, glm::vec2(0.0f) });
        }
        i.push_back(base); i.push_back(base + 1); i.push_back(base + 2);
    };
    for (int b = 0; b < 2; ++b) {
        const float sgn = (b == 0) ? 1.0f : -1.0f;
        Ring prev = makeRing(sgn, sFirst);
        for (int s = sFirst + 1; s <= sLast; ++s) {
            Ring cur = makeRing(sgn, s);
            for (int k = 0; k < kRing; ++k) {
                const int k1 = (k + 1) % kRing;
                const glm::vec3 outward = glm::normalize(prev.n[static_cast<size_t>(k)] + prev.n[static_cast<size_t>(k1)] + cur.n[static_cast<size_t>(k)] + cur.n[static_cast<size_t>(k1)] + glm::vec3(0.0f, 0.0f, 1e-4f));
                addSmooth(prev.p[static_cast<size_t>(k)], prev.p[static_cast<size_t>(k1)], cur.p[static_cast<size_t>(k1)], prev.n[static_cast<size_t>(k)], prev.n[static_cast<size_t>(k1)], cur.n[static_cast<size_t>(k1)], outward);
                addSmooth(prev.p[static_cast<size_t>(k)], cur.p[static_cast<size_t>(k1)], cur.p[static_cast<size_t>(k)], prev.n[static_cast<size_t>(k)], cur.n[static_cast<size_t>(k1)], cur.n[static_cast<size_t>(k)], outward);
            }
            if (s == sLast) {
                for (int k = 0; k < kRing; ++k) {
                    const int k1 = (k + 1) % kRing;
                    pushFlatTriangle(v, i, cur.c, cur.p[static_cast<size_t>(k)], cur.p[static_cast<size_t>(k1)]);
                }
            }
            prev = cur;
        }
    }
    return uploadAttachMesh(v, i);
}

// Blade smear wedges: eight degrees of faint trailing arc behind each blade. Four
// lag-offset draws of this mesh build a fading trail that merges into the disc near
// maximum RPM. Normals face along +Z so the shader beam pass fades it edge-on.
AircraftAttachMesh createPropSmearMesh(float tipRadius) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float R = std::max(0.30f, tipRadius) * 0.985f, r0 = 0.165f, z = -0.115f;
    const float lag0 = glm::radians(3.0f), lag1 = glm::radians(16.0f);
    const glm::vec3 n(0.0f, 0.0f, 1.0f);
    for (int b = 0; b < 2; ++b) {
        const float base = 3.14159265f * static_cast<float>(b);
        const float aA = base - lag1, aB = base - lag0;
        const glm::vec3 p0(std::cos(aA) * r0, std::sin(aA) * r0, z), p1(std::cos(aA) * R, std::sin(aA) * R, z);
        const glm::vec3 q0(std::cos(aB) * r0, std::sin(aB) * r0, z), q1(std::cos(aB) * R, std::sin(aB) * R, z);
        const uint32_t baseIdx = static_cast<uint32_t>(v.size());
        v.push_back({ p0, n, glm::vec2(0.0f, 1.0f) }); v.push_back({ p1, n, glm::vec2(1.0f, 1.0f) });
        v.push_back({ q1, n, glm::vec2(1.0f, 0.0f) }); v.push_back({ q0, n, glm::vec2(0.0f, 0.0f) });
        i.push_back(baseIdx); i.push_back(baseIdx + 1); i.push_back(baseIdx + 2);
        i.push_back(baseIdx); i.push_back(baseIdx + 2); i.push_back(baseIdx + 3);
    }
    return uploadAttachMesh(v, i);
}

// Rotational blur disc for the piston propeller near maximum RPM. The shader
// translucent pass fades the disc by its normal against the view vector, so it is
// invisible edge-on and shows as a soft haze face-on.
AircraftAttachMesh createPropBlurMesh(float tipRadius) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float R = std::max(0.30f, tipRadius) * 0.995f;
    const float z = -0.10f;
    constexpr int kSegs = 28;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = 6.2831853f * static_cast<float>(s) / kSegs;
        const float a1 = 6.2831853f * static_cast<float>(s + 1) / kSegs;
        pushFlatTriangle(v, i, glm::vec3(0.0f, 0.0f, z),
                         glm::vec3(std::cos(a0) * R, std::sin(a0) * R, z),
                         glm::vec3(std::cos(a1) * R, std::sin(a1) * R, z));
    }
    return uploadAttachMesh(v, i);
}

void drawAttachMesh(const AircraftAttachMesh& mesh) {
    if (mesh.vao == 0 || mesh.indexCount == 0) return;
    glBindVertexArray(mesh.vao);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indexCount), GL_UNSIGNED_INT, nullptr);
}

} // namespace

Aircraft::~Aircraft() {
    releaseGL();
}

void Aircraft::releaseGL() {
    for (auto& sec : m_sections) {
        if (sec.material.diffuseTex != 0) {
            glDeleteTextures(1, &sec.material.diffuseTex);
            sec.material.diffuseTex = 0;
        }
    }
    m_sections.clear();

    if (m_cockpitEbo != 0) { glDeleteBuffers(1, &m_cockpitEbo); m_cockpitEbo = 0; }
    if (m_cockpitVao != 0) { glDeleteVertexArrays(1, &m_cockpitVao); m_cockpitVao = 0; }
    if (m_ebo != 0) { glDeleteBuffers(1, &m_ebo); m_ebo = 0; }
    if (m_vbo != 0) { glDeleteBuffers(1, &m_vbo); m_vbo = 0; }
    if (m_vao != 0) { glDeleteVertexArrays(1, &m_vao); m_vao = 0; }
    releaseAttachedMeshes();
}

GLuint Aircraft::loadTexture2D(const std::string& path) {
    int width = 0, height = 0, channels = 0;
    stbi_set_flip_vertically_on_load(1);
    unsigned char* data = stbi_load(path.c_str(), &width, &height, &channels, 4);
    if (!data) {
        std::cerr << "[Aircraft Warning] Failed to load texture: " << path << "\n";
        return 0;
    }
    GLuint texId = 0;
    glGenTextures(1, &texId);
    glBindTexture(GL_TEXTURE_2D, texId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    stbi_image_free(data);
    return texId;
}

std::unordered_map<std::string, AircraftMaterial> Aircraft::loadMtlFile(const std::string& mtlPath) {
    std::unordered_map<std::string, AircraftMaterial> materials;
    std::ifstream file(mtlPath);
    if (!file.is_open()) {
        std::cerr << "[Aircraft Warning] Could not open MTL file: " << mtlPath << "\n";
        return materials;
    }

    const std::filesystem::path mtlDir = std::filesystem::path(mtlPath).parent_path();
    AircraftMaterial current;
    bool hasCurrent = false;

    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd) || cmd[0] == '#') {
            continue;
        }
        if (cmd == "newmtl") {
            if (hasCurrent) {
                materials[current.name] = current;
            }
            current = AircraftMaterial{};
            iss >> current.name;
            hasCurrent = true;
        } else if (cmd == "Kd") {
            iss >> current.diffuse.r >> current.diffuse.g >> current.diffuse.b;
        } else if (cmd == "Ks") {
            iss >> current.specular.r >> current.specular.g >> current.specular.b;
        } else if (cmd == "Ke") {
            iss >> current.emissive.r >> current.emissive.g >> current.emissive.b;
        } else if (cmd == "Ns") {
            iss >> current.shininess;
            current.shininess = std::max(current.shininess, 4.0f);
        } else if (cmd == "map_Kd") {
            std::string texFile;
            iss >> texFile;
            const std::filesystem::path fullTex = mtlDir / texFile;
            current.diffuseTex = loadTexture2D(fullTex.string());
            current.hasTexture = (current.diffuseTex != 0);
        }
    }

    if (hasCurrent) {
        materials[current.name] = current;
    }
    return materials;
}

bool Aircraft::loadModel(const std::string& objPath) {
    releaseGL();

    const std::string resolvedObj = AssetPath::resolve(objPath);
    std::ifstream file(resolvedObj);
    if (!file.is_open()) {
        std::cerr << "[Aircraft Error] Failed to open OBJ file: " << resolvedObj << "\n";
        return false;
    }

    const std::filesystem::path objDir = std::filesystem::path(resolvedObj).parent_path();

    std::vector<glm::vec3> rawPositions;
    std::vector<glm::vec2> rawTexCoords;
    std::vector<glm::vec3> rawNormals;
    std::unordered_map<std::string, AircraftMaterial> materials;

    struct RawTriangle {
        AircraftVertex v[3];
    };
    std::vector<std::string> matOrder;
    std::unordered_map<std::string, std::vector<RawTriangle>> buckets;
    std::string activeMaterial = "Default";
    matOrder.push_back(activeMaterial);

    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd) || cmd[0] == '#') {
            continue;
        }

        if (cmd == "mtllib") {
            std::string mtlFile;
            iss >> mtlFile;
            const auto loadedMats = loadMtlFile((objDir / mtlFile).string());
            materials.insert(loadedMats.begin(), loadedMats.end());
        } else if (cmd == "usemtl") {
            iss >> activeMaterial;
            if (buckets.find(activeMaterial) == buckets.end()) {
                matOrder.push_back(activeMaterial);
            }
        } else if (cmd == "v") {
            glm::vec3 p(0.0f);
            iss >> p.x >> p.y >> p.z;
            rawPositions.push_back(p);
        } else if (cmd == "vt") {
            glm::vec2 uv(0.0f);
            iss >> uv.x >> uv.y;
            rawTexCoords.push_back(uv);
        } else if (cmd == "vn") {
            glm::vec3 n(0.0f, 1.0f, 0.0f);
            iss >> n.x >> n.y >> n.z;
            if (glm::dot(n, n) > 1e-8f) {
                n = glm::normalize(n);
            }
            rawNormals.push_back(n);
        } else if (cmd == "f") {
            std::vector<ObjFaceCorner> corners;
            std::string tok;
            while (iss >> tok) {
                corners.push_back(parseFaceToken(
                    tok,
                    static_cast<int>(rawPositions.size()),
                    static_cast<int>(rawTexCoords.size()),
                    static_cast<int>(rawNormals.size())
                ));
            }
            if (corners.size() < 3) {
                continue;
            }

            // Fan-triangulate arbitrary convex/simple polygon faces
            for (size_t i = 1; i + 1 < corners.size(); ++i) {
                const ObjFaceCorner triCorners[3] = { corners[0], corners[i], corners[i + 1] };
                RawTriangle tri{};
                bool needsFaceNormal = false;

                for (int k = 0; k < 3; ++k) {
                    const ObjFaceCorner& fc = triCorners[k];
                    if (fc.vIdx >= 0 && fc.vIdx < static_cast<int>(rawPositions.size())) {
                        tri.v[k].position = rawPositions[static_cast<size_t>(fc.vIdx)];
                    }
                    if (fc.vtIdx >= 0 && fc.vtIdx < static_cast<int>(rawTexCoords.size())) {
                        tri.v[k].texCoord = rawTexCoords[static_cast<size_t>(fc.vtIdx)];
                    }
                    if (fc.vnIdx >= 0 && fc.vnIdx < static_cast<int>(rawNormals.size())) {
                        tri.v[k].normal = rawNormals[static_cast<size_t>(fc.vnIdx)];
                    } else {
                        needsFaceNormal = true;
                    }
                }

                if (needsFaceNormal) {
                    const glm::vec3 e1 = tri.v[1].position - tri.v[0].position;
                    const glm::vec3 e2 = tri.v[2].position - tri.v[0].position;
                    const glm::vec3 c = glm::cross(e1, e2);
                    const glm::vec3 fn = (glm::dot(c, c) > 1e-10f) ? glm::normalize(c) : glm::vec3(0.0f, 1.0f, 0.0f);
                    for (int k = 0; k < 3; ++k) {
                        tri.v[k].normal = fn;
                    }
                }

                buckets[activeMaterial].push_back(tri);
            }
        }
    }

    if (rawPositions.empty()) {
        std::cerr << "[Aircraft Error] OBJ contained no vertex positions: " << resolvedObj << "\n";
        return false;
    }

    // Assemble packed vertex/index buffers grouped by material section
    std::vector<AircraftVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<uint32_t> cockpitIndices;

    for (const std::string& matName : matOrder) {
        auto it = buckets.find(matName);
        if (it == buckets.end() || it->second.empty()) {
            continue;
        }

        AircraftMeshSection section;
        section.startIndex = static_cast<uint32_t>(indices.size());
        section.cockpitStartIndex = static_cast<uint32_t>(cockpitIndices.size());
        auto matIt = materials.find(matName);
        if (matIt != materials.end()) {
            section.material = matIt->second;
        } else {
            section.material.name = matName;
        }

        const bool isCanopy = (matName == "CanopyGlass" || matName == "CabinGlass");
        const bool hideGlazing = (matName == "CockpitFrame") ||
                                 (isCanopy && m_spec.hideCanopyGlassInCockpitView);
        for (const RawTriangle& tri : it->second) {
            uint32_t triIdx[3] = { 0, 0, 0 };
            for (int k = 0; k < 3; ++k) {
                const uint32_t idx = static_cast<uint32_t>(vertices.size());
                vertices.push_back(tri.v[k]);
                indices.push_back(idx);
                triIdx[k] = idx;
            }
            if (hideGlazing) {
                // Exterior cockpit glazing is driven by the interior frame and the
                // transparent glass layer in cockpit view; keep the hull sides intact.
                if (!isCanopy) {
                    cockpitIndices.push_back(triIdx[0]);
                    cockpitIndices.push_back(triIdx[1]);
                    cockpitIndices.push_back(triIdx[2]);
                    const glm::vec3 p0 = tri.v[0].position, p1 = tri.v[1].position, p2 = tri.v[2].position;
                    const float maxZ = std::max({ p0.z, p1.z, p2.z });
                    const float minZ = std::min({ p0.z, p1.z, p2.z });
                    const float minAbsX = std::min({ std::abs(p0.x), std::abs(p1.x), std::abs(p2.x) });
                    const float maxY = std::max({ p0.y, p1.y, p2.y });
                    const bool touchesWell = (maxZ > m_spec.cockpitCutoutFrontZ && minZ < m_spec.cockpitCutoutRearZ &&
                                              minAbsX < m_spec.cockpitCutoutHalfWidth && maxY > m_spec.cockpitCutoutMinY);
                    if (touchesWell) cockpitIndices.resize(cockpitIndices.size() - 3);
                }
            } else if (!isCanopy) {
                const glm::vec3 p0 = tri.v[0].position;
                const glm::vec3 p1 = tri.v[1].position;
                const glm::vec3 p2 = tri.v[2].position;
                const float minZ = std::min({ p0.z, p1.z, p2.z });
                const float maxZ = std::max({ p0.z, p1.z, p2.z });
                const float maxY = std::max({ p0.y, p1.y, p2.y });
                const float minAbsX = std::min({ std::abs(p0.x), std::abs(p1.x), std::abs(p2.x) });
                // Per-airframe cockpit well cutout derived from the applied specification.
                const bool touchesCockpitWell =
                    (maxZ > m_spec.cockpitCutoutFrontZ && minZ < m_spec.cockpitCutoutRearZ &&
                     minAbsX < m_spec.cockpitCutoutHalfWidth && maxY > m_spec.cockpitCutoutMinY);
                if (!touchesCockpitWell) {
                    cockpitIndices.push_back(triIdx[0]);
                    cockpitIndices.push_back(triIdx[1]);
                    cockpitIndices.push_back(triIdx[2]);
                }
            }
        }
        section.indexCount = static_cast<uint32_t>(indices.size()) - section.startIndex;
        section.cockpitIndexCount = static_cast<uint32_t>(cockpitIndices.size()) - section.cockpitStartIndex;
        m_sections.push_back(section);
    }

    m_vertexCount = vertices.size();
    m_triangleCount = indices.size() / 3;

    // Derive conservative vertical/belly collision clearance radius from geometry
    // and record the local-space mesh bounds for the hangar preview camera.
    float maxYDown = 1.0f;
    float maxSpan = 1.0f;
    m_localBoundsMin = glm::vec3(std::numeric_limits<float>::max());
    m_localBoundsMax = glm::vec3(-std::numeric_limits<float>::max());
    for (const auto& v : vertices) {
        maxYDown = std::max(maxYDown, -v.position.y + 1.2f);
        maxSpan = std::max(maxSpan, std::abs(v.position.x));
        m_localBoundsMin = glm::min(m_localBoundsMin, v.position);
        m_localBoundsMax = glm::max(m_localBoundsMax, v.position);
    }
    if (vertices.empty()) {
        m_localBoundsMin = glm::vec3(0.0f);
        m_localBoundsMax = glm::vec3(0.0f);
    }
    m_boundingRadius = std::max(2.6f, std::min(maxSpan * 0.45f, maxYDown * 2.2f));
    if (m_spec.boundingRadiusOverride > 0.0f) {
        m_boundingRadius = m_spec.boundingRadiusOverride;
    }

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glGenBuffers(1, &m_ebo);

    glBindVertexArray(m_vao);

    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(AircraftVertex)),
        vertices.data(),
        GL_STATIC_DRAW
    );

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_ebo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
        indices.data(),
        GL_STATIC_DRAW
    );

    const auto bindAttribs = []() {
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, texCoord)));
    };
    bindAttribs();

    glGenVertexArrays(1, &m_cockpitVao);
    glGenBuffers(1, &m_cockpitEbo);
    glBindVertexArray(m_cockpitVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_cockpitEbo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(cockpitIndices.size() * sizeof(uint32_t)),
        cockpitIndices.data(),
        GL_STATIC_DRAW
    );
    bindAttribs();

    glBindVertexArray(0);
    buildAttachedMeshes();
    return true;
}

void Aircraft::applySpec(const AircraftSpec& spec, bool resetState) {
    m_spec = spec;
    m_maxSpeed = std::max(10.0f, spec.maxSpeedMps);
    m_minSpeed = 0.0f;
    m_maxAltitude = std::max(50.0f, spec.maxAltitudeM);
    m_maxFuelKg = std::max(1.0f, spec.maxFuelKg);
    if (spec.boundingRadiusOverride > 0.0f) {
        m_boundingRadius = spec.boundingRadiusOverride;
    }

    if (!resetState) {
        return;
    }

    // Switching airframe must never carry aircraft-specific state across.
    m_fuelKg = m_maxFuelKg;
    m_fuelFlowKgPerHr = 0.0f;
    m_fuelStarved = false;
    m_throttle = 0.42f;
    m_enginePower = 0.42f;
    m_flapNotch = 0;
    m_flapAngleDeg = 0.0f;
    m_flapOverspeedTimer = 0.0f;
    m_gearDown = true;
    m_gearDeployProgress = 1.0f;
    m_aileronDeflectionDeg = 0.0f;
    m_elevatorDeflectionDeg = 0.0f;
    m_rudderDeflectionDeg = 0.0f;
    m_speedBrakeArmed = false;
    m_spoilerAngleDeg = 0.0f;
    m_pitchRate = 0.0f;
    m_rollRate = 0.0f;
    m_yawRate = 0.0f;
    m_verticalVel = 0.0f;
    m_brakePressure01 = 0.0f;
    m_groundStoppedLatched = false;
    m_parkingBrake = false;
    for (size_t i = 0; i < m_engines.size(); ++i) {
        TwinEngineUnit& e = m_engines[i];
        const bool active = static_cast<int>(i) < std::clamp(spec.engineCount, 1, 2);
        e.state = active ? EngineLifecycleState::Running : EngineLifecycleState::Off;
        e.spool01 = active ? m_throttle : 0.0f;
        e.health01 = 1.0f;
        e.egtCelsius = active ? (385.0f + 465.0f * m_throttle) : 22.0f;
    }
    m_speed = std::clamp(spec.spawnSpeedMps, m_minSpeed, m_maxSpeed);
    m_velocity = getForward() * m_speed;
}

void Aircraft::rotateLocal(float pitchDeltaRad, float yawDeltaRad, float rollDeltaRad) {
    // Incremental local-axis rotations prevent gimbal lock in 6-DOF flight:
    //   +pitch -> nose up   (around local +X)
    //   +yaw   -> nose left (around local +Y)
    //   +roll  -> bank right (around local -Z; right-hand rule moves +X toward -Y)
    const glm::quat qYaw   = glm::angleAxis(yawDeltaRad,   glm::vec3(0.0f, 1.0f,  0.0f));
    const glm::quat qPitch = glm::angleAxis(pitchDeltaRad, glm::vec3(1.0f, 0.0f,  0.0f));
    const glm::quat qRoll  = glm::angleAxis(rollDeltaRad,  glm::vec3(0.0f, 0.0f, -1.0f));

    m_orientation = glm::normalize(m_orientation * qYaw * qPitch * qRoll);
}

void Aircraft::setDamageVisualState(float scorchFactor, float enginePowerScale, bool crashedVisual) {
    m_damageScorch = std::clamp(scorchFactor, 0.0f, 1.0f);
    m_engineGlowScale = std::clamp(enginePowerScale, 0.0f, 1.0f);
    m_crashedVisual = crashedVisual;
}

void Aircraft::setGearDown(bool down, bool instant) {
    // Fixed-gear airframes ignore retraction commands and stay locked down.
    if (!m_spec.retractableGear) {
        down = true;
        instant = true;
    }
    m_gearDown = down;
    if (instant) {
        m_gearDeployProgress = down ? 1.0f : 0.0f;
    }
}

void Aircraft::toggleGear() {
    setGearDown(!m_gearDown, false);
}

GearDeploymentState Aircraft::getGearDeploymentState() const {
    if (m_gearDeployProgress >= 0.985f) {
        return GearDeploymentState::Down;
    }
    if (m_gearDeployProgress <= 0.015f) {
        return GearDeploymentState::Up;
    }
    return GearDeploymentState::Moving;
}

std::array<glm::dvec3, 3> Aircraft::getLandingGearContactPoints() const {
    std::array<glm::dvec3, 3> points{};
    for (size_t i = 0; i < points.size(); ++i) {
        glm::vec3 local = m_spec.gearContactLocal[i];
        if (m_spec.retractableGear) {
            local.y = glm::mix(m_spec.gearRetractedY, local.y, m_gearDeployProgress);
        }
        points[i] = m_position + glm::dvec3(m_orientation * local);
    }
    return points;
}

void Aircraft::setThrottle(float norm01) {
    m_throttle = std::clamp(norm01, 0.0f, 1.0f);
}

void Aircraft::setSpeed(float speed, bool syncEngine) {
    m_speed = std::clamp(speed, m_minSpeed, m_maxSpeed);
    m_velocity = getForward() * m_speed;
    if (m_speed > kGroundStopThresholdMps) {
        m_groundStoppedLatched = false;
    }
    if (syncEngine) {
        const float span = std::max(1.0f, m_maxSpeed - m_minSpeed);
        const float norm = std::clamp((m_speed - m_minSpeed) / span, 0.0f, 1.0f);
        m_throttle = norm;
        m_enginePower = norm;
        for (TwinEngineUnit& e : m_engines) {
            if (e.state == EngineLifecycleState::Running) {
                e.spool01 = norm * e.health01;
            }
        }
    }
}

void Aircraft::resetEnginesAndFuel(bool enginesRunning, float initialPower01) {
    const float clamped = std::clamp(initialPower01, 0.0f, 1.0f);
    m_fuelKg = m_maxFuelKg;
    m_fuelFlowKgPerHr = 0.0f;
    m_fuelStarved = false;
    m_throttle = enginesRunning ? clamped : 0.0f;
    m_enginePower = enginesRunning ? clamped : 0.0f;
    m_brakePressure01 = 0.0f;
    m_groundStoppedLatched = false;
    const int activeEngines = std::clamp(m_spec.engineCount, 1, 2);
    for (size_t i = 0; i < m_engines.size(); ++i) {
        TwinEngineUnit& e = m_engines[i];
        const bool active = static_cast<int>(i) < activeEngines;
        e.state = (enginesRunning && active) ? EngineLifecycleState::Running : EngineLifecycleState::Off;
        e.spool01 = (enginesRunning && active) ? clamped : 0.0f;
        e.health01 = 1.0f;
        e.egtCelsius = (enginesRunning && active) ? (385.0f + 465.0f * clamped) : 22.0f;
    }
}

bool Aircraft::commandEngineStart(int engineIdx) {
    if (isFuelEmpty()) {
        return false;
    }
    bool startedAny = false;
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        if (e.state != EngineLifecycleState::Failed && e.health01 > 0.15f) {
            if (e.state == EngineLifecycleState::Off || e.state == EngineLifecycleState::Shutdown) {
                e.state = EngineLifecycleState::Starting;
                startedAny = true;
            }
        }
    }
    m_fuelStarved = false;
    return startedAny;
}

void Aircraft::commandEngineShutdown(int engineIdx) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
            e.state = EngineLifecycleState::Shutdown;
        }
    }
}

bool Aircraft::toggleEngine(int engineIdx) {
    const int idx = std::clamp(engineIdx, 0, 1);
    const TwinEngineUnit& e = m_engines[static_cast<size_t>(idx)];
    if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
        commandEngineShutdown(idx);
        return true;
    }
    return commandEngineStart(idx);
}

void Aircraft::setEngineHealth(int engineIdx, float health01) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    const float h = std::clamp(health01, 0.0f, 1.0f);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        e.health01 = h;
        if (h <= 0.10f) {
            e.state = EngineLifecycleState::Failed;
            e.spool01 = 0.0f;
        }
    }
}

void Aircraft::failEngine(int engineIdx) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        e.health01 = 0.0f;
        e.state = EngineLifecycleState::Failed;
        e.spool01 = 0.0f;
    }
}

const TwinEngineUnit& Aircraft::getEngine(int engineIdx) const {
    return m_engines[static_cast<size_t>(std::clamp(engineIdx, 0, 1))];
}

int Aircraft::getRunningEngineCount() const {
    int cnt = 0;
    for (const TwinEngineUnit& e : m_engines) {
        if (e.state == EngineLifecycleState::Running) {
            ++cnt;
        }
    }
    return cnt;
}

bool Aircraft::isAnyEngineRunningOrStarting() const {
    for (const TwinEngineUnit& e : m_engines) {
        if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
            return true;
        }
    }
    return false;
}

bool Aircraft::hasAnyEngineFailed() const {
    return m_engines[0].state == EngineLifecycleState::Failed ||
           m_engines[1].state == EngineLifecycleState::Failed;
}

float Aircraft::getPropRpm() const {
    const TwinEngineUnit& e = m_engines[0];
    switch (e.state) {
        case EngineLifecycleState::Running:  return 650.0f + 1750.0f * e.spool01;
        case EngineLifecycleState::Starting: return 140.0f + 320.0f * std::min(1.0f, e.spool01 / 0.24f);
        case EngineLifecycleState::Shutdown: return std::max(120.0f, 650.0f * e.spool01);
        case EngineLifecycleState::Failed:
        case EngineLifecycleState::Off:
        default:                             return std::min(700.0f, m_speed * 8.0f);
    }
}

float Aircraft::getEngineAsymmetryYawBias() const {
    const float s0 = (m_engines[0].state == EngineLifecycleState::Running) ? m_engines[0].spool01 : 0.0f;
    const float s1 = (m_engines[1].state == EngineLifecycleState::Running) ? m_engines[1].spool01 : 0.0f;
    return -(s0 - s1); // Positive if Right engine pushes nose LEFT, Negative if Left pushes nose RIGHT
}

void Aircraft::setFuelKg(float kg) {
    m_fuelKg = std::clamp(kg, 0.0f, m_maxFuelKg);
    if (m_fuelKg > 0.1f) {
        m_fuelStarved = false;
    }
}

void Aircraft::refuelFull() {
    m_fuelKg = m_maxFuelKg;
    m_fuelStarved = false;
}

const char* Aircraft::getEngineStateName(EngineLifecycleState state) {
    switch (state) {
    case EngineLifecycleState::Off:      return "OFF";
    case EngineLifecycleState::Starting: return "START";
    case EngineLifecycleState::Running:  return "RUN";
    case EngineLifecycleState::Shutdown: return "SHDN";
    case EngineLifecycleState::Failed:   return "FAIL";
    default:                             return "OFF";
    }
}

void Aircraft::setParkingBrake(bool engaged) {
    m_parkingBrake = engaged;
    if (!engaged) {
        m_groundStoppedLatched = false;
    }
}

bool Aircraft::toggleParkingBrake() {
    setParkingBrake(!m_parkingBrake);
    return m_parkingBrake;
}

float Aircraft::computeBeaconPulse(float simTimeSec) {
    const float t = std::fmod(std::max(0.0f, simTimeSec), 1.05f) / 1.05f;
    const float s = std::max(0.0f, std::sin(3.14159265f * t));
    return std::pow(s, 8.0f);
}

float Aircraft::computeStrobeFlash(float simTimeSec) {
    const float cyc = std::fmod(std::max(0.0f, simTimeSec), 1.40f);
    if (cyc < 0.055f) return 1.0f;
    if (cyc >= 0.145f && cyc < 0.200f) return 1.0f;
    return 0.0f;
}

void Aircraft::applyExteriorLightsToShader(const Shader& shader,
                                           const glm::dvec3& cameraWorldPos,
                                           float nightFactor,
                                           float weatherDarkness,
                                           float simTimeSec,
                                           bool disableSpotlights) const {
    shader.use();
    if (disableSpotlights) {
        shader.setInt("uAcLightMask", 0);
        return;
    }

    const float darkMix = std::clamp(std::max(nightFactor, weatherDarkness), 0.0f, 1.0f);
    m_cachedDarkMix = darkMix;
    const float landScale = m_extLights.landingLights ? glm::mix(0.42f, 6.40f, darkMix) : 0.0f;
    const float taxiScale = (m_extLights.taxiLights && m_gearDeployProgress > 0.70f)
        ? glm::mix(0.28f, 4.40f, darkMix)
        : 0.0f;

    glm::vec3 standCol(0.0f);
    if (m_extLights.parkingLights) {
        standCol += glm::vec3(1.00f, 0.84f, 0.56f) * glm::mix(0.14f, 1.45f, darkMix);
    }
    if (m_extLights.beaconLight) {
        standCol += glm::vec3(1.00f, 0.12f, 0.06f) * (computeBeaconPulse(simTimeSec) * glm::mix(0.08f, 1.15f, darkMix));
    }
    if (m_extLights.strobeLights) {
        standCol += glm::vec3(0.95f, 0.98f, 1.00f) * (computeStrobeFlash(simTimeSec) * glm::mix(0.05f, 0.85f, darkMix));
    }

    const bool hasLand  = (landScale > 0.001f);
    const bool hasTaxi  = (taxiScale > 0.001f);
    const bool hasStand = (glm::dot(standCol, standCol) > 1e-6f);
    const int lightMask = (hasLand ? 1 : 0) | (hasTaxi ? 2 : 0) | (hasStand ? 4 : 0);
    shader.setInt("uAcLightMask", lightMask);
    if (lightMask == 0) {
        return;
    }

    const auto toCamRel = [&](const glm::vec3& localPt) -> glm::vec3 {
        const glm::dvec3 worldPt = m_position + glm::dvec3(m_orientation * localPt);
        return glm::vec3(worldPt - cameraWorldPos);
    };

    const glm::vec3 acCenterRel = glm::vec3(m_position - cameraWorldPos);
    const glm::vec3 landDir = glm::normalize(m_orientation * m_spec.parts.landingDir);
    const glm::vec3 taxiDir = glm::normalize(m_orientation * m_spec.parts.taxiDir);

    // Conservative tight bounding sphere enclosing active spots + omni halo for 3-ALU GPU early-out
    glm::vec4 lightBound(acCenterRel, 86.0f * 86.0f);
    if (hasLand) {
        lightBound = glm::vec4(acCenterRel + landDir * 280.0f, 415.0f * 415.0f);
    } else if (hasTaxi) {
        lightBound = glm::vec4(acCenterRel + taxiDir * 95.0f, 140.0f * 140.0f);
    }
    shader.setVec4("uAcLightBound", lightBound);

    const AircraftPartLayout& pl = m_spec.parts;
    if (hasLand) {
        shader.setVec3("uAcLandPosL", toCamRel(pl.landingPosL));
        shader.setVec3("uAcLandPosR", toCamRel(pl.landingPosR));
        shader.setVec3("uAcLandDir", landDir);
        shader.setVec3("uAcLandColor", glm::vec3(0.98f, 0.99f, 1.00f) * landScale);
    }
    if (hasTaxi) {
        shader.setVec3("uAcTaxiPos", toCamRel(pl.taxiPos));
        shader.setVec3("uAcTaxiDir", taxiDir);
        shader.setVec3("uAcTaxiColor", glm::vec3(1.00f, 0.93f, 0.78f) * taxiScale);
    }
    if (hasStand) {
        shader.setVec3("uAcStandPos", toCamRel(glm::vec3(0.0f, 0.80f, 0.15f)));
        shader.setVec3("uAcStandColor", standCol);
    }
}

float Aircraft::getFlapMaxSafeSpeedMps(int notch) {
    constexpr std::array<float, 4> kMaxSafeMps{ 250.0f, 150.0f, 128.0f, 112.0f };
    return kMaxSafeMps[std::clamp(notch, 0, 3)];
}

float Aircraft::getFlapLimitSpeedMps(int notch) const {
    // Piston props use their own (much lower) flap limit speeds: Cessna 172 POH limits are
    // 110 KIAS for 10 deg and 85 KIAS for 20/30 deg. Jets keep the shared limits above.
    if (m_spec.engineKind == EngineKind::PistonProp) {
        constexpr std::array<float, 4> kPistonVfeMps{ 78.0f, 56.6f, 43.7f, 43.7f };
        return kPistonVfeMps[std::clamp(notch, 0, 3)];
    }
    return getFlapMaxSafeSpeedMps(notch);
}

float Aircraft::getTargetFlapDegrees() const {
    constexpr std::array<float, 4> kNotchDegrees{ 0.0f, 10.0f, 20.0f, 30.0f };
    return kNotchDegrees[std::clamp(m_flapNotch, 0, 3)];
}

bool Aircraft::setFlapNotch(int notch, bool bypassSpeedCheck, bool instant) {
    const int clamped = std::clamp(notch, 0, 3);
    if (!bypassSpeedCheck && clamped > m_flapNotch) {
        if (m_speed > getFlapLimitSpeedMps(clamped) + 0.5f) {
            m_flapOverspeedTimer = 2.2f;
            return false;
        }
    }
    m_flapNotch = clamped;
    if (instant) {
        m_flapAngleDeg = getTargetFlapDegrees();
    }
    return true;
}

bool Aircraft::stepFlaps(int deltaNotch) {
    return setFlapNotch(m_flapNotch + deltaNotch, false);
}

void Aircraft::update(const FlightControlInput& input,
                      float deltaTime,
                      const glm::vec3& windVector,
                      const glm::vec3& turbulenceAngular,
                      float turbulenceVertical,
                      const FlightDamageModifiers& damageMods) {
    const float dt = std::clamp(deltaTime, 0.0f, 0.05f);
    if (dt <= 0.0f) return;

    m_flapOverspeedTimer = std::max(0.0f, m_flapOverspeedTimer - dt);

    // Smoothly deploy or retract landing gear over ~2.2 seconds
    constexpr float kGearRate = 1.0f / 2.2f;
    if (m_gearDown) {
        m_gearDeployProgress = std::min(1.0f, m_gearDeployProgress + kGearRate * dt);
    } else {
        m_gearDeployProgress = std::max(0.0f, m_gearDeployProgress - kGearRate * dt);
    }

    // Smooth hydraulic flap transition toward commanded 0/10/20/30 deg notch
    if (m_flapNotch > 0 && m_speed > getFlapLimitSpeedMps(m_flapNotch) + 12.0f) {
        m_flapNotch = std::max(0, m_flapNotch - 1);
        m_flapOverspeedTimer = 1.8f;
    }
    const float targetFlapDeg = getTargetFlapDegrees();
    const float flapAlpha = 1.0f - std::exp(-5.2f * dt);
    m_flapAngleDeg += (targetFlapDeg - m_flapAngleDeg) * flapAlpha;
    if (std::abs(targetFlapDeg - m_flapAngleDeg) < 0.05f) {
        m_flapAngleDeg = targetFlapDeg;
    }

    const float surfAlpha = 1.0f - std::exp(-12.0f * dt);
    if (damageMods.controlsLocked) {
        // Post-crash arrest: disable pilot controls & bring wreckage cleanly to rest
        const float stopAlpha = 1.0f - std::exp(-6.5f * dt);
        m_pitchRate += (0.0f - m_pitchRate) * stopAlpha;
        m_rollRate  += (0.0f - m_rollRate)  * stopAlpha;
        m_yawRate   += (0.0f - m_yawRate)   * stopAlpha;
        m_verticalVel += (0.0f - m_verticalVel) * stopAlpha;
        m_throttle = 0.0f;
        m_enginePower += (0.0f - m_enginePower) * stopAlpha;
        m_fuelFlowKgPerHr = 0.0f;
        for (TwinEngineUnit& e : m_engines) {
            e.state = EngineLifecycleState::Failed;
            e.spool01 += (0.0f - e.spool01) * stopAlpha;
            e.egtCelsius += (22.0f - e.egtCelsius) * stopAlpha;
        }
        m_aileronDeflectionDeg += (0.0f - m_aileronDeflectionDeg) * surfAlpha;
        m_elevatorDeflectionDeg += (0.0f - m_elevatorDeflectionDeg) * surfAlpha;
        m_rudderDeflectionDeg += (0.0f - m_rudderDeflectionDeg) * surfAlpha;
        m_speed = std::max(0.0f, m_speed - 140.0f * dt);
        if (m_speed > 0.25f) {
            const glm::vec3 fwdFlat = glm::normalize(glm::vec3(getForward().x, 0.0f, getForward().z) + glm::vec3(0.0f, 0.0f, -1e-4f));
            m_velocity = fwdFlat * m_speed;
            m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
        } else {
            m_speed = 0.0f;
            m_velocity = glm::vec3(0.0f);
        }
        return;
    }

    // Spoiler / speed brake deployment: automatic ground spoilers on rollout plus the
    // cockpit speed brake lever in flight. Only airframes with modelled spoiler panels.
    {
        const bool groundSpoiler = damageMods.onGround && m_throttle < 0.16f && m_speed > 4.0f;
        const float spoilerTarget = (m_spec.parts.spoilerCount > 0 && (groundSpoiler || m_speedBrakeArmed)) ? 45.0f : 0.0f;
        m_spoilerAngleDeg += (spoilerTarget - m_spoilerAngleDeg) * (1.0f - std::exp(-3.6f * dt));
        if (std::abs(spoilerTarget - m_spoilerAngleDeg) < 0.05f) m_spoilerAngleDeg = spoilerTarget;
        if (m_spec.parts.spoilerCount <= 0) m_speedBrakeArmed = false;
    }
    const float spoilerFrac = std::clamp(m_spoilerAngleDeg / 45.0f, 0.0f, 1.0f);

    // Flap aerodynamic stability & drag influence (0..1 fraction)
    const float flapFrac = std::clamp(m_flapAngleDeg / 30.0f, 0.0f, 1.0f);
    const float flapHandleScale = 1.0f - 0.22f * flapFrac; // Slower, steadier approach control feel
    const float flapDragScale = (1.0f - 0.34f * flapFrac) * (1.0f - 0.20f * spoilerFrac);
    const float gearDragScale = 1.0f - 0.05f * m_gearDeployProgress;

    // Per-airframe rotational limits, thrust response and spool rates
    const float kMaxPitchRate = glm::radians(m_spec.pitchRateDegPerSec);
    const float kMaxRollRate  = glm::radians(m_spec.rollRateDegPerSec);
    const float kMaxYawRate   = glm::radians(m_spec.yawRateDegPerSec);
    const float kAngularBlend = m_spec.angularBlend;

    const float kThrottleRate = m_spec.throttleRatePerSec;
    const float kEngineSpool = m_spec.engineSpoolRate;
    const float kVerticalSpeed = m_spec.verticalSpeedMps;
    const float kVerticalBlend = 8.0f;
    const int activeEngineCount = std::clamp(m_spec.engineCount, 1, 2);

    const float auth = std::clamp(damageMods.controlAuthority, 0.1f, 1.0f);

    // Smooth animated deflections of ailerons, elevator, and rudder
    m_aileronDeflectionDeg  += (input.roll  * 20.0f * auth - m_aileronDeflectionDeg)  * surfAlpha;
    m_elevatorDeflectionDeg += (input.pitch * 22.0f * auth - m_elevatorDeflectionDeg) * surfAlpha;
    m_rudderDeflectionDeg   += (input.yaw   * 24.0f * auth - m_rudderDeflectionDeg)   * surfAlpha;

    // Smooth exponential approach toward commanded control rates (scaled by structural health & flap damping)
    const float angAlpha = 1.0f - std::exp(-kAngularBlend * dt);

    // Soft pitch envelope: elevator authority is full through the normal flight
    // band and tapers off as the nose leaves it, so a normal climb stays easy to
    // hold and a long full pull settles in a steep climb instead of looping the
    // jet. It is an authority taper, not an attitude clamp: roll, yaw and the
    // aircraft's own aerodynamics are unchanged.
    const float pitchBlendStartDeg = 15.0f;
    const float pitchBlendEndDeg   = 40.0f;
    float pitchEnvelopeAuth = 1.0f;
    if (input.pitch > 0.0f && getPitchDegrees() > pitchBlendStartDeg) {
        pitchEnvelopeAuth = std::clamp(
            1.0f - (getPitchDegrees() - pitchBlendStartDeg) / (pitchBlendEndDeg - pitchBlendStartDeg),
            0.0f, 1.0f);
    } else if (input.pitch < 0.0f && getPitchDegrees() < -pitchBlendStartDeg) {
        pitchEnvelopeAuth = std::clamp(
            1.0f - (-getPitchDegrees() - pitchBlendStartDeg) / (pitchBlendEndDeg - pitchBlendStartDeg),
            0.0f, 1.0f);
    }
    m_pitchRate += (input.pitch * kMaxPitchRate * auth * flapHandleScale * pitchEnvelopeAuth - m_pitchRate) * angAlpha;
    if (damageMods.onGround) {
        // Keep wings level on tricycle main gear and prevent burying the nosewheel on ground taxi/rollout
        const float levelRollRate = -glm::radians(getRollDegrees()) * 5.0f;
        m_rollRate += (levelRollRate - m_rollRate) * angAlpha;
        if (getPitchDegrees() <= -1.5f && m_pitchRate < 0.0f) {
            m_pitchRate = 0.0f;
        }
    } else {
        m_rollRate += (input.roll * kMaxRollRate * auth * flapHandleScale - m_rollRate) * angAlpha;
    }
    m_yawRate   += (input.yaw   * kMaxYawRate   * auth * flapHandleScale - m_yawRate) * angAlpha;

    // Continuous throttle (0..1) -> Twin-engine turbine spool + Jet-A1 fuel consumption
    m_throttle = std::clamp(m_throttle + input.throttle * kThrottleRate * dt, 0.0f, 1.0f);
    const float dmgSpeedScale = std::clamp(damageMods.maxSpeedScale, 0.05f, 1.0f);
    const float engineAlpha = 1.0f - std::exp(-kEngineSpool * dt);

    if (m_fuelKg <= 0.005f) {
        m_fuelKg = 0.0f;
        m_fuelStarved = true;
        for (TwinEngineUnit& e : m_engines) {
            if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
                e.state = EngineLifecycleState::Shutdown;
            }
        }
    }

    float totalFuelBurnKgPerSec = 0.0f;
    int runningCount = 0;
    float sumRunningPower = 0.0f;
    for (size_t engineIdx = 0; engineIdx < m_engines.size(); ++engineIdx) {
        TwinEngineUnit& e = m_engines[engineIdx];
        if (static_cast<int>(engineIdx) >= activeEngineCount) {
            e.state = EngineLifecycleState::Off;
            e.spool01 = 0.0f;
            e.egtCelsius += (22.0f - e.egtCelsius) * std::min(1.0f, dt * 0.8f);
            continue;
        }
        const float maxAllowed = std::min(e.health01, dmgSpeedScale);
        const bool piston = (m_spec.engineKind == EngineKind::PistonProp);
        if (e.state == EngineLifecycleState::Starting) {
            e.spool01 = std::min(maxAllowed * 0.26f, e.spool01 + dt * 0.18f);
            e.egtCelsius += ((piston ? 320.0f : 610.0f) - e.egtCelsius) * std::min(1.0f, dt * 1.6f);
            totalFuelBurnKgPerSec += piston ? 0.0012f : (0.12f * m_spec.fuelFlowScale);
            if (e.spool01 >= std::min(0.24f, maxAllowed * 0.25f)) {
                e.state = EngineLifecycleState::Running;
            }
        } else if (e.state == EngineLifecycleState::Running) {
            ++runningCount;
            // A piston engine keeps idling with the throttle closed; jets spool to zero.
            const float targetSp = std::max(piston ? 0.035f : 0.0f, m_throttle * maxAllowed);
            e.spool01 += (targetSp - e.spool01) * engineAlpha;
            const float targetEgt = piston
                ? (430.0f + 300.0f * e.spool01 + (1.0f - e.health01) * 120.0f)
                : (385.0f + 465.0f * e.spool01 + (1.0f - e.health01) * 145.0f);
            e.egtCelsius += (targetEgt - e.egtCelsius) * std::min(1.0f, dt * 2.5f);
            totalFuelBurnKgPerSec += piston
                ? (0.0011f + 0.0063f * e.spool01)
                : ((0.09f + 0.56f * e.spool01) * m_spec.fuelFlowScale);
            sumRunningPower += e.spool01;
        } else if (e.state == EngineLifecycleState::Shutdown) {
            e.spool01 = std::max(0.0f, e.spool01 - dt * 0.22f);
            e.egtCelsius += (24.0f - e.egtCelsius) * std::min(1.0f, dt * 0.85f);
            if (e.spool01 <= 0.01f) {
                e.spool01 = 0.0f;
                e.state = EngineLifecycleState::Off;
            }
        } else if (e.state == EngineLifecycleState::Failed) {
            e.spool01 = std::max(0.0f, e.spool01 - dt * 0.55f);
            e.egtCelsius += (26.0f - e.egtCelsius) * std::min(1.0f, dt * 1.1f);
        } else {
            e.spool01 = 0.0f;
            e.egtCelsius += (22.0f - e.egtCelsius) * std::min(1.0f, dt * 0.8f);
        }
    }

    if (totalFuelBurnKgPerSec > 0.0f && m_fuelKg > 0.0f) {
        const float consumed = std::min(m_fuelKg, totalFuelBurnKgPerSec * dt);
        m_fuelKg -= consumed;
        m_fuelFlowKgPerHr = totalFuelBurnKgPerSec * 3600.0f;
        if (m_fuelKg <= 0.005f) {
            m_fuelKg = 0.0f;
            m_fuelStarved = true;
            for (TwinEngineUnit& e : m_engines) {
                if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
                    e.state = EngineLifecycleState::Shutdown;
                }
            }
        }
    } else {
        m_fuelFlowKgPerHr = 0.0f;
    }

    // Effective thrust capacity: 2 engines = 1.0x average spool; 1 engine = 0.56x thrust; 0 engines = 0 thrust glide
    if (activeEngineCount == 1) {
        m_enginePower = (runningCount == 1) ? sumRunningPower : 0.0f;
    } else if (runningCount == 2) {
        m_enginePower = 0.5f * sumRunningPower;
    } else if (runningCount == 1) {
        m_enginePower = 0.56f * sumRunningPower;
    } else {
        m_enginePower = 0.0f;
    }

    // Asymmetric thrust yaw/roll torque when Left and Right engines produce unequal thrust
    const float thrustDiff = (activeEngineCount > 1)
        ? (((m_engines[0].state == EngineLifecycleState::Running) ? m_engines[0].spool01 : 0.0f) -
           ((m_engines[1].state == EngineLifecycleState::Running) ? m_engines[1].spool01 : 0.0f))
        : 0.0f;
    const float asymYawRate  = -thrustDiff * glm::radians(3.4f);
    const float asymRollRate =  thrustDiff * glm::radians(2.8f);

    // Stall model: below the configured stall speed the wing loses lift, which
    // pitches the nose down and adds sink until airspeed recovers.
    const float stallFrac = (!damageMods.onGround && m_spec.stallSpeedMps > 0.5f && m_speed < m_spec.stallSpeedMps)
        ? std::clamp((m_spec.stallSpeedMps - m_speed) / m_spec.stallSpeedMps, 0.0f, 1.0f)
        : 0.0f;

    // Apply pilot control rotations plus damaged structural asymmetry, engine-out yaw & storm buffeting
    rotateLocal(
        (m_pitchRate + turbulenceAngular.x + damageMods.damagedTorqueBias.x - glm::radians(26.0f) * stallFrac) * dt,
        (m_yawRate   + turbulenceAngular.y + damageMods.damagedTorqueBias.y + asymYawRate) * dt,
        (m_rollRate  + turbulenceAngular.z + damageMods.damagedTorqueBias.z + asymRollRate) * dt
    );

    const float targetBrakeCmd = std::clamp(input.brake, 0.0f, 1.0f);
    if (targetBrakeCmd > 0.01f) {
        m_brakePressure01 = std::min(1.0f, m_brakePressure01 + targetBrakeCmd * 3.6f * dt);
    } else {
        m_brakePressure01 = std::max(0.0f, m_brakePressure01 - 4.8f * dt);
    }

    if (damageMods.onGround) {
        // Real longitudinal ground rollout, wheel braking, parking brake hold & static friction latch
        const float aeroDrag = (0.00048f + 0.00038f * flapFrac) * m_speed * m_speed + 0.75f * flapFrac;
        const float rollDrag = std::max(0.35f, damageMods.groundRollingDrag);
        const float wheelBrakeDecel = 13.5f * m_brakePressure01 + 2.2f * spoilerFrac;
        const float driveAccel = (runningCount == 0)
            ? 0.0f
            : ((m_throttle < 0.05f)
                ? (0.65f * m_enginePower)
                : (m_enginePower * m_spec.groundAccelMps2 * dmgSpeedScale + std::max(0.0f, input.throttle) * 10.0f * dmgSpeedScale));

        float slopeAccel = 0.0f;
        if (!m_parkingBrake && m_brakePressure01 < 0.05f && std::abs(damageMods.groundSlopeSin) > 0.025f) {
            slopeAccel = 9.81f * (damageMods.groundSlopeSin - std::copysign(0.025f, damageMods.groundSlopeSin));
        }
        const float forwardDrive = driveAccel + slopeAccel;

        if (m_parkingBrake) {
            float nextSpeed = std::max(0.0f, m_speed - (34.0f + aeroDrag + rollDrag) * dt);
            if (nextSpeed <= 0.55f) {
                nextSpeed = 0.0f;
                m_groundStoppedLatched = true;
            }
            m_speed = nextSpeed;
        } else if (m_groundStoppedLatched) {
            const float breakawayThresh = rollDrag + wheelBrakeDecel + 0.35f;
            if (forwardDrive > breakawayThresh && m_brakePressure01 < 0.20f) {
                m_groundStoppedLatched = false;
                m_speed = std::clamp((forwardDrive - rollDrag - wheelBrakeDecel) * dt, 0.0f, m_maxSpeed);
            } else {
                m_speed = 0.0f;
            }
        } else {
            const float netAccel = forwardDrive - (rollDrag + aeroDrag + wheelBrakeDecel);
            float nextSpeed = std::clamp(m_speed + netAccel * dt, 0.0f, m_maxSpeed);
            if (nextSpeed <= kGroundStopThresholdMps && (m_brakePressure01 > 0.08f || forwardDrive <= rollDrag)) {
                nextSpeed = 0.0f;
                m_groundStoppedLatched = true;
            }
            m_speed = nextSpeed;
        }
    } else {
        m_groundStoppedLatched = false;
        const float unpoweredMinTarget = (runningCount == 0) ? 0.0f : 38.0f;
        const float effectiveMaxSpeed = (runningCount == 0)
            ? 0.0f
            : std::max(unpoweredMinTarget, m_maxSpeed * dmgSpeedScale * flapDragScale * gearDragScale);
        const float targetSpeed = (runningCount == 0)
            ? 0.0f
            : std::clamp(m_enginePower * m_maxSpeed * flapDragScale * gearDragScale, m_minSpeed, effectiveMaxSpeed);
        const float speedDiff = targetSpeed - m_speed;
        const float accelRate = (runningCount == 0)
            ? (8.5f + 16.0f * flapFrac + 6.0f * m_gearDeployProgress)
            : ((speedDiff >= 0.0f)
                ? (m_spec.thrustAccelMps2 + 1.5714f * m_spec.thrustAccelMps2 * m_enginePower)
                : (m_spec.coastDecelMps2 + 28.0f * flapFrac + 8.0f * m_gearDeployProgress + 14.0f * spoilerFrac));
        const float maxStep = accelRate * dt;
        float nextSpeed = (std::abs(speedDiff) <= maxStep)
            ? targetSpeed
            : (m_speed + std::copysign(maxStep, speedDiff));
        if (runningCount > 0 && std::abs(input.throttle) > 0.01f) {
            nextSpeed += input.throttle * 12.0f * dmgSpeedScale * dt;
        }
        m_speed = std::clamp(nextSpeed, m_minSpeed, m_maxSpeed);
    }

    // Direct vertical thruster control (R = climb, F = descend) + flap gust damping + airborne unpowered glide sink
    const float vertAlpha = 1.0f - std::exp(-kVerticalBlend * dt);
    const float unpoweredSinkBias = (!damageMods.onGround && runningCount == 0 && std::abs(input.vertical) < 0.05f && m_speed < 65.0f) ? -4.8f : 0.0f;
    m_verticalVel += (input.vertical * kVerticalSpeed * auth - 14.0f * stallFrac + unpoweredSinkBias - m_verticalVel) * vertAlpha;
    if (damageMods.onGround && input.vertical >= -0.05f && m_verticalVel < 0.0f) {
        m_verticalVel = 0.0f;
    }
    const float dampedTurbVert = damageMods.onGround ? 0.0f : turbulenceVertical * (1.0f - 0.30f * flapFrac);

    // Integrate 6-DOF displacement; on ground, tires resist wind drift and settle strictly to zero when stopped
    const glm::vec3 forwardVec = getForward();
    if (damageMods.onGround) {
        if (m_speed <= 0.001f && input.vertical <= 0.01f && std::abs(m_verticalVel) < 0.01f) {
            m_velocity = glm::vec3(0.0f);
        } else {
            glm::vec3 moveFwd = (forwardVec.y > 0.015f)
                ? forwardVec
                : glm::normalize(glm::vec3(forwardVec.x, 0.0f, forwardVec.z) + glm::vec3(0.0f, 0.0f, -1e-5f));
            m_velocity = moveFwd * m_speed + glm::vec3(0.0f, std::max(0.0f, m_verticalVel), 0.0f);
            m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
        }
    } else {
        const glm::vec3 windDrift = windVector * 0.42f;
        m_velocity = forwardVec * m_speed + windDrift + glm::vec3(0.0f, m_verticalVel + dampedTurbVert, 0.0f);
        m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
    }
    m_position.y = std::clamp(m_position.y, -10.0, static_cast<double>(m_maxAltitude));

    // Spin each turbofan fan with its engine spool (slow windmill when shut down)
    for (int fi = 0; fi < 2; ++fi) {
        if (fi >= m_spec.parts.fanCount) {
            m_fanAngleRad[static_cast<size_t>(fi)] = 0.0f;
            continue;
        }
        const TwinEngineUnit& e = m_engines[static_cast<size_t>(fi)];
        const bool spinning = (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting);
        const float spool = spinning ? e.spool01 : 0.0f;
        const float omega = 2.2f + m_spec.parts.fanSpinSpeed * spool;
        m_fanAngleRad[static_cast<size_t>(fi)] = std::fmod(m_fanAngleRad[static_cast<size_t>(fi)] + omega * dt, 6.2831853f);
    }

    // Spin the tractor propeller with the piston engine (starter crank, idle, power or windmill)
    if (m_spec.parts.propCount > 0) {
        const TwinEngineUnit& pe = m_engines[0];
        float propDrive = 0.0f;
        if (pe.state == EngineLifecycleState::Running) propDrive = 0.06f + 0.94f * pe.spool01;
        else if (pe.state == EngineLifecycleState::Starting) propDrive = 0.05f + 0.12f * (pe.spool01 / 0.24f);
        else if (m_speed > 5.0f) propDrive = std::min(0.14f, 0.0022f * m_speed);
        const float propOmega = 1.5f + m_spec.parts.propSpinSpeed * propDrive;
        m_fanAngleRad[0] = std::fmod(m_fanAngleRad[0] + propOmega * dt, 6.2831853f);
    }
}

glm::mat4 Aircraft::getModelMatrix(const glm::dvec3& cameraWorldPos) const {
    const glm::vec3 relPos(
        static_cast<float>(m_position.x - cameraWorldPos.x),
        static_cast<float>(m_position.y),
        static_cast<float>(m_position.z - cameraWorldPos.z)
    );
    const glm::mat4 translation = glm::translate(glm::mat4(1.0f), relPos);
    const glm::mat4 rotation = glm::mat4_cast(m_orientation);
    return translation * rotation;
}

void Aircraft::buildAttachedMeshes() {
    releaseAttachedMeshes();
    const AircraftPartLayout& pl = m_spec.parts;
    const float flapT = pl.flaps[0].thickness;
    const float ailT = pl.ailerons[0].thickness;
    const float elevT = pl.elevators[0].thickness;
    m_flapMesh         = createBeveledSurfaceMesh(pl.flaps[0].halfSpan, pl.flaps[0].chord, flapT, flapT * 0.26f);
    m_aileronMesh      = createBeveledSurfaceMesh(pl.ailerons[0].halfSpan, pl.ailerons[0].chord, ailT, ailT * 0.28f);
    if (pl.flapsOutboardEnabled) {
        const AircraftHingedPartDef& fo = pl.flapsOutboard[0];
        m_flapOutMesh = createBeveledSurfaceMesh(fo.halfSpan, fo.chord, fo.thickness, fo.thickness * 0.28f);
    }
    if (pl.slatsEnabled) {
        const AircraftHingedPartDef& sl = pl.slats[0];
        m_slatMesh = createBeveledSurfaceMesh(sl.halfSpan, sl.chord, sl.thickness, sl.thickness * 0.35f);
    }
    if (pl.spoilerCount > 0) {
        const AircraftHingedPartDef& s0 = pl.spoilers[0];
        m_spoilerMesh = createBeveledSurfaceMesh(s0.halfSpan, s0.chord, s0.thickness, s0.thickness * 0.45f);
        const AircraftHingedPartDef& s1 = pl.spoilers[pl.spoilerCount > 1 ? 1 : 0];
        m_spoilerOutMesh = createBeveledSurfaceMesh(s1.halfSpan, s1.chord, s1.thickness, s1.thickness * 0.45f);
    }
    m_elevatorMesh     = createBeveledSurfaceMesh(pl.elevators[0].halfSpan, pl.elevators[0].chord, elevT, elevT * 0.28f);
    m_rudderMesh       = createVerticalRudderMesh(pl.rudder.height, pl.rudder.chord, pl.rudder.chord * 0.68f, pl.rudder.thickness, pl.rudder.sweepDeg);
    if (pl.detailedSurfaces) {
        // 737-800: airfoil-section surfaces with rounded leading edges and thin trailing edges.
        m_flapMesh     = createAirfoilSurfaceMesh(pl.flaps[0].halfSpan, pl.flaps[0].chord, flapT * 1.15f, flapT * 0.22f);
        m_aileronMesh  = createAirfoilSurfaceMesh(pl.ailerons[0].halfSpan, pl.ailerons[0].chord, ailT * 1.30f, ailT * 0.24f);
        m_elevatorMesh = createAirfoilSurfaceMesh(pl.elevators[0].halfSpan, pl.elevators[0].chord, elevT * 1.25f, elevT * 0.24f);
        m_rudderMesh   = createAirfoilRudderMesh(pl.rudder.height, pl.rudder.chord, pl.rudder.chord * 0.66f, pl.rudder.thickness * 1.10f, pl.rudder.sweepDeg);
        if (pl.flapsOutboardEnabled) {
            const AircraftHingedPartDef& fo = pl.flapsOutboard[0];
            m_flapOutMesh = createAirfoilSurfaceMesh(fo.halfSpan, fo.chord, fo.thickness * 1.15f, fo.thickness * 0.22f);
        }
        if (pl.slatsEnabled) {
            const AircraftHingedPartDef& sl = pl.slats[0];
            m_slatMesh = createAirfoilSurfaceMesh(sl.halfSpan, sl.chord, sl.thickness * 1.65f, sl.thickness * 0.28f);
        }
        if (pl.spoilerCount > 0) {
            const AircraftHingedPartDef& s0 = pl.spoilers[0];
            m_spoilerMesh = createAirfoilSurfaceMesh(s0.halfSpan, s0.chord, s0.thickness * 1.30f, s0.thickness * 0.55f);
            const AircraftHingedPartDef& s1 = pl.spoilers[pl.spoilerCount > 1 ? 1 : 0];
            m_spoilerOutMesh = createAirfoilSurfaceMesh(s1.halfSpan, s1.chord, s1.thickness * 1.30f, s1.thickness * 0.55f);
        }
    }
    m_gearStrutMesh    = createStrutMesh();
    m_gearTireMesh     = createTireMesh();
    m_gearWheelRimMesh = createWheelRimMesh();
    if (pl.singleWheelGear) {
        // Light general-aviation gear: single rounded tire per leg on a simple oleo strut.
        m_gearStrutMesh    = createStrutMeshLight();
        m_gearTireMesh     = createTireMeshLight();
        m_gearWheelRimMesh = createWheelRimMeshLight();
        // Streamlined wheel fairings sized to the nose and main tires.
        m_gearFairingNoseMesh = createGearFairingMesh(true, pl.gear[0].tireRadius,
                                                      pl.gear[0].tireWidthScale * pl.gear[0].tireRadius);
        m_gearFairingMainMesh = createGearFairingMesh(false, pl.gear[1].tireRadius,
                                                      pl.gear[1].tireWidthScale * pl.gear[1].tireRadius);
    } else if (pl.detailedGear) {
        m_gearStrutMesh    = createStrutMeshDetailed();
        m_gearTireMesh     = createTireMeshDetailed();
        m_gearWheelRimMesh = createWheelRimMeshDetailed();
    }
    m_gearDoorMesh     = createBoxMesh(glm::vec3(0.22f, 0.022f, 0.28f));
    m_lightBulbMesh    = createBulbSphereMesh();
    m_lightBezelMesh   = createBezelRingMesh();
    m_flapTrackMesh    = createFlapTrackMesh();
    m_beamConeMesh     = createBeamConeMesh();
    m_fanMesh          = (pl.fanCount > 0) ? createFanMesh(pl.fanHubRadius, pl.fanRadius) : AircraftAttachMesh{};
    m_propMesh         = (pl.propCount > 0) ? createPropMesh(pl.propBladeWidth, pl.propRadius) : AircraftAttachMesh{};
    m_propSpinnerMesh  = (pl.propCount > 0) ? createPropSpinnerMesh() : AircraftAttachMesh{};
    m_propTipMesh      = (pl.propCount > 0) ? createPropTipMesh(pl.propBladeWidth, pl.propRadius) : AircraftAttachMesh{};
    m_propSmearMesh    = (pl.propCount > 0) ? createPropSmearMesh(pl.propRadius) : AircraftAttachMesh{};
    m_propBlurMesh     = (pl.propCount > 0) ? createPropBlurMesh(pl.propRadius) : AircraftAttachMesh{};
    m_fanAngleRad = { 0.0f, 0.0f };
}

void Aircraft::releaseAttachedMeshes() {
    destroyAttachMesh(m_flapMesh);
    destroyAttachMesh(m_aileronMesh);
    destroyAttachMesh(m_flapOutMesh);
    destroyAttachMesh(m_slatMesh);
    destroyAttachMesh(m_spoilerMesh);
    destroyAttachMesh(m_spoilerOutMesh);
    destroyAttachMesh(m_elevatorMesh);
    destroyAttachMesh(m_rudderMesh);
    destroyAttachMesh(m_gearStrutMesh);
    destroyAttachMesh(m_gearTireMesh);
    destroyAttachMesh(m_gearWheelRimMesh);
    destroyAttachMesh(m_gearDoorMesh);
    destroyAttachMesh(m_gearFairingNoseMesh);
    destroyAttachMesh(m_gearFairingMainMesh);
    destroyAttachMesh(m_lightBulbMesh);
    destroyAttachMesh(m_lightBezelMesh);
    destroyAttachMesh(m_flapTrackMesh);
    destroyAttachMesh(m_beamConeMesh);
    destroyAttachMesh(m_fanMesh);
    destroyAttachMesh(m_propMesh);
    destroyAttachMesh(m_propSpinnerMesh);
    destroyAttachMesh(m_propTipMesh);
    destroyAttachMesh(m_propSmearMesh);
    destroyAttachMesh(m_propBlurMesh);
}

namespace {

struct AttachDrawSpec {
    const AircraftAttachMesh* mesh = nullptr;
    glm::mat4 localMtx{ 1.0f };
    glm::vec3 diffuse{ 0.75f };
    glm::vec3 specular{ 0.45f };
    glm::vec3 emissive{ 0.0f };
    float shininess = 48.0f;
    bool castShadow = true;
    int matKind = 0;
};

void buildAttachDrawList(const AircraftAttachMesh& flapMesh,
                         const AircraftAttachMesh& aileronMesh,
                         const AircraftAttachMesh& elevatorMesh,
                         const AircraftAttachMesh& rudderMesh,
                         const AircraftAttachMesh& strutMesh,
                         const AircraftAttachMesh& tireMesh,
                         const AircraftAttachMesh& rimMesh,
                         const AircraftAttachMesh& doorMesh,
                         const AircraftAttachMesh& trackMesh,
                         const AircraftAttachMesh& bulbMesh,
                         const AircraftAttachMesh& bezelMesh,
                         const AircraftAttachMesh& fanMesh,
                         const AircraftAttachMesh& propMesh,
                         const AircraftAttachMesh& propSpinnerMesh,
                         const AircraftAttachMesh& propTipMesh,
                         const AircraftAttachMesh& flapOutMesh,
                         const AircraftAttachMesh& slatMesh,
                         const AircraftAttachMesh& spoilerMesh,
                         const AircraftAttachMesh& spoilerOutMesh,
                         const AircraftPartLayout& layout,
                         float flapDeg,
                         float aileronDeg,
                         float elevatorDeg,
                         float rudderDeg,
                         float spoilerDeg,
                         float gearProg,
                         const AircraftExteriorLights& lights,
                         float simTimeSec,
                         float nightFactor,
                         const std::array<float, 2>& fanAngleRad,
                         std::vector<AttachDrawSpec>& outDraws) {
    outDraws.clear();
    outDraws.reserve(48);

    const auto makeHingedSurface = [](const glm::vec3& pos, float dihedralZDeg, float sweepYDeg, float deflectXDeg) {
        glm::mat4 m = glm::translate(glm::mat4(1.0f), pos);
        m = glm::rotate(m, glm::radians(dihedralZDeg), glm::vec3(0.0f, 0.0f, 1.0f));
        m = glm::rotate(m, glm::radians(sweepYDeg),    glm::vec3(0.0f, 1.0f, 0.0f));
        m = glm::rotate(m, glm::radians(deflectXDeg),  glm::vec3(1.0f, 0.0f, 0.0f));
        return m;
    };

    const glm::vec3 kFlapColor = layout.flapColor;
    const glm::vec3 kSurfColor = layout.surfaceColor;
    const glm::vec3 kRudderColor = (glm::dot(layout.rudderColor, layout.rudderColor) > 1e-6f)
        ? layout.rudderColor : layout.surfaceColor;
    const glm::vec3 kElevColor = (glm::dot(layout.elevatorColor, layout.elevatorColor) > 1e-6f)
        ? layout.elevatorColor : layout.surfaceColor;
    const glm::vec3 kStrutColor(0.82f, 0.84f, 0.87f);
    const glm::vec3 kRimColor(0.74f, 0.76f, 0.80f);
    const glm::vec3 kBezelColor(0.28f, 0.31f, 0.36f);
    const glm::vec3 kTireColor(0.085f, 0.090f, 0.096f);
    const glm::vec3 kDoorColor(0.88f, 0.90f, 0.94f);
    const glm::vec3 kTrackColor(0.84f, 0.86f, 0.90f);

    // 1. Flaps (index 0 = left, 1 = right; +flapDeg extends the trailing edge down)
    for (int side = 0; side < 2; ++side) {
        const AircraftHingedPartDef& f = layout.flaps[side];
        if (!f.enabled) continue;
        outDraws.push_back({ &flapMesh, makeHingedSurface(f.pos, f.dihedralDeg, f.sweepDeg, +flapDeg),
                             kFlapColor, glm::vec3(0.55f), glm::vec3(0.0f), 72.0f, true, 7 });
    }
    // 1b. Outboard flaps, leading-edge slats and spoiler / speed brake panels (when modelled)
    if (layout.flapsOutboardEnabled && flapOutMesh.vao != 0) {
        for (int side = 0; side < 2; ++side) {
            const AircraftHingedPartDef& f = layout.flapsOutboard[side];
            outDraws.push_back({ &flapOutMesh, makeHingedSurface(f.pos, f.dihedralDeg, f.sweepDeg, +flapDeg),
                                 kFlapColor, glm::vec3(0.55f), glm::vec3(0.0f), 72.0f, true, 7 });
        }
    }
    if (layout.slatsEnabled && slatMesh.vao != 0) {
        const float slatFrac = glm::clamp(flapDeg / 30.0f, 0.0f, 1.0f);
        for (int si = 0; si < 4; ++si) {
            const AircraftHingedPartDef& s = layout.slats[si];
            const AircraftHingedPartDef& s0 = layout.slats[0];
            glm::mat4 m = glm::translate(glm::mat4(1.0f), s.pos);
            m = glm::rotate(m, glm::radians(s.dihedralDeg), glm::vec3(0.0f, 0.0f, 1.0f));
            m = glm::rotate(m, glm::radians(s.sweepDeg), glm::vec3(0.0f, 1.0f, 0.0f));
            m = glm::rotate(m, glm::radians(-s.dihedralDeg * 0.45f * slatFrac), glm::vec3(1.0f, 0.0f, 0.0f));
            m = glm::scale(m, glm::vec3(s.halfSpan / s0.halfSpan, 1.0f, s.chord / s0.chord));
            m = glm::translate(m, glm::vec3(0.0f, -0.022f * slatFrac, -0.115f * slatFrac));
            outDraws.push_back({ &slatMesh, m, kFlapColor, glm::vec3(0.55f), glm::vec3(0.0f), 76.0f, true, 7 });
        }
    }
    for (int si = 0; si < layout.spoilerCount && si < 4; ++si) {
        const AircraftHingedPartDef& sp = layout.spoilers[static_cast<size_t>(si)];
        const AircraftAttachMesh& meshForPanel = ((si % 2) == 0) ? spoilerMesh : spoilerOutMesh;
        if (meshForPanel.vao == 0) continue;
        outDraws.push_back({ &meshForPanel, makeHingedSurface(sp.pos, sp.dihedralDeg, sp.sweepDeg, -spoilerDeg),
                             kSurfColor, glm::vec3(0.55f), glm::vec3(0.0f), 72.0f, true, 7 });
    }
    for (int t = 0; t < layout.flapTrackCount && t < 4; ++t) {
        outDraws.push_back({ &trackMesh, glm::translate(glm::mat4(1.0f), layout.flapTracks[t]),
                             kTrackColor, glm::vec3(0.55f), glm::vec3(0.0f), 64.0f, true, 6 });
    }

    // 2. Ailerons (+roll => right wing down: right aileron UP (-deg), left aileron DOWN (+deg))
    for (int side = 0; side < 2; ++side) {
        const AircraftHingedPartDef& a = layout.ailerons[side];
        if (!a.enabled) continue;
        const float defl = (side == 0) ? +aileronDeg : -aileronDeg;
        outDraws.push_back({ &aileronMesh, makeHingedSurface(a.pos, a.dihedralDeg, a.sweepDeg, defl),
                             kSurfColor, glm::vec3(0.58f), glm::vec3(0.0f), 80.0f, true, 7 });
    }

    // 3. Elevators (+pitch => nose up: trailing edge UP (-deg))
    for (int side = 0; side < 2; ++side) {
        const AircraftHingedPartDef& e = layout.elevators[side];
        if (!e.enabled) continue;
        outDraws.push_back({ &elevatorMesh, makeHingedSurface(e.pos, e.dihedralDeg, e.sweepDeg, -elevatorDeg),
                             kElevColor, glm::vec3(0.58f), glm::vec3(0.0f), 80.0f, true, 7 });
    }

    // 4. Swept vertical fin rudder (+yaw => nose left: trailing edge LEFT)
    {
        const AircraftHingedPartDef& r = layout.rudder;
        if (r.enabled) {
            const float sw = glm::radians(r.sweepDeg);
            const glm::vec3 hingeAxis = glm::normalize(glm::vec3(0.0f, std::cos(sw), std::sin(sw)));
            glm::mat4 m = glm::translate(glm::mat4(1.0f), r.pos);
            m = glm::rotate(m, glm::radians(-rudderDeg), hingeAxis);
            outDraws.push_back({ &rudderMesh, m, kRudderColor, glm::vec3(0.58f), glm::vec3(0.0f), 80.0f, true, 7 });
        }
    }

    // 5. Retractable tricycle landing gear + wheel hubs + wheel-well doors
    const float deployT = glm::smoothstep(0.10f, 0.96f, gearProg);
    const float retractFrac = 1.0f - deployT;
    const float doorOpen = glm::smoothstep(0.02f, 0.36f, gearProg);
    const float hideScale = glm::smoothstep(0.02f, 0.14f, gearProg);
    const float ls = layout.lightScale;
    const glm::vec3 kDoorBaseHalf(0.22f, 0.022f, 0.28f);
    const auto doorScale = [&](const glm::vec3& half) {
        return glm::vec3(half.x / kDoorBaseHalf.x, half.y / kDoorBaseHalf.y, half.z / kDoorBaseHalf.z);
    };

    for (int gi = 0; gi < 3; ++gi) {
        const AircraftGearLegDef& leg = layout.gear[gi];
        if (leg.hasDoor && leg.nose && layout.detailedGear) {
            // Twin nose-gear doors hinged at the outer edges of the bay, opening downward
            const glm::vec3 h = layout.noseDoorHalf;
            for (int dside = -1; dside <= 1; dside += 2) {
                const float hingeX = dside * (h.x + 0.20f);
                glm::mat4 d = glm::translate(glm::mat4(1.0f), glm::vec3(hingeX, leg.anchor.y - 0.20f, leg.anchor.z));
                d = glm::rotate(d, glm::radians(static_cast<float>(dside) * 82.0f * doorOpen), glm::vec3(0.0f, 0.0f, 1.0f));
                d = glm::translate(d, glm::vec3(-static_cast<float>(dside) * h.x, 0.0f, 0.0f));
                d = glm::scale(d, doorScale(h));
                outDraws.push_back({ &doorMesh, d, kDoorColor, glm::vec3(0.50f), glm::vec3(0.0f), 64.0f, true, 6 });
            }
        } else if (leg.hasDoor) {
            if (leg.nose) {
                const glm::vec3 h = layout.noseDoorHalf;
                glm::mat4 d = glm::translate(glm::mat4(1.0f), glm::vec3(h.x, leg.anchor.y - 0.26f, leg.anchor.z));
                d = glm::rotate(d, glm::radians(-84.0f * doorOpen), glm::vec3(0.0f, 0.0f, 1.0f));
                d = glm::translate(d, glm::vec3(-h.x, 0.0f, 0.0f));
                d = glm::scale(d, doorScale(h));
                outDraws.push_back({ &doorMesh, d, kDoorColor, glm::vec3(0.50f), glm::vec3(0.0f), 64.0f, true, 6 });
            } else {
                const float sx = (gi == 1) ? -1.0f : 1.0f;
                const glm::vec3 h = layout.mainDoorHalf;
                glm::mat4 d = glm::translate(glm::mat4(1.0f), glm::vec3(leg.anchor.x - sx * h.x * 1.35f, leg.anchor.y + 0.01f, leg.anchor.z));
                d = glm::rotate(d, glm::radians(sx * 82.0f * doorOpen), glm::vec3(0.0f, 0.0f, 1.0f));
                d = glm::scale(d, doorScale(h));
                outDraws.push_back({ &doorMesh, d, kDoorColor, glm::vec3(0.50f), glm::vec3(0.0f), 64.0f, true, 6 });
            }
        }
        if (hideScale <= 0.02f) continue;
        glm::mat4 legRoot = glm::translate(glm::mat4(1.0f), leg.anchor);
        if (leg.retractAxis == 0) {
            legRoot = glm::rotate(legRoot, glm::radians(leg.retractAngleDeg * retractFrac), glm::vec3(1.0f, 0.0f, 0.0f));
        } else {
            legRoot = glm::rotate(legRoot, glm::radians(leg.retractAngleDeg * retractFrac), glm::vec3(0.0f, 0.0f, 1.0f));
        }
        const float strutLen = leg.strutLen * hideScale;
        const float tireR = leg.tireRadius * hideScale;
        const float lateralOut = leg.lateralOffset * hideScale;
        const float legSide = (leg.anchor.x >= 0.0f) ? 1.0f : -1.0f;
        glm::mat4 legM = legRoot;
        glm::vec3 wheelOffset(0.0f, -strutLen, 0.0f);
        float legLen = strutLen;
        if (lateralOut > 0.001f) {
            // Canted spring-steel leg: angle the strut from the fuselage socket
            // outboard to the wheel, but keep the wheel itself upright.
            const float cantDeg = glm::degrees(std::atan2(lateralOut, strutLen));
            legM = glm::rotate(legM, glm::radians(legSide * cantDeg), glm::vec3(0.0f, 0.0f, 1.0f));
            wheelOffset.x = legSide * lateralOut;
            legLen = std::sqrt(strutLen * strutLen + lateralOut * lateralOut);
        }
        glm::mat4 strutM = glm::scale(legM, glm::vec3(leg.strutThickScale, legLen, leg.strutThickScale));
        glm::mat4 wheelBase = glm::translate(legRoot, wheelOffset);
        if (layout.detailedGear && leg.nose) {
            // Nose-wheel steering follows rudder pedal input (limited to +-30 deg)
            const float steerDeg = glm::clamp(-rudderDeg * 1.2f, -30.0f, 30.0f);
            wheelBase = glm::rotate(wheelBase, glm::radians(steerDeg), glm::vec3(0.0f, 1.0f, 0.0f));
        }
        glm::mat4 wheelM = glm::scale(wheelBase,
                                      glm::vec3(leg.tireWidthScale * hideScale, tireR, tireR));
        // Light general-aviation gear uses the dedicated paint/chrome leg, rubber tire and
        // aluminium hub material kinds; all other aircraft keep the original gear kinds.
        const int strutKind = layout.singleWheelGear ? 15 : 1;
        const int tireKind  = layout.singleWheelGear ? 13 : 4;
        const int rimKind   = layout.singleWheelGear ? 14 : 1;
        outDraws.push_back({ &strutMesh, strutM, kStrutColor, glm::vec3(0.85f), glm::vec3(0.0f), 128.0f, true, strutKind });
        outDraws.push_back({ &tireMesh,  wheelM, kTireColor,  glm::vec3(0.15f), glm::vec3(0.0f), 22.0f,  true, tireKind });
        outDraws.push_back({ &rimMesh,   wheelM, kRimColor,   glm::vec3(0.88f), glm::vec3(0.0f), 132.0f, false, rimKind });

        if (leg.nose) {
            const bool taxiActive = lights.taxiLights && (gearProg > 0.70f);
            const float tireNorm = leg.tireRadius / 0.17f;
            const glm::vec3 tOff(0.0f, -strutLen * 0.62f, -0.09f * tireNorm);
            glm::mat4 taxiBezelM = glm::scale(glm::translate(legM, tOff),
                                              glm::vec3(0.10f * ls * hideScale, 0.10f * ls * hideScale, 0.08f * ls * hideScale));
            outDraws.push_back({ &bezelMesh, taxiBezelM, kBezelColor, glm::vec3(0.86f), glm::vec3(0.0f), 120.0f, false, 1 });
            glm::mat4 taxiLensM = glm::scale(glm::translate(legM, tOff + glm::vec3(0.0f, 0.0f, -0.005f)),
                                             glm::vec3(0.082f * ls * hideScale, 0.082f * ls * hideScale, 0.055f * ls * hideScale));
            outDraws.push_back({
                &bulbMesh, taxiLensM,
                taxiActive ? glm::vec3(1.0f, 0.96f, 0.85f) : glm::vec3(0.18f, 0.20f, 0.22f),
                glm::vec3(0.8f),
                taxiActive ? glm::vec3(1.00f, 0.92f, 0.76f) * (1.6f + 1.9f * nightFactor) : glm::vec3(0.0f),
                160.0f, false, 5
            });
        }
    }

    // 6. Exterior Aircraft Lighting Housings & Emitters
    const auto makeBulbMtx = [](const glm::vec3& pos, const glm::vec3& rad) {
        return glm::scale(glm::translate(glm::mat4(1.0f), pos), rad);
    };
    const float hdrBoost = 1.0f + 1.45f * nightFactor;

    // 6a. Landing light parabolic bezels + high-output lenses
    const glm::vec3 landEmis = lights.landingLights ? glm::vec3(1.0f, 0.99f, 0.95f) * (2.2f * hdrBoost) : glm::vec3(0.0f);
    for (const glm::vec3& lp : { layout.landingPosL, layout.landingPosR }) {
        outDraws.push_back({
            &bezelMesh,
            makeBulbMtx(lp, glm::vec3(0.135f, 0.105f, 0.09f) * ls),
            kBezelColor, glm::vec3(0.86f), glm::vec3(0.0f), 120.0f, false, 1
        });
        outDraws.push_back({
            &bulbMesh,
            makeBulbMtx(lp, glm::vec3(0.115f, 0.088f, 0.068f) * ls),
            lights.landingLights ? glm::vec3(1.0f) : glm::vec3(0.18f, 0.20f, 0.22f),
            glm::vec3(0.9f), landEmis, 160.0f, false, 5
        });
    }

    // 6b. Continuous navigation lights (Left red, Right green, Tail white)
    const glm::vec3 navRed   = lights.navLights ? glm::vec3(1.0f, 0.08f, 0.06f) * (1.85f * hdrBoost) : glm::vec3(0.0f);
    const glm::vec3 navGreen = lights.navLights ? glm::vec3(0.08f, 1.0f, 0.24f) * (1.85f * hdrBoost) : glm::vec3(0.0f);
    const glm::vec3 navWhite = lights.navLights ? glm::vec3(0.95f, 0.98f, 1.0f) * (1.45f * hdrBoost) : glm::vec3(0.0f);
    outDraws.push_back({ &bulbMesh, makeBulbMtx(layout.navL, glm::vec3(0.048f * ls)),
                         lights.navLights ? glm::vec3(0.95f, 0.14f, 0.10f) : glm::vec3(0.26f, 0.08f, 0.08f),
                         glm::vec3(0.8f), navRed, 140.0f, false, 5 });
    outDraws.push_back({ &bulbMesh, makeBulbMtx(layout.navR, glm::vec3(0.048f * ls)),
                         lights.navLights ? glm::vec3(0.12f, 0.95f, 0.28f) : glm::vec3(0.08f, 0.26f, 0.10f),
                         glm::vec3(0.8f), navGreen, 140.0f, false, 5 });
    outDraws.push_back({ &bulbMesh, makeBulbMtx(layout.navTail, glm::vec3(0.044f * ls)),
                         lights.navLights ? glm::vec3(0.98f) : glm::vec3(0.24f),
                         glm::vec3(0.8f), navWhite, 140.0f, false, 5 });

    // 6c. Flashing strobe lights
    const float strobeVal = lights.strobeLights ? Aircraft::computeStrobeFlash(simTimeSec) : 0.0f;
    const glm::vec3 strobeEmis = glm::vec3(1.0f, 0.99f, 1.0f) * (strobeVal * (2.8f * hdrBoost));
    for (const glm::vec3& sp : { layout.strobeL, layout.strobeR, layout.strobeTail }) {
        outDraws.push_back({ &bulbMesh, makeBulbMtx(sp, glm::vec3(0.040f * ls)),
                             (strobeVal > 0.1f) ? glm::vec3(1.0f) : glm::vec3(0.45f),
                             glm::vec3(0.9f), strobeEmis, 160.0f, false, 5 });
    }

    // 6d. Top dorsal & bottom belly red anti-collision beacons
    const float bPulse = lights.beaconLight ? Aircraft::computeBeaconPulse(simTimeSec) : 0.0f;
    const glm::vec3 bEmis = lights.beaconLight
        ? glm::vec3(1.0f, 0.10f, 0.06f) * ((0.22f + 2.50f * bPulse) * hdrBoost)
        : glm::vec3(0.0f);
    for (const glm::vec3& bp : { layout.beaconTop, layout.beaconBottom }) {
        outDraws.push_back({ &bulbMesh, makeBulbMtx(bp, glm::vec3(0.054f, 0.042f, 0.054f) * ls),
                             lights.beaconLight ? glm::vec3(0.95f, 0.14f, 0.10f) : glm::vec3(0.25f, 0.08f, 0.08f),
                             glm::vec3(0.8f), bEmis, 140.0f, false, 5 });
    }

    // 6e. Parking / stand inspection lights
    if (lights.parkingLights) {
        const glm::vec3 parkEmis = glm::vec3(1.0f, 0.86f, 0.60f) * (1.00f * hdrBoost);
        for (int i = 0; i < layout.parkCount && i < 4; ++i) {
            outDraws.push_back({ &bulbMesh, makeBulbMtx(layout.parkPos[static_cast<size_t>(i)], glm::vec3(0.034f * ls)),
                                 glm::vec3(1.0f, 0.90f, 0.65f), glm::vec3(0.7f), parkEmis, 100.0f, false, 5 });
        }
    }

    // 6f. Spinning turbofan fans inside the engine inlets
    for (int fi = 0; fi < layout.fanCount && fi < 2; ++fi) {
        glm::mat4 fm = glm::translate(glm::mat4(1.0f), layout.fanPos[static_cast<size_t>(fi)]);
        fm = glm::rotate(fm, fanAngleRad[static_cast<size_t>(fi)], glm::vec3(0.0f, 0.0f, 1.0f));
        outDraws.push_back({ &fanMesh, fm, glm::vec3(0.30f, 0.33f, 0.38f), glm::vec3(0.90f), glm::vec3(0.0f), 124.0f, false, 1 });
    }

    // 6g. Spinning tractor propeller: satin painted blades with yellow tip markings and
    // a polished aluminium spinner.
    if (layout.propCount > 0 && propMesh.vao != 0) {
        glm::mat4 pm = glm::translate(glm::mat4(1.0f), layout.propPos);
        pm = glm::rotate(pm, fanAngleRad[0], glm::vec3(0.0f, 0.0f, 1.0f));
        outDraws.push_back({ &propMesh, pm, glm::vec3(0.105f, 0.110f, 0.120f), glm::vec3(0.55f), glm::vec3(0.0f), 96.0f, true, 12 });
        if (propTipMesh.vao != 0) {
            outDraws.push_back({ &propTipMesh, pm, glm::vec3(0.820f, 0.670f, 0.100f), glm::vec3(0.62f), glm::vec3(0.0f), 110.0f, true, 17 });
        }
        if (propSpinnerMesh.vao != 0) {
            // Glossy white spinner paint (kind 21 clearcoat) matches the livery.
            outDraws.push_back({ &propSpinnerMesh, pm, glm::vec3(0.935f, 0.940f, 0.945f), glm::vec3(0.70f, 0.72f, 0.76f), glm::vec3(0.0f), 118.0f, true, 21 });
        }
    }
}

} // namespace

void Aircraft::renderAttachedParts(const Shader& shader,
                                   const glm::mat4& modelBase,
                                   float simTimeSec,
                                   float nightFactor) const {
    if (m_flapMesh.vao == 0) return;

    std::vector<AttachDrawSpec> draws;
    buildAttachDrawList(m_flapMesh, m_aileronMesh, m_elevatorMesh, m_rudderMesh,
                        m_gearStrutMesh, m_gearTireMesh, m_gearWheelRimMesh, m_gearDoorMesh,
                        m_flapTrackMesh, m_lightBulbMesh, m_lightBezelMesh, m_fanMesh, m_propMesh,
                        m_propSpinnerMesh, m_propTipMesh,
                        m_flapOutMesh, m_slatMesh, m_spoilerMesh, m_spoilerOutMesh, m_spec.parts,
                        m_flapAngleDeg, m_aileronDeflectionDeg, m_elevatorDeflectionDeg,
                        m_rudderDeflectionDeg, m_spoilerAngleDeg, m_gearDeployProgress, m_extLights,
                        simTimeSec, nightFactor, m_fanAngleRad, draws);

    // Light GA wheel fairings: fixed to the gear legs; the nose fairing steers with
    // the nose wheel (same clamp as the wheel base in buildAttachDrawList).
    if (m_spec.parts.singleWheelGear) {
        const AircraftPartLayout& lay = m_spec.parts;
        for (int gi = 0; gi < 3; ++gi) {
            const AircraftGearLegDef& leg = lay.gear[gi];
            const AircraftAttachMesh& fm = (gi == 0) ? m_gearFairingNoseMesh : m_gearFairingMainMesh;
            if (fm.vao == 0) continue;
            const glm::mat4 legM = glm::translate(glm::mat4(1.0f), leg.anchor);
            const float legSide = (leg.anchor.x >= 0.0f) ? 1.0f : -1.0f;
            glm::mat4 wb = glm::translate(legM, glm::vec3(legSide * leg.lateralOffset, -leg.strutLen, 0.0f));
            if (gi == 0) {
                const float steerDeg = glm::clamp(-m_rudderDeflectionDeg * 1.2f, -30.0f, 30.0f);
                wb = glm::rotate(wb, glm::radians(steerDeg), glm::vec3(0.0f, 1.0f, 0.0f));
            }
            draws.push_back({ &fm, wb, glm::vec3(0.935f, 0.940f, 0.945f), glm::vec3(0.70f, 0.72f, 0.76f),
                              glm::vec3(0.0f), 118.0f, true, 21 });
        }
    }

    shader.setBool("uHasTexture", false);

    for (const AttachDrawSpec& d : draws) {
        const glm::mat4 partModel = modelBase * d.localMtx;
        shader.setMat4("uModel", partModel);
        shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(partModel))));

        glm::vec3 diffuse = d.diffuse;
        if (m_damageScorch > 0.01f && d.castShadow) {
            const glm::vec3 charTint = m_crashedVisual ? glm::vec3(0.14f, 0.12f, 0.11f) : glm::vec3(0.28f, 0.25f, 0.22f);
            diffuse = glm::mix(diffuse, charTint, m_damageScorch * 0.65f);
        }
        shader.setVec3("uMatDiffuse", diffuse);
        shader.setVec3("uMatSpecular", d.specular * (d.castShadow ? (1.0f - m_damageScorch * 0.65f) : 1.0f));
        shader.setVec3("uMatEmissive", m_crashedVisual ? glm::vec3(0.0f) : d.emissive);
        shader.setFloat("uMatShininess", d.shininess);
        shader.setInt("uAcMatKind", d.matKind);
        drawAttachMesh(*d.mesh);
    }

    glBindVertexArray(0);
}

// Piston propeller rotational blur (C172 only). Four smear slices trail behind each
// blade and a faint full disc closes the pattern near maximum RPM. It is drawn after
// the opaque scene (terrain, city, sky) because the slices are alpha blended with
// depth writes off; drawing it earlier lets the later sky/terrain pass erase it.
// Nothing is drawn at low RPM: engine off, starter cranking, idle and taxi power show
// clear individual blades.
void Aircraft::renderPropBlur(const Shader& shader, const glm::dvec3& cameraWorldPos) const {
    if (m_spec.parts.propCount <= 0 || m_propBlurMesh.vao == 0) return;
    const TwinEngineUnit& pe = m_engines[0];
    float propDrive = 0.0f;
    if (pe.state == EngineLifecycleState::Running) propDrive = 0.06f + 0.94f * pe.spool01;
    else if (pe.state == EngineLifecycleState::Starting) propDrive = 0.05f + 0.12f * (pe.spool01 / 0.24f);
    else if (m_speed > 5.0f) propDrive = std::min(0.14f, 0.0022f * m_speed);
    const float smear = glm::smoothstep(0.42f, 0.80f, propDrive);
    const float disc = glm::smoothstep(0.86f, 1.00f, propDrive);
    if (smear <= 0.02f && disc <= 0.02f) return;

    shader.use();
    const glm::mat4 modelBase = getModelMatrix(cameraWorldPos);
    const glm::mat4 bm = modelBase * glm::translate(glm::mat4(1.0f), m_spec.parts.propPos);
    shader.setVec3("uMatDiffuse", glm::vec3(0.0f));
    shader.setVec3("uMatSpecular", glm::vec3(0.0f));
    shader.setFloat("uMatShininess", 8.0f);
    shader.setInt("uAcMatKind", 20); // translucent prop blur slices / disc (visible from every angle)
    shader.setVec3("uMatEmissive", glm::vec3(0.30f, 0.31f, 0.34f));
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    if (m_propSmearMesh.vao != 0 && smear > 0.02f) {
        static const float kSliceAlpha[4] = { 0.34f, 0.20f, 0.11f, 0.055f };
        const float sliceStep = glm::radians(13.0f);
        for (int k = 0; k < 4; ++k) {
            const glm::mat4 sm = bm * glm::rotate(glm::mat4(1.0f), m_fanAngleRad[0] - sliceStep * static_cast<float>(k), glm::vec3(0.0f, 0.0f, 1.0f));
            shader.setMat4("uModel", sm);
            shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(sm))));
            shader.setFloat("uAcBeamAlpha", kSliceAlpha[k] * smear);
            drawAttachMesh(m_propSmearMesh);
        }
    }
    if (disc > 0.02f) {
        shader.setMat4("uModel", bm);
        shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(bm))));
        shader.setFloat("uAcBeamAlpha", 0.36f * disc);
        drawAttachMesh(m_propBlurMesh);
    }
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    shader.setMat4("uModel", modelBase);
    shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(modelBase))));
    shader.setFloat("uAcBeamAlpha", 0.0f);
    shader.setInt("uAcMatKind", 0);
    glBindVertexArray(0);
}

void Aircraft::renderVolumetricBeams(const Shader& shader,
                                     const glm::mat4& modelBase,
                                     float nightFactor,
                                     float weatherWetness) const {
    if (m_beamConeMesh.vao == 0 || m_crashedVisual) return;
    const float darkBoost = std::max({ nightFactor, weatherWetness * 0.85f, m_cachedDarkMix });
    if (darkBoost <= 0.12f) return;

    const bool hasLand = m_extLights.landingLights;
    const bool hasTaxi = isTaxiBeamActive();
    if (!hasLand && !hasTaxi) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    shader.setBool("uHasTexture", false);
    shader.setInt("uAcMatKind", 0);
    shader.setVec3("uMatDiffuse", glm::vec3(0.0f));
    shader.setVec3("uMatSpecular", glm::vec3(0.0f));
    shader.setFloat("uMatShininess", 8.0f);

    if (hasLand) {
        const float landAlpha = glm::mix(0.018f, 0.088f, darkBoost);
        shader.setFloat("uAcBeamAlpha", landAlpha);
        shader.setVec3("uMatEmissive", glm::vec3(0.95f, 0.98f, 1.00f));
        const float bs = std::clamp(m_spec.lengthM / 13.5f, 0.55f, 2.4f);
        for (const glm::vec3& lp : { m_spec.parts.landingPosL, m_spec.parts.landingPosR }) {
            glm::mat4 bm = glm::translate(modelBase, lp + glm::vec3(0.0f, 0.0f, -0.02f));
            bm = glm::rotate(bm, glm::radians(-5.5f), glm::vec3(1.0f, 0.0f, 0.0f));
            bm = glm::scale(bm, glm::vec3(4.2f, 3.6f, 26.0f) * bs);
            shader.setMat4("uModel", bm);
            shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(bm))));
            drawAttachMesh(m_beamConeMesh);
        }
    }
    if (hasTaxi) {
        const float taxiAlpha = glm::mix(0.015f, 0.072f, darkBoost);
        shader.setFloat("uAcBeamAlpha", taxiAlpha);
        shader.setVec3("uMatEmissive", glm::vec3(1.00f, 0.90f, 0.72f));
        const float bs = std::clamp(m_spec.lengthM / 13.5f, 0.55f, 2.4f);
        glm::mat4 bm = glm::translate(modelBase, m_spec.parts.taxiPos + glm::vec3(0.0f, 0.0f, -0.02f));
        bm = glm::rotate(bm, glm::radians(-8.2f), glm::vec3(1.0f, 0.0f, 0.0f));
        bm = glm::scale(bm, glm::vec3(3.2f, 2.5f, 14.5f) * bs);
        shader.setMat4("uModel", bm);
        shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(bm))));
        drawAttachMesh(m_beamConeMesh);
    }

    shader.setFloat("uAcBeamAlpha", 0.0f);
    glBindVertexArray(0);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void Aircraft::renderAttachedPartsShadow(const Shader& shadowShader, const glm::mat4& modelBase) const {
    if (m_flapMesh.vao == 0) return;

    std::vector<AttachDrawSpec> draws;
    buildAttachDrawList(m_flapMesh, m_aileronMesh, m_elevatorMesh, m_rudderMesh,
                        m_gearStrutMesh, m_gearTireMesh, m_gearWheelRimMesh, m_gearDoorMesh,
                        m_flapTrackMesh, m_lightBulbMesh, m_lightBezelMesh, m_fanMesh, m_propMesh,
                        m_propSpinnerMesh, m_propTipMesh,
                        m_flapOutMesh, m_slatMesh, m_spoilerMesh, m_spoilerOutMesh, m_spec.parts,
                        m_flapAngleDeg, m_aileronDeflectionDeg, m_elevatorDeflectionDeg,
                        m_rudderDeflectionDeg, m_spoilerAngleDeg, m_gearDeployProgress, m_extLights,
                        0.0f, 0.0f, m_fanAngleRad, draws);

    for (const AttachDrawSpec& d : draws) {
        if (!d.castShadow) continue;
        shadowShader.setMat4("uModel", modelBase * d.localMtx);
        drawAttachMesh(*d.mesh);
    }
    glBindVertexArray(0);
}

void Aircraft::render(const Shader& shader,
                      const glm::dvec3& cameraWorldPos,
                      bool cockpitView,
                      float simTimeSec,
                      float nightFactor) const {
    if (m_vao == 0) return;

    shader.use();
    shader.setFloat("uNightFactor", nightFactor);
    shader.setFloat("uAcBeamAlpha", 0.0f);
    shader.setFloat("uAcUnderBounce", m_spec.engineKind == EngineKind::PistonProp ? 1.0f : 0.0f);

    const glm::mat4 model = getModelMatrix(cameraWorldPos);
    shader.setMat4("uModel", model);
    shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(model))));

    // Scale jet exhaust glow dynamically with engine turbine spool power & airspeed
    const float speedRatio = std::abs(m_speed) / m_maxSpeed;
    const float throttleRatio = glm::clamp(std::max(m_enginePower, speedRatio * 0.55f), 0.10f, 1.0f);

    glBindVertexArray(cockpitView ? m_cockpitVao : m_vao);
    for (const auto& sec : m_sections) {
        const uint32_t drawCount = cockpitView ? sec.cockpitIndexCount : sec.indexCount;
        const uint32_t drawStart = cockpitView ? sec.cockpitStartIndex : sec.startIndex;
        if (drawCount == 0) {
            continue;
        }
        glm::vec3 diffuse = sec.material.diffuse;
        if (m_damageScorch > 0.01f) {
            const glm::vec3 charTint = m_crashedVisual ? glm::vec3(0.14f, 0.12f, 0.11f) : glm::vec3(0.28f, 0.25f, 0.22f);
            diffuse = glm::mix(diffuse, charTint, m_damageScorch * 0.65f);
        }
        shader.setVec3("uMatDiffuse", diffuse);
        shader.setVec3("uMatSpecular", sec.material.specular * (1.0f - m_damageScorch * 0.65f));
        shader.setFloat("uMatShininess", sec.material.shininess);

        int matKind = 6; // Airframe fuselage/wing/tail painted clearcoat
        const std::string& matName = sec.material.name;
        if (matName == "DarkMetal") {
            matKind = 1;
        } else if (matName == "CanopyGlass") {
            matKind = 2;
        } else if (matName == "EngineGlow") {
            matKind = 3;
        } else if (matName == "NavLightRed" || matName == "NavLightGreen" || matName == "NavLightWhite") {
            matKind = 5;
        } else if (matName == "CabinGlass") {
            matKind = 19; // Cessna 172 tinted cabin and windshield glazing
        } else if (matName == "GasketRubber") {
            matKind = 18; // matte rubber seals, window gaskets, dark intake and cavity surfaces
        } else if (matName == "ExhaustMetal") {
            matKind = 16; // dark heat-stained exhaust steel
        } else if (matName == "WindowGlass") {
            matKind = 10;
        } else if (matName == "ExhaustGlow") {
            matKind = 11;
        } else if (matName == "Radome") {
            matKind = 8; // matte composite radome / intake duct
        } else if (matName == "SkinMetal" || matName == "SkinTitanium") {
            matKind = 1; // polished metal inlet lips and titanium exhaust nozzles
        } else if (matName == "CockpitFrame") {
            matKind = 9; // painted exterior cockpit window frame
        } else if (matName.rfind("Skin", 0) == 0) {
            matKind = 9; // new airframes: clean painted skin (no legacy 6-pack engraving)
        }
        shader.setInt("uAcMatKind", matKind);

        glm::vec3 emissive = sec.material.emissive;
        if (sec.material.name == "EngineGlow" || sec.material.name == "ExhaustGlow") {
            const float activeGlow = isAnyEngineRunningOrStarting() ? 1.0f : 0.04f;
            emissive *= (0.35f + 1.40f * throttleRatio) * (m_crashedVisual ? 0.0f : (m_engineGlowScale * activeGlow));
        }
        shader.setVec3("uMatEmissive", emissive);

        shader.setBool("uHasTexture", sec.material.hasTexture);
        if (sec.material.hasTexture) {
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, sec.material.diffuseTex);
            shader.setInt("uDiffuseTex", 0);
        }

        glDrawElements(
            GL_TRIANGLES,
            static_cast<GLsizei>(drawCount),
            GL_UNSIGNED_INT,
            reinterpret_cast<void*>(static_cast<uintptr_t>(drawStart) * sizeof(uint32_t))
        );
    }
    glBindVertexArray(0);

    // Keep moving wing ailerons/flaps & exterior lights visible when looking out cockpit windows
    renderAttachedParts(shader, model, simTimeSec, nightFactor);

    // Volumetric atmospheric light shafts in exterior camera under night / rain / fog
    if (!cockpitView) {
        renderVolumetricBeams(shader, model, nightFactor, m_cachedDarkMix);
    }

    // Leave shader state clean for subsequent Cockpit::render pass
    shader.setInt("uAcMatKind", 0);
    shader.setFloat("uAcBeamAlpha", 0.0f);
}

void Aircraft::renderShadow(const Shader& shadowShader, const glm::dvec3& cameraWorldPos) const {
    if (m_vao == 0) return;
    const glm::mat4 model = getModelMatrix(cameraWorldPos);
    shadowShader.setMat4("uModel", model);
    glBindVertexArray(m_vao);
    for (const auto& sec : m_sections) {
        glDrawElements(
            GL_TRIANGLES,
            static_cast<GLsizei>(sec.indexCount),
            GL_UNSIGNED_INT,
            reinterpret_cast<void*>(static_cast<uintptr_t>(sec.startIndex) * sizeof(uint32_t))
        );
    }
    glBindVertexArray(0);
    renderAttachedPartsShadow(shadowShader, model);
}

float Aircraft::getHeadingDegrees() const {
    const glm::vec3 fwd = getForward();
    float heading = glm::degrees(std::atan2(fwd.x, -fwd.z));
    if (heading < 0.0f) heading += 360.0f;
    return heading;
}

float Aircraft::getPitchDegrees() const {
    const glm::vec3 fwd = getForward();
    return glm::degrees(std::asin(glm::clamp(fwd.y, -1.0f, 1.0f)));
}

float Aircraft::getRollDegrees() const {
    const glm::vec3 fwd = getForward();
    const glm::vec3 rightVec = getRight();
    const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);

    // Project onto the horizontal frame perpendicular to forward so roll stays accurate at steep pitch
    glm::vec3 horizonRight = glm::cross(fwd, worldUp);
    const float lenSq = glm::dot(horizonRight, horizonRight);
    if (lenSq < 1e-6f) {
        return 0.0f;
    }
    horizonRight /= std::sqrt(lenSq);
    const glm::vec3 horizonUp = glm::cross(horizonRight, fwd);

    const float cosRoll = glm::dot(rightVec, horizonRight);
    const float sinRoll = -glm::dot(rightVec, horizonUp);
    return glm::degrees(std::atan2(sinRoll, cosRoll));
}

glm::dvec3 Aircraft::getCockpitWorldPosition() const {
    // Positioned at the seated pilot's eye looking forward over the cockpit panel & nose cone
    return m_position + glm::dvec3(m_orientation * m_spec.cockpitEyeLocal);
}
