#pragma once
#include <glad/glad.h>
#include <glm/glm.hpp>
#include <cmath>
#include <cstddef>
#include <vector>

// One vertex: position, normal, color. Every mesh in the visualizer uses this layout.
struct Vertex {
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec3 color;
};

// A vertex buffer uploaded to the GPU, drawn with one primitive mode.
struct Mesh {
    GLuint vao = 0, vbo = 0;
    GLsizei count = 0;
    GLenum mode = GL_TRIANGLES;

    void upload(const std::vector<Vertex>& vertices, GLenum drawMode) {
        mode = drawMode;
        count = static_cast<GLsizei>(vertices.size());
        if (!vao) {
            glGenVertexArrays(1, &vao);
            glGenBuffers(1, &vbo);
        }
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(Vertex), vertices.data(), GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, position));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, normal));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, color));
        glBindVertexArray(0);
    }

    void draw() const { draw(0, count); }

    void draw(GLint first, GLsizei n) const {
        if (n <= 0) return;
        glBindVertexArray(vao);
        glDrawArrays(mode, first, n);
    }

    ~Mesh() {
        if (vbo) glDeleteBuffers(1, &vbo);
        if (vao) glDeleteVertexArrays(1, &vao);
    }
};

// Helpers for building triangle / line geometry on the CPU.
struct MeshBuilder {
    std::vector<Vertex> vertices;

    void triangle(glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 color) {
        glm::vec3 n = glm::cross(b - a, c - a);
        float len = glm::length(n);
        n = len > 1e-12f ? n / len : glm::vec3(0, 1, 0);
        vertices.push_back({a, n, color});
        vertices.push_back({b, n, color});
        vertices.push_back({c, n, color});
    }

    // Quad a-b-c-d (in order around the edge). The normal comes from the
    // diagonals, so degenerate quads (e.g. at a cone tip) still get one.
    void quad(glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec3 color) {
        glm::vec3 n = glm::cross(c - a, d - b);
        float len = glm::length(n);
        n = len > 1e-12f ? n / len : glm::vec3(0, 1, 0);
        vertices.push_back({a, n, color});
        vertices.push_back({b, n, color});
        vertices.push_back({c, n, color});
        vertices.push_back({a, n, color});
        vertices.push_back({c, n, color});
        vertices.push_back({d, n, color});
    }

    void line(glm::vec3 a, glm::vec3 b, glm::vec3 color) {
        vertices.push_back({a, glm::vec3(0, 1, 0), color});
        vertices.push_back({b, glm::vec3(0, 1, 0), color});
    }

    // A flat four-cornered plate (wing, tail fin...) given its top face and a
    // thickness offset that points from the top face to the bottom face.
    void slab(const glm::vec3 top[4], glm::vec3 offset, glm::vec3 color) {
        glm::vec3 bottom[4];
        for (int i = 0; i < 4; i++) bottom[i] = top[i] + offset;
        quad(top[0], top[1], top[2], top[3], color);
        quad(bottom[3], bottom[2], bottom[1], bottom[0], color);
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            quad(top[i], bottom[i], bottom[j], top[j], color);
        }
    }

    void box(glm::vec3 lo, glm::vec3 hi, glm::vec3 color) {
        glm::vec3 top[4] = {
            {lo.x, hi.y, lo.z}, {hi.x, hi.y, lo.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
        slab(top, glm::vec3(0, lo.y - hi.y, 0), color);
    }
};

// Low-poly airliner in model space: +X is forward (nose), +Y is up, +Z is the
// right wing. Wingspan and length are both roughly 1 unit.
inline std::vector<Vertex> buildAirplane() {
    MeshBuilder b;
    const glm::vec3 body(0.95f, 0.95f, 0.97f);
    const glm::vec3 wing(0.72f, 0.75f, 0.80f);
    const glm::vec3 tail(0.15f, 0.35f, 0.78f);
    const glm::vec3 engine(0.38f, 0.40f, 0.45f);
    const glm::vec3 window(0.10f, 0.12f, 0.18f);

    // Fuselage: rings of points around the X axis, joined by quads.
    struct Station { float x, radius, yOffset; };
    const Station stations[] = {
        {0.56f, 0.000f, 0.000f}, {0.50f, 0.030f, 0.000f}, {0.42f, 0.055f, 0.000f},
        {0.30f, 0.065f, 0.000f}, {-0.28f, 0.065f, 0.005f}, {-0.42f, 0.045f, 0.025f},
        {-0.55f, 0.012f, 0.045f}};
    const int stationCount = sizeof(stations) / sizeof(stations[0]);
    const int sides = 12;
    auto ring = [&](int s, int k) {
        float a = 2.0f * 3.14159265f * k / sides;
        const Station& st = stations[s];
        return glm::vec3(st.x, st.yOffset + st.radius * std::cos(a), st.radius * std::sin(a));
    };
    for (int s = 0; s + 1 < stationCount; s++) {
        for (int k = 0; k < sides; k++) {
            // Dark band just behind the nose for the cockpit windows (upper half only).
            bool cockpit = (s == 1) && (k <= 2 || k >= sides - 2);
            b.quad(ring(s, k), ring(s + 1, k), ring(s + 1, k + 1), ring(s, k + 1), cockpit ? window : body);
        }
    }
    const Station& last = stations[stationCount - 1];
    glm::vec3 tailCenter(last.x, last.yOffset, 0);
    for (int k = 0; k < sides; k++)
        b.triangle(ring(stationCount - 1, k), tailCenter, ring(stationCount - 1, k + 1), body);

    // Main wings (swept back, slight dihedral), mirrored left/right.
    for (float side : {1.0f, -1.0f}) {
        glm::vec3 w[4] = {{0.12f, -0.01f, 0.0f}, {-0.12f, -0.01f, 0.0f},
                          {-0.24f, 0.02f, 0.50f * side}, {-0.14f, 0.02f, 0.50f * side}};
        b.slab(w, glm::vec3(0, -0.018f, 0), wing);

        glm::vec3 h[4] = {{-0.36f, 0.045f, 0.0f}, {-0.48f, 0.045f, 0.0f},
                          {-0.53f, 0.045f, 0.17f * side}, {-0.46f, 0.045f, 0.17f * side}};
        b.slab(h, glm::vec3(0, -0.012f, 0), tail);

        b.box(glm::vec3(-0.02f, -0.085f, 0.17f * side - 0.03f),
              glm::vec3(0.13f, -0.030f, 0.17f * side + 0.03f), engine);
    }

    // Vertical tail fin.
    glm::vec3 fin[4] = {{-0.32f, 0.05f, -0.007f}, {-0.50f, 0.05f, -0.007f},
                        {-0.55f, 0.25f, -0.007f}, {-0.46f, 0.25f, -0.007f}};
    b.slab(fin, glm::vec3(0, 0, 0.014f), tail);

    return b.vertices;
}

// Diamond-shaped marker used for waypoints (unit size).
inline std::vector<Vertex> buildOctahedron() {
    MeshBuilder b;
    const glm::vec3 c(1.0f);
    glm::vec3 px(1, 0, 0), nx(-1, 0, 0), py(0, 1.4f, 0), ny(0, -1.4f, 0), pz(0, 0, 1), nz(0, 0, -1);
    glm::vec3 ring[4] = {px, pz, nx, nz};
    for (int i = 0; i < 4; i++) {
        glm::vec3 a = ring[i], d = ring[(i + 1) % 4];
        b.triangle(a, py, d, c);
        b.triangle(d, ny, a, c);
    }
    return b.vertices;
}
