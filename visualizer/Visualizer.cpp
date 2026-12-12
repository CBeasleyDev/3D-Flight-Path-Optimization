// FlightPath 3D visualizer.
//
// Builds a waypoint graph, runs the project's A* (findPath) over it, then
// renders the graph and animates an aircraft taking off, flying the computed
// route, and landing.
//
// Controls:
//   Left-drag   orbit camera        Scroll   zoom
//   C           toggle follow / overview camera
//   Space       pause / resume      R        restart the flight
//   + / -       faster / slower     Esc      quit
//
// Debug: FlightPathViz --capture out.ppm [--at-km 5] [--overview]
//   renders one frame at that point of the flight, saves it, and exits.

#define GLFW_INCLUDE_NONE
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "Vec3.h"
#include "WayPoint.h"
#include "Edge.h"
#include "Graph.h"
#include "aStar.h"
#include "CostModel.h"

#include "Shader.h"
#include "MeshBuilder.h"
#include "FlightTrajectory.h"

// ---------------------------------------------------------------------------
// Scene scale: 1 render unit = 1 km horizontally. Altitude is exaggerated so
// a 10 km cruise altitude is visible next to a route a few hundred km long.
// ---------------------------------------------------------------------------
static const double kVerticalExaggeration = 5.0;

static glm::vec3 toRender(const glm::dvec3& local) {
    return glm::vec3(float(local.x / 1000.0),
                     float(local.z * kVerticalExaggeration / 1000.0),
                     float(-local.y / 1000.0));  // north points into the screen (-Z)
}

// East/North/Up frame tangent to the Earth at a reference waypoint, built from
// the project's own lat/lon -> XYZ conversion.
struct LocalFrame {
    Vec3 origin, east, north, up;

    explicit LocalFrame(const WayPoint& ref) {
        origin = latLonAltToVec3(ref.latitude, ref.longitude, 0);
        up = origin.normalise();
        east = Vec3(0, 0, 1).cross(up).normalise();
        north = up.cross(east);
    }

    // x = east (m), y = north (m), z = altitude above ground (m)
    glm::dvec3 toLocal(const WayPoint& w) const {
        Vec3 d = latLonAltToVec3(w.latitude, w.longitude, 0) - origin;
        return glm::dvec3(d.dot(east), d.dot(north), w.altitude);
    }
};

// ---------------------------------------------------------------------------
// Demo network: Atlanta -> Charlotte with a few en-route fixes. Altitudes are
// above ground level. The direct CLIMB -> DIRECT leg is restricted airspace,
// so A* has to detour around it.
// ---------------------------------------------------------------------------
static Graph buildDemoGraph(std::vector<std::pair<int, int>>& edgeList) {
    Graph g;
    g.addWayPoint(WayPoint(1, "ATL (departure)", 33.6407, -84.4277, 0));
    g.addWayPoint(WayPoint(2, "CLIMB", 33.85, -84.05, 3000));
    g.addWayPoint(WayPoint(3, "HAWK", 34.35, -83.55, 10000));
    g.addWayPoint(WayPoint(4, "DIRECT", 34.05, -83.20, 10000));
    g.addWayPoint(WayPoint(5, "RIVER", 33.75, -82.60, 10000));
    g.addWayPoint(WayPoint(6, "RIDGE", 34.65, -82.55, 10000));
    g.addWayPoint(WayPoint(7, "DESCENT", 34.85, -81.75, 4500));
    g.addWayPoint(WayPoint(8, "CLT (arrival)", 35.2144, -80.9473, 0));

    struct Leg { int from, to; bool forbidden; };
    const Leg legs[] = {
        {1, 2, false}, {2, 3, false}, {2, 4, true}, {2, 5, false}, {3, 4, false},
        {3, 6, false}, {4, 6, false}, {4, 7, false}, {5, 7, false}, {6, 7, false},
        {7, 8, false}};

    for (const Leg& leg : legs) {
        WayPoint a = g.getWayPointId(leg.from), b = g.getWayPointId(leg.to);
        double dist = (b.position - a.position).length();
        double fuel = estimateFuelCost(dist, std::min(a.altitude, b.altitude));
        double time = estimateTimeCost(dist);
        g.addEdge(Edge(a.id, b.id, a.position, b.position, fuel, time, leg.forbidden));
        edgeList.push_back({leg.from, leg.to});
    }
    return g;
}

// ---------------------------------------------------------------------------
// Shaders: flat-shaded, optional per-draw color override, distance fog.
// ---------------------------------------------------------------------------
static const char* kVertexShader = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
uniform mat4 uModel;
uniform mat4 uViewProj;
out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;
void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorld = world.xyz;
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor;
    gl_Position = uViewProj * world;
}
)";

static const char* kFragmentShader = R"(
#version 330 core
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;
uniform bool uLit;
uniform bool uOverride;
uniform vec3 uColor;
uniform float uAlpha;
uniform vec3 uLightDir;
uniform vec3 uCamPos;
uniform vec3 uFogColor;
uniform float uFogDist;
out vec4 FragColor;
void main() {
    vec3 c = uOverride ? uColor : vColor;
    if (uLit) {
        float d = abs(dot(normalize(vNormal), normalize(uLightDir)));
        c *= 0.35 + 0.65 * d;
    }
    float f = clamp(length(vWorld - uCamPos) / uFogDist, 0.0, 1.0);
    c = mix(c, uFogColor, f * f * 0.85);
    FragColor = vec4(c, uAlpha);
}
)";

// ---------------------------------------------------------------------------
// Input / camera state
// ---------------------------------------------------------------------------
struct AppState {
    bool followCam = true;
    float followYaw = 0.35f, followPitch = 0.22f, followDist = 0.22f;
    float overYaw = 0.5f, overPitch = 0.75f, overDist = 400.0f;

    bool paused = false;
    bool restart = false;
    double userSpeed = 1.0;

    bool dragging = false;
    double lastX = 0, lastY = 0;
};

static void onMouseButton(GLFWwindow* w, int button, int action, int) {
    AppState* app = static_cast<AppState*>(glfwGetWindowUserPointer(w));
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        app->dragging = (action == GLFW_PRESS);
        glfwGetCursorPos(w, &app->lastX, &app->lastY);
    }
}

static void onCursor(GLFWwindow* w, double x, double y) {
    AppState* app = static_cast<AppState*>(glfwGetWindowUserPointer(w));
    if (!app->dragging) return;
    float dx = float(x - app->lastX), dy = float(y - app->lastY);
    app->lastX = x;
    app->lastY = y;
    float& yaw = app->followCam ? app->followYaw : app->overYaw;
    float& pitch = app->followCam ? app->followPitch : app->overPitch;
    yaw -= dx * 0.005f;
    pitch = std::clamp(pitch + dy * 0.005f, 0.02f, 1.5f);
}

static void onScroll(GLFWwindow* w, double, double yoff) {
    AppState* app = static_cast<AppState*>(glfwGetWindowUserPointer(w));
    float factor = std::pow(0.9f, float(yoff));
    if (app->followCam) app->followDist = std::clamp(app->followDist * factor, 0.08f, 60.0f);
    else app->overDist = std::clamp(app->overDist * factor, 5.0f, 2000.0f);
}

static void onKey(GLFWwindow* w, int key, int, int action, int) {
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    AppState* app = static_cast<AppState*>(glfwGetWindowUserPointer(w));
    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, 1); break;
        case GLFW_KEY_C: app->followCam = !app->followCam; break;
        case GLFW_KEY_SPACE: app->paused = !app->paused; break;
        case GLFW_KEY_R: app->restart = true; break;
        case GLFW_KEY_EQUAL:
        case GLFW_KEY_KP_ADD: app->userSpeed = std::min(app->userSpeed * 2.0, 16.0); break;
        case GLFW_KEY_MINUS:
        case GLFW_KEY_KP_SUBTRACT: app->userSpeed = std::max(app->userSpeed / 2.0, 0.125); break;
        default: break;
    }
}

static const char* phaseName(const FlightTrajectory& t, double s, const FlightTrajectory::State& st) {
    if (s >= t.totalS - 0.5) return "Arrived";
    if (s < t.liftoffS) return "Takeoff roll";
    if (s > t.touchdownS) return "Landing rollout";
    if (s > t.approachS) return "Final approach";
    if (st.climbGradient > 0.004) return "Climb";
    if (st.climbGradient < -0.004) return "Descent";
    return "Cruise";
}

static void saveFramebuffer(const char* path, int w, int h) {
    std::vector<unsigned char> px(size_t(w) * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << w << " " << h << "\n255\n";
    for (int y = h - 1; y >= 0; y--) out.write(reinterpret_cast<char*>(&px[size_t(y) * w * 3]), w * 3);
}

int main(int argc, char** argv) {
    const char* capturePath = nullptr;
    double captureKm = 0.0;
    bool captureOverview = false;
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "--capture") && i + 1 < argc) capturePath = argv[++i];
        else if (!std::strcmp(argv[i], "--at-km") && i + 1 < argc) captureKm = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--overview")) captureOverview = true;
    }
    // ---- Route planning with the project's A* --------------------------------
    std::vector<std::pair<int, int>> edgeList;
    Graph graph = buildDemoGraph(edgeList);
    const int startId = 1, goalId = 8;
    std::vector<int> route = findPath(graph, startId, goalId);
    if (route.size() < 2) {
        std::cerr << "A* found no route from " << startId << " to " << goalId << std::endl;
        return 1;
    }

    double totalDist = 0, totalFuel = 0, totalTime = 0;
    std::set<std::pair<int, int>> routeLegs;
    for (size_t i = 0; i + 1 < route.size(); i++) {
        routeLegs.insert({route[i], route[i + 1]});
        for (const Edge& e : graph.getEdgesFrom(route[i])) {
            if (e.toId == route[i + 1]) {
                totalDist += e.distance;
                totalFuel += e.fuelCost;
                totalTime += e.timeCost;
            }
        }
    }
    std::cout << "A* route: ";
    for (size_t i = 0; i < route.size(); i++)
        std::cout << (i ? " -> " : "") << graph.getWayPointId(route[i]).name;
    std::printf("\nDistance %.1f km | Fuel %.0f L | Time %.0f min\n",
                totalDist / 1000.0, totalFuel, totalTime / 60.0);
    std::cout << "Red dashed legs are restricted airspace (forbidden edges).\n";

    // ---- Local coordinates & trajectory -------------------------------------
    LocalFrame frame(graph.getWayPointId(startId));
    auto localOf = [&](int id) { return frame.toLocal(graph.getWayPointId(id)); };

    TrajectoryInput input;
    glm::dvec3 dep = localOf(route.front()), depNext = localOf(route[1]);
    glm::dvec3 arr = localOf(route.back()), arrPrev = localOf(route[route.size() - 2]);
    input.departure = glm::dvec2(dep);
    input.departureDir = glm::normalize(glm::dvec2(depNext) - glm::dvec2(dep));
    input.arrival = glm::dvec2(arr);
    input.arrivalDir = glm::normalize(glm::dvec2(arr) - glm::dvec2(arrPrev));
    for (size_t i = 1; i + 1 < route.size(); i++) input.enroute.push_back(localOf(route[i]));

    FlightTrajectory traj;
    traj.build(input);

    // ---- Window & OpenGL ----------------------------------------------------
    if (!glfwInit()) {
        std::cerr << "Failed to initialise GLFW" << std::endl;
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);  // required on macOS
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1280, 800, "FlightPath", nullptr, nullptr);
    if (!window) {
        std::cerr << "Failed to create window" << std::endl;
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cerr << "Failed to load OpenGL functions" << std::endl;
        return 1;
    }

    AppState app;
    glfwSetWindowUserPointer(window, &app);
    glfwSetMouseButtonCallback(window, onMouseButton);
    glfwSetCursorPosCallback(window, onCursor);
    glfwSetScrollCallback(window, onScroll);
    glfwSetKeyCallback(window, onKey);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_MULTISAMPLE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    {  // scope so GPU objects are released before the context is destroyed
    Shader shader(kVertexShader, kFragmentShader);

    // ---- Static geometry ----------------------------------------------------
    glm::vec3 lo(1e9f), hi(-1e9f);
    std::vector<glm::vec3> wpPos;
    for (const WayPoint& w : graph.waypoints) {
        glm::vec3 p = toRender(frame.toLocal(w));
        wpPos.push_back(p);
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
    }
    const float margin = 70.0f;
    lo -= glm::vec3(margin);
    hi += glm::vec3(margin);
    const glm::vec3 sceneCenter((lo.x + hi.x) * 0.5f, 0.0f, (lo.z + hi.z) * 0.5f);
    app.overDist = std::max(hi.x - lo.x, hi.z - lo.z) * 0.9f;

    Mesh ground, grid, runways, runwayMarks, network, marker, path, curtain, airplane;
    {
        MeshBuilder b;
        b.quad({lo.x, 0, lo.z}, {lo.x, 0, hi.z}, {hi.x, 0, hi.z}, {hi.x, 0, lo.z}, {0.36f, 0.52f, 0.32f});
        ground.upload(b.vertices, GL_TRIANGLES);
    }
    {
        MeshBuilder b;
        const glm::vec3 c(0.42f, 0.58f, 0.38f);
        for (float x = std::ceil(lo.x / 10) * 10; x <= hi.x; x += 10) b.line({x, 0, lo.z}, {x, 0, hi.z}, c);
        for (float z = std::ceil(lo.z / 10) * 10; z <= hi.z; z += 10) b.line({lo.x, 0, z}, {hi.x, 0, z}, c);
        grid.upload(b.vertices, GL_LINES);
    }
    {
        MeshBuilder strip, marks;
        auto addRunway = [&](glm::dvec2 center, glm::dvec2 dir) {
            glm::vec3 c = toRender(glm::dvec3(center, 0));
            glm::vec3 f = glm::normalize(glm::vec3(float(dir.x), 0, float(-dir.y)));
            glm::vec3 side = glm::cross(f, glm::vec3(0, 1, 0));
            float halfLen = float(FlightTrajectory::kRunwayLength / 2000.0), halfW = 0.03f;
            strip.quad(c - f * halfLen - side * halfW, c + f * halfLen - side * halfW,
                       c + f * halfLen + side * halfW, c - f * halfLen + side * halfW, {0.22f, 0.22f, 0.24f});
            for (float t = -halfLen + 0.05f; t + 0.05f < halfLen; t += 0.1f) {
                glm::vec3 a = c + f * t, e = c + f * (t + 0.05f);
                glm::vec3 w = side * 0.0015f;
                marks.quad(a - w, e - w, e + w, a + w, {0.95f, 0.95f, 0.95f});
            }
        };
        addRunway(input.departure, input.departureDir);
        addRunway(input.arrival, input.arrivalDir);
        runways.upload(strip.vertices, GL_TRIANGLES);
        runwayMarks.upload(marks.vertices, GL_TRIANGLES);
    }
    {
        MeshBuilder b;
        auto index = [&](int id) {
            for (size_t i = 0; i < graph.waypoints.size(); i++)
                if (graph.waypoints[i].id == id) return i;
            return size_t(0);
        };
        for (const Edge& e : graph.edges) {
            glm::vec3 a = wpPos[index(e.fromId)], c = wpPos[index(e.toId)];
            if (e.forbidden) {
                const int dashes = 40;  // dashed red line = restricted
                for (int i = 0; i < dashes; i += 2)
                    b.line(glm::mix(a, c, float(i) / dashes), glm::mix(a, c, float(i + 1) / dashes),
                           {0.95f, 0.15f, 0.15f});
            } else if (routeLegs.count({e.fromId, e.toId})) {
                b.line(a, c, {0.25f, 1.0f, 0.45f});
            } else {
                b.line(a, c, {0.55f, 0.6f, 0.68f});
            }
        }
        for (const glm::vec3& p : wpPos) b.line(p, {p.x, 0, p.z}, {0.45f, 0.5f, 0.55f});
        network.upload(b.vertices, GL_LINES);
    }
    marker.upload(buildOctahedron(), GL_TRIANGLES);
    airplane.upload(buildAirplane(), GL_TRIANGLES);
    {
        std::vector<Vertex> line;
        MeshBuilder wall;
        const glm::vec3 yellow(1.0f, 0.82f, 0.2f);
        for (size_t i = 0; i < traj.samples.size(); i++) {
            glm::vec3 p = toRender(traj.samples[i].local);
            line.push_back({p, {0, 1, 0}, yellow});
            if (i > 0) {
                glm::vec3 q = toRender(traj.samples[i - 1].local);
                wall.quad(q, p, {p.x, 0, p.z}, {q.x, 0, q.z}, yellow);
            }
        }
        path.upload(line, GL_LINE_STRIP);
        curtain.upload(wall.vertices, GL_TRIANGLES);
    }

    // ---- Main loop ----------------------------------------------------------
    double simS = 0.0;
    bool arrived = false;
    double arrivedAt = 0.0, lastTime = glfwGetTime(), lastTitle = 0.0;
    double camHeading = traj.samples.front().heading;
    if (capturePath) {
        simS = captureKm * 1000.0;
        app.paused = true;
        app.followCam = !captureOverview;
        camHeading = traj.at(simS).heading;
    }
    int frameCount = 0;
    const glm::vec3 sky(0.62f, 0.78f, 0.93f);

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        double now = glfwGetTime();
        double dt = std::min(now - lastTime, 0.1);
        lastTime = now;

        if (app.restart || (arrived && now - arrivedAt > 4.0)) {
            simS = 0.0;
            arrived = false;
            app.restart = false;
            camHeading = traj.samples.front().heading;
        }

        // Advance the aircraft. Time is sped up more at altitude so the whole
        // flight takes a couple of minutes, but the takeoff is near real speed.
        FlightTrajectory::State st = traj.at(simS);
        double warp = (3.0 + 37.0 * std::clamp(st.local.z / 10000.0, 0.0, 1.0)) * app.userSpeed;
        if (!app.paused && !arrived) {
            simS += st.speed * dt * warp;
            if (simS >= traj.totalS) {
                simS = traj.totalS;
                arrived = true;
                arrivedAt = now;
            }
            st = traj.at(simS);
        }
        camHeading += FlightTrajectory::wrapAngle(st.heading - camHeading) * (1.0 - std::exp(-dt * 2.5));

        // Aircraft orientation, from the drawn (exaggerated) path so it lines up.
        glm::vec3 planePos = toRender(st.local);
        glm::vec3 fwd = toRender(traj.at(simS + 40.0).local) - toRender(traj.at(simS - 40.0).local);
        if (glm::length(fwd) < 1e-6f)
            fwd = glm::vec3(float(std::sin(st.heading)), 0, float(-std::cos(st.heading)));
        glm::vec3 f = glm::normalize(fwd);
        glm::vec3 r = glm::normalize(glm::cross(f, glm::vec3(0, 1, 0)));
        glm::vec3 u = glm::cross(r, f);
        float bank = float(st.bank);
        u = u * std::cos(bank) + r * std::sin(bank);
        r = glm::cross(f, u);

        // Camera
        glm::vec3 target;
        float yaw, pitch, dist;
        if (app.followCam) {
            target = planePos;
            yaw = float(-camHeading) + app.followYaw;
            pitch = app.followPitch;
            dist = app.followDist;
        } else {
            target = sceneCenter;
            yaw = app.overYaw;
            pitch = app.overPitch;
            dist = app.overDist;
        }
        glm::vec3 eye = target + dist * glm::vec3(std::cos(pitch) * std::sin(yaw), std::sin(pitch),
                                                  std::cos(pitch) * std::cos(yaw));
        eye.y = std::max(eye.y, 0.004f);

        int fbw, fbh;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        if (fbw == 0 || fbh == 0) {  // minimised
            glfwWaitEvents();
            continue;
        }
        float nearPlane = std::clamp(dist * 0.02f, 0.002f, 5.0f);
        glm::mat4 proj = glm::perspective(glm::radians(50.0f), float(fbw) / float(fbh), nearPlane, 4000.0f);
        glm::mat4 view = glm::lookAt(eye, target, glm::vec3(0, 1, 0));

        // The plane is drawn bigger when the camera is far away so it stays visible.
        float planeScale = std::max(0.04f, glm::length(eye - planePos) * 0.025f);
        glm::mat4 planeModel(1.0f);
        planeModel[0] = glm::vec4(f * planeScale, 0);
        planeModel[1] = glm::vec4(u * planeScale, 0);
        planeModel[2] = glm::vec4(r * planeScale, 0);
        planeModel[3] = glm::vec4(planePos + u * (0.085f * planeScale), 1);

        glViewport(0, 0, fbw, fbh);
        glClearColor(sky.r, sky.g, sky.b, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        shader.use();
        shader.setMat4("uViewProj", proj * view);
        shader.setVec3("uCamPos", eye);
        shader.setVec3("uLightDir", glm::vec3(0.4f, 1.0f, 0.3f));
        shader.setVec3("uFogColor", sky);
        shader.setFloat("uFogDist", std::max(500.0f, dist * 4.0f));
        shader.setFloat("uAlpha", 1.0f);
        shader.setBool("uOverride", false);
        shader.setBool("uLit", false);
        shader.setMat4("uModel", glm::mat4(1.0f));

        // Ground layers, pushed back in depth so they don't z-fight.
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(2.0f, 2.0f);
        ground.draw();
        glPolygonOffset(1.0f, 1.0f);
        runways.draw();
        glDisable(GL_POLYGON_OFFSET_FILL);
        runwayMarks.draw();
        grid.draw();
        network.draw();

        // Flight path: whole route in yellow, the part already flown in white.
        path.draw();
        shader.setBool("uOverride", true);
        shader.setVec3("uColor", glm::vec3(1.0f));
        path.draw(0, GLsizei(st.index + 1));

        // Waypoint markers
        shader.setBool("uLit", true);
        for (size_t i = 0; i < graph.waypoints.size(); i++) {
            int id = graph.waypoints[i].id;
            bool onRoute = std::find(route.begin(), route.end(), id) != route.end();
            glm::vec3 color = (id == startId || id == goalId) ? glm::vec3(0.2f, 0.85f, 1.0f)
                              : onRoute ? glm::vec3(0.25f, 1.0f, 0.45f)
                                        : glm::vec3(0.85f, 0.85f, 0.9f);
            float size = std::clamp(glm::length(eye - wpPos[i]) * 0.012f, 0.03f, 4.0f);
            shader.setVec3("uColor", color);
            shader.setMat4("uModel", glm::scale(glm::translate(glm::mat4(1.0f), wpPos[i]), glm::vec3(size)));
            marker.draw();
        }

        // Aircraft
        shader.setBool("uOverride", false);
        shader.setMat4("uModel", planeModel);
        airplane.draw();

        // Transparent things last.
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        shader.setBool("uLit", false);
        shader.setBool("uOverride", true);

        float shadowAlpha = 0.4f * (1.0f - std::clamp(float(st.local.z) / 3000.0f, 0.0f, 1.0f));
        if (shadowAlpha > 0.01f) {
            glm::mat4 flatten = glm::translate(glm::mat4(1.0f), glm::vec3(0, 0.0005f, 0)) *
                                glm::scale(glm::mat4(1.0f), glm::vec3(1, 0, 1));
            shader.setVec3("uColor", glm::vec3(0.05f));
            shader.setFloat("uAlpha", shadowAlpha);
            shader.setMat4("uModel", flatten * planeModel);
            airplane.draw();
        }

        shader.setVec3("uColor", glm::vec3(1.0f, 0.82f, 0.2f));
        shader.setFloat("uAlpha", 0.16f);
        shader.setMat4("uModel", glm::mat4(1.0f));
        curtain.draw();

        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        // Heads-up info lives in the window title.
        if (now - lastTitle > 0.15) {
            lastTitle = now;
            double hdg = std::fmod(st.heading * 180.0 / M_PI + 360.0, 360.0);
            char title[256];
            std::snprintf(title, sizeof(title),
                          "FlightPath  |  %s%s  |  Alt %5.0f m  |  %4.0f km/h  |  Hdg %03.0f  |  %.1f / %.1f km  |  "
                          "x%.0f time  |  %s cam  [C] cam  [Space] pause  [R] restart  [+/-] speed",
                          phaseName(traj, simS, st), app.paused ? " (paused)" : "", st.local.z,
                          st.speed * 3.6, hdg, simS / 1000.0, traj.totalS / 1000.0, warp,
                          app.followCam ? "Follow" : "Overview");
            glfwSetWindowTitle(window, title);
        }

        if (capturePath && ++frameCount == 3) {
            saveFramebuffer(capturePath, fbw, fbh);
            glfwSetWindowShouldClose(window, 1);
        }
        glfwSwapBuffers(window);
    }
    }  // GPU objects destroyed here

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
