#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <glm/glm.hpp>

// Turns the A* route (a list of waypoints) into a smooth, flyable trajectory:
// takeoff roll down the runway, liftoff, a curved climb through the route's
// waypoints, a 3-degree-ish final approach, touchdown, and rollout.
//
// All positions are in a local frame in meters: x = east, y = north, z = altitude.

struct TrajectorySample {
    glm::dvec3 local;
    double s = 0;        // distance flown along the trajectory so far (m)
    double speed = 0;    // m/s
    double heading = 0;  // radians clockwise from north
    double bank = 0;     // radians, positive = right wing down
};

struct TrajectoryInput {
    glm::dvec2 departure;             // runway center of the departure airport
    glm::dvec2 departureDir;          // unit vector the runway points along
    std::vector<glm::dvec3> enroute;  // waypoints between the two airports
    glm::dvec2 arrival;               // runway center of the arrival airport
    glm::dvec2 arrivalDir;            // unit vector the arrival runway points along
};

class FlightTrajectory {
public:
    static constexpr double kRotateSpeed = 78.0;    // m/s (~150 knots) at liftoff/touchdown
    static constexpr double kCruiseSpeed = 230.0;   // m/s (~830 km/h)
    static constexpr double kCruiseAltitude = 10000.0;
    static constexpr double kRunwayLength = 3000.0;

    std::vector<TrajectorySample> samples;
    double liftoffS = 0, approachS = 0, touchdownS = 0, totalS = 0;

    struct State {
        glm::dvec3 local;
        double speed, heading, bank;
        double climbGradient;  // altitude change per meter flown
        size_t index;          // sample at or just before this point
    };

    void build(const TrajectoryInput& in) {
        const glm::dvec2 dd = in.departureDir, ad = in.arrivalDir;
        auto at = [](glm::dvec2 p, double alt) { return glm::dvec3(p.x, p.y, alt); };

        const glm::dvec3 runwayStart = at(in.departure - dd * 1400.0, 0);
        const glm::dvec3 liftoff = at(in.departure + dd * 900.0, 0);
        const glm::dvec3 initialClimb = at(in.departure + dd * 8900.0, 450);
        const glm::dvec3 finalApproach = at(in.arrival - ad * 12000.0, 650);
        const glm::dvec3 touchdown = at(in.arrival - ad * 1000.0, 0);
        const glm::dvec3 rolloutEnd = at(in.arrival + ad * 1300.0, 0);

        std::vector<glm::dvec3> pts;
        appendLine(pts, runwayStart, liftoff, 50.0);
        size_t liftoffIdx = pts.size() - 1;

        std::vector<glm::dvec3> ctrl = {runwayStart, liftoff, initialClimb};
        ctrl.insert(ctrl.end(), in.enroute.begin(), in.enroute.end());
        ctrl.push_back(finalApproach);
        ctrl.push_back(touchdown);
        ctrl.push_back(rolloutEnd);

        size_t approachIdx = 0;
        for (size_t i = 1; i + 2 < ctrl.size(); i++) {
            if (i == ctrl.size() - 3) approachIdx = pts.size() - 1;
            appendSpline(pts, ctrl[i - 1], ctrl[i], ctrl[i + 1], ctrl[i + 2], 250.0);
        }
        size_t touchdownIdx = pts.size() - 1;
        appendLine(pts, touchdown, rolloutEnd, 50.0);

        // Cumulative distance.
        samples.assign(pts.size(), TrajectorySample{});
        for (size_t i = 0; i < pts.size(); i++) {
            samples[i].local = pts[i];
            if (i > 0) samples[i].s = samples[i - 1].s + glm::length(pts[i] - pts[i - 1]);
        }
        liftoffS = samples[liftoffIdx].s;
        approachS = samples[approachIdx].s;
        touchdownS = samples[touchdownIdx].s;
        totalS = samples.back().s;

        // Speed profile: constant acceleration on the takeoff roll, speed that
        // grows with altitude in the air, and braking to a stop after touchdown.
        const double accel = kRotateSpeed * kRotateSpeed / (2.0 * liftoffS);
        const double rollout = totalS - touchdownS;
        for (size_t i = 0; i < samples.size(); i++) {
            TrajectorySample& smp = samples[i];
            if (i <= liftoffIdx) {
                smp.speed = std::max(4.0, std::sqrt(2.0 * accel * smp.s));
            } else if (i >= touchdownIdx) {
                double remaining = std::max(0.0, totalS - smp.s);
                smp.speed = std::max(3.0, kRotateSpeed * std::sqrt(remaining / rollout));
            } else {
                double frac = std::clamp(smp.local.z / kCruiseAltitude, 0.0, 1.0);
                smp.speed = kRotateSpeed + (kCruiseSpeed - kRotateSpeed) * std::sqrt(frac);
            }
        }

        // Heading from the horizontal direction of travel.
        const size_t n = samples.size();
        for (size_t i = 0; i < n; i++) {
            const glm::dvec3& a = samples[i > 0 ? i - 1 : 0].local;
            const glm::dvec3& b = samples[std::min(n - 1, i + 1)].local;
            samples[i].heading = std::atan2(b.x - a.x, b.y - a.y);
        }

        // Bank angle for a coordinated turn: tan(bank) = v^2 * curvature / g.
        std::vector<double> bank(n, 0.0);
        const size_t k = 6;
        for (size_t i = 0; i < n; i++) {
            if (i <= liftoffIdx || i >= touchdownIdx) continue;
            size_t i0 = i > k ? i - k : 0, i1 = std::min(n - 1, i + k);
            double ds = samples[i1].s - samples[i0].s;
            if (ds <= 0) continue;
            double curvature = wrapAngle(samples[i1].heading - samples[i0].heading) / ds;
            double v = samples[i].speed;
            bank[i] = std::clamp(std::atan(v * v * curvature / 9.81), -0.55, 0.55);
        }
        for (int pass = 0; pass < 3; pass++) bank = smooth(bank, 10);
        for (size_t i = 0; i < n; i++)
            samples[i].bank = (i <= liftoffIdx || i >= touchdownIdx) ? 0.0 : bank[i];
    }

    State at(double s) const {
        s = std::clamp(s, 0.0, totalS);
        auto it = std::upper_bound(samples.begin(), samples.end(), s,
                                   [](double v, const TrajectorySample& smp) { return v < smp.s; });
        size_t i = it == samples.begin() ? 0 : static_cast<size_t>(it - samples.begin()) - 1;
        size_t j = std::min(samples.size() - 1, i + 1);
        const TrajectorySample& a = samples[i];
        const TrajectorySample& b = samples[j];
        double t = (b.s > a.s) ? (s - a.s) / (b.s - a.s) : 0.0;

        State st;
        st.local = glm::mix(a.local, b.local, t);
        st.speed = a.speed + (b.speed - a.speed) * t;
        st.heading = a.heading + wrapAngle(b.heading - a.heading) * t;
        st.bank = a.bank + (b.bank - a.bank) * t;
        st.index = i;

        size_t g0 = i > 3 ? i - 3 : 0, g1 = std::min(samples.size() - 1, i + 3);
        double ds = samples[g1].s - samples[g0].s;
        st.climbGradient = ds > 0 ? (samples[g1].local.z - samples[g0].local.z) / ds : 0.0;
        return st;
    }

    static double wrapAngle(double a) {
        while (a > M_PI) a -= 2 * M_PI;
        while (a < -M_PI) a += 2 * M_PI;
        return a;
    }

private:
    static void push(std::vector<glm::dvec3>& pts, const glm::dvec3& p) {
        if (pts.empty() || glm::length(p - pts.back()) > 1e-6) pts.push_back(p);
    }

    static void appendLine(std::vector<glm::dvec3>& pts, glm::dvec3 a, glm::dvec3 b, double step) {
        int count = std::max(1, static_cast<int>(std::ceil(glm::length(b - a) / step)));
        for (int i = 0; i <= count; i++) push(pts, glm::mix(a, b, double(i) / count));
    }

    // Centripetal Catmull-Rom between p1 and p2: passes through every control
    // point without the loops/overshoot of the uniform version.
    static glm::dvec3 catmullRom(glm::dvec3 p0, glm::dvec3 p1, glm::dvec3 p2, glm::dvec3 p3, double u) {
        auto knot = [](double t, glm::dvec3 a, glm::dvec3 b) {
            return t + std::sqrt(std::max(glm::length(b - a), 1e-6));
        };
        double t0 = 0, t1 = knot(t0, p0, p1), t2 = knot(t1, p1, p2), t3 = knot(t2, p2, p3);
        double t = t1 + (t2 - t1) * u;
        glm::dvec3 a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1;
        glm::dvec3 a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2;
        glm::dvec3 a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3;
        glm::dvec3 b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2;
        glm::dvec3 b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3;
        return (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2;
    }

    static void appendSpline(std::vector<glm::dvec3>& pts, glm::dvec3 p0, glm::dvec3 p1,
                             glm::dvec3 p2, glm::dvec3 p3, double step) {
        int count = std::max(8, static_cast<int>(std::ceil(glm::length(p2 - p1) / step)));
        for (int i = 0; i <= count; i++) {
            glm::dvec3 p = catmullRom(p0, p1, p2, p3, double(i) / count);
            p.z = std::max(0.0, p.z);  // never dip below the ground
            push(pts, p);
        }
    }

    static std::vector<double> smooth(const std::vector<double>& v, size_t radius) {
        std::vector<double> out(v.size(), 0.0);
        for (size_t i = 0; i < v.size(); i++) {
            size_t lo = i > radius ? i - radius : 0, hi = std::min(v.size() - 1, i + radius);
            double sum = 0;
            for (size_t j = lo; j <= hi; j++) sum += v[j];
            out[i] = sum / double(hi - lo + 1);
        }
        return out;
    }
};
