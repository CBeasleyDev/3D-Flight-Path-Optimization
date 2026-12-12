#pragma once

// Simple fuel/time cost helpers, shared by the console tests (Main.cpp)
// and the OpenGL visualizer.
inline double estimateFuelCost(double distance, double altitude) {
    const double fuelBurnRate = 0.0003; // liters per meter, made-up placeholder
    double baseCost = distance * fuelBurnRate;

    // At higher altitudes, the air is thinner, which means less aerodynamic drag
    // on the aircraft. Less drag means the engine doesn't have to work as hard
    // to maintain speed, so less fuel is burned per mile. That's why we apply
    // a fuel discount above the altitude threshold.
    if (altitude > 9000) {
        baseCost = baseCost * 0.9;
    }
    return baseCost;
}

inline double estimateTimeCost(double distance) {
    const double averageSpeed = 222.0; // meters per second, ~800 km/h cruise
    return distance / averageSpeed;
}
