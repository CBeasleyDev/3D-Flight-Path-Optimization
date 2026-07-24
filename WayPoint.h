#pragma once 
#include <cmath>
#include <string>
#include "Vec3.h"

// Converts geographic coordinates (latitude, longitude, altitude) into 
// Cartesian XYZ, since straight-line math (distance, direction) only 
// gives correct real-world results in XYZ, not in raw lat/lon/alt.
Vec3 latLonAltToVec3(double latitude, double longitude, double altitude){
    const double radius_earth = 6371000.0; // units in meters
    // Degree to Rad conversions
    double latitude_r = (latitude * 3.14159/180.0);
    double longitude_r = (longitude * 3.14159/180.0);
    //Spherical to cartesian formula 
    double x = (radius_earth + altitude) * cos(latitude_r) * cos(longitude_r);
    double y = (radius_earth + altitude) * cos(latitude_r) * sin(longitude_r);
    double z = (radius_earth + altitude) * sin(latitude_r);
    return Vec3(x,y,z);
}

struct WayPoint {
    int id;
    double longitude;
    double latitude;
    double altitude;
    Vec3 position;
    std::string name;

WayPoint()
        : id(0), name(""), latitude(0), longitude(0), altitude(0),
          position(latLonAltToVec3(0, 0, 0)) {}

    WayPoint(int id, std::string name, double latitude, double longitude, double altitude)
        : id(id), name(name), latitude(latitude), longitude(longitude), altitude(altitude),
          position(latLonAltToVec3(latitude, longitude, altitude)) {}
};