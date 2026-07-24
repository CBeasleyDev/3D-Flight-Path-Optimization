#pragma once
#include <cmath>
#include <string>
#include "Vec3.h"
#include "WayPoint.h"


struct Edge {
    int fromId;
    int toId;
    double distance;
    double fuelCost;
    double timeCost;
    bool forbidden;

    Edge()
: fromId(0), toId(0), distance(0), fuelCost(0), timeCost(0), forbidden(false)  {}

Edge(int fromId, int toId, Vec3 fromPosition, Vec3 toPosition, double fuelCost, double timeCost, bool forbidden) :
fromId(fromId), toId(toId), fuelCost(fuelCost), timeCost(timeCost), forbidden(forbidden), distance((fromPosition - toPosition).length()) {}


};



/*
WayPoint()
        : id(0), name(""), latitude(0), longitude(0), altitude(0),
          position(latLonAltToVec3(0, 0, 0)) {}

    WayPoint(int id, std::string name, double latitude, double longitude, double altitude)
        : id(id), name(name), latitude(latitude), longitude(longitude), altitude(altitude),
          position(latLonAltToVec3(latitude, longitude, altitude)) {}
};
*/