#pragma once 
#include <vector>
#include "Vec3.h"
#include "WayPoint.h"
#include "Edge.h"


struct Graph {

    std::vector <WayPoint> waypoints;
    std::vector<Edge> edges;

    Graph() {}

    void addWayPoint(WayPoint w) {
        waypoints.push_back(w);
    }
    void addEdge(Edge e) {
        edges.push_back(e);
    }
    std::vector<Edge> getEdgesFrom(int waypointId) {
        std::vector<Edge> results;

        for (Edge e: edges) {
            if (e.fromId == waypointId) {
                results.push_back(e);
            }
        }

        return results;
    }

    WayPoint getWayPointId(int waypointId) {
        for (WayPoint w : waypoints) {
            if(w.id == waypointId) {
                return w;
            }
        }
        return WayPoint();
    }


};