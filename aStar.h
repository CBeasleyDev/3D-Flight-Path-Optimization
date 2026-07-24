#pragma once
#include <vector>
#include "Edge.h"
#include "WayPoint.h"
#include "Vec3.h"
#include "Graph.h"

double heuristic(WayPoint a, WayPoint b) {
    return (a.position - b.position).length();
}

struct aStarNode {
    int wayPointId;
    int parentId;
    double g;
    double h;
    double f;

    aStarNode() : wayPointId(0), parentId(0), g(0), h(0), f(0) {}

    aStarNode(int wayPointId, int parentId, double g, double h)
        : wayPointId(wayPointId), parentId(parentId), g(g), h(h) {
        f = g + h;
    }
};

std::vector<int> findPath(Graph graph, int startId, int goalId) {
    std::vector<aStarNode> openList;
    std::vector<aStarNode> closedList;

    WayPoint startWaypoint = graph.getWayPointId(startId);
    WayPoint goalWaypoint = graph.getWayPointId(goalId);

    aStarNode startNode(startId, -1, 0.0, heuristic(startWaypoint, goalWaypoint));
    openList.push_back(startNode);

    while (!openList.empty()) {

        int bestIndex = 0;
        for (int i = 1; i < openList.size(); i++) {
            if (openList[i].f < openList[bestIndex].f) {
                bestIndex = i;
            }
        }

        aStarNode current = openList[bestIndex];
        openList.erase(openList.begin() + bestIndex);
        closedList.push_back(current);

        if (current.wayPointId == goalId) {
            std::vector<int> path;
            aStarNode node = current;
            path.push_back(node.wayPointId);

            while (node.parentId != -1) {
                for (aStarNode n : closedList) {
                    if (n.wayPointId == node.parentId) {
                        node = n;
                        break;
                    }
                }
                path.push_back(node.wayPointId);
            }

            std::vector<int> reversedPath;
            for (int i = path.size() - 1; i >= 0; i--) {
                reversedPath.push_back(path[i]);
            }
            return reversedPath;
        }

        std::vector<Edge> neighbors = graph.getEdgesFrom(current.wayPointId);
        for (Edge edge : neighbors) {
            if (edge.forbidden) continue;

            double candidateG = current.g + edge.distance;
            WayPoint neighborWaypoint = graph.getWayPointId(edge.toId);
            double neighborH = heuristic(neighborWaypoint, goalWaypoint);

            bool skip = false;
            for (aStarNode n : closedList) {
                if (n.wayPointId == edge.toId && n.g <= candidateG) {
                    skip = true;
                }
            }

            if (!skip) {
                openList.push_back(aStarNode(edge.toId, current.wayPointId, candidateG, neighborH));
            }
        }
    }

    return {};
}
