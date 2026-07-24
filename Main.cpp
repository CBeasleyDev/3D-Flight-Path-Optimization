#include "Vec3.h"
#include "WayPoint.h"
#include "Edge.h"
#include "Graph.h"
#include <iostream>
#include "aStar.h"

// Simple fuel/time cost helpers
double estimateFuelCost(double distance, double altitude) {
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

double estimateTimeCost(double distance) {
    const double averageSpeed = 222.0; // meters per second, ~800 km/h cruise
    return distance / averageSpeed;
}


int main() {
    Vec3 a(1, 2, 3);
    Vec3 b(4, 5, 6);

    // Test Vector Addition
    Vec3 sum = a + b;
    std::cout << "The sum of this vector is: x = " << sum.x << ", y = " << sum.y << ", z = " << sum.z << std::endl;

    // Test Vector Subtraction
    Vec3 diff = a - b;
    std::cout << "The difference of this vector is: x = " << diff.x << ", y = " << diff.y << ", z = " << diff.z << std::endl;

    // Test Scalar Multiplication
    Vec3 product = a * 2.0;
    std::cout << "The product of this vector is: x = " << product.x << ", y = " << product.y << ", z = " << product.z << std::endl;
    /*
    There is no universally agreed upon way to multiplying two 3D vector values
    That is why we have dot product & cross
    Also in our Vec3.h we defined our parameter variable as a scalar
    C++ can't multiply 2 vectors it can only accept 1 so
    instead of doing Vec3 product = a * b; we sub b out for a regular #
    */

    // Test Division
    Vec3 quot = a / 2;
    std::cout << "The quotient of this vector is: x = " << quot.x << ", y = " << quot.y << ", z = " << quot.z << std::endl;

    // Find Length
    std::cout << "The length of vector a is " << a.length() << ", and the length of vector b is " << b.length() << std::endl;

    // Find Length^2
    std::cout << "The length squared of vector a is " << a.lengthsquared() << ", and of vector b is " << b.lengthsquared() << std::endl;

    // Normalise
    Vec3 normA = a.normalise();
    Vec3 normB = b.normalise();
    std::cout << "The normalised values for Vector A are: x = " << normA.x << ", y = " << normA.y << ", z = " << normA.z << std::endl;
    std::cout << "The normalised values for Vector B are: x = " << normB.x << ", y = " << normB.y << ", z = " << normB.z << std::endl;

    // Dot Product
    double dotResult = a.dot(b);
    std::cout << "The dot product of a and b is " << dotResult << std::endl;

    // Cross Product
    Vec3 crossResult = a.cross(b);
    std::cout << "The cross product of a and b is: x = " << crossResult.x << ", y = " << crossResult.y << ", z = " << crossResult.z << std::endl;

    // Equality
    bool isEqual = (a == b);
    std::cout << "Is a equal to b? " << isEqual << std::endl;

    Vec3 c(1, 2, 3);
    bool isEqualToC = (a == c);
    std::cout << "Is a equal to c? " << isEqualToC << std::endl;

    // Test Waypoint - Equator case
    WayPoint equator(1, "Equator Point", 0.0, 0.0, 0.0);
    std::cout << "Equator waypoint: id = " << equator.id
               << ", name = " << equator.name
               << ", lat = " << equator.latitude
               << ", lon = " << equator.longitude
               << ", alt = " << equator.altitude << std::endl;
    std::cout << "Equator position: x = " << equator.position.x
               << ", y = " << equator.position.y
               << ", z = " << equator.position.z << std::endl;

    // Test Waypoint - North Pole case
    WayPoint northPole(2, "North Pole", 90.0, 0.0, 0.0);
    std::cout << "North Pole waypoint: id = " << northPole.id
               << ", name = " << northPole.name
               << ", lat = " << northPole.latitude
               << ", lon = " << northPole.longitude
               << ", alt = " << northPole.altitude << std::endl;
    std::cout << "North Pole position: x = " << northPole.position.x
               << ", y = " << northPole.position.y
               << ", z = " << northPole.position.z << std::endl;

    // Test Edge - connecting equator and north pole
    double dist = (northPole.position - equator.position).length();
    double fuel = estimateFuelCost(dist, 8000);
    double fuelDiscounted = estimateFuelCost(dist, 9500);
    double time = estimateTimeCost(dist);

    Edge testEdge(equator.id, northPole.id, equator.position, northPole.position, fuel, time, false);

    std::cout << "Edge from " << testEdge.fromId << " to " << testEdge.toId << std::endl;
    std::cout << "Distance: " << testEdge.distance << " meters" << std::endl;
    std::cout << "Fuel cost: " << testEdge.fuelCost << std::endl;
    std::cout << "Time cost: " << testEdge.timeCost << " seconds" << std::endl;
    std::cout << "Forbidden: " << testEdge.forbidden << std::endl;

    Graph graph;
    graph.addWayPoint(equator);
    graph.addWayPoint(northPole);
    graph.addEdge(testEdge);

    // Test getEdgesFrom
    std::vector<Edge> edgesFromEquator = graph.getEdgesFrom(equator.id);
    std::cout << "Edges from Equator (id = " << equator.id << "):" << std::endl;
    for (Edge e : edgesFromEquator) {
        std::cout << "  -> to id " << e.toId << ", distance " << e.distance << std::endl;
    }

    // Test getWayPointId
    WayPoint found = graph.getWayPointId(equator.id);
    std::cout << "Looked up waypoint id " << equator.id << ": name = " << found.name << std::endl;

    // 1. Create the four waypoints
    WayPoint wpA(1, "A", 0.0, 0.0, 0);
    WayPoint wpB(2, "B", 1.0, 0.0, 0);
    WayPoint wpC(3, "C", 0.3, 0.3, 0);
    WayPoint wpD(4, "D", 0.0, 1.0, 0);

    // 2. Create the four edges connecting them
    Edge edgeAC(wpA.id, wpC.id, wpA.position, wpC.position, 10.0, 1.0, true);  // forbidden shortcut
    Edge edgeAB(wpA.id, wpB.id, wpA.position, wpB.position, 10.0, 1.0, false);
    Edge edgeBD(wpB.id, wpD.id, wpB.position, wpD.position, 10.0, 1.0, false);
    Edge edgeCD(wpC.id, wpD.id, wpC.position, wpD.position, 10.0, 1.0, false);

    // 3. Build the graph and add everything into it
    Graph testGraph;
    testGraph.addWayPoint(wpA);
    testGraph.addWayPoint(wpB);
    testGraph.addWayPoint(wpC);
    testGraph.addWayPoint(wpD);
    testGraph.addEdge(edgeAC);
    testGraph.addEdge(edgeAB);
    testGraph.addEdge(edgeBD);
    testGraph.addEdge(edgeCD);

    // 4. Run A* from A to D
    std::vector<int> path = findPath(testGraph, wpA.id, wpD.id);

    // 5. Print the result
    std::cout << "Path found: ";
    for (int id : path) {
        std::cout << id << " ";
    }
    std::cout << std::endl;

    std::cout << "Fuel at 8000m: " << fuel << std::endl;
    std::cout << "Fuel at 9500m: " << fuelDiscounted << std::endl;

    return 0;
}