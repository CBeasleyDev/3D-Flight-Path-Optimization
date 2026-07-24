#pragma once 
#include <cmath>


struct Vec3 {
    double x,y,z;

    // Constructor to show how to create Vector3 in C++
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double x, double y, double z) : x(x) , y(y) , z(z) {}

    Vec3 operator+(const Vec3& other) const {
        return Vec3{x + other.x, y + other.y, z + other.z};
    }

    Vec3 operator-(const Vec3& other) const {
        return Vec3{x-other.x, y - other.y, z - other.z};
    }

    Vec3 operator*(double scalar) const {
        return Vec3{x * scalar, y * scalar, z * scalar};
    }

    Vec3 operator/(double scalar) const {
        return Vec3(x / scalar, y / scalar, z / scalar);
    }

    double length() const {
        return sqrt(x*x + y*y + z*z);
    }

    double lengthsquared() const {
        return(x*x + y*y + z*z);
    }

    Vec3 normalise() const {
        double len = length();

        if(len == 0) {
            return Vec3{0,0,0};
        }

        return Vec3(x / len , y / len , z / len);
    }

    Vec3 cross(const Vec3 other) const {
        return Vec3{
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x

        };
    }

    double dot(const Vec3& other) const{
    return x * other.x + y * other.y + z * other.z;
}

// Equality Comparison with Epsilon tolerance (used since floating points can't store exact data)
bool operator==(const Vec3& other) const {
    const double epsilon = 1e-9;
    return (std::abs(x - other.x) < epsilon) &&
           (std::abs(y - other.y) < epsilon) &&
           (std::abs(z - other.z) < epsilon);
}

};