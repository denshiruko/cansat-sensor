#pragma once
#include <cstdint>

class vector3d_t
{
public:
    vector3d_t();
    vector3d_t(double x, double y, double z);

    double magnitude() const;
    void normalize();
    double dot(const vector3d_t& v) const;

    vector3d_t cross(const vector3d_t& v) const;
    vector3d_t scale(double scalar) const;
    vector3d_t invert() const;

    vector3d_t& operator=(const vector3d_t& v);
    double& operator[](int index);
    double operator[](int index) const;
    double& operator()(int index);
    double operator()(int index) const;
    vector3d_t operator+(const vector3d_t& v) const;
    vector3d_t operator-(const vector3d_t& v) const;
    vector3d_t operator*(double scalar) const;
    vector3d_t operator/(double scalar) const;

    void toDegrees();
    void toRadians();

    double& x();
    double& y();
    double& z();
    double x() const;
    double y() const;
    double z() const;

private:
    static constexpr uint8_t N = 3;
    double p_vec[N];
};
