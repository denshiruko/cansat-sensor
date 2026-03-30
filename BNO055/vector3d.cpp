#include "vector3d.h"

#include <cstring>
#include <math.h>

vector3d_t::vector3d_t()
{
    memset(p_vec, 0, sizeof(double) * N);
}

vector3d_t::vector3d_t(const double x, const double y, const double z)
{
    memset(p_vec, 0, sizeof(double) * N);
    p_vec[0] = x;
    p_vec[1] = y;
    p_vec[2] = z;
}

double vector3d_t::magnitude() const
{
    double res = 0;
    for (uint8_t i = 0; i < N; ++i)
    {
        res += p_vec[i] * p_vec[i];
    }
    return sqrt(res);
}

void vector3d_t::normalize()
{
    const double mag = magnitude();
    if (isnan(mag) || mag == 0) return;
    for (uint8_t i = 0; i < N; ++i)
    {
        p_vec[i] /= mag;
    }
}

double vector3d_t::dot(const vector3d_t& v) const
{
    double res = 0;
    for (uint8_t i = 0; i < N; ++i)
    {
        res += p_vec[i] * v.p_vec[i];
    }
    return res;
}

vector3d_t vector3d_t::cross(const vector3d_t& v) const
{
    return vector3d_t(p_vec[1] * v.p_vec[2] - p_vec[2] * v.p_vec[1],
                      p_vec[2] * v.p_vec[0] - p_vec[0] * v.p_vec[2],
                      p_vec[0] * v.p_vec[1] - p_vec[1] * v.p_vec[0]);
}

vector3d_t vector3d_t::scale(const double scalar) const
{
    vector3d_t ret;
    for (uint8_t i = 0; i < N; ++i)
    {
        ret.p_vec[i] = p_vec[i] * scalar;
    }
    return ret;
}

vector3d_t vector3d_t::invert() const
{
    vector3d_t ret;
    for (uint8_t i = 0; i < N; ++i)
    {
        ret.p_vec[i] = -p_vec[i];
    }
    return ret;
}

vector3d_t& vector3d_t::operator=(const vector3d_t& v)
{
    for (uint8_t i = 0; i < N; ++i)
    {
        p_vec[i] = v.p_vec[i];
    }
    return *this;
}

double& vector3d_t::operator[](const int index)
{
    return p_vec[index];
}

double vector3d_t::operator[](const int index) const
{
    return p_vec[index];
}

double& vector3d_t::operator()(const int index)
{
    return p_vec[index];
}

double vector3d_t::operator()(const int index) const
{
    return p_vec[index];
}

vector3d_t vector3d_t::operator+(const vector3d_t& v) const
{
    vector3d_t ret;
    for (uint8_t i = 0; i < N; ++i)
    {
        ret.p_vec[i] = p_vec[i] + v.p_vec[i];
    }
    return ret;
}

vector3d_t vector3d_t::operator-(const vector3d_t& v) const
{
    vector3d_t ret;
    for (uint8_t i = 0; i < N; ++i)
    {
        ret.p_vec[i] = p_vec[i] - v.p_vec[i];
    }
    return ret;
}

vector3d_t vector3d_t::operator*(const double scalar) const { return scale(scalar); }

vector3d_t vector3d_t::operator/(const double scalar) const
{
    vector3d_t ret;
    for (uint8_t i = 0; i < N; ++i)
    {
        ret.p_vec[i] = p_vec[i] / scalar;
    }
    return ret;
}

void vector3d_t::toDegrees()
{
    for (uint8_t i = 0; i < N; ++i)
    {
        p_vec[i] = p_vec[i] * (180.0 / M_PI);
    }
}

void vector3d_t::toRadians()
{
    for (uint8_t i = 0; i < N; ++i)
    {
        p_vec[i] = p_vec[i] * (M_PI / 180.0);
    }
}

double& vector3d_t::x() { return p_vec[0]; }
double& vector3d_t::y() { return p_vec[1]; }
double& vector3d_t::z() { return p_vec[2]; }
double vector3d_t::x() const { return p_vec[0]; }
double vector3d_t::y() const { return p_vec[1]; }
double vector3d_t::z() const { return p_vec[2]; }
