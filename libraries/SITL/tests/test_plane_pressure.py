#!/usr/bin/env python3
"""Exercise the pinned SIM_Plane force and moment code with a controlled atmosphere.

Run with python3 test_plane_pressure.py /path/to/ardupilot. Like the pitot
regression, compile the real functions without starting the flight stack.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile


def source(root):
    plane = root / "libraries/SITL/SIM_Plane"
    header = plane.with_suffix(".h").read_text()
    code = plane.with_suffix(".cpp").read_text()
    coefficients = header[header.index("    struct {"):header.index("    float thrust_scale;")]
    functions = code[code.index("float Plane::liftCoeff"):code.index("void Plane::calculate_forces")]
    return r"""
#include <initializer_list>
#include <cmath>
#include <cstdio>
using namespace std;
struct Vector3f {
    float x, y, z;
    Vector3f(float x=0, float y=0, float z=0) : x(x), y(y), z(z) {}
    float length() const { return sqrtf(x*x+y*y+z*z); }
};
float constrain_float(float x,float lo,float hi) { return fmaxf(lo,fminf(x,hi)); }
bool is_zero(float x) { return x==0; }
struct Plane {
    Vector3f velocity_air_ef, gyro;
    float beta=0, angle_of_attack=0, airspeed=0, air_density=0;
    bool tailsitter=false, aerobatic=false;
    float liftCoeff(float) const;
    float dragCoeff(float) const;
    Vector3f getForce(float,float,float) const;
    Vector3f getTorque(float,float,float,float,const Vector3f&) const;
""" + coefficients + "};\n" + functions + r"""
bool check(const char *name, double value, double expected) {
    if (isfinite(value) && fabs(value-expected)<=1.e-5*(1+fabs(expected))) return true;
    fprintf(stderr, "%s: measured %.9g, expected %.9g\n",name,value,expected);
    return false;
}
int main() {
    Plane plane{};
    bool ok=true;
    // Same true speed and pitch rate at two densities. Include a vertical component.
    for (float sigma : {1.0f,0.64f}) {
        plane.air_density=1.225f*sigma;
        plane.velocity_air_ef={24,0,18};
        plane.airspeed=30*sqrtf(sigma);
        plane.gyro.y=0.2f;
        const auto &c=plane.coefficient;
        const double qs=0.5*plane.air_density*30*30*c.s;
        const auto f=plane.getForce(0,0,0);
        ok &= check("lift",-f.z,qs*plane.liftCoeff(0));
        // The default force rate derivatives are zero. Exercise pitch damping
        // separately so a regression in the normalization cannot hide behind them.
        plane.coefficient.c_lift_q=2.0f;
        const auto damped=plane.getForce(0,0,0);
        ok &= check("lift rate",-damped.z,qs*(plane.liftCoeff(0)+c.c_lift_q*c.c*0.2/60));
        plane.coefficient.c_lift_q=0;
        // Zero force here isolates aerodynamic pitch moment from the CG offset.
        const auto m=plane.getTorque(0,0,0,0,{});
        ok &= check("pitch moment",m.y,qs*c.c*(c.c_m_0+c.c_m_q*c.c*0.2/60));
    }
    plane.velocity_air_ef={};
    plane.airspeed=0;
    ok &= check("still air force",plane.getForce(0,0,0).length(),0);
    ok &= check("still air moment",plane.getTorque(0,0,0,0,{}).length(),0);
    return ok ? 0 : 1;
}
"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "pressure"
        subprocess.run(["g++", "-std=c++17", "-x", "c++", "-", "-o", binary],
                       input=source(args.root), text=True, check=True)
        raise SystemExit(subprocess.run([binary]).returncode)
