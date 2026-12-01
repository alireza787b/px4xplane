#include "CameraPresets.h"

#include <cassert>
#include <cmath>
#include <limits>

namespace {

void expectNear(double actual, double expected)
{
    assert(std::fabs(actual - expected) < 1e-4);
}

void expectPosition(const CameraPresets::Point& actual, const CameraPresets::Point& expected)
{
    expectNear(actual.x, expected.x);
    expectNear(actual.y, expected.y);
    expectNear(actual.z, expected.z);
}

} // namespace

int main()
{
    using namespace CameraPresets;
    const Point launch{100.0, 20.0, -50.0};
    const Point next{120.0, 30.0, -80.0};

    const auto rearNorth = rearChase(launch, 0.0f, 10.0f);
    expectPosition(rearNorth.position, {100.0, 25.6, -30.0});
    expectNear(rearNorth.heading, 0.0);
    expectNear(rearNorth.pitch, -std::atan(0.28) / RadiansPerDegree);
    const auto rearEast = rearChase(next, 90.0f, 10.0f);
    expectPosition(rearEast.position, {100.0, 35.6, -80.0});
    expectNear(rearEast.heading, 90.0);

    const auto top = topChase(next, -10.0f, 10.0f);
    expectPosition(top.position, {120.0, 53.0, -80.0});
    expectNear(top.pitch, -90.0);
    expectNear(top.heading, 350.0);

    auto operatorEye = operatorPosition(launch, 0.0f, 10.0f);
    expectPosition(operatorEye, {111.0, 20.0, -44.5});
    operatorEye.y = 21.7;
    const auto operatorAtLaunch = lookAt(operatorEye, launch, 0.0f);
    const auto operatorInFlight = lookAt(operatorEye, next, 0.0f);
    expectPosition(operatorAtLaunch.position, operatorInFlight.position);
    assert(operatorAtLaunch.pitch < 0.0f && operatorInFlight.pitch > 0.0f);
    assert(operatorAtLaunch.heading > 270.0f && operatorInFlight.heading < 90.0f);

    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    assert(!isFinite({invalid, 0.0, 0.0}));
    expectNear(chaseDistance(invalid), 22.0);
    expectNear(chaseDistance(0.1f), 4.0);
    expectNear(chaseDistance(1000.0f), 100.0);
}
