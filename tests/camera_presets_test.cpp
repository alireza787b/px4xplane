#include "CameraPresets.h"
#include "CameraViewControls.h"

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

    RearChaseTrack chaseTrack;
    expectNear(chaseTrack.update(355.0f, 0.0, 0.0, 0.02), 355.0);
    expectNear(chaseTrack.update(75.0f, 0.2, 0.5, 0.02), 355.0);
    const auto turnNorth = chaseTrack.update(75.0f, 0.0, -20.0, 0.1);
    assert(turnNorth > 355.0f && turnNorth < 360.0f);
    float track = turnNorth;
    for (int i = 0; i < 80; ++i) {
        track = chaseTrack.update(75.0f, 20.0, 0.0, 0.1);
    }
    assert(std::fabs(track - 90.0f) < 0.01f);
    expectNear(chaseTrack.update(290.0f, 0.0, 0.0, 0.1), track);
    chaseTrack.reset();
    expectNear(chaseTrack.update(270.0f, -20.0, 0.0, 0.02), 270.0);

    const auto top = topChase(next, 10.0f);
    const auto topAtLaunch = topChase(launch, 10.0f);
    expectPosition(top.position, {120.0, 53.0, -80.0});
    expectPosition(topAtLaunch.position, {100.0, 43.0, -50.0});
    expectNear(top.pitch, -90.0);
    expectNear(topAtLaunch.pitch, top.pitch);
    expectNear(top.heading, 0.0);
    expectNear(topAtLaunch.heading, top.heading);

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

    using CameraViewControls::Motion;
    using CameraViewControls::Pose;
    using CameraViewControls::mountedPose;
    using CameraViewControls::OrbitView;
    const auto toPose = [](const View& view) {
        return Pose{view.position, view.heading, view.pitch, 0.0f, 1.0f};
    };
    OrbitView rearOrbit;
    expectPosition(rearOrbit.frame(toPose(rearNorth), launch).position, rearNorth.position);
    Motion orbitInput;
    orbitInput.yaw = 90.0;
    orbitInput.zoomStops = 1.0;
    rearOrbit.move(orbitInput);
    const auto rearEdited = rearOrbit.frame(toPose(rearNorth), launch);
    expectPosition(rearEdited.position, {90.0, 22.8, -50.0});
    expectNear(rearEdited.heading, 90.0);
    const auto rearFollow = rearOrbit.frame(toPose(rearEast), next);
    expectPosition(rearFollow.position, {120.0, 32.8, -90.0});
    expectNear(rearFollow.heading, 180.0);

    OrbitView aboveOrbit;
    expectPosition(aboveOrbit.frame(toPose(topAtLaunch), launch).position, topAtLaunch.position);
    expectNear(aboveOrbit.frame(toPose(top), next).heading, 0.0);
    orbitInput.pitch = 30.0;
    aboveOrbit.move(orbitInput);
    const auto aboveFollow = aboveOrbit.frame(toPose(top), next);
    expectPosition(aboveFollow.position, {114.25, 30.0 + 11.5 * std::sqrt(0.75), -80.0});
    expectNear(aboveFollow.heading, 90.0);
    expectNear(aboveFollow.pitch, -60.0);
    const auto aboveMoved = aboveOrbit.frame(toPose(topAtLaunch), launch);
    expectPosition(aboveMoved.position, {94.25, 20.0 + 11.5 * std::sqrt(0.75), -50.0});
    aboveOrbit = {};
    expectPosition(aboveOrbit.frame(toPose(top), next).position, top.position);

    const auto fpvLevel = mountedPose({launch, 32.0f, -90.0f, -15.0f, 1.0f},
                                    0, 90, 0, 0.85f, 0, 0, .9f);
    expectNear(fpvLevel.heading, 17.0);
    expectNear(fpvLevel.pitch, 0.0);
    expectNear(fpvLevel.roll, 0.0);
    const auto fpvBanked = mountedPose({launch, 90.0f, -70.0f, -90.0f, 1.0f},
                                     0, 90, 0, 0.85f, 0, 0, .9f);
    expectPosition(fpvBanked.position, {100.0, 20.0, -50.85});
    expectNear(fpvBanked.pitch, 0.0);
    expectNear(fpvBanked.roll, -20.0);
    const auto fpvHover = mountedPose({launch, 65.0f, 0.0f, 0.0f, 1.0f},
                                    0, 90, 0, 0.85f, 0, 0, .9f);
    expectPosition(fpvHover.position, {100.0, 20.85, -50.0});
    expectNear(fpvHover.pitch, 90.0);
    expectNear(fpvHover.heading, 65.0);

    Pose adjusted{top.position, top.heading, top.pitch, 0.0f, 1.0f};
    Motion turn;
    turn.yaw = 450.0;
    turn.pitch = 90.0;
    CameraViewControls::move(adjusted, turn);
    expectPosition(adjusted.position, top.position);
    expectNear(adjusted.heading, 90.0);
    expectNear(adjusted.pitch, 0.0);
    Motion translate;
    translate.forward = 10.0;
    translate.right = 2.0;
    translate.up = 3.0;
    translate.zoomStops = 1.0;
    CameraViewControls::move(adjusted, translate);
    expectPosition(adjusted.position, {130.0, 56.0, -78.0});
    expectNear(adjusted.zoom, 2.0);
    Motion limits;
    limits.pitch = 500.0;
    limits.zoomStops = 100.0;
    CameraViewControls::move(adjusted, limits);
    expectNear(adjusted.pitch, 90.0);
    expectNear(adjusted.zoom, 16.0);
    limits.pitch = -500.0;
    limits.zoomStops = -100.0;
    limits.forward = 5.0;
    CameraViewControls::move(adjusted, limits);
    expectPosition(adjusted.position, {130.0, 51.0, -78.0});
    expectNear(adjusted.pitch, -90.0);
    expectNear(adjusted.zoom, 0.25);
    adjusted.zoom = invalid;
    assert(!CameraViewControls::isFinite(adjusted));

    CameraViewControls::CommandLatch command;
    command.begin(false);
    assert(!command.consumed && !command.held && !command.end());
    command.begin(true);
    assert(command.consumed && command.held);
    command.clearMotion();
    assert(command.consumed && !command.held);
    assert(command.end());
    assert(!command.consumed && !command.held);
}
