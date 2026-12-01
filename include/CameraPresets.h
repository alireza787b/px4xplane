#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace CameraPresets {

struct Point {
    double x;
    double y;
    double z;
};

struct View {
    Point position;
    float heading;
    float pitch;
};

inline constexpr double RadiansPerDegree = 0.01745329251994329577;

inline bool isFinite(const Point& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

inline float normalHeading(double heading) {
    const double wrapped = std::fmod(heading, 360.0);
    return static_cast<float>(wrapped < 0.0 ? wrapped + 360.0 : wrapped);
}

// X-Plane local axes are east, up and south.
inline Point offsetFrom(const Point& point, float heading, double forward, double right, double up) {
    const double angle = heading * RadiansPerDegree;
    const double sinHeading = std::sin(angle);
    const double cosHeading = std::cos(angle);
    return {point.x + forward * sinHeading + right * cosHeading,
            point.y + up,
            point.z - forward * cosHeading + right * sinHeading};
}

inline View lookAt(const Point& eye, const Point& target, float verticalHeading) {
    const double dx = target.x - eye.x;
    const double dy = target.y - eye.y;
    const double dz = target.z - eye.z;
    const double horizontal = std::hypot(dx, dz);
    const float heading = horizontal > 0.001
        ? normalHeading(std::atan2(dx, -dz) / RadiansPerDegree)
        : normalHeading(verticalHeading);
    return {eye, heading, static_cast<float>(std::atan2(dy, horizontal) / RadiansPerDegree)};
}

inline double chaseDistance(float viewSizeHint) {
    // The ACF view size is a framing hint, not a physical wingspan.
    return std::isfinite(viewSizeHint) && viewSizeHint > 0.0f
        ? std::clamp(2.0 * viewSizeHint, 4.0, 100.0)
        : 22.0;
}

inline Point operatorPosition(const Point& launch, float heading, float viewSizeHint) {
    const double side = std::clamp(0.55 * chaseDistance(viewSizeHint), 5.0, 18.0);
    return offsetFrom(launch, heading, -0.5 * side, side, 0.0);
}

inline View rearChase(const Point& aircraft, float heading, float viewSizeHint) {
    const double distance = chaseDistance(viewSizeHint);
    return lookAt(offsetFrom(aircraft, heading, -distance, 0.0, 0.28 * distance), aircraft, heading);
}

class RearChaseTrack {
public:
    float update(float heading, double eastSpeed, double southSpeed, double seconds) {
        const bool moving = std::isfinite(eastSpeed) && std::isfinite(southSpeed)
            && std::hypot(eastSpeed, southSpeed) >= 3.0;
        const float target = moving
            ? normalHeading(std::atan2(eastSpeed, -southSpeed) / RadiansPerDegree)
            : _heading.value_or(normalHeading(heading));
        if (!_heading) {
            _heading = target;
        } else {
            const double error = std::remainder(static_cast<double>(target) - *_heading, 360.0);
            const double dt = std::clamp(seconds, 0.0, 0.1);
            // Follow course changes without copying yaw jitter or whipping around during reversals.
            const double maxStep = 45.0 * dt;
            _heading = normalHeading(*_heading + std::clamp(error * -std::expm1(-dt / 0.65), -maxStep, maxStep));
        }
        return *_heading;
    }

    void reset() { _heading.reset(); }

private:
    std::optional<float> _heading;
};

inline View topChase(const Point& aircraft, float viewSizeHint) {
    const Point eye{aircraft.x, aircraft.y + 1.15 * chaseDistance(viewSizeHint), aircraft.z};
    // At nadir, use local north for screen-up rather than the aircraft's yaw.
    return {eye, 0.0f, -90.0f};
}

} // namespace CameraPresets
