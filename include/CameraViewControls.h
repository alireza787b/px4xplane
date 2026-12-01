#pragma once

#include "CameraPresets.h"

namespace CameraViewControls {

struct Pose {
    CameraPresets::Point position;
    float heading;
    float pitch;
    float roll;
    float zoom;
};

struct Orientation {
    CameraPresets::Point right;
    CameraPresets::Point up;
    CameraPresets::Point forward;
};

inline Orientation cameraOrientation(float heading, float pitch, float roll) {
    const double h = heading * CameraPresets::RadiansPerDegree;
    const double p = pitch * CameraPresets::RadiansPerDegree;
    const double r = roll * CameraPresets::RadiansPerDegree;
    const double ch = std::cos(h), sh = std::sin(h), cp = std::cos(p), sp = std::sin(p);
    const double cr = std::cos(r), sr = std::sin(r);
    return {{ch * cr + sh * sp * sr, -cp * sr, sh * cr - ch * sp * sr},
            {-sh * sp * cr + ch * sr, cp * cr, ch * sp * cr + sh * sr},
            {sh * cp, sp, -ch * cp}};
}

inline Pose mountedPose(const Pose& aircraft, float headingOffset, float pitchOffset, float rollOffset,
                        float forward, float right, float up, float zoom) {
    const auto body = cameraOrientation(aircraft.heading, aircraft.pitch, aircraft.roll);
    const auto mount = cameraOrientation(headingOffset, pitchOffset, rollOffset);
    // Both frames use +X right, +Y up, and -Z forward.
    const auto toWorld = [&body](const CameraPresets::Point& v) -> CameraPresets::Point {
        return {body.right.x * v.x + body.up.x * v.y - body.forward.x * v.z,
                body.right.y * v.x + body.up.y * v.y - body.forward.y * v.z,
                body.right.z * v.x + body.up.z * v.y - body.forward.z * v.z};
    };
    const auto lensForward = toWorld(mount.forward);
    const auto lensRight = toWorld(mount.right);
    const auto lensUp = toWorld(mount.up);
    const auto offset = toWorld({mount.forward.x * forward + mount.right.x * right + mount.up.x * up,
                                 mount.forward.y * forward + mount.right.y * right + mount.up.y * up,
                                 mount.forward.z * forward + mount.right.z * right + mount.up.z * up});
    const double horizontal = std::hypot(lensForward.x, lensForward.z);
    const bool vertical = horizontal < 1e-6;
    const double heading = vertical ? std::atan2(lensRight.z, lensRight.x)
                                    : std::atan2(lensForward.x, -lensForward.z);
    const double pitch = std::atan2(lensForward.y, horizontal);
    const double roll = vertical ? 0.0 : std::atan2(-lensRight.y, lensUp.y);
    return {{aircraft.position.x + offset.x, aircraft.position.y + offset.y, aircraft.position.z + offset.z},
            CameraPresets::normalHeading(heading / CameraPresets::RadiansPerDegree),
            static_cast<float>(pitch / CameraPresets::RadiansPerDegree),
            static_cast<float>(roll / CameraPresets::RadiansPerDegree), zoom};
}

struct Motion {
    double forward = 0.0;
    double right = 0.0;
    double up = 0.0;
    double yaw = 0.0;
    double pitch = 0.0;
    double zoomStops = 0.0;
};

struct CommandLatch {
    bool consumed = false;
    bool held = false;

    void begin(bool cameraActive) {
        consumed = held = cameraActive;
    }

    void clearMotion() {
        // After a view change, still swallow End for a Begin we consumed.
        held = false;
    }

    bool end() {
        const bool wasConsumed = consumed;
        consumed = held = false;
        return wasConsumed;
    }
};

inline bool isFinite(const Pose& pose) {
    return CameraPresets::isFinite(pose.position) && std::isfinite(pose.heading)
        && std::isfinite(pose.pitch) && std::isfinite(pose.roll)
        && std::isfinite(pose.zoom) && pose.zoom > 0.0f;
}

inline void move(Pose& pose, const Motion& motion) {
    if (motion.yaw != 0.0) {
        pose.heading = CameraPresets::normalHeading(pose.heading + motion.yaw);
    }
    if (motion.pitch != 0.0) {
        pose.pitch = static_cast<float>(std::clamp(pose.pitch + motion.pitch, -90.0, 90.0));
    }
    const double pitch = pose.pitch * CameraPresets::RadiansPerDegree;
    pose.position = CameraPresets::offsetFrom(pose.position, pose.heading,
        motion.forward * std::cos(pitch), motion.right, motion.up + motion.forward * std::sin(pitch));
    if (motion.zoomStops != 0.0) {
        pose.zoom = static_cast<float>(std::clamp(pose.zoom * std::exp2(motion.zoomStops), 0.25, 16.0));
    }
}

} // namespace CameraViewControls
