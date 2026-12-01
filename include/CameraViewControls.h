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
