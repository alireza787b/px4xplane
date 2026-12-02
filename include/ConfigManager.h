// ConfigManager.h

#ifndef CONFIGMANAGER_H
#define CONFIGMANAGER_H

#include <string>
#include <map>
#include <vector>
#include <bitset>
#include "SimpleIni.h"

/**
 * Enumeration of actuator data types.
 * This enumeration defines the types of data that can be associated with an actuator.
 * - UNKNOWN: Represents an undefined or unrecognized data type.
 * - FLOAT_SINGLE: Represents a single floating-point value.
 * - FLOAT_ARRAY: Represents an array of floating-point values.
 * This is used to specify how the actuator data should be interpreted and processed.
 */
enum ActuatorDataType { UNKNOWN, FLOAT_SINGLE, FLOAT_ARRAY };

/**
 * Structure representing the configuration of a single data reference (dataref).
 * This structure encapsulates all the necessary information for configuring a dataref associated with an actuator.
 * - datarefName: The name of the dataref.
 * - dataType: The type of data (e.g., single float, array of floats).
 * - arrayIndices: Indices in the case of an array data type.
 * - range: The range of values that the actuator can accept.
 *
 * The constructor initializes the structure with the provided values.
 */
struct DatarefConfig {
    std::string datarefName;
    ActuatorDataType dataType;
    std::vector<int> arrayIndices;
    std::pair<float, float> range;

    DatarefConfig(const std::string& name, ActuatorDataType type, const std::vector<int>& indices, const std::pair<float, float>& rng)
        : datarefName(name), dataType(type), arrayIndices(indices), range(rng) {}
}

;

/**
 * Structure representing the configuration of an actuator.
 * This structure holds a collection of DatarefConfig objects, each representing a specific data reference configuration.
 * Actuators in a simulation environment can be associated with multiple data references, each potentially having different
 * data types, indices, and value ranges.
 *
 * - datarefs: A vector of DatarefConfig objects.
 *
 * The addDatarefConfig method allows adding a new DatarefConfig to the actuator configuration.
 * The getDatarefConfigs method provides access to the stored DatarefConfig objects.
 */
struct ActuatorConfig {
    std::vector<DatarefConfig> datarefs;

    void addDatarefConfig(const DatarefConfig& config) {
        datarefs.push_back(config);
    }

    const std::vector<DatarefConfig>& getDatarefConfigs() const {
        return datarefs;
    }
};

struct ConfigValidationSummary {
    bool loaded = false;
    int errors = 0;
    int warnings = 0;
    std::string headline = "Config: not validated";
    std::vector<std::string> messages;
};

struct CameraViewConfig {
    std::string label;
    float forwardOffsetM = 0.0f;
    float rightOffsetM = 0.0f;
    float upOffsetM = 0.0f;
    float pitchOffsetDeg = 0.0f;
    float headingOffsetDeg = 0.0f;
    float rollOffsetDeg = 0.0f;
    float zoom = 1.0f;
    bool bodyMounted = false;
};



class ConfigManager {
public:
    static void loadConfiguration();
    static int getPX4MotorFromXPlane(int xPlaneMotorNumber);
    static int getXPlaneMotorFromPX4(int px4MotorNumber);
    static std::string getConfigName();
    static std::map<int, ActuatorConfig> actuatorConfigs; // Map channel number to ActuatorConfig
    static std::string getSelectedAirframeName(CSimpleIniA& ini);
    static std::string selectedConfig;
    static bool hasPropBrake(int motorIndex);
    static const int MAX_MOTORS = 8;  // Maximum possible motors in X-Plane
    static const int MAX_ACTUATOR_CHANNELS = 16; // HIL_ACTUATOR_CONTROLS channels 0..15
    static const int MAX_CAMERA_VIEWS = 8; // Maximum configurable camera presets
    static void configureMotorBrakes(const CSimpleIniA& ini);
    static void configureCameraViews(const CSimpleIniA& ini);
    static bool operatorViewOnLoad;
    static bool operatorViewOnConnect;
    static bool canUseAutomaticOperatorView();
    static std::vector<std::string> getAirframeLists();
    static std::string getActiveAirframeName();
    static std::string getAirframeDisplayName(const std::string& airframeName);
    static std::string getActiveAirframeDisplayName();
    static void setActiveAirframeName(const std::string& airframeName);
    static std::string getAirframeByIndex(int index);
    static void validateLoadedConfiguration();
    static const ConfigValidationSummary& getValidationSummary();
    static bool hasValidationErrors();


    static bool filter_velocity_enabled;  // Flag for enabling/disabling velocity filtering
    static float velocity_filter_alpha;   // Alpha value for velocity filtering

    static bool filter_accel_enabled;  // Flag for enabling/disabling accelerometer filtering
    static float accel_filter_alpha;   // Alpha value for accelerometer filtering

    // Filtering configuration for barometric pressure data
    static bool filter_barometer_enabled;  // Flag for enabling/disabling barometric pressure filtering
    static float barometer_filter_alpha;   // Alpha value for barometric pressure filtering

    // Deprecated: this flag is no longer used for timestamp generation.
    // Timestamps now use TimestampProvider to avoid float-time quantization.
    // Sensor/actuator scheduling is handled separately by the flight loop.
    // Retained for backward compatibility - may be removed in future version.
    static bool USE_XPLANE_TIME;

    static bool vibration_noise_enabled;
    static bool rotary_vibration_enabled;

    // Accelerometer calibration configuration
    static bool accel_auto_calibrate;    // Enable runtime gravity calibration
    static float accel_offset_x;         // Manual X-axis offset (m/s^2)
    static float accel_offset_y;         // Manual Y-axis offset (m/s^2)
    static float accel_offset_z;         // Manual Z-axis offset (m/s^2)
    static bool ground_stationary_accel_guard_enabled; // Replace stationary ground-contact accel spikes
    static bool ground_stationary_kinematics_guard_enabled; // Publish a coherent zero-motion stationary-ground contract

    static int MEDIAN_FILTER_WINDOW_SIZE;

    // Debug logging configuration
    static bool debug_verbose_logging;
    static bool debug_log_sensor_timing;
    static bool debug_log_sensor_values;
    static bool debug_log_ekf_innovations;  // Log EKF innovation data for diagnostics
    static bool debug_log_accel_pipeline;   // Log accelerometer values at each processing stage
    static bool debug_accel_bypass_calibration;  // Bypass accelerometer calibration (for debugging)
    static bool diagnostic_log_enabled;      // Emit compact bridge diagnostic lines to X-Plane Log.txt
    static float diagnostic_log_interval_s;  // Diagnostic log interval while connected

    // UX configuration
    static bool show_connection_status_hud;  // Show HUD connection status overlay
    static bool fps_warning_enabled;         // Show warning when X-Plane FPS is low
    static int fps_warning_threshold;        // FPS below this triggers warning (default: 50)

    // Prop-brake policy for configured X-Plane motor indices.
    static float prop_brake_apply_threshold;       // Apply only after all configured motors stay below this command
    static float prop_brake_release_threshold;     // Release all brakes as soon as any configured motor rises above this
    static float prop_brake_dwell_s;               // Required continuous low-command dwell before applying
    static float prop_brake_min_airspeed_mps;      // Optional true-airspeed gate for applying
    static std::string prop_brake_mode;            // feather, hard_lock, or prop_separate
    static bool prop_brake_use_failure;            // Experimental: also use X-Plane seizure failure while braked

    // Airspeed/differential-pressure source policy.
    static std::string airspeed_source;            // xplane_indicated, disabled, or body_axis
    static std::string pitot_axis_body;            // +X, -X, +Y, -Y, +Z, or -Z
    static float actuator_smoothing_time_constant_s; // Optional low-pass on normalized actuator commands
    static bool actuator_smoothing_channels_configured; // True when smoothing is limited to explicit channels
    static std::bitset<MAX_ACTUATOR_CHANNELS> actuator_smoothing_channels; // HIL channels eligible for smoothing
    static std::string aircraft_match_tokens;        // Optional comma/semicolon-separated aircraft filename/path match hints
    static std::vector<CameraViewConfig> cameraViews; // Active airframe camera presets

    // MAVLink message rates (Hz)
    static int mavlink_sensor_rate_hz;       // HIL_SENSOR rate (IMU + barometer)
    static int mavlink_gps_rate_hz;          // HIL_GPS rate
    static int mavlink_state_rate_hz;        // HIL_STATE_QUATERNION rate
    static int mavlink_rc_rate_hz;           // HIL_RC_INPUTS rate
    static std::string hil_sensor_flow_control; // actuator_feedback or developer-only async_unsafe
    static int hil_sensor_feedback_timeout_ms;  // Socket/output timeout after feedback starts
    static int hil_sensor_feedback_startup_timeout_ms; // Deadline for initial PX4 output
    static float gps_horizontal_accuracy_m;  // HIL_GPS eph, meters
    static float gps_vertical_accuracy_m;    // HIL_GPS epv, meters

private:
    static std::vector<int> parseMotorIndices(const std::string& indicesStr);

    static std::map<int, int> motorMappingsPX4toXPlane;
    static std::map<int, int> motorMappingsXPlanetoPX4;
    static std::bitset<MAX_MOTORS> motorsWithBrakes; // Bitset to hold the brake configuration
    static std::string configName;
    static std::string getConfigFilePath();
    static void parseConfig(CSimpleIniA& ini) ;
    static ActuatorDataType stringToDataType(const std::string& typeStr);
    static std::vector<int> parseArrayIndices(const std::string& token);
    static std::pair<float, float> parseRange(const std::string& token);
    static void parseChannelValue(const std::string& value, ActuatorConfig& config);
    static void trimWhitespace(std::string& str);
    static bool aircraftMatchesLoadedModel(const std::string& tokens, std::string& loadedAircraftText);
    static ConfigValidationSummary validationSummary;



};

#endif // CONFIGMANAGER_H
