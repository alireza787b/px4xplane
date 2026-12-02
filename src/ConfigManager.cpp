// ConfigManager.cpp

#include "ConfigManager.h"
#include "HILSensorFlowController.h"
#include "XPLMUtilities.h"
#include "XPLMDataAccess.h"
#include "XPLMPlugin.h"
#include "XPLMPlanes.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <regex>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <exception>


// Maps PX4 motor numbers to X-Plane motor numbers. Used in multirotor configurations.
std::map<int, int> ConfigManager::motorMappingsPX4toXPlane;

// Maps X-Plane motor numbers to PX4 motor numbers. Facilitates bidirectional lookup.
std::map<int, int> ConfigManager::motorMappingsXPlanetoPX4;

// Name of the configuration, typically used for display purposes.
std::string ConfigManager::configName;

/**
 * @brief Size of the median filter window.
 *
 * This constant defines the size of the window used for the median filter.
 * The median filter is applied to the sensor data (e.g., accelerometer, velocity)
 * to reduce the impact of outliers or noise spikes. A larger window size provides
 * more smoothing but can introduce lag, while a smaller window reacts more quickly
 * to changes but may be less effective at eliminating noise. The optimal window
 * size should be chosen based on the specific application and expected noise characteristics.
 */
int ConfigManager::MEDIAN_FILTER_WINDOW_SIZE = 4;

/**
 * @brief Flag for enabling/disabling velocity filtering.
 *
 * This flag controls whether the velocity data from the simulation is filtered
 * before being sent to the EKF in the PX4 firmware. When enabled, the velocity data
 * undergoes both median and low-pass filtering to smooth the input and reduce noise.
 * This is particularly important in scenarios where the raw simulation data may
 * experience spikes or small jumps that could negatively affect the EKF's state estimation.
 */
bool ConfigManager::filter_velocity_enabled = false;

/**
 * @brief Alpha value for velocity filtering.
 *
 * This variable controls the strength of the low-pass filter applied to the velocity data.
 * The alpha value should be between 0 and 1, where a higher value retains more of the current
 * data point (less smoothing), and a lower value provides more smoothing (more reliance on
 * previous data points). Tuning this parameter helps balance the responsiveness of the velocity
 * data with the need for noise reduction, depending on the characteristics of the simulation.
 */
float ConfigManager::velocity_filter_alpha = 0.99f;


/**
 * @brief Flag for enabling/disabling accelerometer filtering.
 *
 * This flag controls whether the accelerometer data from the simulation is filtered
 * before being sent to the EKF in the PX4 firmware. Similar to velocity filtering,
 * this helps to smooth the input data and reduce the impact of noise or spikes, ensuring
 * more reliable state estimation in the EKF. When disabled, the raw accelerometer data
 * is used without filtering.
 */
bool ConfigManager::filter_accel_enabled = false;

/**
 * @brief Alpha value for accelerometer filtering.
 *
 * This variable controls the strength of the low-pass filter applied to the accelerometer data.
 * Similar to the velocity filter, the alpha value should be between 0 and 1. A higher alpha value
 * makes the filter more responsive (less smoothing), while a lower alpha value smooths the data more
 * (more reliance on previous data points). This parameter should be tuned based on the noise
 * characteristics of the simulation and the desired filter behavior.
 */
float ConfigManager::accel_filter_alpha = 0.99f;


/**
 * @brief Flag for enabling/disabling barometer filtering.
 *
 * This flag controls whether the barometric pressure data from the simulation is filtered
 * before being sent to the EKF in the PX4 firmware. When enabled, both low-pass and median filtering
 * are applied to the barometric pressure data to smooth the input and reduce noise. This ensures
 * more stable pressure readings and reduces the impact of noisy sensor data on state estimation.
 */
bool ConfigManager::filter_barometer_enabled = false;

/**
 * @brief Alpha value for barometer filtering.
 *
 * This variable controls the strength of the low-pass filter applied to the barometric pressure data.
 * The alpha value should be between 0 and 1, where a higher value retains more of the current data point
 * (less smoothing), and a lower value provides more smoothing (more reliance on previous data points).
 * Tuning this parameter helps balance the responsiveness of the pressure data with the need for noise reduction.
 */
float ConfigManager::barometer_filter_alpha = 0.90f;


// Stores configurations for actuators, indexed by their channel number.
std::map<int, ActuatorConfig> ConfigManager::actuatorConfigs;
ConfigValidationSummary ConfigManager::validationSummary;
std::vector<CameraViewConfig> ConfigManager::cameraViews;
bool ConfigManager::operatorViewOnLoad = false;
bool ConfigManager::operatorViewOnConnect = false;

/**
 * @brief Static member to track motor equipped with prop brakes.
 *
 * This bitset holds the brake status for up to 8 motor, where each bit represents an motor.
 * A set bit indicates that the corresponding motor has a prop brake enabled.
 */
std::bitset<ConfigManager::MAX_MOTORS> ConfigManager::motorsWithBrakes; // Definition of the static member

//TODO: update doc:   
//if use xplane_time, app will be robust in case of pause or chaing menus, since time of xplane controls everything
//if use system_time, it seems better stability when xplane falls behind the plugin loop time (not sure yet)
bool ConfigManager::USE_XPLANE_TIME = true;

bool ConfigManager::vibration_noise_enabled = false;
bool ConfigManager::rotary_vibration_enabled = false;

// Accelerometer calibration defaults
bool ConfigManager::accel_auto_calibrate = false;
float ConfigManager::accel_offset_x = 0.0f;
float ConfigManager::accel_offset_y = 0.0f;
float ConfigManager::accel_offset_z = 0.0f;
bool ConfigManager::ground_stationary_accel_guard_enabled = true;
bool ConfigManager::ground_stationary_kinematics_guard_enabled = true;

// Debug logging flags
bool ConfigManager::debug_verbose_logging = false;
bool ConfigManager::debug_log_sensor_timing = false;
bool ConfigManager::debug_log_sensor_values = false;
bool ConfigManager::debug_log_ekf_innovations = false;
bool ConfigManager::debug_log_accel_pipeline = false;
bool ConfigManager::debug_accel_bypass_calibration = false;
bool ConfigManager::diagnostic_log_enabled = false;
float ConfigManager::diagnostic_log_interval_s = 1.0f;

// UX configuration flags
bool ConfigManager::show_connection_status_hud = true;  // Default: enabled
bool ConfigManager::fps_warning_enabled = true;         // Default: enabled
int ConfigManager::fps_warning_threshold = 50;          // Default: warn below 50 FPS

// Conservative prop-brake defaults. Airframes must opt in with autoPropBrakes.
float ConfigManager::prop_brake_apply_threshold = 0.01f;
float ConfigManager::prop_brake_release_threshold = 0.12f;
float ConfigManager::prop_brake_dwell_s = 2.0f;
float ConfigManager::prop_brake_min_airspeed_mps = 0.0f;
std::string ConfigManager::prop_brake_mode = "feather";
bool ConfigManager::prop_brake_use_failure = false;

std::string ConfigManager::airspeed_source = "xplane_indicated";
std::string ConfigManager::pitot_axis_body = "+X";
float ConfigManager::actuator_smoothing_time_constant_s = 0.0f;
bool ConfigManager::actuator_smoothing_channels_configured = false;
std::bitset<ConfigManager::MAX_ACTUATOR_CHANNELS> ConfigManager::actuator_smoothing_channels;
std::string ConfigManager::aircraft_match_tokens;

// MAVLink message rates (Hz)
int ConfigManager::mavlink_sensor_rate_hz = 200;    // HIL_SENSOR (IMU + baro)
int ConfigManager::mavlink_gps_rate_hz = 20;        // HIL_GPS
int ConfigManager::mavlink_state_rate_hz = 10;      // HIL_STATE_QUATERNION
int ConfigManager::mavlink_rc_rate_hz = 10;         // HIL_RC_INPUTS
std::string ConfigManager::hil_sensor_flow_control = "actuator_feedback";
int ConfigManager::hil_sensor_feedback_timeout_ms = 500;
int ConfigManager::hil_sensor_feedback_startup_timeout_ms = 10000;
float ConfigManager::gps_horizontal_accuracy_m = 1.5f;
float ConfigManager::gps_vertical_accuracy_m = 1.0f;


/**
 * @brief Loads and parses the configuration from the 'config.ini' file.
 *
 * This function initializes the configuration by loading global settings and then
 * determines which specific configuration (e.g., Multirotor or FixedWing) to parse.
 * It delegates the parsing to the respective parse function based on the type of configuration.
 * Additionally, it configures actuator brakes for specific actuators based on the loaded configuration.
 * It also resolves and logs the path to the configuration file.
 *
 * The process involves:
 * 1. Initializing the SimpleIni object and setting it to handle Unicode.
 * 2. Loading the INI file and handling any errors encountered.
 * 3. Retrieving and storing the general configuration settings.
 * 4. Configuring motor brakes based on the specific requirements of the loaded configuration.
 * 5. Parsing additional configuration details specific to the selected airframe or setup.
 */
void ConfigManager::loadConfiguration() {
    actuatorConfigs.clear();
    cameraViews.clear();
    operatorViewOnLoad = false;
    operatorViewOnConnect = false;
    aircraft_match_tokens.clear();
    hil_sensor_flow_control = "actuator_feedback";

    // Initialize the SimpleIni object and set it to handle Unicode
    CSimpleIniA ini;
    ini.SetUnicode();

    std::string configFilePath = getConfigFilePath();
    XPLMDebugString(("px4xplane: Loading config file from: " + configFilePath + "\n").c_str());

    // Load the INI file
    SI_Error rc = ini.LoadFile(configFilePath.c_str());
    if (rc < 0) {
        XPLMDebugString(("px4xplane: Unable to open config file: " + configFilePath + "\n").c_str());
        configName.clear();
        motorsWithBrakes.reset();
        cameraViews.clear();
        aircraft_match_tokens.clear();
        validationSummary = {};
        validationSummary.errors = 1;
        validationSummary.headline = "Config: 1 error(s)";
        validationSummary.messages.push_back("ERROR: unable to open config file: " + configFilePath);
        return;
    }

    // Load general configurations
    // These are global settings not within any specific section
    configName = ini.GetValue("", "config_name", "");

    // Load debug logging configuration
    debug_verbose_logging = ini.GetBoolValue("", "debug_verbose_logging", false);
    debug_log_sensor_timing = ini.GetBoolValue("", "debug_log_sensor_timing", false);
    debug_log_sensor_values = ini.GetBoolValue("", "debug_log_sensor_values", false);
    debug_log_ekf_innovations = ini.GetBoolValue("", "debug_log_ekf_innovations", false);
    debug_log_accel_pipeline = ini.GetBoolValue("", "debug_log_accel_pipeline", false);
    debug_accel_bypass_calibration = ini.GetBoolValue("", "debug_accel_bypass_calibration", false);
    diagnostic_log_enabled = ini.GetBoolValue("", "diagnostic_log_enabled", false);
    diagnostic_log_interval_s = static_cast<float>(ini.GetDoubleValue("", "diagnostic_log_interval_s", 1.0));
    if (diagnostic_log_interval_s < 0.25f || diagnostic_log_interval_s > 60.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid diagnostic_log_interval_s, using default 1.0\n");
        diagnostic_log_interval_s = 1.0f;
    }

    // Load UX configuration
    show_connection_status_hud = ini.GetBoolValue("", "show_connection_status_hud", true);
    fps_warning_enabled = ini.GetBoolValue("", "fps_warning_enabled", true);
    fps_warning_threshold = (int)ini.GetLongValue("", "fps_warning_threshold", 50);

    // Validate FPS threshold (reasonable range: 20-120)
    if (fps_warning_threshold < 20 || fps_warning_threshold > 120) {
        XPLMDebugString("px4xplane: [WARNING] Invalid fps_warning_threshold, using default 50\n");
        fps_warning_threshold = 50;
    }

    // Load accelerometer calibration configuration
    accel_auto_calibrate = ini.GetBoolValue("", "accel_auto_calibrate", false);
    accel_offset_x = static_cast<float>(ini.GetDoubleValue("", "accel_offset_x", 0.0));
    accel_offset_y = static_cast<float>(ini.GetDoubleValue("", "accel_offset_y", 0.0));
    accel_offset_z = static_cast<float>(ini.GetDoubleValue("", "accel_offset_z", 0.0));
    ground_stationary_accel_guard_enabled = ini.GetBoolValue("", "ground_stationary_accel_guard_enabled", true);
    ground_stationary_kinematics_guard_enabled = ini.GetBoolValue("", "ground_stationary_kinematics_guard_enabled", true);

    if (accel_auto_calibrate) {
        XPLMDebugString("px4xplane: Accelerometer auto-calibration ENABLED\n");
    } else {
        char buf[256];
        snprintf(buf, sizeof(buf),
            "px4xplane: Accelerometer manual offset: [%.3f, %.3f, %.3f] m/s^2\n",
            accel_offset_x, accel_offset_y, accel_offset_z);
        XPLMDebugString(buf);
    }
	if (ground_stationary_accel_guard_enabled) {
	    XPLMDebugString("px4xplane: Ground-stationary accelerometer contract enabled\n");
	}
	if (ground_stationary_kinematics_guard_enabled) {
	    XPLMDebugString("px4xplane: Ground-stationary kinematics contract enabled\n");
	}

    // Load MAVLink message rates
    mavlink_sensor_rate_hz = (int)ini.GetLongValue("", "mavlink_sensor_rate_hz", 200);
    mavlink_gps_rate_hz = (int)ini.GetLongValue("", "mavlink_gps_rate_hz", 20);
    mavlink_state_rate_hz = (int)ini.GetLongValue("", "mavlink_state_rate_hz", 10);
    mavlink_rc_rate_hz = (int)ini.GetLongValue("", "mavlink_rc_rate_hz", 10);
    const std::string configuredSensorFlow =
        ini.GetValue("", "hil_sensor_flow_control", "actuator_feedback");
    const auto sensorFlowSelection =
        HILSensorFlowController::resolveConfig(configuredSensorFlow);
    hil_sensor_flow_control = sensorFlowSelection.canonicalName;
    hil_sensor_feedback_timeout_ms =
        (int)ini.GetLongValue("", "hil_sensor_feedback_timeout_ms", 500);
    hil_sensor_feedback_startup_timeout_ms =
        (int)ini.GetLongValue("", "hil_sensor_feedback_startup_timeout_ms", 10000);
    gps_horizontal_accuracy_m = static_cast<float>(ini.GetDoubleValue("", "gps_horizontal_accuracy_m", 1.5));
    gps_vertical_accuracy_m = static_cast<float>(ini.GetDoubleValue("", "gps_vertical_accuracy_m", 1.0));

    // Validate rates (minimum 1 Hz, maximum 500 Hz)
    if (mavlink_sensor_rate_hz < 1 || mavlink_sensor_rate_hz > 500) {
        XPLMDebugString("px4xplane: [WARNING] Invalid sensor rate, using default 200 Hz\n");
        mavlink_sensor_rate_hz = 200;
    }
    if (mavlink_gps_rate_hz < 1 || mavlink_gps_rate_hz > 100) {
        XPLMDebugString("px4xplane: [WARNING] Invalid GPS rate, using default 20 Hz\n");
        mavlink_gps_rate_hz = 20;
    }
    if (mavlink_state_rate_hz < 1 || mavlink_state_rate_hz > 200) {
        XPLMDebugString("px4xplane: [WARNING] Invalid state rate, using default 10 Hz\n");
        mavlink_state_rate_hz = 10;
    }
    if (mavlink_rc_rate_hz < 1 || mavlink_rc_rate_hz > 200) {
        XPLMDebugString("px4xplane: [WARNING] Invalid RC rate, using default 10 Hz\n");
        mavlink_rc_rate_hz = 10;
    }
    if (sensorFlowSelection.resolution ==
        HILSensorFlowController::ConfigResolution::MigratedLegacyAsync) {
        XPLMDebugString(
            "px4xplane: [WARNING] Legacy hil_sensor_flow_control=async was migrated to "
            "actuator_feedback. Use async_unsafe only for controlled timing comparisons.\n");
    } else if (sensorFlowSelection.resolution ==
               HILSensorFlowController::ConfigResolution::InvalidFallback) {
        XPLMDebugString(
            "px4xplane: [WARNING] Invalid HIL sensor flow control, using actuator_feedback\n");
    }
    if (sensorFlowSelection.mode == HILSensorFlowController::Mode::UnsafeAsync) {
        XPLMDebugString(
            "px4xplane: [WARNING] UNSAFE asynchronous HIL sensor mode enabled; primary IMU "
            "intervals are not bounded. Do not use this mode for flight validation.\n");
    }
    if (hil_sensor_feedback_timeout_ms < 100 || hil_sensor_feedback_timeout_ms > 5000) {
        XPLMDebugString("px4xplane: [WARNING] Invalid HIL sensor feedback timeout, using 500 ms\n");
        hil_sensor_feedback_timeout_ms = 500;
    }
    if (hil_sensor_feedback_startup_timeout_ms < 1000 ||
        hil_sensor_feedback_startup_timeout_ms > 60000) {
        XPLMDebugString("px4xplane: [WARNING] Invalid HIL sensor feedback startup timeout, using 10000 ms\n");
        hil_sensor_feedback_startup_timeout_ms = 10000;
    }
    if (!std::isfinite(gps_horizontal_accuracy_m) || gps_horizontal_accuracy_m < 0.1f ||
        gps_horizontal_accuracy_m > 50.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid GPS horizontal accuracy, using default 1.5 m\n");
        gps_horizontal_accuracy_m = 1.5f;
    }
    if (!std::isfinite(gps_vertical_accuracy_m) || gps_vertical_accuracy_m < 0.1f ||
        gps_vertical_accuracy_m > 100.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid GPS vertical accuracy, using default 1.0 m\n");
        gps_vertical_accuracy_m = 1.0f;
    }

    if (debug_verbose_logging) {
        XPLMDebugString("px4xplane: [DEBUG] Verbose logging ENABLED\n");
        if (debug_log_sensor_timing) XPLMDebugString("px4xplane: [DEBUG] Sensor timing logging ENABLED\n");
        if (debug_log_sensor_values) XPLMDebugString("px4xplane: [DEBUG] Sensor values logging ENABLED\n");
        if (debug_log_ekf_innovations) XPLMDebugString("px4xplane: [DEBUG] EKF innovation logging ENABLED\n");
        if (debug_log_accel_pipeline) XPLMDebugString("px4xplane: [DEBUG] Accel pipeline logging ENABLED\n");
        if (debug_accel_bypass_calibration) XPLMDebugString("px4xplane: [DEBUG] Accel calibration BYPASSED\n");
    }
    if (diagnostic_log_enabled) {
        char diagBuf[160];
        snprintf(diagBuf, sizeof(diagBuf), "px4xplane: Diagnostic bridge log enabled (interval %.2fs)\n", diagnostic_log_interval_s);
        XPLMDebugString(diagBuf);
    }

    if (show_connection_status_hud) {
        XPLMDebugString("px4xplane: Connection status HUD enabled\n");
    }
    if (fps_warning_enabled) {
        char fpsBuf[128];
        snprintf(fpsBuf, sizeof(fpsBuf), "px4xplane: FPS warning enabled (threshold: %d FPS)\n", fps_warning_threshold);
        XPLMDebugString(fpsBuf);
    }

    // Log MAVLink rates
    char rateBuf[384];
    snprintf(rateBuf, sizeof(rateBuf),
        "px4xplane: MAVLink rates - SENSOR:%dHz GPS:%dHz STATE:%dHz RC:%dHz "
        "FLOW:%s TIMEOUT:%dms STARTUP_TIMEOUT:%dms GPS_ACC:%.1fm/%.1fm\n",
        mavlink_sensor_rate_hz, mavlink_gps_rate_hz,
        mavlink_state_rate_hz, mavlink_rc_rate_hz,
        hil_sensor_flow_control.c_str(), hil_sensor_feedback_timeout_ms,
        hil_sensor_feedback_startup_timeout_ms,
        gps_horizontal_accuracy_m, gps_vertical_accuracy_m);
    XPLMDebugString(rateBuf);

    // Configure motor brakes based on the loaded configuration
    configureMotorBrakes(ini);

    airspeed_source = ini.GetValue(configName.c_str(), "airspeedSource", "xplane_indicated");
    pitot_axis_body = ini.GetValue(configName.c_str(), "pitotAxisBody", "+X");
    aircraft_match_tokens = ini.GetValue(configName.c_str(), "aircraftMatch", "");
    trimWhitespace(aircraft_match_tokens);
    actuator_smoothing_time_constant_s =
        static_cast<float>(ini.GetDoubleValue(configName.c_str(), "actuatorSmoothingTimeConstantSec", 0.0));
    const std::string actuatorSmoothingChannelsConfig =
        ini.GetValue(configName.c_str(), "actuatorSmoothingChannels", "");
    actuator_smoothing_channels.reset();
    actuator_smoothing_channels_configured = false;

    if (airspeed_source != "xplane_indicated" && airspeed_source != "disabled" && airspeed_source != "body_axis") {
        XPLMDebugString("px4xplane: [WARNING] Invalid airspeedSource, using xplane_indicated\n");
        airspeed_source = "xplane_indicated";
    }
    if (pitot_axis_body != "+X" && pitot_axis_body != "-X" &&
        pitot_axis_body != "+Y" && pitot_axis_body != "-Y" &&
        pitot_axis_body != "+Z" && pitot_axis_body != "-Z") {
        XPLMDebugString("px4xplane: [WARNING] Invalid pitotAxisBody, using +X\n");
        pitot_axis_body = "+X";
    }
    if (!std::isfinite(actuator_smoothing_time_constant_s) ||
        actuator_smoothing_time_constant_s < 0.0f ||
        actuator_smoothing_time_constant_s > 1.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid actuatorSmoothingTimeConstantSec, using 0.0\n");
        actuator_smoothing_time_constant_s = 0.0f;
    }
    if (!actuatorSmoothingChannelsConfig.empty()) {
        std::istringstream stream(actuatorSmoothingChannelsConfig);
        std::string token;
        bool hasValidChannel = false;
        while (std::getline(stream, token, ',')) {
            trimWhitespace(token);
            if (token.empty()) {
                continue;
            }
            try {
                const int channel = std::stoi(token);
                if (channel >= 0 && channel < MAX_ACTUATOR_CHANNELS) {
                    actuator_smoothing_channels.set(static_cast<size_t>(channel));
                    hasValidChannel = true;
                } else {
                    XPLMDebugString(("px4xplane: [WARNING] Actuator smoothing channel out of range: " + token + "\n").c_str());
                }
            } catch (const std::exception&) {
                XPLMDebugString(("px4xplane: [WARNING] Invalid actuator smoothing channel: " + token + "\n").c_str());
            }
        }
        actuator_smoothing_channels_configured = hasValidChannel;
    }

    XPLMDebugString(("px4xplane: Airspeed source=" + airspeed_source +
        " pitotAxisBody=" + pitot_axis_body + "\n").c_str());
    if (actuator_smoothing_time_constant_s > 0.0f) {
        char smoothingBuf[256];
        std::string channelSummary = "all channels";
        if (actuator_smoothing_channels_configured) {
            channelSummary.clear();
            for (size_t channel = 0; channel < actuator_smoothing_channels.size(); ++channel) {
                if (actuator_smoothing_channels.test(channel)) {
                    if (!channelSummary.empty()) {
                        channelSummary += ",";
                    }
                    channelSummary += std::to_string(channel);
                }
            }
        }
        snprintf(smoothingBuf, sizeof(smoothingBuf),
            "px4xplane: Actuator command smoothing enabled (tau %.3fs, channels %s)\n",
            actuator_smoothing_time_constant_s, channelSummary.c_str());
        XPLMDebugString(smoothingBuf);
    }

    configureCameraViews(ini);

    parseConfig(ini);

    validateLoadedConfiguration();

    XPLMDebugString("px4xplane: Config file loaded successfully.\n");
}





/**
 * Resolves and returns the full file path of the 'config.ini' file.
 * This function is used to determine the location of the configuration file
 * relative to the plugin's directory. It is essential for loading the correct
 * configuration file.
 *
 * @return The full file path to the 'config.ini' file.
 */
std::string ConfigManager::getConfigFilePath() {
    char filePath[512];
    XPLMGetPluginInfo(XPLMGetMyID(), nullptr, filePath, nullptr, nullptr);
    std::string path(filePath);
    size_t lastSlash = path.find_last_of("/\\");
    std::string finalPath = path.substr(0, lastSlash + 1) + "config.ini";
    static std::string lastLoggedPath;
    if (finalPath != lastLoggedPath) {
        XPLMDebugString(("px4xplane: Resolved config file path: " + finalPath + "\n").c_str());
        lastLoggedPath = finalPath;
    }
    return finalPath;
}

/**
 * Retrieves the corresponding PX4 motor number for a given X-Plane motor number.
 * This function is used in the mapping between X-Plane and PX4 motor numbers,
 * particularly useful when translating motor commands from one system to another.
 *
 * @param xPlaneMotorNumber The motor number in X-Plane.
 * @return Corresponding PX4 motor number, or -1 if not found.
 */
int ConfigManager::getPX4MotorFromXPlane(int xPlaneMotorNumber) {
    auto it = motorMappingsXPlanetoPX4.find(xPlaneMotorNumber);
    return it != motorMappingsXPlanetoPX4.end() ? it->second : -1;
}

/**
 * Retrieves the corresponding X-Plane motor number for a given PX4 motor number.
 * This function is used in the mapping between PX4 and X-Plane motor numbers,
 * aiding in translating motor commands from PX4 to the X-Plane environment.
 *
 * @param px4MotorNumber The motor number in PX4.
 * @return Corresponding X-Plane motor number, or -1 if not found.
 */
int ConfigManager::getXPlaneMotorFromPX4(int px4MotorNumber) {
    auto it = motorMappingsPX4toXPlane.find(px4MotorNumber);
    return it != motorMappingsPX4toXPlane.end() ? it->second : -1;
}


// Simple getters for configuration properties like name
// These functions provide a clean interface for accessing configuration details.
std::string ConfigManager::getConfigName() {
    return configName;
}

std::string ConfigManager::getAirframeDisplayName(const std::string& airframeName) {
    if (airframeName == "Alia250") {
        return "Alia 250";
    }
    if (airframeName == "ehang184" || airframeName == "Ehang184") {
        return "Ehang 184";
    }
    if (airframeName == "Cessna172") {
        return "Cessna 172";
    }
    if (airframeName == "QuadTailsitter") {
        return "QuadTailsitter";
    }
    return airframeName;
}

std::string ConfigManager::getActiveAirframeDisplayName() {
    std::string activeAirframe = getActiveAirframeName();
    if (activeAirframe.empty()) {
        return "not configured";
    }
    return getAirframeDisplayName(activeAirframe);
}

void ConfigManager::validateLoadedConfiguration() {
    validationSummary = {};
    validationSummary.loaded = !configName.empty();

    auto addMessage = [](bool error, const std::string& message) {
        if (error) {
            ++ConfigManager::validationSummary.errors;
            ConfigManager::validationSummary.messages.push_back("ERROR: " + message);
        }
        else {
            ++ConfigManager::validationSummary.warnings;
            ConfigManager::validationSummary.messages.push_back("WARN: " + message);
        }
    };

    if (configName.empty()) {
        addMessage(true, "config_name is empty");
    }

    if (actuatorConfigs.empty()) {
        addMessage(false, "no actuator channels parsed for active config");
    }

    if (!aircraft_match_tokens.empty()) {
        std::string loadedAircraftText;
        if (!aircraftMatchesLoadedModel(aircraft_match_tokens, loadedAircraftText)) {
            addMessage(false,
                "active config '" + configName + "' may not match loaded X-Plane aircraft '" +
                loadedAircraftText + "'; expected aircraftMatch token(s): " + aircraft_match_tokens);
        }
    }

    for (const auto& [channel, actuatorConfig] : actuatorConfigs) {
        if (channel < 0 || channel > 15) {
            addMessage(true, "channel" + std::to_string(channel) + " is outside supported range 0..15");
        }

        if (actuatorConfig.getDatarefConfigs().empty()) {
            addMessage(true, "channel" + std::to_string(channel) + " has no dataref mappings");
        }

        for (const auto& datarefConfig : actuatorConfig.getDatarefConfigs()) {
            const std::string channelPrefix = "channel" + std::to_string(channel) + ": ";

            if (datarefConfig.datarefName.empty()) {
                addMessage(true, channelPrefix + "empty dataref name");
                continue;
            }

            if (datarefConfig.dataType == UNKNOWN) {
                addMessage(true, channelPrefix + datarefConfig.datarefName + " has unsupported data type");
            }

            if (datarefConfig.dataType == FLOAT_ARRAY && datarefConfig.arrayIndices.empty()) {
                addMessage(true, channelPrefix + datarefConfig.datarefName + " is floatArray without indices");
            }

            for (int index : datarefConfig.arrayIndices) {
                if (index < 0) {
                    addMessage(true, channelPrefix + datarefConfig.datarefName + " has negative array index");
                }
            }

            if (!std::isfinite(datarefConfig.range.first) || !std::isfinite(datarefConfig.range.second)) {
                addMessage(true, channelPrefix + datarefConfig.datarefName + " has non-finite output range");
            }
            else if (datarefConfig.range.first == datarefConfig.range.second) {
                addMessage(true, channelPrefix + datarefConfig.datarefName + " has equal range endpoints");
            }

            if (!XPLMFindDataRef(datarefConfig.datarefName.c_str())) {
                addMessage(true, channelPrefix + datarefConfig.datarefName + " dataref not found in the loaded X-Plane aircraft");
            }
        }
    }

    if (validationSummary.errors > 0) {
        validationSummary.headline = "Config: " + std::to_string(validationSummary.errors) + " error(s)";
        if (validationSummary.warnings > 0) {
            validationSummary.headline += ", " + std::to_string(validationSummary.warnings) + " warning(s)";
        }
    }
    else if (validationSummary.warnings > 0) {
        validationSummary.headline = "Config: " + std::to_string(validationSummary.warnings) + " warning(s)";
    }
    else {
        validationSummary.headline = "Config: OK";
    }

    XPLMDebugString(("px4xplane: " + validationSummary.headline + "\n").c_str());
    for (const auto& message : validationSummary.messages) {
        XPLMDebugString(("px4xplane: [CONFIG_VALIDATION] " + message + "\n").c_str());
    }
}

const ConfigValidationSummary& ConfigManager::getValidationSummary() {
    return validationSummary;
}

bool ConfigManager::hasValidationErrors() {
    return validationSummary.errors > 0;
}

bool ConfigManager::aircraftMatchesLoadedModel(const std::string& tokens, std::string& loadedAircraftText) {
    char aircraftFile[256] = {};
    char aircraftPath[512] = {};
    XPLMGetNthAircraftModel(0, aircraftFile, aircraftPath);

    loadedAircraftText = std::string(aircraftFile);
    if (aircraftPath[0] != '\0') {
        loadedAircraftText += " (" + std::string(aircraftPath) + ")";
    }
    if (loadedAircraftText.empty()) {
        loadedAircraftText = "unknown";
        return true;
    }

    std::string haystack = loadedAircraftText;
    std::transform(haystack.begin(), haystack.end(), haystack.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (haystack.find(".acf") == std::string::npos) {
        XPLMDebugString(
            "px4xplane: [CONFIG_VALIDATION] Aircraft model path is not ready; aircraftMatch check deferred\n");
        return true;
    }

    std::string normalizedTokens = tokens;
    std::replace(normalizedTokens.begin(), normalizedTokens.end(), ';', ',');
    std::istringstream stream(normalizedTokens);
    std::string token;
    bool sawToken = false;
    while (std::getline(stream, token, ',')) {
        trimWhitespace(token);
        if (token.empty()) {
            continue;
        }
        sawToken = true;
        std::transform(token.begin(), token.end(), token.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (haystack.find(token) != std::string::npos) {
            return true;
        }
    }

    return !sawToken;
}



/**
 * Retrieves the name of the selected airframe configuration from the config.ini file.
 * This function is responsible for determining which airframe configuration is currently
 * selected by the user. It reads the 'config_name' value from the config.ini file, which
 * should correspond to one of the defined airframe sections in the file.
 *
 * If the 'config_name' is not specified or is empty, an error message is logged, and an
 * empty string is returned. This function is crucial for ensuring that the correct airframe
 * configuration is loaded and parsed.
 *
 * @param ini Reference to CSimpleIniA object representing the loaded ini file.
 * @return The name of the selected airframe configuration, or an empty string if not specified.
 */
std::string ConfigManager::getSelectedAirframeName(CSimpleIniA& ini) {
    // Retrieve the selected configuration name
    std::string selectedConfig = ini.GetValue("", "config_name", "");
    if (selectedConfig.empty()) {
        XPLMDebugString("px4xplane: No configuration name specified in config.ini.\n");
    }
    return selectedConfig;
}


/**
 * Parses the configuration for the selected airframe from the config.ini file.
 * This function dynamically parses the configuration section corresponding to the
 * airframe selected by the user. It iterates through a predefined number of channels
 * (16 in this implementation) and attempts to read and parse the configuration for
 * each channel. The parsed configuration is stored in the actuatorConfigs map, indexed
 * by the channel number.
 *
 * The function first retrieves the selected airframe name using getSelectedAirframeName.
 * It then reads the configuration values for each channel using a key format "channelX",
 * where X is the channel number. If a channel configuration is found, it is parsed and
 * stored; otherwise, a log message is generated.
 *
 * This approach allows for flexible and dynamic configuration parsing, supporting various
 * airframe types with different channel setups.
 *
 * @param ini Reference to CSimpleIniA object representing the loaded ini file.
 */
void ConfigManager::parseConfig(CSimpleIniA& ini) {
    actuatorConfigs.clear();

    std::string selectedConfig = getSelectedAirframeName(ini);
    if (selectedConfig.empty()) {
        return; // No configuration name specified, or an error occurred.
    }

    XPLMDebugString(("px4xplane: Starting to parse configuration for: " + selectedConfig + "\n").c_str());

    for (int channel = 0; channel < 16; channel++) {
        std::string key = "channel" + std::to_string(channel);
        std::string value = ini.GetValue(selectedConfig.c_str(), key.c_str(), "");

        if (!value.empty()) {
            ActuatorConfig config;
            parseChannelValue(value, config);
            actuatorConfigs[channel] = config;
            XPLMDebugString(("px4xplane: Parsed channel " + std::to_string(channel) + "\n").c_str());
        }
        else {
            XPLMDebugString(("px4xplane: No configuration for channel " + std::to_string(channel) + " in " + selectedConfig + "\n").c_str());
        }
    }

    XPLMDebugString(("px4xplane: Finished parsing configuration for: " + selectedConfig + "\n").c_str());
}

bool ConfigManager::canUseAutomaticOperatorView() {
    if (hasValidationErrors()) {
        return false;
    }
    std::string loadedAircraft;
    return aircraft_match_tokens.empty() || aircraftMatchesLoadedModel(aircraft_match_tokens, loadedAircraft);
}

void ConfigManager::configureCameraViews(const CSimpleIniA& ini) {
    cameraViews.clear();

    if (configName.empty()) {
        return;
    }

    operatorViewOnLoad = ini.GetBoolValue(configName.c_str(), "operatorViewOnLoad", false);
    operatorViewOnConnect = ini.GetBoolValue(configName.c_str(), "operatorViewOnConnect", false);
    std::string raw = ini.GetValue(configName.c_str(), "cameraViews", "");
    trimWhitespace(raw);
    if (raw.empty()) {
        return;
    }

    std::istringstream entries(raw);
    std::string entry;
    int parsedCount = 0;

    while (std::getline(entries, entry, ';')) {
        trimWhitespace(entry);
        if (entry.empty()) {
            continue;
        }

        if (cameraViews.size() >= MAX_CAMERA_VIEWS) {
            XPLMDebugString("px4xplane: [WARNING] Too many cameraViews entries; ignoring extras after 8\n");
            break;
        }

        std::istringstream tokenStream(entry);
        std::string token;
        std::vector<std::string> tokens;
        while (std::getline(tokenStream, token, '|')) {
            trimWhitespace(token);
            tokens.push_back(token);
        }

        if (entry.back() == '|' || (tokens.size() != 8 && (tokens.size() != 9 || tokens[8] != "body"))) {
            XPLMDebugString(("px4xplane: [WARNING] Invalid cameraViews entry, expected 8 fields plus optional '|body': " + entry + "\n").c_str());
            continue;
        }

        CameraViewConfig view;
        view.bodyMounted = tokens.size() == 9;
        view.label = tokens[0];
        if (view.label.empty()) {
            XPLMDebugString("px4xplane: [WARNING] cameraViews entry has empty label; skipping\n");
            continue;
        }

        try {
            view.forwardOffsetM = std::stof(tokens[1]);
            view.rightOffsetM = std::stof(tokens[2]);
            view.upOffsetM = std::stof(tokens[3]);
            view.pitchOffsetDeg = std::stof(tokens[4]);
            view.headingOffsetDeg = std::stof(tokens[5]);
            view.rollOffsetDeg = std::stof(tokens[6]);
            view.zoom = std::stof(tokens[7]);
        }
        catch (const std::exception& e) {
            XPLMDebugString(("px4xplane: [WARNING] Invalid numeric cameraViews entry '" + entry + "': " + e.what() + "\n").c_str());
            continue;
        }

        const bool finite =
            std::isfinite(view.forwardOffsetM) &&
            std::isfinite(view.rightOffsetM) &&
            std::isfinite(view.upOffsetM) &&
            std::isfinite(view.pitchOffsetDeg) &&
            std::isfinite(view.headingOffsetDeg) &&
            std::isfinite(view.rollOffsetDeg) &&
            std::isfinite(view.zoom);

        if (!finite || view.zoom <= 0.0f || view.zoom > 4.0f) {
            XPLMDebugString(("px4xplane: [WARNING] cameraViews entry has non-finite values or invalid zoom: " + entry + "\n").c_str());
            continue;
        }

        cameraViews.push_back(view);
        ++parsedCount;
    }

    if (parsedCount > 0) {
        XPLMDebugString(("px4xplane: Loaded " + std::to_string(parsedCount) + " camera view(s) for " + configName + "\n").c_str());
    }
}





/**
 * Parses an individual channel value string into the ActuatorConfig structure.
 * This function is enhanced to handle multiple datarefs per channel, allowing for more
 * complex actuator configurations. Each dataref configuration within a channel is separated
 * by the '|' delimiter. The function iterates over these configurations, parsing and storing
 * each one as a DatarefConfig object within the ActuatorConfig.
 *
 * The parsing process involves splitting the channel value string into individual dataref
 * configurations and then further splitting each configuration into its components (dataref name,
 * data type, array indices, and range). These components are then used to construct a DatarefConfig
 * object, which is added to the ActuatorConfig.
 *
 * @param value The string containing the channel's configuration data.
 * @param config Reference to ActuatorConfig where the parsed data will be stored.
 */
void ConfigManager::parseChannelValue(const std::string& value, ActuatorConfig& config) {
    std::istringstream channelStream(value);
    std::string datarefConfigStr;

    // Iterate over each dataref configuration separated by '|'
    while (std::getline(channelStream, datarefConfigStr, '|')) {
        trimWhitespace(datarefConfigStr);
        std::istringstream datarefStream(datarefConfigStr);
        std::string token;
        std::vector<std::string> tokens;

        // Parse each component of the dataref configuration
        while (std::getline(datarefStream, token, ',')) {
            trimWhitespace(token);
            tokens.push_back(token);
        }

        // Construct DatarefConfig from parsed tokens
        if (tokens.size() >= 4) {
            std::string datarefName = tokens[0];
            ActuatorDataType dataType = stringToDataType(tokens[1]);
            std::vector<int> arrayIndices = parseArrayIndices(tokens[2]);
            std::pair<float, float> range = parseRange(tokens[3]);

            DatarefConfig datarefConfig(datarefName, dataType, arrayIndices, range);
            config.addDatarefConfig(datarefConfig);
        }
        else {
            XPLMDebugString(("px4xplane: Incomplete dataref configuration: " + datarefConfigStr + "\n").c_str());
        }
    }
}




/**
 * Trims leading and trailing whitespace from a string.
 * This utility function removes any whitespace characters from the beginning
 * and end of a given string, which is useful for cleaning up tokenized parts
 * of a configuration line.
 *
 * @param str Reference to the string that needs whitespace trimming.
 */
void ConfigManager::trimWhitespace(std::string& str) {
    str.erase(0, str.find_first_not_of(" \t\n\r\f\v")); // Trim leading whitespace
    str.erase(str.find_last_not_of(" \t\n\r\f\v") + 1); // Trim trailing whitespace
}

/**
 * Parses the array indices part of a dataref configuration.
 * This function is designed to extract array indices from a string token, typically representing
 * part of a dataref configuration. It handles the parsing of indices specified in a bracketed,
 * space-separated format (e.g., "[0 1 2]"). The function returns a vector of integers, each
 * representing an array index. This is particularly useful for configurations where a dataref
 * is an array, and specific indices within that array need to be accessed or modified.
 *
 * The function checks for the presence of brackets to identify the indices string and then
 * iterates over each index, converting it from a string to an integer. If no indices are specified
 * (indicated by a "0"), an empty vector is returned.
 *
 * @param token The string containing the array indices in bracketed format.
 * @return A vector of integers representing the parsed array indices.
 */
std::vector<int> ConfigManager::parseArrayIndices(const std::string& token) {
    std::vector<int> indices;

    // Check if the token is not just a "0" (indicating no indices)
    if (token != "0") {
        size_t start_bracket = token.find('[');
        size_t end_bracket = token.find(']');

        // Ensure the presence of both opening and closing brackets
        if (start_bracket != std::string::npos && end_bracket != std::string::npos) {
            std::string indicesStr = token.substr(start_bracket + 1, end_bracket - start_bracket - 1);
            std::istringstream arrayStream(indicesStr);
            std::string arrayIndex;

            // Iterate over each index within the brackets
            while (std::getline(arrayStream, arrayIndex, ' ')) {
                trimWhitespace(arrayIndex);
                if (!arrayIndex.empty()) {
                    // Convert the index from string to integer and add to the vector
                    indices.push_back(std::stoi(arrayIndex));
                }
            }
        }
        else {
            XPLMDebugString(("px4xplane: Invalid array indices format: " + token + "\n").c_str());
        }
    }

    return indices;
}



/**
 * Parses the range part of a dataref configuration.
 * This function is responsible for extracting the minimum and maximum values of a range from a string token.
 * The range is expected to be in a specific format, enclosed in brackets and separated by a space (e.g., "[0.0 1.0]").
 * It returns a pair of floats representing these min and max values. This is crucial for scaling actuator commands
 * to the appropriate range as required by the simulation environment or the specific actuator being controlled.
 *
 * The function uses regular expressions to parse the range string, ensuring that the format is correctly followed.
 * If the token matches the expected format, the min and max values are extracted and converted from strings to floats.
 * In case of an invalid format, the function returns a default range (0.0, 0.0), and a debug message is logged.
 *
 * @param token The string containing the range in the expected format.
 * @return A pair of floats representing the parsed min and max values of the range.
 */
std::pair<float, float> ConfigManager::parseRange(const std::string& token) {
    std::pair<float, float> range(0.0f, 0.0f); // Default range
    std::regex rangeRegex(R"(\[(\S+)\s+(\S+)\])");
    std::smatch matches;

    // Check if the token matches the range format
    if (std::regex_search(token, matches, rangeRegex) && matches.size() == 3) {
        try {
            range.first = std::stof(matches[1].str());
            range.second = std::stof(matches[2].str());
        }
        catch (const std::exception& e) {
            XPLMDebugString(("px4xplane: Error parsing range: " + token + ", Exception: " + e.what() + "\n").c_str());
        }
    }
    else {
        XPLMDebugString(("px4xplane: Invalid range format: " + token + "\n").c_str());
    }

    return range;
}




/**
 * Converts a string representation of a data type to its corresponding ActuatorDataType enum.
 * This function maps string descriptions of data types (like "float" or "floatArray")
 * to their respective enumerated values. This is useful for interpreting the data type
 * part of a channel configuration line.
 *
 * @param typeStr The string representing the data type.
 * @return The corresponding ActuatorDataType enum value.
 */
ActuatorDataType ConfigManager::stringToDataType(const std::string& typeStr) {
    if (typeStr == "float") return FLOAT_SINGLE;
    else if (typeStr == "floatArray") return FLOAT_ARRAY;
    return UNKNOWN;
}

/**
 * @brief Checks if a specific motor has a prop brake enabled.
 *
 * This function checks the motorsWithBrakes bitset to determine if the specified motor
 * is configured to have a prop brake.
 *
 * @param motorIndex The index of the motor to check. Valid indices range from 0 to 7.
 * @return True if the motor has a prop brake enabled, false otherwise or if the index is out of range.
 */
bool ConfigManager::hasPropBrake(int motorIndex) {
    if (motorIndex >= 0 && motorIndex < 8) {
        return motorsWithBrakes.test(motorIndex);
    }
    return false; // Index out of range, no brake
}


/**
 * @brief Configures motors with prop brakes based on the configuration loaded from 'config.ini'.
 *
 * This function reads the 'autoPropBrakes' parameter from the configuration file for the
 * current aircraft configuration. It then parses the list of motor indices specified and sets
 * the corresponding bits in the motorsWithBrakes bitset. Each bit in this bitset corresponds to
 * a motor in X-Plane, and a set bit indicates that the motor is equipped with an auto-prop brake.
 *
 * The function performs the following operations:
 * 1. Resets the motorsWithBrakes bitset to ensure a clean configuration.
 * 2. Retrieves the 'autoPropBrakes' configuration from the 'config.ini' file.
 * 3. Parses the comma-separated list of motor indices and sets the corresponding bits.
 * 4. Logs the final brake configuration for verification.
 *
 * If no 'autoPropBrakes' configuration is found or it's left empty, the function assumes no
 * motors are equipped with brakes and logs an appropriate message.
 *
 * @param ini Reference to the loaded CSimpleIniA object containing the configuration settings.
 */
void ConfigManager::configureMotorBrakes(const CSimpleIniA& ini) {
    motorsWithBrakes.reset();
    std::string brakesConfig = ini.GetValue(configName.c_str(), "autoPropBrakes", "");

    prop_brake_apply_threshold = static_cast<float>(ini.GetDoubleValue(configName.c_str(), "autoPropBrakeApplyThreshold", 0.01));
    prop_brake_release_threshold = static_cast<float>(ini.GetDoubleValue(configName.c_str(), "autoPropBrakeReleaseThreshold", 0.12));
    prop_brake_dwell_s = static_cast<float>(ini.GetDoubleValue(configName.c_str(), "autoPropBrakeDwellSec", 2.0));
    prop_brake_min_airspeed_mps = static_cast<float>(ini.GetDoubleValue(configName.c_str(), "autoPropBrakeMinAirspeedMps", 0.0));
    prop_brake_mode = ini.GetValue(configName.c_str(), "autoPropBrakeMode", "feather");
    prop_brake_use_failure = ini.GetBoolValue(configName.c_str(), "autoPropBrakeUseFailure", false);

    if (!std::isfinite(prop_brake_apply_threshold) || prop_brake_apply_threshold < 0.0f || prop_brake_apply_threshold > 1.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid autoPropBrakeApplyThreshold, using 0.01\n");
        prop_brake_apply_threshold = 0.01f;
    }
    if (!std::isfinite(prop_brake_release_threshold) || prop_brake_release_threshold < 0.0f || prop_brake_release_threshold > 1.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid autoPropBrakeReleaseThreshold, using 0.12\n");
        prop_brake_release_threshold = 0.12f;
    }
    if (prop_brake_release_threshold <= prop_brake_apply_threshold) {
        XPLMDebugString("px4xplane: [WARNING] autoPropBrakeReleaseThreshold must exceed apply threshold, using apply+0.05\n");
        prop_brake_release_threshold = (std::min)(1.0f, prop_brake_apply_threshold + 0.05f);
    }
    if (!std::isfinite(prop_brake_dwell_s) || prop_brake_dwell_s < 0.0f || prop_brake_dwell_s > 30.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid autoPropBrakeDwellSec, using 2.0\n");
        prop_brake_dwell_s = 2.0f;
    }
    if (!std::isfinite(prop_brake_min_airspeed_mps) || prop_brake_min_airspeed_mps < 0.0f || prop_brake_min_airspeed_mps > 200.0f) {
        XPLMDebugString("px4xplane: [WARNING] Invalid autoPropBrakeMinAirspeedMps, using 0.0\n");
        prop_brake_min_airspeed_mps = 0.0f;
    }
    if (prop_brake_mode != "feather" && prop_brake_mode != "hard_lock" && prop_brake_mode != "prop_separate") {
        XPLMDebugString("px4xplane: [WARNING] Invalid autoPropBrakeMode, using feather\n");
        prop_brake_mode = "feather";
    }

    if (!brakesConfig.empty()) {
        std::vector<int> motorIndices = parseMotorIndices(brakesConfig);
        for (int index : motorIndices) {
            motorsWithBrakes.set(index);
        }
    }
    else {
        XPLMDebugString(("px4xplane: No autoPropBrakes specified or parameter not found for configuration: " + configName + "\n").c_str());
    }

    // Log the final configuration for verification
    XPLMDebugString(("px4xplane: Motor brakes configured for motors: " + motorsWithBrakes.to_string() + "\n").c_str());
    char policyBuf[256];
    snprintf(policyBuf, sizeof(policyBuf),
        "px4xplane: Prop brake policy mode=%s apply<=%.3f release>=%.3f dwell=%.2fs min_tas=%.1fm/s failure=%s\n",
        prop_brake_mode.c_str(), prop_brake_apply_threshold, prop_brake_release_threshold, prop_brake_dwell_s,
        prop_brake_min_airspeed_mps, prop_brake_use_failure ? "true" : "false");
    XPLMDebugString(policyBuf);
}

/**
 * @brief Parses a comma-separated string of motor indices and returns a vector of integers.
 *
 * This function is a utility designed to convert a string containing a list of comma-separated
 * motor indices into a vector of integers. Each integer represents the index of a motor in
 * X-Plane. The function is robust against invalid input and logs an error for any non-numeric
 * or out-of-range indices encountered in the string.
 *
 * The function performs the following operations:
 * 1. Splits the input string by commas to extract individual motor index strings.
 * 2. Attempts to convert each string to an integer representing the motor index.
 * 3. Validates that the parsed index is within the acceptable range (0 to MAX_MOTORS - 1).
 * 4. Adds valid indices to the vector to be returned and logs errors for invalid entries.
 *
 * This function is typically used in conjunction with configureMotorBrakes to parse the
 * 'autoPropBrakes' configuration parameter.
 *
 * @param indicesStr The string containing the comma-separated list of motor indices.
 * @return A vector of integers representing valid motor indices parsed from the input string.
 */
std::vector<int> ConfigManager::parseMotorIndices(const std::string& indicesStr) {
    std::vector<int> indices;
    std::istringstream stream(indicesStr);
    std::string index;
    while (getline(stream, index, ',')) {
        try {
            int motorIndex = std::stoi(index);
            if (motorIndex >= 0 && motorIndex < MAX_MOTORS) {
                indices.push_back(motorIndex);
            }
            else {
                XPLMDebugString(("px4xplane: Motor index out of range: " + index).c_str());
            }
        }
        catch (const std::invalid_argument& e) {
            XPLMDebugString(("px4xplane: Invalid motor index encountered: " + index).c_str());
        }
    }
    return indices;
}


/**
 * @brief Retrieves a list of airframe configuration names from the config.ini file.
 *
 * This function reads the config.ini file and extracts the names of all sections,
 * which represent different airframe configurations. It uses the SimpleIni library
 * to parse the INI file and collect the section names. Each section name is assumed
 * to correspond to a unique airframe configuration.
 *
 * The function is static and can be called without an instance of ConfigManager.
 * It utilizes the getConfigFilePath method to resolve the path to the config.ini file.
 *
 * Usage example:
 *     std::vector<std::string> airframes = ConfigManager::getAirframeLists();
 *     for (const auto& airframe : airframes) {
 *         // Process each airframe name
 *     }
 *
 * @return A vector of strings, each representing the name of an airframe configuration.
 *         Returns an empty vector if the config.ini file cannot be read or if there are no sections.
 */
std::vector<std::string> ConfigManager::getAirframeLists() {
    CSimpleIniA ini;
    ini.SetUnicode();
    ini.LoadFile(getConfigFilePath().c_str());

    CSimpleIniA::TNamesDepend sections;
    ini.GetAllSections(sections);

    std::vector<std::string> airframeNames;
    for (const auto& section : sections) {
        // Check and ignore the default section which does not represent an airframe.
        if (std::string(section.pItem) != "") {
            airframeNames.push_back(section.pItem);
        }
    }

    return airframeNames;
}



/**
 * @brief Retrieves the name of the currently active airframe configuration.
 *
 * This function reads the 'config.ini' file to obtain the name of the active airframe configuration.
 * It returns the value of the 'config_name' parameter, which indicates the currently selected airframe.
 *
 * @return The name of the active airframe configuration. Returns an empty string if not specified.
 */
std::string ConfigManager::getActiveAirframeName() {
    CSimpleIniA ini;
    ini.SetUnicode();
    ini.LoadFile(getConfigFilePath().c_str());
    return ini.GetValue("", "config_name", "");
}

/**
 * @brief Sets the active airframe configuration to the specified name.
 *
 * This function updates the 'config.ini' file to set the active airframe configuration.
 * It first checks if the specified airframe name exists in the config file. If it does,
 * the 'config_name' parameter is updated with the new airframe name. The updated configuration
 * is then saved back to the 'config.ini' file.
 *
 * @param airframeName The name of the airframe configuration to be set as active.
 */
void ConfigManager::setActiveAirframeName(const std::string& airframeName) {
    CSimpleIniA ini;
    ini.SetUnicode();
    ini.LoadFile(getConfigFilePath().c_str());

    // Check if the airframe name exists in the config
    CSimpleIniA::TNamesDepend sections;
    ini.GetAllSections(sections);
    bool exists = std::any_of(sections.begin(), sections.end(), [&](const CSimpleIniA::Entry& entry) {
        return entry.pItem == airframeName;
        });

    if (exists) {
        ini.SetValue("", "config_name", airframeName.c_str());
        ini.SaveFile(getConfigFilePath().c_str());
        XPLMDebugString("px4xplane: Config File Updated.");

    }
    else {
        XPLMDebugString(("px4xplane: Airframe name not found in config: " + airframeName + "\n").c_str());
    }
}


std::string ConfigManager::getAirframeByIndex(int index) {
    // Retrieve the list of airframes and return the one at the given index
    std::vector<std::string> airframes = getAirframeLists();
    if (index >= 0 && index < airframes.size()) {
        return airframes[index];
    }
    return ""; // Return an empty string if the index is out of range
}
