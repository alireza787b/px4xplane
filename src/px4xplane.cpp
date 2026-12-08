#include "XPLMDisplay.h"
#include "XPLMGraphics.h"
#include "XPLMDataAccess.h"
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMCamera.h"
#include "XPLMScenery.h"
#include "XPLMUtilities.h"
#include <string>
#include <stdio.h>
#include <vector>
#include <functional> // Include this
#include <variant>
#include <fstream>
#include <sstream>
#include <map>
#include "configReader.h"
#include "DataRefManager.h"
#include "ConnectionManager.h"
#include "ConfigManager.h"
#include "HILSensorFlowController.h"
#include "HILSensorResampler.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <optional>
#include "CameraPresets.h"
#include "CameraViewControls.h"
#include "TimestampProvider.h"



#if IBM
#include <windows.h>
#endif
#if LIN || APL
#include <unistd.h>  // For TCP/IP
#include <sys/socket.h> // For TCP/IP
#include <netinet/in.h> // For TCP/IP
#endif
#include "MAVLinkManager.h"
#include "ConnectionStatusHUD.h"
#include "VersionInfo.h"
#include "UIConstants.h"
#include "UIHandler.h"

#ifndef XPLM300
#error This is made to be compiled against the XPLM300 SDK
#endif

static XPLMWindowID g_window = nullptr;
static XPLMMenuID g_menu_id = nullptr;
static XPLMMenuID airframesMenu = nullptr; // Global variable for the airframes submenu
static XPLMMenuID advancedMenu = nullptr; // Global variable for advanced tools submenu
static XPLMMenuID cameraMenu = nullptr; // Global variable for camera submenu
static int g_airframesMenuItemIndex = -1; // Global variable to store the index of the airframes submenu
static int g_advancedMenuItemIndex = -1; // Global variable to store the index of the advanced submenu
static int g_cameraMenuItemIndex = -1; // Global variable to store the index of the camera submenu

// Menu reference constants for menu_handler callback
// Using distinct non-zero values to avoid confusion with NULL
#define MENU_REF_MAIN ((void*)100)
#define MENU_REF_AIRFRAMES ((void*)200)
#define MENU_REF_ADVANCED ((void*)300)
#define MENU_REF_CAMERA ((void*)400)
#define MENU_ITEM_SHOW_DATA ((void*)101)
#define MENU_ITEM_RELOAD_CONFIG ((void*)102)
#define MENU_ITEM_TOGGLE_DIAGNOSTICS ((void*)103)
#define MENU_ITEM_VALIDATE_CONFIG ((void*)104)
#define MENU_ITEM_RELOAD_VALIDATE_CONFIG ((void*)105)
#define MENU_ITEM_SHOW_DOCS_REFERENCE ((void*)106)
#define MENU_ITEM_SHOW_CONFIG_EDITOR_LOCATION ((void*)107)
#define MENU_ITEM_SHOW_REPOSITORY ((void*)108)


// Global variable to hold our command reference
static XPLMCommandRef toggleEnableCmd = nullptr;
static constexpr int MAX_CAMERA_COMMANDS = ConfigManager::MAX_CAMERA_VIEWS;
static XPLMCommandRef cameraViewCmds[MAX_CAMERA_COMMANDS] = {};
enum class CameraPreset { Operator, RearChase, TopChase };
struct CameraPresetCommand {
	CameraPreset preset;
	const char* name;
	const char* label;
};
static constexpr CameraPresetCommand cameraPresets[] = {
	{CameraPreset::Operator, "px4xplane/camera/operator", "Operator View"},
	{CameraPreset::RearChase, "px4xplane/camera/chase_rear", "Chase Behind"},
	{CameraPreset::TopChase, "px4xplane/camera/chase_top", "Chase Above"},
};
static constexpr int CAMERA_PRESET_COUNT = sizeof(cameraPresets) / sizeof(cameraPresets[0]);
static XPLMCommandRef cameraPresetCmds[CAMERA_PRESET_COUNT] = {};
static XPLMCommandRef releaseCameraCmd = nullptr;

static int g_enabled = 0; // Used to toggle connection state


// OLD UI FUNCTIONS - No longer used, replaced by UIHandler
// void draw_px4xplane(XPLMWindowID in_window_id, void* in_refcon);

void menu_handler(void* in_menu_ref, void* in_item_ref);
int toggleEnableHandler(XPLMCommandRef inCommand, XPLMCommandPhase inPhase, void* inRefcon);
void create_menu();
void toggleEnable();
void updateMenuItems();
void createCameraMenuItems();
void releaseCustomCamera();
void initializeMessagePeriods();  // Initialize MAVLink message periods from config
void resetFlightLoopTimers();
float MyFlightLoopCallback(float inElapsedSinceLastCall, float inElapsedTimeSinceLastFlightLoop, int inCounter, void* inRefcon);


// Debugging function - Logs a message to the X-Plane log
void debugLog(const char* message) {
	XPLMDebugString("px4xplane: ");
	XPLMDebugString(message);
	XPLMDebugString("\n");
}

void logConfigValidationSummary() {
	const auto& summary = ConfigManager::getValidationSummary();
	XPLMDebugString(("px4xplane: " + summary.headline + "\n").c_str());
	for (const auto& message : summary.messages) {
		XPLMDebugString(("px4xplane: [CONFIG_VALIDATION] " + message + "\n").c_str());
	}
	ConnectionManager::setLastMessage(summary.headline);
}

void showDocsReference() {
	const std::string docsUrl = std::string(PX4XPlaneVersion::REPOSITORY_URL) + "/tree/master/docs";
	if (UIHandler::openURL(docsUrl.c_str())) {
		ConnectionManager::setLastMessage("Documentation opened in browser");
	}
	else {
		XPLMDebugString(("px4xplane: Documentation: " + docsUrl + "\n").c_str());
		ConnectionManager::setLastMessage("Docs URL written to X-Plane Log.txt");
	}
}

void showRepositoryReference() {
	const std::string repoUrl = PX4XPlaneVersion::REPOSITORY_URL;
	if (UIHandler::openURL(repoUrl.c_str())) {
		ConnectionManager::setLastMessage("Repository opened in browser");
	}
	else {
		XPLMDebugString(("px4xplane: Repository: " + repoUrl + "\n").c_str());
		ConnectionManager::setLastMessage("Repository URL written to X-Plane Log.txt");
	}
}

std::string dirnameOf(const std::string& path) {
	const size_t slash = path.find_last_of("/\\");
	if (slash == std::string::npos) {
		return "";
	}
	return path.substr(0, slash);
}

std::string pathSeparatorFor(const std::string& path) {
	return path.find('\\') != std::string::npos ? "\\" : "/";
}

std::string fileUrlFromPath(const std::string& path) {
	std::string normalized = path;
	std::replace(normalized.begin(), normalized.end(), '\\', '/');

	std::string encoded;
	encoded.reserve(normalized.size());
	for (char c : normalized) {
		switch (c) {
		case ' ': encoded += "%20"; break;
		case '#': encoded += "%23"; break;
		case '%': encoded += "%25"; break;
		case '?': encoded += "%3F"; break;
		default: encoded += c; break;
		}
	}

	if (encoded.size() >= 2 && encoded[1] == ':') {
		return "file:///" + encoded;
	}
	return "file://" + encoded;
}

void showConfigEditorLocation() {
	char pluginPath[512];
	XPLMGetPluginInfo(XPLMGetMyID(), nullptr, pluginPath, nullptr, nullptr);

	const std::string binaryDir = dirnameOf(pluginPath);
	const std::string pluginRoot = dirnameOf(binaryDir);
	const std::string sep = pathSeparatorFor(pluginPath);
	const std::string editorPath = pluginRoot + sep + "docs" + sep + "config-editor.html";

	std::ifstream editorFile(editorPath.c_str());
	if (!editorFile.good()) {
		XPLMDebugString(("px4xplane: Config editor not found: " + editorPath + "\n").c_str());
		ConnectionManager::setLastMessage("Config editor not found; path written to Log.txt");
		return;
	}

	const std::string editorUrl = fileUrlFromPath(editorPath);
	if (UIHandler::openURL(editorUrl.c_str())) {
		ConnectionManager::setLastMessage("Config editor opened in browser");
	}
	else {
		XPLMDebugString(("px4xplane: Config editor: " + editorPath + "\n").c_str());
		ConnectionManager::setLastMessage("Config editor path written to X-Plane Log.txt");
	}
}

struct Vec3f {
	float x;
	float y;
	float z;
};

struct CameraDataRefs {
	XPLMDataRef localX = nullptr;
	XPLMDataRef localY = nullptr;
	XPLMDataRef localZ = nullptr;
	XPLMDataRef localVx = nullptr;
	XPLMDataRef localVz = nullptr;
	XPLMDataRef heading = nullptr;
	XPLMDataRef pitch = nullptr;
	XPLMDataRef roll = nullptr;
	XPLMDataRef onGround = nullptr;
	XPLMDataRef groundSpeed = nullptr;
	XPLMDataRef heightAgl = nullptr;
	XPLMDataRef viewSize = nullptr;
	XPLMDataRef vrEnabled = nullptr;
	bool initialized = false;
};

struct WorldCameraPoint {
	double latitude;
	double longitude;
	double altitude;
};

static int g_activeCameraIndex = -1;
static CameraDataRefs g_cameraRefs;
static XPLMCommandRef g_externalViewCommand = nullptr;
static std::optional<WorldCameraPoint> g_operatorCameraPoint;
static bool g_operatorStartupApplied = false;
static float g_operatorViewLoadTime = -1.0f;
static float g_nextOperatorViewAttempt = 0.0f;
static float g_previousCameraFlightTime = 0.0f;

using CameraViewControls::Motion;
using CameraViewControls::Pose;

struct ManualCamera {
	WorldCameraPoint position;
	float heading;
	float pitch;
	float roll;
	float zoom;
};

struct CameraInputBinding {
	XPLMCommandRef command = nullptr;
	Motion rate{};
	CameraViewControls::CommandLatch state;
};

static std::optional<Pose> g_lastCameraPose;
static std::optional<ManualCamera> g_manualCamera;
static std::array<CameraInputBinding, 36> g_cameraInputs;
static XPLMWindowID g_cameraMouseWindow = nullptr;
static bool g_cameraDragging = false;
static int g_cameraMouseX = 0;
static int g_cameraMouseY = 0;
static float g_lastCameraTime = 0.0f;
static CameraPresets::RearChaseTrack g_rearChaseTrack;
static CameraViewControls::OrbitView g_chaseOrbit;
static bool g_enteringCameraVR = false;

const CameraPresetCommand* cameraPresetForIndex(int index) {
	const int presetIndex = index - MAX_CAMERA_COMMANDS;
	return presetIndex >= 0 && presetIndex < CAMERA_PRESET_COUNT ? &cameraPresets[presetIndex] : nullptr;
}

bool isChasePreset(CameraPreset preset) {
	return preset == CameraPreset::RearChase || preset == CameraPreset::TopChase;
}

constexpr float degToRad(float degrees) {
	return degrees * 0.01745329251994329577f;
}

Vec3f addVec(const Vec3f& a, const Vec3f& b) {
	return { a.x + b.x, a.y + b.y, a.z + b.z };
}

Vec3f scaleVec(const Vec3f& v, float scale) {
	return { v.x * scale, v.y * scale, v.z * scale };
}

Vec3f cameraLookVector(float headingDeg, float pitchDeg) {
	const float headingRad = degToRad(headingDeg);
	const float pitchRad = degToRad(pitchDeg);
	const float cp = std::cos(pitchRad);
	return {
		std::sin(headingRad) * cp,
		std::sin(pitchRad),
		-std::cos(headingRad) * cp,
	};
}

void initializeCameraDataRefs() {
	if (g_cameraRefs.initialized) {
		return;
	}

	g_externalViewCommand = XPLMFindCommand("sim/view/chase");
	g_cameraRefs.localX = XPLMFindDataRef("sim/flightmodel/position/local_x");
	g_cameraRefs.localY = XPLMFindDataRef("sim/flightmodel/position/local_y");
	g_cameraRefs.localZ = XPLMFindDataRef("sim/flightmodel/position/local_z");
	g_cameraRefs.localVx = XPLMFindDataRef("sim/flightmodel/position/local_vx");
	g_cameraRefs.localVz = XPLMFindDataRef("sim/flightmodel/position/local_vz");
	g_cameraRefs.heading = XPLMFindDataRef("sim/flightmodel/position/psi");
	g_cameraRefs.pitch = XPLMFindDataRef("sim/flightmodel/position/theta");
	g_cameraRefs.roll = XPLMFindDataRef("sim/flightmodel/position/phi");
	g_cameraRefs.onGround = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
	g_cameraRefs.groundSpeed = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
	g_cameraRefs.heightAgl = XPLMFindDataRef("sim/flightmodel/position/y_agl");
	g_cameraRefs.viewSize = XPLMFindDataRef("sim/aircraft/view/acf_size_z");
	g_cameraRefs.vrEnabled = XPLMFindDataRef("sim/graphics/VR/enabled");
	g_cameraRefs.initialized = true;
}

bool hasCameraPositionDataRefs() {
	initializeCameraDataRefs();
	return g_cameraRefs.localX && g_cameraRefs.localY && g_cameraRefs.localZ && g_cameraRefs.heading;
}

CameraPresets::Point aircraftCameraPosition() {
	return {XPLMGetDatad(g_cameraRefs.localX), XPLMGetDatad(g_cameraRefs.localY),
		XPLMGetDatad(g_cameraRefs.localZ)};
}

float cameraViewSizeHint() {
	return g_cameraRefs.viewSize ? XPLMGetDataf(g_cameraRefs.viewSize) : 0.0f;
}

bool cameraVRActive() {
	initializeCameraDataRefs();
	return g_enteringCameraVR || (g_cameraRefs.vrEnabled && XPLMGetDatai(g_cameraRefs.vrEnabled));
}

void resetCameraState() {
	g_activeCameraIndex = -1;
	g_manualCamera.reset();
	g_lastCameraPose.reset();
	g_cameraDragging = false;
	g_rearChaseTrack.reset();
	g_chaseOrbit = {};
	g_lastCameraTime = XPLMGetElapsedTime();
	for (auto& input : g_cameraInputs) {
		input.state.clearMotion();
	}
	if (g_cameraMouseWindow) {
		XPLMSetWindowIsVisible(g_cameraMouseWindow, 0);
	}
}

std::optional<Pose> manualCameraPose() {
	if (!g_manualCamera) {
		return std::nullopt;
	}
	const auto& camera = *g_manualCamera;
	Pose pose{{}, camera.heading, camera.pitch, camera.roll, camera.zoom};
	XPLMWorldToLocal(camera.position.latitude, camera.position.longitude, camera.position.altitude,
		&pose.position.x, &pose.position.y, &pose.position.z);
	return CameraViewControls::isFinite(pose) ? std::optional<Pose>{pose} : std::nullopt;
}

void editCamera(const Motion& motion) {
	if (const auto* preset = cameraPresetForIndex(g_activeCameraIndex); preset && isChasePreset(preset->preset)) {
		g_chaseOrbit.move(motion);
		return;
	}
	auto pose = g_manualCamera ? manualCameraPose() : g_lastCameraPose;
	if (!pose) {
		return;
	}
	CameraViewControls::move(*pose, motion);
	if (!CameraViewControls::isFinite(*pose)) {
		return;
	}
	WorldCameraPoint point{};
	XPLMLocalToWorld(pose->position.x, pose->position.y, pose->position.z,
		&point.latitude, &point.longitude, &point.altitude);
	if (!std::isfinite(point.latitude) || !std::isfinite(point.longitude) || !std::isfinite(point.altitude)) {
		return;
	}
	g_manualCamera = ManualCamera{point, pose->heading, pose->pitch, pose->roll, pose->zoom};
}

void applyCameraInputs(float seconds, const CameraInputBinding* single = nullptr) {
	if (seconds <= 0.0f) {
		return;
	}
	Motion motion;
	bool haveInput = false;
	for (const auto& input : g_cameraInputs) {
		if (single ? &input != single : !input.state.held) {
			continue;
		}
		haveInput = true;
		motion.forward += input.rate.forward * seconds;
		motion.right += input.rate.right * seconds;
		motion.up += input.rate.up * seconds;
		motion.yaw += input.rate.yaw * seconds;
		motion.pitch += input.rate.pitch * seconds;
		motion.zoomStops += input.rate.zoomStops * seconds;
	}
	if (haveInput) {
		const double speed = std::clamp(CameraPresets::chaseDistance(cameraViewSizeHint()) * 0.55, 4.0, 40.0);
		motion.forward *= speed;
		motion.right *= speed;
		motion.up *= speed;
		editCamera(motion);
	}
}

int cameraInputCommand(XPLMCommandRef, XPLMCommandPhase phase, void* refcon) {
	auto& input = *static_cast<CameraInputBinding*>(refcon);
	if (phase == xplm_CommandBegin) {
		input.state.begin(g_activeCameraIndex >= 0 && !cameraVRActive());
		if (input.state.held) {
			applyCameraInputs(0.035f, &input);
		}
	}
	return !(phase == xplm_CommandEnd ? input.state.end() : input.state.consumed);
}

void registerCameraInputs() {
	constexpr struct {
		const char* name;
		double Motion::*axis;
		double rate;
	} inputs[] = {
		{"forward", &Motion::forward, 1.0}, {"backward", &Motion::forward, -1.0},
		{"right", &Motion::right, 1.0}, {"left", &Motion::right, -1.0},
		{"up", &Motion::up, 1.0}, {"down", &Motion::up, -1.0},
		{"rot_right", &Motion::yaw, 55.0}, {"rot_left", &Motion::yaw, -55.0},
		{"rot_up", &Motion::pitch, 55.0}, {"rot_down", &Motion::pitch, -55.0},
		{"zoom_in", &Motion::zoomStops, 1.3}, {"zoom_out", &Motion::zoomStops, -1.3},
	};
	constexpr const char* suffixes[] = {"", "_slow", "_fast"};
	constexpr double multipliers[] = {1.0, 0.25, 3.0};
	static_assert(std::size(inputs) * std::size(suffixes) == std::tuple_size<decltype(g_cameraInputs)>::value);
	size_t index = 0;
	for (const auto& action : inputs) {
		for (size_t variant = 0; variant < std::size(suffixes); ++variant) {
			auto& binding = g_cameraInputs[index++];
			binding.command = XPLMFindCommand((std::string("sim/general/") + action.name + suffixes[variant]).c_str());
			binding.rate.*(action.axis) = action.rate * multipliers[variant];
			if (binding.command) {
				XPLMRegisterCommandHandler(binding.command, cameraInputCommand, 1, &binding);
			}
		}
	}
}

int cameraRightClick(XPLMWindowID, int x, int y, XPLMMouseStatus status, void*) {
	if (g_activeCameraIndex < 0 || cameraVRActive()) {
		return 0;
	}
	if (status == xplm_MouseDown) {
		g_cameraDragging = true;
		g_cameraMouseX = x;
		g_cameraMouseY = y;
		return 1;
	}
	if (!g_cameraDragging) {
		return 0;
	}
	if (status == xplm_MouseDrag && (x != g_cameraMouseX || y != g_cameraMouseY)) {
		Motion motion;
		motion.yaw = (x - g_cameraMouseX) * 0.20;
		motion.pitch = (y - g_cameraMouseY) * 0.20;
		editCamera(motion);
		g_cameraMouseX = x;
		g_cameraMouseY = y;
	}
	if (status == xplm_MouseUp) {
		g_cameraDragging = false;
	}
	return 1;
}

int cameraMouseWheel(XPLMWindowID, int, int, int wheel, int clicks, void*) {
	if (g_activeCameraIndex < 0 || cameraVRActive() || wheel != 0 || clicks == 0) {
		return 0;
	}
	Motion motion;
	motion.zoomStops = clicks * 0.15;
	editCamera(motion);
	return 1;
}

void showCameraMouseWindow() {
	XPLMCreateWindow_t window{};
	XPLMGetScreenBoundsGlobal(&window.left, &window.top, &window.right, &window.bottom);
	if (g_cameraMouseWindow) {
		XPLMSetWindowGeometry(g_cameraMouseWindow, window.left, window.top, window.right, window.bottom);
		XPLMSetWindowIsVisible(g_cameraMouseWindow, 1);
		return;
	}
	// Lowest-layer, undecorated input surface: leave left clicks and floating UI alone.
	window.structSize = sizeof(window);
	window.visible = 1;
	window.drawWindowFunc = [](XPLMWindowID, void*) {};
	window.handleRightClickFunc = cameraRightClick;
	window.handleMouseWheelFunc = cameraMouseWheel;
	window.decorateAsFloatingWindow = xplm_WindowDecorationNone;
	window.layer = xplm_WindowLayerFlightOverlay;
	g_cameraMouseWindow = XPLMCreateWindowEx(&window);
	if (g_cameraMouseWindow) {
		XPLMSetWindowGravity(g_cameraMouseWindow, 0.0f, 1.0f, 1.0f, 0.0f);
	}
}

bool captureOperatorCamera() {
	if (!hasCameraPositionDataRefs() || !g_cameraRefs.onGround || !g_cameraRefs.groundSpeed ||
		!XPLMGetDatai(g_cameraRefs.onGround)) {
		return false;
	}

	const auto aircraft = aircraftCameraPosition();
	const float heading = XPLMGetDataf(g_cameraRefs.heading);
	const float speed = XPLMGetDataf(g_cameraRefs.groundSpeed);
	if (!CameraPresets::isFinite(aircraft) || !std::isfinite(heading) ||
		!std::isfinite(speed) || std::abs(speed) > 0.5f) {
		return false;
	}

	auto eye = CameraPresets::operatorPosition(aircraft, heading, cameraViewSizeHint());
	XPLMProbeInfo_t terrain{};
	terrain.structSize = sizeof(terrain);
	bool foundGround = false;
	if (const auto probe = XPLMCreateProbe(xplm_ProbeY)) {
		foundGround = XPLMProbeTerrainXYZ(probe, static_cast<float>(eye.x), static_cast<float>(eye.y + 30.0),
			static_cast<float>(eye.z), &terrain) == xplm_ProbeHitTerrain;
		XPLMDestroyProbe(probe);
	}
	if (foundGround && std::isfinite(terrain.locationY)) {
		eye.y = terrain.locationY;
	}
	else {
		const float heightAgl = g_cameraRefs.heightAgl ? XPLMGetDataf(g_cameraRefs.heightAgl) : NAN;
		if (!std::isfinite(heightAgl)) {
			return false;
		}
		eye.y -= std::max(heightAgl, 0.0f);
	}
	eye.y += 1.7; // Operator eye height above the ground.

	// Use a geographic anchor so scenery origin changes don't move the operator.
	WorldCameraPoint point{};
	XPLMLocalToWorld(eye.x, eye.y, eye.z, &point.latitude, &point.longitude, &point.altitude);
	if (!std::isfinite(point.latitude) || !std::isfinite(point.longitude) || !std::isfinite(point.altitude)) {
		return false;
	}
	g_operatorCameraPoint = point;
	return true;
}

std::optional<CameraPresets::View> builtInCameraView(CameraPreset preset,
	const CameraPresets::Point& aircraft, float heading, float seconds) {
	switch (preset) {
	case CameraPreset::Operator: {
		if (!g_operatorCameraPoint) {
			return std::nullopt;
		}
		const auto& point = *g_operatorCameraPoint;
		CameraPresets::Point eye{};
		XPLMWorldToLocal(point.latitude, point.longitude, point.altitude, &eye.x, &eye.y, &eye.z);
		if (!CameraPresets::isFinite(eye)) {
			return std::nullopt;
		}
		return CameraPresets::lookAt(eye, aircraft, heading);
	}
	case CameraPreset::RearChase: {
		const double east = g_cameraRefs.localVx ? XPLMGetDataf(g_cameraRefs.localVx) : 0.0;
		const double south = g_cameraRefs.localVz ? XPLMGetDataf(g_cameraRefs.localVz) : 0.0;
		const float track = g_rearChaseTrack.update(heading, east, south, seconds);
		return CameraPresets::rearChase(aircraft, track, cameraViewSizeHint());
	}
	case CameraPreset::TopChase:
		return CameraPresets::topChase(aircraft, cameraViewSizeHint());
	}
	return std::nullopt;
}

int renderCameraPose(XPLMCameraPosition_t& output, const Pose& pose) {
	if (!CameraViewControls::isFinite(pose)) {
		resetCameraState();
		return 0;
	}
	g_lastCameraPose = pose;
	output.x = static_cast<float>(pose.position.x);
	output.y = static_cast<float>(pose.position.y);
	output.z = static_cast<float>(pose.position.z);
	output.pitch = pose.pitch;
	output.heading = pose.heading;
	output.roll = pose.roll;
	output.zoom = pose.zoom;
	return 1;
}

int customCameraCallback(XPLMCameraPosition_t* outCameraPosition, int inIsLosingControl, void*) {
	if (inIsLosingControl || !outCameraPosition || g_activeCameraIndex < 0 || cameraVRActive()) {
		resetCameraState();
		return 0;
	}

	const float now = XPLMGetElapsedTime();
	const float elapsed = now - g_lastCameraTime;
	applyCameraInputs(std::clamp(elapsed, 0.0f, 0.05f));
	g_lastCameraTime = now;
	if (const auto manual = manualCameraPose()) {
		return renderCameraPose(*outCameraPosition, *manual);
	}

	const auto aircraft = aircraftCameraPosition();
	const float psi = XPLMGetDataf(g_cameraRefs.heading);
	if (!CameraPresets::isFinite(aircraft) || !std::isfinite(psi)) {
		resetCameraState();
		return 0;
	}

	if (const auto* preset = cameraPresetForIndex(g_activeCameraIndex)) {
		const auto view = builtInCameraView(preset->preset, aircraft, psi, elapsed);
		if (!view) {
			resetCameraState();
			return 0;
		}
		const Pose pose{view->position, view->heading, view->pitch, 0.0f, 1.0f};
		return renderCameraPose(*outCameraPosition,
			isChasePreset(preset->preset) ? g_chaseOrbit.frame(pose, aircraft) : pose);
	}

	if (g_activeCameraIndex >= static_cast<int>(ConfigManager::cameraViews.size()) ||
		!g_cameraRefs.pitch || !g_cameraRefs.roll) {
		resetCameraState();
		return 0;
	}
	const CameraViewConfig& view = ConfigManager::cameraViews[static_cast<size_t>(g_activeCameraIndex)];
	const float theta = XPLMGetDataf(g_cameraRefs.pitch);
	const float phi = XPLMGetDataf(g_cameraRefs.roll);
	if (!std::isfinite(theta) || !std::isfinite(phi)) {
		resetCameraState();
		return 0;
	}

	if (view.bodyMounted) {
		return renderCameraPose(*outCameraPosition, CameraViewControls::mountedPose(
			{aircraft, psi, theta, phi, 1.0f}, view.headingOffsetDeg, view.pitchOffsetDeg,
			view.rollOffsetDeg, view.forwardOffsetM, view.rightOffsetM, view.upOffsetM, view.zoom));
	}

	const float cameraPitch = theta + view.pitchOffsetDeg;
	const float cameraHeading = CameraPresets::normalHeading(static_cast<double>(psi) + view.headingOffsetDeg);
	const float cameraRoll = phi + view.rollOffsetDeg;
	const Vec3f forward = cameraLookVector(cameraHeading, cameraPitch);
	const Vec3f right = cameraLookVector(cameraHeading + 90.0f, 0.0f);
	const Vec3f up = { 0.0f, 1.0f, 0.0f };
	const Vec3f offset = addVec(
		addVec(scaleVec(forward, view.forwardOffsetM), scaleVec(right, view.rightOffsetM)),
		scaleVec(up, view.upOffsetM));

	return renderCameraPose(*outCameraPosition, {{aircraft.x + offset.x, aircraft.y + offset.y, aircraft.z + offset.z},
		cameraHeading, cameraPitch, cameraRoll, view.zoom});
}

void activateCustomCamera(int cameraIndex) {
	const auto* preset = cameraPresetForIndex(cameraIndex);
	if (cameraIndex < 0 || (!preset && cameraIndex >= static_cast<int>(ConfigManager::cameraViews.size()))) {
		releaseCustomCamera();
		return;
	}
	if (cameraVRActive()) {
		ConnectionManager::setLastMessage("Use X-Plane's native views in VR");
		debugLog("Desktop camera preset not activated in VR");
		return;
	}

	if (!hasCameraPositionDataRefs() || (!preset && (!g_cameraRefs.pitch || !g_cameraRefs.roll))) {
		ConnectionManager::setLastMessage("Camera datarefs unavailable");
		debugLog("Camera command failed because required X-Plane position datarefs are unavailable");
		return;
	}

	if (preset && preset->preset == CameraPreset::Operator &&
		!g_operatorCameraPoint && !captureOperatorCamera()) {
		ConnectionManager::setLastMessage("Operator View needs a stationary ground position");
		debugLog("Operator View unavailable until the aircraft is parked on the ground");
		return;
	}

	const std::string label = preset ? preset->label : ConfigManager::cameraViews[static_cast<size_t>(cameraIndex)].label;
	if (g_activeCameraIndex >= 0) {
		XPLMDontControlCamera();
	}
	resetCameraState();
	if (g_externalViewCommand) {
		XPLMCommandOnce(g_externalViewCommand);
	}
	g_activeCameraIndex = cameraIndex;
	XPLMControlCamera(xplm_ControlCameraUntilViewChanges, customCameraCallback, nullptr);
	showCameraMouseWindow();
	ConnectionManager::setLastMessage(label + " camera active");
	debugLog((std::string("Activated camera view: ") + label).c_str());
}

bool applyAutomaticOperatorView() {
	if (g_operatorStartupApplied || cameraVRActive() || !ConfigManager::canUseAutomaticOperatorView()) {
		return false;
	}
	const auto* activePreset = cameraPresetForIndex(g_activeCameraIndex);
	if (activePreset && activePreset->preset == CameraPreset::Operator) {
		g_operatorStartupApplied = true;
		return true;
	}
	if (!captureOperatorCamera()) {
		return false;
	}
	for (int index = 0; index < CAMERA_PRESET_COUNT; ++index) {
		if (cameraPresets[index].preset == CameraPreset::Operator) {
			activateCustomCamera(MAX_CAMERA_COMMANDS + index);
			g_operatorStartupApplied = g_activeCameraIndex == MAX_CAMERA_COMMANDS + index;
			return g_operatorStartupApplied;
		}
	}
	return false;
}

void resetOperatorStartupView() {
	g_operatorStartupApplied = false;
	g_operatorViewLoadTime = -1.0f;
	g_operatorCameraPoint.reset();
}

void updateOperatorStartupView() {
	if (!ConfigManager::operatorViewOnLoad) {
		return;
	}
	static const auto flightTime = XPLMFindDataRef("sim/time/total_flight_time_sec");
	static const auto paused = XPLMFindDataRef("sim/time/paused");
	if (!flightTime || !paused) {
		return;
	}
	const float current = XPLMGetDataf(flightTime);
	if (current + 0.25f < g_previousCameraFlightTime) {
		resetOperatorStartupView();
	}
	g_previousCameraFlightTime = current;
	if (g_operatorStartupApplied || XPLMGetDatai(paused)) {
		return;
	}
	// Let the aircraft settle in simulation time so long scenery loads do not use up the window.
	if (g_operatorViewLoadTime < 0.0f) {
		g_operatorViewLoadTime = current;
		g_nextOperatorViewAttempt = current + 0.75f;
	}
	if (current < g_nextOperatorViewAttempt || current - g_operatorViewLoadTime > 15.0f) {
		return;
	}
	g_nextOperatorViewAttempt = current + 0.25f;
	if (applyAutomaticOperatorView()) {
		debugLog("Automatic Operator View applied after flight load");
	}
}

void releaseCustomCamera() {
	if (g_activeCameraIndex < 0) {
		return;
	}

	XPLMDontControlCamera();
	resetCameraState();
	ConnectionManager::setLastMessage("Camera released to X-Plane");
	debugLog("Released custom camera control");
}

int cameraCommandHandler(XPLMCommandRef inCommand, XPLMCommandPhase inPhase, void*) {
	if (inPhase != xplm_CommandBegin) {
		return 1;
	}

	for (int i = 0; i < MAX_CAMERA_COMMANDS; ++i) {
		if (inCommand == cameraViewCmds[i]) {
			activateCustomCamera(i);
			return 1;
		}
	}
	for (int i = 0; i < CAMERA_PRESET_COUNT; ++i) {
		if (inCommand == cameraPresetCmds[i]) {
			activateCustomCamera(MAX_CAMERA_COMMANDS + i);
			return 1;
		}
	}

	if (inCommand == releaseCameraCmd) {
		releaseCustomCamera();
	}

	return 1;
}

void registerCameraCommands() {
	registerCameraInputs();
	for (int i = 0; i < MAX_CAMERA_COMMANDS; ++i) {
		char commandName[64];
		char commandDesc[96];
		snprintf(commandName, sizeof(commandName), "px4xplane/camera/view_%d", i + 1);
		snprintf(commandDesc, sizeof(commandDesc), "Activate px4xplane configured camera view %d", i + 1);
		cameraViewCmds[i] = XPLMCreateCommand(commandName, commandDesc);
		XPLMRegisterCommandHandler(cameraViewCmds[i], cameraCommandHandler, 1, nullptr);
	}
	for (int i = 0; i < CAMERA_PRESET_COUNT; ++i) {
		cameraPresetCmds[i] = XPLMCreateCommand(cameraPresets[i].name, cameraPresets[i].label);
		XPLMRegisterCommandHandler(cameraPresetCmds[i], cameraCommandHandler, 1, nullptr);
	}
	releaseCameraCmd = XPLMCreateCommand("px4xplane/camera/release", "Release px4xplane custom camera");
	XPLMRegisterCommandHandler(releaseCameraCmd, cameraCommandHandler, 1, nullptr);
}

void unregisterCameraCommands() {
	for (auto& input : g_cameraInputs) {
		if (input.command) {
			XPLMUnregisterCommandHandler(input.command, cameraInputCommand, 1, &input);
		}
		input = {};
	}
	if (g_cameraMouseWindow) {
		XPLMDestroyWindow(g_cameraMouseWindow);
		g_cameraMouseWindow = nullptr;
	}
	for (int i = 0; i < MAX_CAMERA_COMMANDS; ++i) {
		if (cameraViewCmds[i]) {
			XPLMUnregisterCommandHandler(cameraViewCmds[i], cameraCommandHandler, 1, nullptr);
			cameraViewCmds[i] = nullptr;
		}
	}
	for (auto& command : cameraPresetCmds) {
		if (command) {
			XPLMUnregisterCommandHandler(command, cameraCommandHandler, 1, nullptr);
			command = nullptr;
		}
	}
	if (releaseCameraCmd) {
		XPLMUnregisterCommandHandler(releaseCameraCmd, cameraCommandHandler, 1, nullptr);
		releaseCameraCmd = nullptr;
	}
}

void destroySubmenu(XPLMMenuID& menu) {
	if (menu) {
		XPLMDestroyMenu(menu);
		menu = nullptr;
	}
}

void destroyChildMenus() {
	destroySubmenu(cameraMenu);
	destroySubmenu(advancedMenu);
	destroySubmenu(airframesMenu);
}



// ============================================================================
// OLD UI DRAWING FUNCTIONS - DEPRECATED - Replaced by UIHandler system
// Kept for reference only - these are no longer called
// ============================================================================

/*
int drawHeader(int l, int t, float col_white[]) {
	char header[512];
	snprintf(header, sizeof(header), "PX4-XPlane Interface %s", PX4XPlaneVersion::getFullVersionString());
	XPLMDrawString(col_white, l + 10, t - 20, header, NULL, xplmFont_Proportional);
	return l + 20;
}

int drawStatusAndConfig(int l, int t, float col_white[], int& lineOffset, int columnWidth) {
	char buf[512];
	int droneConfigOffset = 20;

	std::string droneConfigStr = DataRefManager::GetFormattedDroneConfig();
	std::istringstream iss(droneConfigStr);
	std::string line;
	while (std::getline(iss, line)) {
		char lineBuffer[512];
		strncpy(lineBuffer, line.c_str(), sizeof(lineBuffer));
		lineBuffer[sizeof(lineBuffer) - 1] = '\0';
		XPLMDrawString(col_white, l + droneConfigOffset, t - lineOffset, lineBuffer, NULL, xplmFont_Proportional);
		lineOffset += 20;
	}

	const std::string& status = ConnectionManager::getStatus();
	bool isConnected = ConnectionManager::isConnected();

	float statusColor[3];
	if (isConnected) {
		memcpy(statusColor, UIConstants::Colors::CONNECTED, sizeof(statusColor));
		snprintf(buf, sizeof(buf), "%s Status: %s", UIConstants::Status::CONNECTED_ICON, UIConstants::Status::CONNECTED_TEXT);
	} else {
		memcpy(statusColor, UIConstants::Colors::DISCONNECTED, sizeof(statusColor));
		snprintf(buf, sizeof(buf), "%s Status: %s", UIConstants::Status::DISCONNECTED_ICON, UIConstants::Status::DISCONNECTED_TEXT);
	}
	XPLMDrawString(statusColor, l + 10, t - lineOffset, buf, NULL, xplmFont_Proportional);
	lineOffset += 20;

	snprintf(buf, sizeof(buf), "Details: %s", status.c_str());
	XPLMDrawString(col_white, l + 10, t - lineOffset, buf, NULL, xplmFont_Proportional);
	lineOffset += 20;

	snprintf(buf, sizeof(buf), "SITL Time Step: %.3f", DataRefManager::SIM_Timestep);
	XPLMDrawString(col_white, l + 10, t - lineOffset, buf, NULL, xplmFont_Proportional);
	lineOffset += 20;

	return lineOffset;
}

void drawFooter(int l, int b, float col_white[]) {
	char footer[512];
	snprintf(footer, sizeof(footer), "Copyright (c) Alireza Ghaderi - https://github.com/alireza787b/px4xplane");
	XPLMDrawString(col_white, l + 10, b + 10, footer, NULL, xplmFont_Proportional);
}
*/


PLUGIN_API void XPluginStop(void);


PLUGIN_API int XPluginStart(
	char* outName,
	char* outSig,
	char* outDesc)
{
	// Without this, macOS XPLMGetPluginInfo returns an HFS path separated by
	// colons. Config and editor lookup only split on '/' and '\'.
	if (XPLMHasFeature("XPLM_USE_NATIVE_PATHS")) {
		XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
	}

	// Use centralized version information
	strcpy(outName, PX4XPlaneVersion::PLUGIN_NAME);
	strcpy(outSig, PX4XPlaneVersion::PLUGIN_SIGNATURE);
	strcpy(outDesc, PX4XPlaneVersion::getBuildInfo());

	// Initialize professional UI system
	UIConstants::XPlaneColors::initialize();
	UIHandler::initialize();

	debugLog("Plugin starting with enhanced UI system...");
	debugLog(("Version: " + std::string(PX4XPlaneVersion::getFullVersionString())).c_str());

	ConfigManager::loadConfiguration();

	create_menu();

	XPLMCreateWindow_t params;
	params.structSize = sizeof(params);
	params.visible = 0; // Window is initially invisible
	params.drawWindowFunc = UIHandler::drawMainWindow;
	// Register professional UI handlers
	params.handleMouseClickFunc = UIHandler::handleMainWindowMouse;
	params.handleRightClickFunc = NULL;
	params.handleMouseWheelFunc = UIHandler::handleMainWindowWheel;
	params.handleKeyFunc = NULL;
	params.handleCursorFunc = NULL;
	params.refcon = NULL;
	params.layer = xplm_WindowLayerFloatingWindows;
	params.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;

	int left, bottom, right, top;
	XPLMGetScreenBoundsGlobal(&left, &top, &right, &bottom);

	int screenWidth = right - left;
	int screenHeight = top - bottom;
	int windowWidth = (screenWidth * 0.3 > 550) ? static_cast<int>(screenWidth * 0.3) : 550;

	params.left = left + screenWidth * 0.1; // 10% from the left edge of the screen
	params.bottom = bottom + screenHeight * 0.1; // 10% from the bottom edge of the screen
	params.right = params.left + windowWidth;
	params.top = params.bottom + screenHeight * 0.5; // Initial height, adjust as needed



	g_window = XPLMCreateWindowEx(&params);

	XPLMSetWindowPositioningMode(g_window, xplm_WindowPositionFree, -1);
	XPLMSetWindowTitle(g_window, "PX4 to X-Plane");
	XPLMSetWindowResizingLimits(g_window, 600, 200, windowWidth, 1000); // Set minimum width to 550px



#if IBM
	if (!ConnectionManager::initializeWinSock()) {
		XPLMDebugString("initializeWinSock failed \n");
	}
#endif

	// Register the flight loop callback to be called at the next cycle
	XPLMRegisterFlightLoopCallback(MyFlightLoopCallback, -1.0f, NULL);

	// Initialize connection status HUD overlay
	ConnectionStatusHUD::initialize();
	ConnectionStatusHUD::setEnabled(ConfigManager::show_connection_status_hud);

	// Initialize MAVLink message periods from config
	initializeMessagePeriods();

	debugLog("Plugin started successfully");


	return 1;
}


// Define a handler for the command like this
int toggleEnableHandler(XPLMCommandRef inCommand, XPLMCommandPhase inPhase, void* inRefcon)
{
	if (inPhase == xplm_CommandBegin)
		toggleEnable(); // Call your function to toggle enable/disable
	return 0;
}

/*
// OLD DRAW FUNCTION - DEPRECATED - Replaced by UIHandler::drawMainWindow
void draw_px4xplane(XPLMWindowID in_window_id, void* in_refcon) {
	// This function is no longer used - UIHandler provides professional tabbed interface
	// Kept for reference only
}
*/

// Function to refresh the airframes submenu to indicate the active airframe.
void refreshAirframesMenu() {
	if (!airframesMenu) {
		return;
	}

	// Clear the current submenu items.
	XPLMClearAllMenuItems(airframesMenu);

	// Repopulate the submenu with updated airframe names and active status.
	std::vector<std::string> airframeNames = ConfigManager::getAirframeLists();
	std::string activeAirframe = ConfigManager::getActiveAirframeName();

	for (size_t i = 0; i < airframeNames.size(); ++i) {
		const std::string& name = airframeNames[i];
		std::string menuItemName = ConfigManager::getAirframeDisplayName(name);
		if (name == activeAirframe) {
			menuItemName += " *";
		}
		// Pass integer index as item refcon (not a pointer!)
		XPLMAppendMenuItem(airframesMenu, menuItemName.c_str(), (void*)(intptr_t)i, 1);
	}
}

void disconnectBeforeConfigurationReload()
{
	if (!ConnectionManager::isConnectionActiveOrWaiting()) {
		return;
	}

	XPLMDebugString(
		"px4xplane: Disconnecting before configuration reload to preserve HIL flow state\n");
	resetFlightLoopTimers();
	ConnectionManager::disconnect();
}


void menu_handler(void* in_menu_ref, void* in_item_ref) {
	char debugBuf[256];
	snprintf(debugBuf, sizeof(debugBuf), "Menu handler called - menu_ref: %p, item_ref: %p", in_menu_ref, in_item_ref);
	debugLog(debugBuf);

	if (in_menu_ref == MENU_REF_MAIN) {
		debugLog("Main menu item clicked");

		if (in_item_ref == MENU_ITEM_SHOW_DATA) {
			XPLMSetWindowIsVisible(g_window, 1);
			debugLog("Show Data menu item selected - window should now be visible");
		}
		else if (in_item_ref == MENU_ITEM_RELOAD_CONFIG) {
			disconnectBeforeConfigurationReload();
			ConfigManager::loadConfiguration();
			initializeMessagePeriods();
			ConnectionStatusHUD::setEnabled(ConfigManager::show_connection_status_hud);
			updateMenuItems();
			debugLog("Configuration reloaded from menu");
		}
		else if (in_item_ref == MENU_ITEM_TOGGLE_DIAGNOSTICS) {
			ConfigManager::diagnostic_log_enabled = !ConfigManager::diagnostic_log_enabled;
			updateMenuItems();
			debugLog(ConfigManager::diagnostic_log_enabled ? "Diagnostics enabled from menu" : "Diagnostics disabled from menu");
		}
		else {
			snprintf(debugBuf, sizeof(debugBuf), "Unknown main menu item: %p", in_item_ref);
			debugLog(debugBuf);
		}
	}
	else if (in_menu_ref == MENU_REF_AIRFRAMES) {
		debugLog("Airframe submenu item clicked");

		int index = (int)(intptr_t)in_item_ref;
		std::vector<std::string> airframeNames = ConfigManager::getAirframeLists();

		if (index >= 0 && index < (int)airframeNames.size()) {
			const std::string& selectedAirframe = airframeNames[index];
			debugLog(("Airframe selected: " + ConfigManager::getAirframeDisplayName(selectedAirframe) + " (" + selectedAirframe + ")").c_str());

			disconnectBeforeConfigurationReload();
			ConfigManager::setActiveAirframeName(selectedAirframe);
			ConfigManager::loadConfiguration();
			initializeMessagePeriods();

			releaseCustomCamera();
			updateMenuItems();
			XPLMDebugString(("px4xplane: Configuration reloaded for: " + ConfigManager::getAirframeDisplayName(selectedAirframe) + " (" + selectedAirframe + ")\n").c_str());
		}
		else {
			snprintf(debugBuf, sizeof(debugBuf), "Invalid airframe index: %d (total: %d)", index, (int)airframeNames.size());
			debugLog(debugBuf);
		}
	}
	else if (in_menu_ref == MENU_REF_ADVANCED) {
		debugLog("Advanced submenu item clicked");

		if (in_item_ref == MENU_ITEM_VALIDATE_CONFIG) {
			ConfigManager::validateLoadedConfiguration();
			logConfigValidationSummary();
			updateMenuItems();
		}
		else if (in_item_ref == MENU_ITEM_RELOAD_VALIDATE_CONFIG) {
			disconnectBeforeConfigurationReload();
			ConfigManager::loadConfiguration();
			initializeMessagePeriods();
			ConnectionStatusHUD::setEnabled(ConfigManager::show_connection_status_hud);
			logConfigValidationSummary();
			updateMenuItems();
		}
		else if (in_item_ref == MENU_ITEM_TOGGLE_DIAGNOSTICS) {
			ConfigManager::diagnostic_log_enabled = !ConfigManager::diagnostic_log_enabled;
			updateMenuItems();
			debugLog(ConfigManager::diagnostic_log_enabled ? "Diagnostics enabled from advanced menu" : "Diagnostics disabled from advanced menu");
		}
		else if (in_item_ref == MENU_ITEM_SHOW_DOCS_REFERENCE) {
			showDocsReference();
		}
		else if (in_item_ref == MENU_ITEM_SHOW_CONFIG_EDITOR_LOCATION) {
			showConfigEditorLocation();
		}
		else if (in_item_ref == MENU_ITEM_SHOW_REPOSITORY) {
			showRepositoryReference();
		}
		else {
			snprintf(debugBuf, sizeof(debugBuf), "Unknown advanced menu item: %p", in_item_ref);
			debugLog(debugBuf);
		}
	}
	else if (in_menu_ref == MENU_REF_CAMERA) {
		debugLog("Camera submenu item clicked");
	}
	else {
		snprintf(debugBuf, sizeof(debugBuf), "Unknown menu ref: %p", in_menu_ref);
		debugLog(debugBuf);
	}
}

void createAdvancedMenuItems() {
	if (!g_menu_id) {
		return;
	}

	g_advancedMenuItemIndex = XPLMAppendMenuItem(g_menu_id, "Advanced", NULL, 1);
	if (g_advancedMenuItemIndex < 0) {
		return;
	}

	advancedMenu = XPLMCreateMenu("Advanced", g_menu_id, g_advancedMenuItemIndex, menu_handler, MENU_REF_ADVANCED);
	if (!advancedMenu) {
		return;
	}

	const std::string validationStatus = ConfigManager::getValidationSummary().headline;
	XPLMAppendMenuItem(advancedMenu, validationStatus.c_str(), MENU_ITEM_VALIDATE_CONFIG, 1);
	XPLMAppendMenuSeparator(advancedMenu);
	XPLMAppendMenuItem(advancedMenu, "Validate Config", MENU_ITEM_VALIDATE_CONFIG, 1);
	XPLMAppendMenuItem(advancedMenu, "Reload and Validate Config", MENU_ITEM_RELOAD_VALIDATE_CONFIG, 1);
	XPLMAppendMenuItem(advancedMenu,
		ConfigManager::diagnostic_log_enabled ? "Bridge Diagnostics: On" : "Bridge Diagnostics: Off",
		MENU_ITEM_TOGGLE_DIAGNOSTICS, 1);
	XPLMAppendMenuSeparator(advancedMenu);
	XPLMAppendMenuItem(advancedMenu, "Open Config Editor", MENU_ITEM_SHOW_CONFIG_EDITOR_LOCATION, 1);
	XPLMAppendMenuItem(advancedMenu, "Open Documentation", MENU_ITEM_SHOW_DOCS_REFERENCE, 1);
	XPLMAppendMenuItem(advancedMenu, "Open GitHub Repository", MENU_ITEM_SHOW_REPOSITORY, 1);
}

void createCameraMenuItems() {
	if (!g_menu_id) {
		return;
	}

	g_cameraMenuItemIndex = XPLMAppendMenuItem(g_menu_id, "Camera Views", nullptr, 1);
	if (g_cameraMenuItemIndex < 0) {
		return;
	}

	cameraMenu = XPLMCreateMenu("Camera Views", g_menu_id, g_cameraMenuItemIndex, menu_handler, MENU_REF_CAMERA);
	if (!cameraMenu) {
		return;
	}

	for (size_t i = 0; i < ConfigManager::cameraViews.size() && i < static_cast<size_t>(MAX_CAMERA_COMMANDS); ++i) {
		XPLMAppendMenuItemWithCommand(cameraMenu, ConfigManager::cameraViews[i].label.c_str(), cameraViewCmds[i]);
	}
	if (!ConfigManager::cameraViews.empty()) {
		XPLMAppendMenuSeparator(cameraMenu);
	}
	for (int i = 0; i < CAMERA_PRESET_COUNT; ++i) {
		XPLMAppendMenuItemWithCommand(cameraMenu, cameraPresets[i].label, cameraPresetCmds[i]);
	}
	XPLMAppendMenuSeparator(cameraMenu);
	XPLMAppendMenuItemWithCommand(cameraMenu, "Release px4xplane Camera", releaseCameraCmd);
}



/**
 * @brief Resets all flight loop static state variables.
 *
 * CRITICAL BUG FIX (January 2025): Clear timing/statistics on disconnect
 *
 * PROBLEM: Static variables persist across disconnect/reconnect cycles
 * → Timing variables (lastSensorSendTime, etc.) not reset
 * → Logging statistics (sensorMessageCount, sumRate, etc.) accumulate
 * → Can cause timing issues or corrupted statistics on reconnect
 *
 * SOLUTION: Reset all static state when disconnecting
 * → Next connection starts with clean timing
 * → Statistics start from zero
 * → No accumulated state from previous sessions
 *
 * NOTE: This function is defined here (before MyFlightLoopCallback) so it
 * can access the static timing variables declared later in this file.
 * The actual reset happens in toggleEnable() before disconnect.
 */
void toggleEnable() {
	XPLMDebugString("px4xplane: toggleEnable() called.\n");
	if (ConnectionManager::isConnectionActiveOrWaiting()) {
		XPLMDebugString(ConnectionManager::isConnected() ?
			"px4xplane: Currently connected, attempting to disconnect.\n" :
			"px4xplane: Currently waiting for PX4, cancelling connection wait.\n");

		resetFlightLoopTimers();  // Reset timing state BEFORE disconnect
		ConnectionManager::disconnect();
	}
	else {
		XPLMDebugString("px4xplane: Currently disconnected, attempting to set up server socket.\n");
		const auto* camera = cameraPresetForIndex(g_activeCameraIndex);
		if (!camera || camera->preset != CameraPreset::Operator) {
			captureOperatorCamera();
		}
		resetFlightLoopTimers();
		ConnectionManager::setupServerSocket();
	}
	updateMenuItems(); // Update menu items after toggling connection
}


int getDataRefInt(const char* dataRefName) {
	XPLMDataRef dataRef = XPLMFindDataRef(dataRefName);
	if (!dataRef) return -1; // or some error value
	return XPLMGetDatai(dataRef);
}

float getDataRefFloat(const char* dataRefName) {
	XPLMDataRef dataRef = XPLMFindDataRef(dataRefName);
	if (!dataRef) return -1.0f; // or some error value
	return XPLMGetDataf(dataRef);
}

double getDataRefDouble(const char* dataRefName) {
	XPLMDataRef dataRef = XPLMFindDataRef(dataRefName);
	if (!dataRef) return -1.0; // or some error value
	return XPLMGetDatad(dataRef);
}

std::vector<float> getDataRefFloatArray(const char* dataRefName) {
	XPLMDataRef dataRef = XPLMFindDataRef(dataRefName);
	std::vector<float> result;

	if (!dataRef) return result; // Return an empty vector if the data ref is not found

	int arraySize = XPLMGetDatavf(dataRef, NULL, 0, 0);
	if (arraySize > 0) {
		result.resize(arraySize);
		XPLMGetDatavf(dataRef, result.data(), 0, arraySize);
	}

	return result;
}



void create_menu() {
	debugLog("Creating plugin menu");

	int menu_container_idx = XPLMAppendMenuItem(XPLMFindPluginsMenu(), "PX4 X-Plane", NULL, 1);
	g_menu_id = XPLMCreateMenu("px4xplane", XPLMFindPluginsMenu(), menu_container_idx, menu_handler, MENU_REF_MAIN);

	// Save the index of the airframes submenu in the main menu
	g_airframesMenuItemIndex = XPLMAppendMenuItem(g_menu_id, "Airframes", NULL, 1);
	// Create airframes submenu with distinct menu ref constant
	airframesMenu = XPLMCreateMenu("Airframes", g_menu_id, g_airframesMenuItemIndex, menu_handler, MENU_REF_AIRFRAMES);


	debugLog("Airframes submenu created");

	std::vector<std::string> airframeNames = ConfigManager::getAirframeLists();
	std::string activeAirframe = ConfigManager::getActiveAirframeName();
	for (size_t i = 0; i < airframeNames.size(); ++i) {
		const std::string& name = airframeNames[i];
		std::string menuItemName = ConfigManager::getAirframeDisplayName(name);
		if (name == activeAirframe) {
			menuItemName += " *";
		}
		XPLMAppendMenuItem(airframesMenu, menuItemName.c_str(), (void*)(intptr_t)i, 1);
	}

	XPLMAppendMenuItem(g_menu_id, "Show Data", MENU_ITEM_SHOW_DATA, 1);
	XPLMAppendMenuItem(g_menu_id, "Reload Config", MENU_ITEM_RELOAD_CONFIG, 1);
	createAdvancedMenuItems();
	toggleEnableCmd = XPLMCreateCommand("px4xplane/toggleEnable", "Toggle enable/disable state");
	XPLMRegisterCommandHandler(toggleEnableCmd, toggleEnableHandler, 1, (void*)0);
	registerCameraCommands();
	createCameraMenuItems();
	XPLMAppendMenuSeparator(g_menu_id);
	XPLMAppendMenuItemWithCommand(g_menu_id, "Connect to SITL", toggleEnableCmd);
	XPLMAppendMenuItemWithCommand(g_menu_id, "Disconnect from SITL", toggleEnableCmd);

	updateMenuItems();

	debugLog("Menu created successfully");
}


void updateMenuItems() {
	if (!g_menu_id) {
		return;
	}

	if (!cameraPresetForIndex(g_activeCameraIndex) &&
		g_activeCameraIndex >= static_cast<int>(ConfigManager::cameraViews.size())) {
		releaseCustomCamera();
	}

	destroyChildMenus();
	XPLMClearAllMenuItems(g_menu_id);

	// Recreate the main menu items
	// Important: Update the airframesMenuItemIndex to reflect the new index after clearing
	g_airframesMenuItemIndex = XPLMAppendMenuItem(g_menu_id, "Airframes", NULL, 1);
	// Recreate airframes submenu with distinct menu ref constant
	airframesMenu = XPLMCreateMenu("Airframes", g_menu_id, g_airframesMenuItemIndex, menu_handler, MENU_REF_AIRFRAMES);

	std::vector<std::string> airframeNames = ConfigManager::getAirframeLists();
	std::string activeAirframe = ConfigManager::getActiveAirframeName();
	for (size_t i = 0; i < airframeNames.size(); ++i) {
		const std::string& name = airframeNames[i];
		std::string menuItemName = ConfigManager::getAirframeDisplayName(name);
		if (name == activeAirframe) {
			menuItemName += " *";
		}
		XPLMAppendMenuItem(airframesMenu, menuItemName.c_str(), (void*)(intptr_t)i, 1);
	}

	// Recreate the remaining main menu items
	XPLMAppendMenuItem(g_menu_id, "Show Data", MENU_ITEM_SHOW_DATA, 1);
	XPLMAppendMenuItem(g_menu_id, "Reload Config", MENU_ITEM_RELOAD_CONFIG, 1);
	createAdvancedMenuItems();
	createCameraMenuItems();
	XPLMAppendMenuSeparator(g_menu_id);
	if (ConnectionManager::isConnected()) {
		XPLMAppendMenuItemWithCommand(g_menu_id, "Disconnect from SITL", toggleEnableCmd);
	}
	else if (ConnectionManager::isWaitingForConnection()) {
		XPLMAppendMenuItemWithCommand(g_menu_id, "Cancel SITL Connection Wait", toggleEnableCmd);
	}
	else {
		XPLMAppendMenuItemWithCommand(g_menu_id, "Connect to SITL", toggleEnableCmd);
	}
}


// Placeholder function for handling airframe selection commands.
void handleAirframeSelection(const std::string& airframeName) {
	// TODO: Implement the logic for when a user selects an airframe from the "Airframes" submenu.
	debugLog(("Airframe selected: " + ConfigManager::getAirframeDisplayName(airframeName) + " (" + airframeName + ")").c_str());
	// Perform necessary actions to activate the selected airframe.
}




// TARGET update periods (in seconds) - CONFIGURABLE via config.ini
// These are loaded from ConfigManager and converted to periods
// Using simulation time ensures consistent timing regardless of rendering FPS
//
// Secondary message rates are bounded by the X-Plane flight-loop rate. In
// actuator_feedback mode, long primary-sensor frame intervals are split into
// bounded interpolated samples while preserving one-response-per-sensor flow.
static float TARGET_SENSOR_PERIOD = 0.005f;      // Default 200 Hz (updated from config)
static float TARGET_GPS_PERIOD = 0.1f;           // Default 10 Hz (updated from config)
static float TARGET_STATE_QUAT_PERIOD = 0.02f;   // Default 50 Hz (updated from config)
static float TARGET_RC_PERIOD = 0.02f;           // Default 50 Hz (updated from config)
static HILSensorFlowController gHILSensorFlowController;
static HILSensorResampler gHILSensorResampler;
static bool gActuatorFeedbackEnabled = true;

// Initialize periods from config (called once during plugin startup)
void initializeMessagePeriods() {
    TARGET_SENSOR_PERIOD = 1.0f / (float)ConfigManager::mavlink_sensor_rate_hz;
    TARGET_GPS_PERIOD = 1.0f / (float)ConfigManager::mavlink_gps_rate_hz;
    TARGET_STATE_QUAT_PERIOD = 1.0f / (float)ConfigManager::mavlink_state_rate_hz;
    TARGET_RC_PERIOD = 1.0f / (float)ConfigManager::mavlink_rc_rate_hz;

    const auto flowSelection =
        HILSensorFlowController::resolveConfig(ConfigManager::hil_sensor_flow_control);
    const auto flowMode = flowSelection.mode;
    gActuatorFeedbackEnabled = flowMode == HILSensorFlowController::Mode::ActuatorFeedback;
    gHILSensorFlowController.configure(
        flowMode,
        static_cast<uint64_t>(ConfigManager::hil_sensor_feedback_timeout_ms) * 1000ULL,
        static_cast<uint64_t>(ConfigManager::hil_sensor_feedback_startup_timeout_ms) * 1000ULL);

    char buf[300];
    snprintf(buf, sizeof(buf),
        "px4xplane: Message periods initialized - SENSOR:%.4fs (%dHz) GPS:%.4fs (%dHz) STATE:%.4fs (%dHz) RC:%.4fs (%dHz)\n",
        TARGET_SENSOR_PERIOD, ConfigManager::mavlink_sensor_rate_hz,
        TARGET_GPS_PERIOD, ConfigManager::mavlink_gps_rate_hz,
        TARGET_STATE_QUAT_PERIOD, ConfigManager::mavlink_state_rate_hz,
        TARGET_RC_PERIOD, ConfigManager::mavlink_rc_rate_hz);
    XPLMDebugString(buf);
}

// Track LAST SEND TIME (not accumulated time!)
// This approach is frame-rate independent and works at any FPS (30-150+)
static float lastSensorSendTime = 0.0f;
static float lastGpsSendTime = 0.0f;
static float lastStateQuatSendTime = 0.0f;
static float lastRcSendTime = 0.0f;
static float lastDiagnosticLogTime = 0.0f;
static int diagnosticSensorCount = 0;
static int diagnosticGpsCount = 0;
static int diagnosticStateCount = 0;
static int diagnosticRcCount = 0;

float lastFlightTime = 0.0f;

namespace {

uint64_t monotonicTimeUsec()
{
	const auto now = std::chrono::steady_clock::now().time_since_epoch();
	return static_cast<uint64_t>(
		std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

struct SendTimingDiagnostics {
	std::uint64_t intervalLate{0};
	std::uint64_t intervalMissed{0};
	std::uint64_t totalLate{0};
	std::uint64_t totalMissed{0};
};

struct FrameTimingDiagnostics {
	std::vector<float> intervalPeriodsMs;
	std::uint64_t intervalNonMonotonicSimTime{0};
	std::uint64_t totalNonMonotonicSimTime{0};
	float lastWarnTime{-1000.0f};
};

SendTimingDiagnostics gSensorTimingDiagnostics;
SendTimingDiagnostics gGpsTimingDiagnostics;
SendTimingDiagnostics gStateTimingDiagnostics;
SendTimingDiagnostics gRcTimingDiagnostics;
FrameTimingDiagnostics gFrameTimingDiagnostics;
bool gWasSimPausedOrStalled = false;
float gPauseWallElapsed = 0.0f;
float gLastPauseLogWallElapsed = -1000.0f;

float percentileMs(const std::vector<float>& samples, float percentile)
{
	if (samples.empty()) {
		return 0.0f;
	}

	std::vector<float> sorted = samples;
	std::sort(sorted.begin(), sorted.end());
	const float clamped = (std::max)(0.0f, (std::min)(1.0f, percentile));
	const std::size_t index = static_cast<std::size_t>(
		std::floor(clamped * static_cast<float>(sorted.size() - 1)));
	return sorted[index];
}

float maxTargetRateHz()
{
	return static_cast<float>((std::max)(
		(std::max)(ConfigManager::mavlink_sensor_rate_hz, ConfigManager::mavlink_gps_rate_hz),
		(std::max)(ConfigManager::mavlink_state_rate_hz, ConfigManager::mavlink_rc_rate_hz)));
}

void appendLimitedRate(char* buffer, std::size_t bufferSize, const char* name, int targetHz, float frameHz)
{
	if (targetHz <= 0 || frameHz <= 0.0f || static_cast<float>(targetHz) <= frameHz * 1.05f) {
		return;
	}

	const std::size_t used = strlen(buffer);
	if (used >= bufferSize) {
		return;
	}

	snprintf(buffer + used, bufferSize - used, "%s%s(%dHz)",
		used > 0 ? "," : "", name, targetHz);
}

void maybeLogRateLimitWarning(float currentSimTime, float frameP50Ms)
{
	if (frameP50Ms <= 0.0f) {
		return;
	}

	const float frameHz = 1000.0f / frameP50Ms;
	if (maxTargetRateHz() <= frameHz * 1.05f) {
		return;
	}

	if ((currentSimTime - gFrameTimingDiagnostics.lastWarnTime) < 10.0f) {
		return;
	}

	char limited[128] = {};
	appendLimitedRate(limited, sizeof(limited), "sensor", ConfigManager::mavlink_sensor_rate_hz, frameHz);
	appendLimitedRate(limited, sizeof(limited), "gps", ConfigManager::mavlink_gps_rate_hz, frameHz);
	appendLimitedRate(limited, sizeof(limited), "state", ConfigManager::mavlink_state_rate_hz, frameHz);
	appendLimitedRate(limited, sizeof(limited), "rc", ConfigManager::mavlink_rc_rate_hz, frameHz);

	char buf[512];
	snprintf(buf, sizeof(buf),
		"px4xplane: [BRIDGE_RATE_WARNING] target rate exceeds observed frame rate: frame_p50=%.1fHz limited=%s; secondary streams remain frame-limited while primary IMU safety substeps are generated only for long frames\n",
		frameHz, limited[0] ? limited : "none");
	XPLMDebugString(buf);

	gFrameTimingDiagnostics.lastWarnTime = currentSimTime;
}

void recordFrameTiming(float currentSimTime, float callbackDt)
{
	float framePeriod = DataRefManager::getFloat("sim/operation/misc/frame_rate_period");
	if (!(framePeriod > 0.0f) && callbackDt > 0.0f) {
		framePeriod = callbackDt;
	}
	if (framePeriod > 0.0f && std::isfinite(framePeriod)) {
		gFrameTimingDiagnostics.intervalPeriodsMs.push_back(framePeriod * 1000.0f);
	}

	if (lastFlightTime > 0.0f && currentSimTime < lastFlightTime) {
		++gFrameTimingDiagnostics.intervalNonMonotonicSimTime;
		++gFrameTimingDiagnostics.totalNonMonotonicSimTime;
	}
}

void recordSendTiming(float previousSendTime, float currentSimTime, float targetPeriod, SendTimingDiagnostics& diagnostics)
{
	if (previousSendTime <= 0.0f || targetPeriod <= 0.0f || currentSimTime <= previousSendTime) {
		return;
	}

	const float actualDt = currentSimTime - previousSendTime;
	if (actualDt > targetPeriod * 1.5f) {
		++diagnostics.intervalLate;
		++diagnostics.totalLate;
	}

	const auto expectedIntervals = static_cast<std::uint64_t>(std::floor((actualDt / targetPeriod) + 0.0001f));
	if (expectedIntervals > 1) {
		const std::uint64_t missed = expectedIntervals - 1;
		diagnostics.intervalMissed += missed;
		diagnostics.totalMissed += missed;
	}
}

void resetDiagnosticCounters()
{
	diagnosticSensorCount = 0;
	diagnosticGpsCount = 0;
	diagnosticStateCount = 0;
	diagnosticRcCount = 0;
	gSensorTimingDiagnostics = {};
	gGpsTimingDiagnostics = {};
	gStateTimingDiagnostics = {};
	gRcTimingDiagnostics = {};
	gFrameTimingDiagnostics = {};
	gWasSimPausedOrStalled = false;
	gPauseWallElapsed = 0.0f;
	gLastPauseLogWallElapsed = -1000.0f;
}

bool handleSensorFlowFaultIfNeeded()
{
	const auto fault = gHILSensorFlowController.getFault();
	if (fault == HILSensorFlowController::Fault::None) {
		return false;
	}

	const char* logMessage = nullptr;
	const char* userMessage = nullptr;
	switch (fault) {
	case HILSensorFlowController::Fault::BootstrapTimeout:
		logMessage = "px4xplane: PX4 actuator-feedback startup timed out; disconnecting instead of continuing with unbounded sensor traffic.\n";
		userMessage = "PX4 actuator feedback did not start. Reconnect SITL.";
		break;
	case HILSensorFlowController::Fault::TransmissionTimeout:
		logMessage = "px4xplane: HIL sensor socket transmission timed out; disconnecting.\n";
		userMessage = "PX4 sensor transmission timed out. Reconnect SITL.";
		break;
	case HILSensorFlowController::Fault::ResponseTimeout:
		logMessage = "px4xplane: PX4 actuator response timed out; disconnecting instead of resuming unrestricted sensor traffic.\n";
		userMessage = "PX4 actuator response timed out. Reconnect SITL.";
		break;
	case HILSensorFlowController::Fault::MissingLockstepFlag:
		logMessage = "px4xplane: PX4 peer did not set the HIL actuator lockstep flag; actuator-feedback flow control requires a lockstep-enabled PX4 peer.\n";
		userMessage = "PX4 peer is not lockstep-enabled. Use compatible PX4 SITL or developer-only async_unsafe mode.";
		break;
	case HILSensorFlowController::Fault::None:
		return false;
	}

	XPLMDebugString(logMessage);
	ConnectionManager::disconnect();
	ConnectionManager::setLastMessage(userMessage);
	return true;
}

constexpr uint64_t SENSOR_FLOW_PUMP_BUDGET_USEC =
    HILSensorFlowController::FRAME_PUMP_BUDGET_USEC;
constexpr uint32_t SENSOR_FLOW_POLL_SLICE_USEC = 500;

void observeSensorFlow(uint32_t waitUsec = 0)
{
	ConnectionManager::receiveData(waitUsec);
	if (!ConnectionManager::isConnected()) {
		return;
	}

	const uint64_t nowUsec = monotonicTimeUsec();
	const uint64_t pendingToken = gHILSensorFlowController.getPendingCompletionToken();
	gHILSensorFlowController.observeTransmission(
		ConnectionManager::isSendComplete(pendingToken), nowUsec);
	gHILSensorFlowController.observeActuator(
		MAVLinkManager::getHILActuatorControlsGeneration(),
		MAVLinkManager::hilActuatorControlsData.timestamp,
		MAVLinkManager::hilActuatorControlsData.flags);
}

bool handleSensorResamplerFaultIfNeeded()
{
	const auto fault = gHILSensorResampler.getFault();
	if (fault == HILSensorResampler::Fault::None) {
		return false;
	}

	const char* logMessage = fault == HILSensorResampler::Fault::BacklogOverflow
		? "px4xplane: Primary sensor interpolation backlog overflow; disconnecting instead of dropping simulation time.\n"
		: "px4xplane: Primary sensor interpolation timestamp fault; disconnecting.\n";
	const char* userMessage = fault == HILSensorResampler::Fault::BacklogOverflow
		? "PX4 sensor feedback cannot keep up. Reduce simulator load and reconnect."
		: "PX4 sensor timestamp fault. Reconnect SITL.";

	XPLMDebugString(logMessage);
	const auto diagnostics = gHILSensorResampler.getDiagnostics();
	const auto flow = gHILSensorFlowController.getDiagnostics();
	char details[320];
	snprintf(details, sizeof(details),
		"px4xplane: Sensor fault details: frames=%llu generated=%llu consumed=%llu pending=%zu max_pending=%zu actuator_acks=%llu feedback_established=%d pump_budget_us=%llu\n",
		static_cast<unsigned long long>(diagnostics.frames_captured),
		static_cast<unsigned long long>(diagnostics.samples_generated),
		static_cast<unsigned long long>(diagnostics.samples_consumed),
		diagnostics.pending_samples, diagnostics.max_pending_samples,
		static_cast<unsigned long long>(flow.actuator_acks),
		flow.feedback_established ? 1 : 0,
		static_cast<unsigned long long>(SENSOR_FLOW_PUMP_BUDGET_USEC));
	XPLMDebugString(details);
	ConnectionManager::disconnect();
	ConnectionManager::setLastMessage(userMessage);
	return true;
}

bool drainScheduledHILSensorSamples(bool& sensorSentThisFrame)
{
	const uint64_t startUsec = monotonicTimeUsec();

	while (ConnectionManager::isConnected() && gHILSensorResampler.hasPending()) {
		const uint64_t nowUsec = monotonicTimeUsec();
		if (!gHILSensorFlowController.canSendSensor(nowUsec)) {
			if (handleSensorFlowFaultIfNeeded()) {
				return false;
			}

			const uint64_t elapsedUsec = nowUsec - startUsec;
			if (elapsedUsec >= SENSOR_FLOW_PUMP_BUDGET_USEC) {
				break;
			}

			const uint64_t remainingUsec = SENSOR_FLOW_PUMP_BUDGET_USEC - elapsedUsec;
			const uint32_t waitUsec = static_cast<uint32_t>((std::min)(
				remainingUsec, static_cast<uint64_t>(SENSOR_FLOW_POLL_SLICE_USEC)));
			observeSensorFlow(waitUsec);
			continue;
		}

		const ScheduledHILSensorSample scheduled = gHILSensorResampler.front();
		const auto sensorSend = MAVLinkManager::sendHILSensorAt(
			scheduled.sample, scheduled.timestamp_usec, 0,
			scheduled.frame_endpoint);
		if (!sensorSend) {
			return false;
		}

		const uint64_t queuedUsec = monotonicTimeUsec();
		gHILSensorFlowController.markSensorQueued(
			MAVLinkManager::getHILActuatorControlsGeneration(),
			sensorSend.timestamp_usec,
			sensorSend.completion_token,
			queuedUsec);
		gHILSensorFlowController.observeTransmission(
			ConnectionManager::isSendComplete(sensorSend.completion_token),
			queuedUsec);
		gHILSensorResampler.popFront();

		++diagnosticSensorCount;
		sensorSentThisFrame = true;

		// Bootstrap samples do not yet have a response to wait for. Poll without
		// blocking so the first eligible PX4 response establishes feedback as
		// soon as it arrives. Once established, the next loop iteration waits
		// within the fixed per-frame budget before sending another sample.
		if (gHILSensorResampler.hasPending()) {
			observeSensorFlow();
		}
	}

	return ConnectionManager::isConnected() &&
		!handleSensorFlowFaultIfNeeded() &&
		!handleSensorResamplerFaultIfNeeded();
}

void clearIntervalDiagnosticCounters()
{
	diagnosticSensorCount = 0;
	diagnosticGpsCount = 0;
	diagnosticStateCount = 0;
	diagnosticRcCount = 0;
	gSensorTimingDiagnostics.intervalLate = 0;
	gSensorTimingDiagnostics.intervalMissed = 0;
	gGpsTimingDiagnostics.intervalLate = 0;
	gGpsTimingDiagnostics.intervalMissed = 0;
	gStateTimingDiagnostics.intervalLate = 0;
	gStateTimingDiagnostics.intervalMissed = 0;
	gRcTimingDiagnostics.intervalLate = 0;
	gRcTimingDiagnostics.intervalMissed = 0;
	gFrameTimingDiagnostics.intervalNonMonotonicSimTime = 0;
	gFrameTimingDiagnostics.intervalPeriodsMs.clear();
}

bool isSimPausedOrStalled(float currentSimTime, float callbackDt)
{
	const bool simPaused = DataRefManager::getInt("sim/time/paused") != 0;
	const bool simTimeStalled = lastFlightTime > 0.0f &&
		std::fabs(currentSimTime - lastFlightTime) < 0.000001f &&
		callbackDt > 0.05f;
	return simPaused || simTimeStalled;
}

void handleSimPausedOrStalled(float currentSimTime, float callbackDt)
{
	if (std::isfinite(callbackDt) && callbackDt > 0.0f) {
		gPauseWallElapsed += callbackDt;
	}

	if (!gWasSimPausedOrStalled ||
		(gPauseWallElapsed - gLastPauseLogWallElapsed) >= 2.0f) {
		char buf[256];
		snprintf(buf, sizeof(buf),
			"px4xplane: [BRIDGE_PAUSE] X-Plane sim time paused/stalled at %.3fs for %.1fs wall time; holding HIL sensor stream until sim time resumes\n",
			currentSimTime, gPauseWallElapsed);
		XPLMDebugString(buf);
		gLastPauseLogWallElapsed = gPauseWallElapsed;
	}

	gWasSimPausedOrStalled = true;
	lastFlightTime = currentSimTime;
	DataRefManager::SIM_Timestep = 0.0f;
}

void resumeAfterSimPause(float currentSimTime)
{
	if (!gWasSimPausedOrStalled) {
		return;
	}

	char buf[256];
	snprintf(buf, sizeof(buf),
		"px4xplane: [BRIDGE_RESUME] X-Plane sim time resumed at %.3fs after %.1fs wall-time pause; resuming HIL stream without timestamp reset\n",
		currentSimTime, gPauseWallElapsed);
	XPLMDebugString(buf);

	lastSensorSendTime = currentSimTime - TARGET_SENSOR_PERIOD;
	lastGpsSendTime = currentSimTime - TARGET_GPS_PERIOD;
	lastStateQuatSendTime = currentSimTime - TARGET_STATE_QUAT_PERIOD;
	lastRcSendTime = currentSimTime - TARGET_RC_PERIOD;
	lastDiagnosticLogTime = 0.0f;
	gPauseWallElapsed = 0.0f;
	gLastPauseLogWallElapsed = -1000.0f;
	gWasSimPausedOrStalled = false;
}

} // namespace

// Implementation of resetFlightLoopTimers (declared earlier, defined here after statics)
void resetFlightLoopTimers() {
	lastSensorSendTime = 0.0f;
	lastGpsSendTime = 0.0f;
	lastStateQuatSendTime = 0.0f;
	lastRcSendTime = 0.0f;
	lastDiagnosticLogTime = 0.0f;
	lastFlightTime = 0.0f;
	gHILSensorFlowController.reset(MAVLinkManager::getHILActuatorControlsGeneration());
	gHILSensorResampler.reset();
	resetDiagnosticCounters();
	XPLMDebugString("px4xplane: Flight loop timers reset\n");
}

void logBridgeDiagnostics(float currentSimTime, float callbackDt, int counter) {
	if (!ConfigManager::diagnostic_log_enabled) {
		return;
	}
	if (lastDiagnosticLogTime > 0.0f &&
		(currentSimTime - lastDiagnosticLogTime) < ConfigManager::diagnostic_log_interval_s) {
		return;
	}

	const float elapsed = (lastDiagnosticLogTime > 0.0f)
		? (currentSimTime - lastDiagnosticLogTime)
		: ConfigManager::diagnostic_log_interval_s;
	if (elapsed <= 0.0f) {
		return;
	}

	const float frameMinMs = percentileMs(gFrameTimingDiagnostics.intervalPeriodsMs, 0.0f);
	const float frameP50Ms = percentileMs(gFrameTimingDiagnostics.intervalPeriodsMs, 0.50f);
	const float frameP95Ms = percentileMs(gFrameTimingDiagnostics.intervalPeriodsMs, 0.95f);
	const float frameMaxMs = percentileMs(gFrameTimingDiagnostics.intervalPeriodsMs, 1.0f);
	const float fps = frameP50Ms > 0.0f ? 1000.0f / frameP50Ms : 0.0f;
	maybeLogRateLimitWarning(currentSimTime, frameP50Ms);

	const auto timestampDiagnostics = TimestampProvider::getDiagnostics();
	const float localVx = DataRefManager::getFloat("sim/flightmodel/position/local_vx");
	const float localVy = DataRefManager::getFloat("sim/flightmodel/position/local_vy");
	const float localVz = DataRefManager::getFloat("sim/flightmodel/position/local_vz");
	const float gAxil = DataRefManager::getFloat("sim/flightmodel/forces/g_axil");
	const float gSide = DataRefManager::getFloat("sim/flightmodel/forces/g_side");
	const float gNrml = DataRefManager::getFloat("sim/flightmodel/forces/g_nrml");
	const float psi = DataRefManager::getFloat("sim/flightmodel/position/psi");
	const float magPsi = DataRefManager::getFloat("sim/flightmodel/position/mag_psi");
	const float ias = DataRefManager::getFloat("sim/flightmodel/position/indicated_airspeed");
	const float tas = DataRefManager::getFloat("sim/flightmodel/position/true_airspeed");
	const auto flowDiagnostics = gHILSensorFlowController.getDiagnostics();
	const auto resampleDiagnostics = gHILSensorResampler.getDiagnostics();
	const uint64_t actuatorAgeUsec = MAVLinkManager::getHILActuatorControlsAgeUsec();

	char buf[2200];
	snprintf(buf, sizeof(buf),
		"px4xplane: [BRIDGE_DIAG] sim=%.3f cb_dt=%.4f fps_p50=%.1f counter=%d "
		"sent_hz sensor=%.1f gps=%.1f state=%.1f rc=%.1f "
		"frame_ms min/p50/p95/max=%.2f/%.2f/%.2f/%.2f "
		"late sensor/gps/state/rc=%llu/%llu/%llu/%llu "
		"missed sensor/gps/state/rc=%llu/%llu/%llu/%llu "
		"ts last_delta_ms=%.2f monotonic_fix=%llu backwards=%llu large_delta=%llu subframe=%llu sim_backwards=%llu "
		"ned_v_ms=[%.3f,%.3f,%.3f] acc_frd_ms2=[%.3f,%.3f,%.3f] "
		"raw_g=[%.4f,%.4f,%.4f] psi=%.2f mag_psi=%.2f ias_kt=%.2f tas_ms=%.2f "
		"flow=%s queued/tx/ack/bootstrap/blocked/bootstrap_to/tx_to/response_to/protocol/max_out=%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu "
		"tx_pending=%d outstanding=%d established=%d actuator_gen=%llu actuator_ts=%llu flags=%llu "
		"resample frames/split/generated/consumed/pending/max_pending/max_dt_us/fault=%llu/%llu/%llu/%llu/%zu/%zu/%llu/%d "
		"actuator_age_us=%llu tx_pending=%zu\n",
		currentSimTime, callbackDt, fps, counter,
		diagnosticSensorCount / elapsed,
		diagnosticGpsCount / elapsed,
		diagnosticStateCount / elapsed,
		diagnosticRcCount / elapsed,
		frameMinMs, frameP50Ms, frameP95Ms, frameMaxMs,
		static_cast<unsigned long long>(gSensorTimingDiagnostics.intervalLate),
		static_cast<unsigned long long>(gGpsTimingDiagnostics.intervalLate),
		static_cast<unsigned long long>(gStateTimingDiagnostics.intervalLate),
		static_cast<unsigned long long>(gRcTimingDiagnostics.intervalLate),
		static_cast<unsigned long long>(gSensorTimingDiagnostics.intervalMissed),
		static_cast<unsigned long long>(gGpsTimingDiagnostics.intervalMissed),
		static_cast<unsigned long long>(gStateTimingDiagnostics.intervalMissed),
		static_cast<unsigned long long>(gRcTimingDiagnostics.intervalMissed),
		timestampDiagnostics.last_delta_usec / 1000.0,
		static_cast<unsigned long long>(timestampDiagnostics.monotonic_corrections),
		static_cast<unsigned long long>(timestampDiagnostics.backward_resets),
		static_cast<unsigned long long>(timestampDiagnostics.large_deltas),
		static_cast<unsigned long long>(timestampDiagnostics.sub_frame_fallbacks),
		static_cast<unsigned long long>(gFrameTimingDiagnostics.totalNonMonotonicSimTime),
		-localVz, localVx, -localVy,
		-gAxil * DataRefManager::g_earth,
		gSide * DataRefManager::g_earth,
		-gNrml * DataRefManager::g_earth,
		gAxil, gSide, gNrml, psi, magPsi, ias, tas,
		ConfigManager::hil_sensor_flow_control.c_str(),
		static_cast<unsigned long long>(flowDiagnostics.sensors_queued),
		static_cast<unsigned long long>(flowDiagnostics.sensors_transmitted),
		static_cast<unsigned long long>(flowDiagnostics.actuator_acks),
		static_cast<unsigned long long>(flowDiagnostics.bootstrap_sensors),
		static_cast<unsigned long long>(flowDiagnostics.blocked_samples),
		static_cast<unsigned long long>(flowDiagnostics.bootstrap_timeouts),
		static_cast<unsigned long long>(flowDiagnostics.transmission_timeouts),
		static_cast<unsigned long long>(flowDiagnostics.response_timeouts),
		static_cast<unsigned long long>(flowDiagnostics.protocol_faults),
		static_cast<unsigned long long>(flowDiagnostics.max_outstanding_sensors),
		flowDiagnostics.transmission_pending ? 1 : 0,
		flowDiagnostics.sensor_outstanding ? 1 : 0,
		flowDiagnostics.feedback_established ? 1 : 0,
		static_cast<unsigned long long>(MAVLinkManager::getHILActuatorControlsGeneration()),
		static_cast<unsigned long long>(MAVLinkManager::hilActuatorControlsData.timestamp),
		static_cast<unsigned long long>(MAVLinkManager::hilActuatorControlsData.flags),
		static_cast<unsigned long long>(resampleDiagnostics.frames_captured),
		static_cast<unsigned long long>(resampleDiagnostics.split_frames),
		static_cast<unsigned long long>(resampleDiagnostics.samples_generated),
		static_cast<unsigned long long>(resampleDiagnostics.samples_consumed),
		resampleDiagnostics.pending_samples,
		resampleDiagnostics.max_pending_samples,
		static_cast<unsigned long long>(resampleDiagnostics.max_generated_interval_usec),
		static_cast<int>(resampleDiagnostics.fault),
		static_cast<unsigned long long>(actuatorAgeUsec),
		ConnectionManager::getPendingSendBytes());
	XPLMDebugString(buf);

	lastDiagnosticLogTime = currentSimTime;
	clearIntervalDiagnosticCounters();
}

float MyFlightLoopCallback(float inElapsedSinceLastCall, float inElapsedTimeSinceLastFlightLoop, int inCounter, void* inRefcon) {
	updateOperatorStartupView();
	if (!g_operatorCameraPoint) {
		captureOperatorCamera();
	}

	// CRITICAL FIX (January 2025): Non-blocking connection polling with timeout
	// Poll for incoming PX4 connection if socket is waiting
	static float waitElapsedTime = 0.0f;
	static bool wasWaitingForConnection = false;
	static int lastWaitLogBucket = -1;
	static const float CONNECTION_TIMEOUT = 60.0f;  // PX4 can be between simulator TCP retry attempts

	if (ConnectionManager::isWaitingForConnection()) {
		if (!wasWaitingForConnection) {
			waitElapsedTime = 0.0f;
			lastWaitLogBucket = -1;
			wasWaitingForConnection = true;
		}

		if (std::isfinite(inElapsedSinceLastCall) && inElapsedSinceLastCall > 0.0f) {
			waitElapsedTime += inElapsedSinceLastCall;
		}

		// Update HUD with current wait time
		ConnectionStatusHUD::updateStatus(
			ConnectionStatusHUD::Status::WAITING,
			"Start PX4 SITL to connect",
			waitElapsedTime
		);

		const int waitLogBucket = static_cast<int>(waitElapsedTime) / 5;
		if (waitLogBucket > 0 && waitLogBucket != lastWaitLogBucket) {
			lastWaitLogBucket = waitLogBucket;
			char waitBuf[192];
			snprintf(waitBuf, sizeof(waitBuf),
				"px4xplane: Waiting for PX4 SITL TCP connection on port 4560 for %.1fs\n",
				waitElapsedTime);
			XPLMDebugString(waitBuf);
		}

		// Timeout after the configured wait window.
		if (waitElapsedTime > CONNECTION_TIMEOUT) {
			XPLMDebugString("px4xplane: Connection timeout after 60s\n");

			ConnectionManager::setLastMessage(
				"Connection timeout. Is PX4 running? Click Connect to retry.");
			XPLMSpeakString("Connection timeout");

			// Update HUD to show timeout
			ConnectionStatusHUD::updateStatus(
				ConnectionStatusHUD::Status::TIMEOUT,
				"Is PX4 SITL running?"
			);

			// Auto-disconnect to allow retry
			ConnectionManager::disconnect();
			waitElapsedTime = 0.0f;
			wasWaitingForConnection = false;
			lastWaitLogBucket = -1;
			return -1.0f;
		}

		// Try to accept connection (non-blocking)
		ConnectionManager::tryAcceptConnection();

		// If still waiting, return and try next frame
		if (!ConnectionManager::isConnected()) {
			return -1.0f;
		}

		if (ConfigManager::operatorViewOnConnect && applyAutomaticOperatorView()) {
			debugLog("Automatic Operator View applied on SITL connection");
		}

		// Connection succeeded - reset wait timer and update HUD
		ConnectionStatusHUD::updateStatus(
			ConnectionStatusHUD::Status::CONNECTED,
			gActuatorFeedbackEnabled
				? "Ready to fly - bounded sensor flow"
				: "WARNING: connected with unsafe async sensor flow"
		);
		waitElapsedTime = 0.0f;
		wasWaitingForConnection = false;
		lastWaitLogBucket = -1;
	} else {
		waitElapsedTime = 0.0f;  // Reset when not waiting
		wasWaitingForConnection = false;
		lastWaitLogBucket = -1;

		// Hide HUD when not connecting
		if (!ConnectionManager::isConnected()) {
			ConnectionStatusHUD::updateStatus(ConnectionStatusHUD::Status::DISCONNECTED);
		}
	}

	// Ensure we're connected before proceeding with sensor data
	if (!ConnectionManager::isConnected()) return -1.0f;

	// Notify HUD that we're actively connected (for FPS monitoring)
	ConnectionStatusHUD::notifyConnected();

	// Get current simulation time (frame-rate independent!)
	float currentSimTime = XPLMGetDataf(XPLMFindDataRef("sim/time/total_flight_time_sec"));
	recordFrameTiming(currentSimTime, inElapsedSinceLastCall);
	DataRefManager::SIM_Timestep =
		(std::isfinite(inElapsedSinceLastCall) && inElapsedSinceLastCall > 0.0f)
		? inElapsedSinceLastCall : 0.0f;

	if (isSimPausedOrStalled(currentSimTime, inElapsedSinceLastCall)) {
		handleSimPausedOrStalled(currentSimTime, inElapsedSinceLastCall);
		observeSensorFlow();
		if (handleSensorFlowFaultIfNeeded()) {
			return -1.0f;
		}
		return -1.0f;
	}
	resumeAfterSimPause(currentSimTime);

	// Check for simulation restart
	if (currentSimTime < lastFlightTime) {
		if (ConnectionManager::isConnected()) {
			toggleEnable();
		}
		// Reset all timing trackers on simulation restart
		lastSensorSendTime = 0.0f;
		lastGpsSendTime = 0.0f;
		lastStateQuatSendTime = 0.0f;
		lastRcSendTime = 0.0f;
		lastDiagnosticLogTime = 0.0f;
	}

	// Consume and apply the response to the previous sensor update before sending
	// another one. X-Plane still advances freely, so this is flow control rather
	// than strict physics lockstep.
	observeSensorFlow();
	if (!ConnectionManager::isConnected()) {
		return -1.0f;
	}
	const uint64_t wallTimeUsec = monotonicTimeUsec();
	if (handleSensorFlowFaultIfNeeded()) {
		return -1.0f;
	}
	DataRefManager::overrideActuators();

	bool sensorSentThisFrame = false;

	const bool actuatorFeedback = gActuatorFeedbackEnabled;
	const bool sensorCaptureDue =
		(currentSimTime - lastSensorSendTime) >= TARGET_SENSOR_PERIOD;

	if (actuatorFeedback) {
		if (sensorCaptureDue) {
			const uint64_t frameTimestampUsec = TimestampProvider::getTimestampUsec();
			const HILSensorSample frameSample = MAVLinkManager::captureHILSensorSample(0);
			if (!gHILSensorResampler.appendFrame(frameTimestampUsec, frameSample)) {
				handleSensorResamplerFaultIfNeeded();
				return -1.0f;
			}

			recordSendTiming(lastSensorSendTime, currentSimTime,
				TARGET_SENSOR_PERIOD, gSensorTimingDiagnostics);
			lastSensorSendTime = currentSimTime;
		}

		if (!drainScheduledHILSensorSamples(sensorSentThisFrame)) {
			return -1.0f;
		}

		// Apply the newest response produced by any same-frame safety substeps.
		DataRefManager::overrideActuators();
	} else if (sensorCaptureDue &&
		gHILSensorFlowController.canSendSensor(wallTimeUsec)) {
		const auto sensorSend = MAVLinkManager::sendHILSensor(0);
		if (!sensorSend) {
			return -1.0f;
		}

		gHILSensorFlowController.markSensorQueued(
			MAVLinkManager::getHILActuatorControlsGeneration(),
			sensorSend.timestamp_usec,
			sensorSend.completion_token,
			wallTimeUsec);
		gHILSensorFlowController.observeTransmission(
			ConnectionManager::isSendComplete(sensorSend.completion_token),
			wallTimeUsec);
		recordSendTiming(lastSensorSendTime, currentSimTime,
			TARGET_SENSOR_PERIOD, gSensorTimingDiagnostics);
		++diagnosticSensorCount;
		sensorSentThisFrame = true;
		lastSensorSendTime = currentSimTime;
	}
	if (handleSensorFlowFaultIfNeeded()) {
		return -1.0f;
	}

	const bool secondaryMessagesAllowed = !actuatorFeedback ||
		(sensorSentThisFrame && !gHILSensorResampler.hasPending());

	// Keep secondary sensor timestamps behind the primary PX4 clock update when
	// actuator-feedback flow control is waiting for a response.
	if (secondaryMessagesAllowed && (currentSimTime - lastGpsSendTime) >= TARGET_GPS_PERIOD) {
		recordSendTiming(lastGpsSendTime, currentSimTime, TARGET_GPS_PERIOD, gGpsTimingDiagnostics);
		MAVLinkManager::sendHILGPS();
		diagnosticGpsCount++;
		lastGpsSendTime = currentSimTime;
	}

	// Optional: Send state quaternion data (10 Hz)
	if (secondaryMessagesAllowed && (currentSimTime - lastStateQuatSendTime) >= TARGET_STATE_QUAT_PERIOD) {
		recordSendTiming(lastStateQuatSendTime, currentSimTime, TARGET_STATE_QUAT_PERIOD, gStateTimingDiagnostics);
		MAVLinkManager::sendHILStateQuaternion();
		diagnosticStateCount++;
		lastStateQuatSendTime = currentSimTime;
	}

	// Optional: Send RC data (10 Hz)
	if (secondaryMessagesAllowed && (currentSimTime - lastRcSendTime) >= TARGET_RC_PERIOD) {
		recordSendTiming(lastRcSendTime, currentSimTime, TARGET_RC_PERIOD, gRcTimingDiagnostics);
		MAVLinkManager::sendHILRCInputs();
		diagnosticRcCount++;
		lastRcSendTime = currentSimTime;
	}


	ConnectionManager::flushSendQueue();
	logBridgeDiagnostics(currentSimTime, inElapsedSinceLastCall, inCounter);

	lastFlightTime = currentSimTime;

	// Return -1.0f to be called EVERY FRAME (most robust for frame-rate independence)
	// This ensures the plugin works correctly at any X-Plane FPS (30-150+)
	// Message rates are controlled by simulation time, not callback frequency
	return -1.0f;
}









PLUGIN_API void XPluginStop(void) {
	// Unregister the flight loop callback
	if (ConnectionManager::isConnectionActiveOrWaiting()) {
		toggleEnable();
	}

	releaseCustomCamera();
	unregisterCameraCommands();
	if (toggleEnableCmd) {
		XPLMUnregisterCommandHandler(toggleEnableCmd, toggleEnableHandler, 1, (void*)0);
		toggleEnableCmd = nullptr;
	}

	XPLMUnregisterFlightLoopCallback(MyFlightLoopCallback, NULL);

	// Cleanup UI systems
	UIHandler::cleanup();
	ConnectionStatusHUD::cleanup();

	if (g_window) {
		XPLMDestroyWindow(g_window);
		g_window = nullptr;
	}

	destroyChildMenus();
	if (g_menu_id) {
		XPLMDestroyMenu(g_menu_id);
		g_menu_id = nullptr;
	}

#if IBM
	ConnectionManager::cleanupWinSock();
	XPLMDebugString("px4xplane: WinSock cleaned up\n");
#endif
	// ...
	XPLMDebugString("px4xplane: Plugin stopped\n");
}

PLUGIN_API int XPluginEnable(void) {
	g_enteringCameraVR = false;
	resetOperatorStartupView();
	XPLMDebugString("px4xplane: Plugin enabled\n");
	return 1;
}

PLUGIN_API void XPluginDisable(void) {
	if (ConnectionManager::isConnectionActiveOrWaiting()) {
		resetFlightLoopTimers();
		ConnectionManager::disconnect();
	}
	releaseCustomCamera();
	g_operatorCameraPoint.reset();
	ConnectionStatusHUD::updateStatus(ConnectionStatusHUD::Status::DISCONNECTED);
	updateMenuItems();
	XPLMDebugString("px4xplane: Plugin disabled\n");
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID inFromWho, int inMessage, void* inParam) {
	if (inFromWho != XPLM_PLUGIN_XPLANE) {
		return;
	}
	if (inMessage == XPLM_MSG_ENTERED_VR) {
		g_enteringCameraVR = true;
		releaseCustomCamera();
	} else if (inMessage == XPLM_MSG_EXITING_VR) {
		g_enteringCameraVR = false;
	}
	const bool userPlaneChanged = (inMessage == XPLM_MSG_PLANE_LOADED ||
		inMessage == XPLM_MSG_PLANE_UNLOADED) && inParam == nullptr;
	if (userPlaneChanged || inMessage == XPLM_MSG_AIRPORT_LOADED) {
		releaseCustomCamera();
		resetOperatorStartupView();
	}
}
