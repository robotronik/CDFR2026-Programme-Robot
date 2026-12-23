#include "restAPI/restAPI.hpp"
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <net/if.h>

#include "Robot.hpp"
#include "utils/logger.hpp"
#include "TableState.hpp"
#include "i2c/Arduino.hpp"
#include "lidar/Lidar.hpp"
#include "navigation/navigation.hpp"
#include "navigation/pathfind.hpp" // for to_json(Pathfind)
#include "vision/Cam.hpp" // for vision functions
#include "manual_mode.hpp" // for manual mode functions

#include <crow.h>
#include "utils/json.hpp" // For handling JSON
using json = nlohmann::json;

#define API_PORT 80

RestAPI::RestAPI(Robot& robot)
    : robot(robot) {}

static crow::response serveFile(const std::string& path);
static std::string getContentType(const std::string& path);

static std::vector<std::string> getLocalIPv4Addresses() {
    std::vector<std::string> ips;
    ifaddrs* ifaddr = nullptr;
    if (getifaddrs(&ifaddr) == -1 || !ifaddr) {
        return ips;
    }

    for (ifaddrs* ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
        if (!ifa->ifa_addr) continue;
        if (ifa->ifa_addr->sa_family != AF_INET) continue;
        if (ifa->ifa_flags & IFF_LOOPBACK) continue;

        char buffer[INET_ADDRSTRLEN];
        void* addr_ptr = &reinterpret_cast<sockaddr_in*>(ifa->ifa_addr)->sin_addr;
        if (inet_ntop(AF_INET, addr_ptr, buffer, sizeof(buffer)) != nullptr) {
            ips.emplace_back(buffer);
        }
    }

    freeifaddrs(ifaddr);
    return ips;
}

static crow::SimpleApp app;

// Error reply with a JSON body, so every failure path looks the same.
static crow::response jsonError(int code, const std::string& message) {
    json response;
    response["message"] = message;
    return crow::response(code, response.dump(4));
}

static crow::response jsonMessage(const std::string& message) {
    json response;
    response["message"] = message;
    return crow::response(response.dump(4));
}

// Parses the request body into `out`; returns false when it is not valid JSON.
static bool parseBody(const crow::request& req, json& out) {
    out = json::parse(req.body, nullptr, false);
    return !out.is_discarded();
}

// Reads x/y/a from the request, keeping the current value for absent fields.
static position_t readRequestedPosition(const json& req_data, const position_t& current) {
    position_t pos = current;
    if (req_data.contains("x")) pos.x = req_data["x"];
    if (req_data.contains("y")) pos.y = req_data["y"];
    if (req_data.contains("a")) pos.a = req_data["a"];
    return pos;
}

void RestAPI::start() {
    LOG_INFO("Starting API Server on port ", API_PORT);

    // ------------------------------- HTML Pages -------------------------------

    // Define a simple route for the root endpoint
    CROW_ROUTE(app, "/")
    ([this]() {
        return serveFile("html/index.html");
    });

    // Define a simple route for the display page
    CROW_ROUTE(app, "/display")
    ([this]() {
        return serveFile("html/display.html");
    });

    // Define a simple route for the lidar page
    CROW_ROUTE(app, "/lidar")
    ([this]() {
        return serveFile("html/lidar.html");
    });

    // Define a simple route for the lidar page
    CROW_ROUTE(app, "/logs")
    ([this]() {
        return serveFile("html/logs.html");
    });

    // Define a simple route for the navbar
    CROW_ROUTE(app, "/navbar.html")
    ([this]() {
        return serveFile("html/navbar.html");
    });

    // Define a simple route for robot page
    CROW_ROUTE(app, "/robot")
    ([this]() {
        return serveFile("html/robot.html");
    });

    // Define a simple route for the control page
    CROW_ROUTE(app, "/control")
    ([this]() {
        return serveFile("html/control.html");
    });

    // Define a simple route for the camera page
    CROW_ROUTE(app, "/camera")
    ([this]() {
        return serveFile("html/camera.html");
    });

    // ------------------------------- GET Routes -------------------------------

    // Define a route for a simple GET request that returns the status
    CROW_ROUTE(app, "/get_status")
    ([this]() {
        json response;
        response["status"] = static_cast<int>(robot.state());

        return crow::response(response.dump(4));
    });

    // Define a route for a simple GET request that returns the position
    CROW_ROUTE(app, "/get_pos")
    ([this]() {
        json response;
        response["pos"] = (position_t)robot.drive.position;

        return crow::response(response.dump(4));
    });

    // Define a route for a simple GET request that returns all of the information
    CROW_ROUTE(app, "/get_global")
    ([this]() {
        json response;
        response["status"] = static_cast<int>(robot.state());
        response["robot"] = robot;
        response["table"] = robot.table;

        json limitedAbsoluteLidarData = json::array();

        // Add the first robot.sensor.lidar.count elements to the new array
        for (int i = 0; i < robot.sensor.lidar.count; ++i) {
            limitedAbsoluteLidarData.push_back({{"x", robot.sensor.lidar.data[i].x}, {"y", robot.sensor.lidar.data[i].y}});
        }
        response["lidar"] = limitedAbsoluteLidarData;
        json current_navigation_path;
        robot.navigation.pathJson(current_navigation_path);
        response["navigation"] = current_navigation_path;
        response["target_pos"] = (position_t)robot.drive.target;
        response["pos"] = (position_t)robot.drive.position;
        // Obstacles and the planned path, for the web display.
        json pathfinding;
        to_json(pathfinding, robot.pathfind);
        response["pathfinding"] = pathfinding;

        return crow::response(response.dump());
    });

    // Define a route for a simple GET request that returns the lidar data
    CROW_ROUTE(app, "/get_lidar")
    ([this]() {
        json response;

        json limitedLidarData = json::array();

        // Add the first lidar_count elements to the new array
        for (int i = 0; i < robot.sensor.lidar.count; ++i) {
            limitedLidarData.push_back(robot.sensor.lidar.data[i]);
        }
        response["data"] = limitedLidarData;
        return crow::response(response.dump());
    });

    // Define a route for a simple GET request that returns the general data
    CROW_ROUTE(app, "/get_robot")
    ([this]() {
        json response;
        response["robot"] = robot;
        response["time"] = (robot.table.startTime == 0) ? 0 : (_millis() - robot.table.startTime);
        response["strategy"] = robot.actions.strategyName();
        response["runid"] = log_main_get_id();
        return crow::response(response.dump(4));
    });

    // Define a route that returns the names of the available strategies
    CROW_ROUTE(app, "/get_strategies")
    ([this]() {
        json strategies_json = json::array();
        for (const std::string& name : robot.actions.strategyNames())
            strategies_json.push_back(name);
        json response;
        response["strategies"] = strategies_json;
        return crow::response(response.dump());
    });

    // Define a route to return the local IP address(es)
    CROW_ROUTE(app, "/get_ip")
    ([this]() {
        json response;
        auto ips = getLocalIPv4Addresses();
        if (ips.empty()) {
            response["ip"] = "127.0.0.1";
            response["ips"] = json::array();
        } else {
            response["ip"] = ips.front();
            response["ips"] = ips;
        }
        return crow::response(response.dump(4));
    });

    CROW_ROUTE(app, "/get_log")
    ([this]() {
        //std::string test = "\x1b[1;31mTESTTAPI\x1b[0m\x1b[2;37mFaint Gray\x1b[0m\x1b[3;34mItalic Blue\x1b[0m\x1b[4;32mUnderlined Green\x1b[0m\x1b[7;30;47mReverse Black on White\x1b[0m\n\ntest";
        std::string test = log_main_get_screen();
        json response;
        response["log"] = test;
        return crow::response(response.dump(4));
    });

    // Define a route for a simple GET request that returns all of the information from the arduino
    CROW_ROUTE(app, "/get_arduino")
    ([this]() {
        json response;
        response["message"] = "Failure to get Arduino data!";
        json stepper_pos = json::array();
        for (int i = 1; i <= 4; i++) {
            int32_t val;
            if (!robot.arduino.getStepper(val, i)) return crow::response(400, response.dump(4));
            stepper_pos.push_back({i, val});
        }
        json sensor_state = json::array();
        for (int i = 1; i <= 6; i++) {
            bool val;
            if (!robot.arduino.readSensor(i, val)) return crow::response(400, response.dump(4));
            sensor_state.push_back({i, val});
        }
        response["steppers_pos"] = stepper_pos;
        response["sensors_state"] = sensor_state;
        response["message"] = "Success to fetch Arduino data";
        return crow::response(response.dump(4));
    });

    // Obstacles and the last planned path (replaces the old grid costmap).
    CROW_ROUTE(app, "/get_pathfinding")
    ([this]() {
        json response;
        to_json(response, robot.pathfind);
        return crow::response(response.dump());
    });

    // --------------------------- Camera Routes ---------------------------

    // Game elements (ArUco id 13 markers) seen by the camera, as full poses on
    // the table. Placed from the camera's own localisation when it has one,
    // otherwise from the robot's known position.
    CROW_ROUTE(app, "/objects")
    ([this]() {
        position_t camera_pos = {0.0, 0.0, 0.0};
        if (!robot.sensor.cam.getLocalisation(camera_pos)) {
            camera_pos = robotToCamera(robot.drive.position);
        }
        const std::vector<GameElement> elements = robot.sensor.cam.getGameElements(camera_pos);
        json objects = json::array();
        for (const GameElement& element : elements) {
            objects.push_back(json{{"x", element.x}, {"y", element.y}, {"z", element.z}, {"roll", element.roll}, {"pitch", element.pitch}, {"yaw", element.yaw}});
        }
        json response;
        response["objects"] = objects;
        crow::response res(response.dump());
        res.set_header("Content-Type", "application/json");
        return res;
    });

    // Latest camera localisation, converted to the robot's frame.
    CROW_ROUTE(app, "/position")
    ([this]() {
        position_t camera_pos = {0.0, 0.0, 0.0};
        json response;
        if (robot.sensor.cam.getLocalisation(camera_pos)) {
            const position_t robot_pos = cameraToRobot(camera_pos);
            response["object"] = json{{"x", robot_pos.x}, {"y", robot_pos.y}, {"a", robot_pos.a}};
        } else {
            response["object"] = nullptr;
        }
        crow::response res(response.dump());
        res.set_header("Content-Type", "application/json");
        return res;
    });

    // Starts/stops the camera capture thread.
    CROW_ROUTE(app, "/start")
    ([this]() {
        robot.sensor.cam.start();
        json response;
        response["message"] = "Camera started";
        return crow::response(response.dump());
    });

    CROW_ROUTE(app, "/stop")
    ([this]() {
        robot.sensor.cam.stop();
        json response;
        response["message"] = "Camera stopped";
        return crow::response(response.dump());
    });

    // Latest captured frame as a JPEG.
    CROW_ROUTE(app, "/preview")
    ([this]() {
        std::vector<uchar> jpeg;
        if (!robot.sensor.cam.getPreview(jpeg))
            return jsonError(503, "No preview available");
        crow::response res(200, std::string(jpeg.begin(), jpeg.end()));
        res.set_header("Content-Type", "image/jpeg");
        return res;
    });

    // Latest captured frame as a JPEG, without the marker overlay.
    CROW_ROUTE(app, "/preview_raw")
    ([this]() {
        std::vector<uchar> jpeg;
        if (!robot.sensor.cam.getRawPreview(jpeg))
            return jsonError(503, "No preview available");
        crow::response res(200, std::string(jpeg.begin(), jpeg.end()));
        res.set_header("Content-Type", "image/jpeg");
        return res;
    });

    // Camera settings (exposure compensation, contrast, brightness)
    CROW_ROUTE(app, "/camera_settings").methods(crow::HTTPMethod::GET)([this]() {
        json response;
        response["exposure_value"] = robot.sensor.cam.getExposureValue();
        response["contrast"] = robot.sensor.cam.getContrast();
        response["brightness"] = robot.sensor.cam.getBrightness();
        return crow::response(200, response.dump());
    });

    CROW_ROUTE(app, "/camera_settings").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");
        if (req_data.contains("exposure_value") && req_data["exposure_value"].is_number()) {
            robot.sensor.cam.setExposureValue(req_data["exposure_value"].get<float>());
        }
        if (req_data.contains("contrast") && req_data["contrast"].is_number()) {
            robot.sensor.cam.setContrast(req_data["contrast"].get<float>());
        }
        if (req_data.contains("brightness") && req_data["brightness"].is_number()) {
            robot.sensor.cam.setBrightness(req_data["brightness"].get<float>());
        }
        json response;
        response["message"] = "Camera settings updated";
        response["exposure_value"] = robot.sensor.cam.getExposureValue();
        response["contrast"] = robot.sensor.cam.getContrast();
        response["brightness"] = robot.sensor.cam.getBrightness();
        return crow::response(200, response.dump());
    });

    // ------------------------------- POST Routes -------------------------------

    // Define a route for a POST request that accepts a color as JSON data (0:None, 1:Blue, 2:Yellow)
    CROW_ROUTE(app, "/set_color").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        const int req_color_value = req_data["color"].get<int>();

        if (req_color_value < static_cast<int>(TeamColor::None) ||
            req_color_value > static_cast<int>(TeamColor::Yellow))
            return jsonError(400, "Invalid Request Color");
        const TeamColor req_color = static_cast<TeamColor>(req_color_value);
        if (robot.state() == RobotState::Run)
            return jsonError(400, "Cannot change the color in the current state");

        robot.requestColor(req_color);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request that accepts a strategy to apply
    CROW_ROUTE(app, "/set_strat").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        std::string req_strat = req_data["strat"];

        if (!robot.actions.hasStrategy(req_strat))
            return jsonError(400, "Invalid Strategy Request");
        if (robot.state() == RobotState::Run)
            return jsonError(400, "Cannot change the strategy in the current state");

        robot.actions.requestStrategy(req_strat);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request that sets the manual control mode
    CROW_ROUTE(app, "/set_manual_control_mode").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        bool req_value = req_data["value"];
        if (req_value && robot.state() != RobotState::WaitStart && robot.state() != RobotState::Calibration)
            return jsonError(400, "Cannot enter manual mode when not in WAITSTART or CALIBRATION");
        if (!req_value && robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot exit manual mode when not in MANUAL");

        manual_ctrl = req_value;
        return jsonMessage("Successful");
    });

    // Define a route for a POST request that sets the robot position coordinates
    CROW_ROUTE(app, "/set_coordinates").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot change the coordinates when not in MANUAL mode");

        const position_t pos = readRequestedPosition(req_data, robot.drive.position);
        robot.drive.setCoordinates(pos);
        robot.navigation.goTo(pos, false);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request that sets a target position
    CROW_ROUTE(app, "/set_target_coordinates").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot change the coordinates when not in MANUAL mode");

        const position_t pos = readRequestedPosition(req_data, robot.drive.position);
        LOG_INFO("Manual ctrl : Requested set_target_coordinates, x=", pos.x, " y=", pos.y, " a=", pos.a);
        robot.navigation.goTo(pos, false);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request that sets a target position using Astarts
    CROW_ROUTE(app, "/set_target_coordinates_Astart").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot change the coordinates when not in MANUAL mode");

        const position_t pos = readRequestedPosition(req_data, robot.drive.position);
        LOG_INFO("Manual ctrl : Requested set_target_coordinates_Astart, x=", pos.x, " y=", pos.y, " a=", pos.a);
        robot.navigation.goTo(pos, true);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request that move by a certain amount in mm
    CROW_ROUTE(app, "/set_move").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot move when not in MANUAL mode");

        double req_value = req_data["value"];

        double newXvalue = robot.drive.position.x + cos(robot.drive.position.a * DEG_TO_RAD) * req_value;
        double newYvalue = robot.drive.position.y + sin(robot.drive.position.a * DEG_TO_RAD) * req_value;

        LOG_INFO("Manual ctrl : Requested set_move, value=", req_value);

        position_t pos = {newXvalue, newYvalue, robot.drive.position.a};
        robot.navigation.goTo(pos);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to rotate by a certain amount in degrees
    CROW_ROUTE(app, "/set_rotate").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot rotate when not in MANUAL mode");

        int req_value = req_data["value"];

        // TODO
        position_t pos = {robot.drive.position.x, robot.drive.position.y, robot.drive.position.a + req_value};
        robot.navigation.goTo(pos);

        LOG_INFO("Manual ctrl : Requested set_rotate, value=", req_value);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to rotate a servo to a certain value
    CROW_ROUTE(app, "/set_servo").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot rotate servo when not in MANUAL mode");

        if (manual_currentFunc != nullptr)
            return jsonError(400, "Another action is currently running, cannot execute the requested action");

        int req_value = req_data["value"];
        int req_id = req_data["id"];
        int req_speed = req_data["speed"];

        // The move is executed from the main loop, not from the API thread.
        manual_currentFunc = [this, req_id, req_value, req_speed] {
            return robot.actuators.moveServoAndWait(req_id, req_value, req_speed);
        };

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to rotate a stepper to a certain value
    CROW_ROUTE(app, "/set_stepper").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot rotate stepper when not in MANUAL mode");

        int req_value = req_data["value"];
        int req_id = req_data["id"];

        robot.arduino.moveStepper(req_value, req_id);

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to enable/disable a pump
    CROW_ROUTE(app, "/set_pump").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot control a pump when not in MANUAL mode");
        if (!req_data.contains("id") || !req_data.contains("state"))
            return jsonError(400, "Missing pump id or state");

        const int req_id = req_data["id"];
        const bool req_state = req_data["state"];
        if (req_id < PUMP_ID_MIN || req_id > PUMP_ID_MAX)
            return jsonError(400, "Pump id out of range");
        if (manual_currentFunc != nullptr)
            return jsonError(400, "Another action is currently running, cannot execute the requested action");

        // Run from the main control loop, like the other manual actions, so the
        // I2C bus is not driven from the HTTP thread.
        manual_currentFunc = [this, req_id, req_state] {
            robot.actuators.setPumpState(req_state, req_id);
            return true;
        };

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to enable/disable an electrovalve
    CROW_ROUTE(app, "/set_ev").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot control an electrovalve when not in MANUAL mode");
        if (!req_data.contains("id") || !req_data.contains("state"))
            return jsonError(400, "Missing electrovalve id or state");

        const int req_id = req_data["id"];
        const bool req_state = req_data["state"];
        if (req_id < EV_ID_MIN || req_id > EV_ID_MAX)
            return jsonError(400, "Electrovalve id out of range");
        if (manual_currentFunc != nullptr)
            return jsonError(400, "Another action is currently running, cannot execute the requested action");

        // Run from the main control loop, like the other manual actions, so the
        // I2C bus is not driven from the HTTP thread.
        manual_currentFunc = [this, req_id, req_state] {
            robot.actuators.setElectroState(req_state, req_id);
            return true;
        };

        return jsonMessage("Successful");
    });

    // Define a route for a POST request to test action functions
    CROW_ROUTE(app, "/test_action").methods(crow::HTTPMethod::POST)([this](const crow::request& req) {
        json req_data;
        if (!parseBody(req, req_data))
            return jsonError(400, "Invalid JSON");

        if (robot.state() != RobotState::Manual)
            return jsonError(400, "Cannot test actions when not in MANUAL mode");
        if (manual_currentFunc != nullptr)
            return jsonError(400, "Another action is currently running, cannot execute the requested action");

        std::string req_value = req_data["value"];

        // Face-specific actions run on the face chosen on the control page.
        const int req_face = req_data.value("face", 0);
        if (req_face < 0 || req_face >= GRIPPER_COUNT)
            return jsonError(400, "Invalid actuator face");
        ActuatorFace* face = robot.actuatorFaces[req_face];

        if (req_value == "GrabStone")
            manual_currentFunc = [face] {
                face->grabStone();
                face->fillStones();
                return true;
            };
        else if (req_value == "DropAllStones")
            manual_currentFunc = [face] { return face->dropAllStonesAndWait(); };
        else if (req_value == "TowerInitial")
            manual_currentFunc = [face] { return face->rotate(0); };
        else if (req_value == "TowerPosition")
            manual_currentFunc = [face] { return face->rotate(1); };
        else if (req_value == "GraalPosition")
            manual_currentFunc = [face] { return face->rotate(2); };
        else if (req_value == "DeployBackGripper")
            manual_currentFunc = [this] { return robot.actuators.deployBackGripper(true); };
        else if (req_value == "RetractBackGripper")
            manual_currentFunc = [this] { return robot.actuators.deployBackGripper(false); };
        else if (req_value != "Test")
            return jsonError(400, "Invalid action requested");

        return jsonMessage("Successful");
    });

    // Stops the match: the robot moves to its Fin state.
    CROW_ROUTE(app, "/stop_robot").methods(crow::HTTPMethod::POST)([this](const crow::request&) {
        robot.requestStop();
        return jsonMessage("Successful");
    });

    // ------------------------------- Routes for serving files -------------------------------

    // Route for serving SVG and PNG files
    CROW_ROUTE(app, "/assets/<string>")
        .methods(crow::HTTPMethod::GET)([this](const std::string& filename) {
            return serveFile("html/assets/" + filename);
        });

    // Route for serving css files
    CROW_ROUTE(app, "/css/<string>")
        .methods(crow::HTTPMethod::GET)([this](const std::string& filename) {
            return serveFile("html/css/" + filename);
        });
    // Route for serving js files
    CROW_ROUTE(app, "/js/<string>")
        .methods(crow::HTTPMethod::GET)([this](const std::string& filename) {
            return serveFile("html/js/" + filename);
        });

    // Route for serving the favicon ico files
    CROW_ROUTE(app, "/favicon.ico")
    ([this]() {
        return serveFile("html/favicon.ico");
    });

    // Set the port and run the app with 2 threads.
    // signal_clear() stops crow from installing its own SIGINT handler, which
    // would otherwise steal Ctrl-C from the main loop.
    app.loglevel(crow::LogLevel::Warning);
    app.signal_clear().port(API_PORT).concurrency(2).run();
}

void RestAPI::stop() {
    app.stop();
    LOG_INFO("Stopped API Server");
}
// Serves a file from disk with its Content-Type, or a 404. Binary read so that
// images work as well as HTML/CSS/JS.
static crow::response serveFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);

    if (!file) {
        return crow::response(404, "File not found");
    }

    std::stringstream buffer;
    buffer << file.rdbuf();

    crow::response res{buffer.str()};
    res.set_header("Content-Type", getContentType(path));
    res.set_header("Cache-Control", "public, max-age=3600");
    return res;
}

// Content-Type from the file extension.
static std::string getContentType(const std::string& path) {
    std::string extension = path.substr(path.find_last_of(".") + 1);
    if (extension == "css") {
        return "text/css";
    } else if (extension == "js") {
        return "application/javascript";
    } else if (extension == "svg") {
        return "image/svg+xml";
    } else if (extension == "png") {
        return "image/png";
    } else if (extension == "ico") {
        return "image/x-icon";
    } else if (extension == "html") {
        return "text/html";
    } else {
        return "text/plain";  // Default to plain text
    }
}
