#include "navigation/driveControl.hpp"
#include "utils/logger.hpp"
#include "defs/structs.hpp"
#include <algorithm>
#include <cmath>

namespace {

// --- Tunable parameters (the single source of truth; sent to the board) ---
constexpr double V_MAX = 1200.0;    // mm/s  (max cruise speed, near the wheel limit)
constexpr double A_MAX = 300.0;     // mm/s² (acceleration & deceleration limit)
constexpr double A_ANG_MAX = 150.0; // deg/s² (angular acceleration limit)

constexpr double SLOW_SPEED_FACTOR = 0.5; // slow mode: ~half max speed (carrying objects)
constexpr double SLOW_ACCEL_FACTOR = 0.4; // slow mode: gentler accel/decel (carrying objects)

// --- Fixed geometry / safety tolerances ---
constexpr double LOOKAHEAD = 180.0;    // mm (old look-ahead distance)
constexpr double CAPTURE_RADIUS = 80.0; // mm (hand off to the board's 250 Hz capture)
constexpr double POS_TOL = 5.0;        // mm (complete_stop: stay until settled)
constexpr double THETA_TOL = 1.0;      // deg
constexpr double PASS_POS_TOL = 20.0;  // mm (no complete_stop: report done earlier)
constexpr double PASS_THETA_TOL = 2.0; // deg
constexpr double STOP_VEL = 35.0;      // mm/s (complete_stop: settled linear speed)
constexpr double STOP_ANG_VEL = 4.0;   // deg/s
constexpr double PASS_VEL = 200.0;     // mm/s (no complete_stop: lenient)
constexpr double PASS_ANG_VEL = 40.0;  // deg/s

// Point `lookahead` mm along the polyline, starting from the robot.
position_t lookaheadPoint(const position_t& robot, const position_t* path, int n, double lookahead) {
    double px = robot.x;
    double py = robot.y;
    double remaining = lookahead;
    for (int i = 0; i < n; i++) {
        const double dx = path[i].x - px;
        const double dy = path[i].y - py;
        const double seg = std::hypot(dx, dy);
        if (seg > 1e-9 && seg >= remaining) {
            const double t = remaining / seg;
            return {px + dx * t, py + dy * t, 0.0};
        }
        remaining -= seg;
        px = path[i].x;
        py = path[i].y;
    }
    return {px, py, 0.0};
}

} // namespace

bool DriveControl::init() {
    if (!drive_interface_init()) {
        LOG_ERROR("Failed to open the drive interface");
        return false;
    }

    int version = drive_interface::get_version();

    if (version != DRIVE_I2C_VERSION) {
        LOG_ERROR("Protocol version mismatch, expected ", DRIVE_I2C_VERSION, " but got ", version);
        return false;
    } 
    LOG_GREEN_INFO("Protocol version ", version, " is compatible");

    reset();
    return true;
}
DriveControl::~DriveControl() {}

void DriveControl::sendVelocityTarget(bool arrive_mode, double vx, double vy, double va,
                                      double accel, double angular_accel, const position_t& goal) {
    target_t packet{};
    packet.vel.x = static_cast<float>(vx);
    packet.vel.y = static_cast<float>(vy);
    packet.vel.a = static_cast<float>(va);
    packet.pos.x = static_cast<float>(goal.x);
    packet.pos.y = static_cast<float>(goal.y);
    packet.pos.a = static_cast<float>(goal.a);
    packet.accel = static_cast<uint16_t>(std::lround(accel));
    packet.angular_accel = static_cast<uint16_t>(std::lround(angular_accel));
    packet.arrive_mode = arrive_mode ? 1 : 0;
    drive_interface::set_target(packet);
}

void DriveControl::stopMotion() {
    target = position;
    velocity = {0, 0, 0};
    sendVelocityTarget(false, 0.0, 0.0, 0.0, A_MAX, A_ANG_MAX, position);
}

void DriveControl::reset() {
    position = {0.0, 0.0, 0.0};
    velocity = {0.0, 0.0, 0.0};
    acceleration = {0.0, 0.0, 0.0};
    is_enabled = false;
    is_slow_mode = false;
    drive_interface::disable();
    drive_interface::set_coordinates(convertPositionToPacked(position));
    drive_interface::set_brake_state(false);
    drive_interface::set_max_torque(10.0);
}

// Pure-pursuit follow of the path, true when the goal is reached.
bool DriveControl::drive(position_t pos[], int n, bool slow_mode, bool complete_stop) {
    if (!is_enabled){
        LOG_WARNING("Not enabled");
        return false;
    }
    if (n <= 0){
        LOG_WARNING("No position given");
        return false;
    }
    is_slow_mode = slow_mode;
    // Without complete_stop, report done as soon as the goal is "good enough"
    // so the next action can start earlier (the board keeps settling meanwhile).
    const double pos_tol = complete_stop ? POS_TOL : PASS_POS_TOL;
    const double theta_tol = complete_stop ? THETA_TOL : PASS_THETA_TOL;
    const double vel_tol = complete_stop ? STOP_VEL : PASS_VEL;
    const double ang_vel_tol = complete_stop ? STOP_ANG_VEL : PASS_ANG_VEL;

    const double v_max = V_MAX * (slow_mode ? SLOW_SPEED_FACTOR : 1.0);
    const double a_max = A_MAX * (slow_mode ? SLOW_ACCEL_FACTOR : 1.0);
    const double a_ang = A_ANG_MAX * (slow_mode ? SLOW_ACCEL_FACTOR : 1.0);

    const position_t goal = pos[n - 1];

    // Terminal capture: the board finishes the last few cm at 250 Hz.
    const double dist_goal = position_distance(position, goal);
    const double heading_err = normalize_angle(goal.a - position.a);
    if (dist_goal <= CAPTURE_RADIUS) {
        sendVelocityTarget(true, 0.0, 0.0, 0.0, a_max, a_ang, goal);
        target = goal;
        const double speed = std::hypot(velocity.x, velocity.y);
        if (dist_goal <= pos_tol && std::fabs(heading_err) <= theta_tol &&
            speed <= vel_tol && std::fabs(velocity.a) <= ang_vel_tol)
            return true;
        return false;
    }

    // Look-ahead point along the path, drive toward it.
    const position_t look = lookaheadPoint(position, pos, n, LOOKAHEAD);
    double dx = look.x - position.x;
    double dy = look.y - position.y;
    double len = std::hypot(dx, dy);
    if (len < 1e-6) {
        dx = goal.x - position.x;
        dy = goal.y - position.y;
        len = std::hypot(dx, dy);
        if (len < 1e-6)
            len = 1.0;
    }
    dx /= len;
    dy /= len;

    // Cruise, braking for the goal so the hand-off is already slowed down.
    const double speed = std::min(v_max, std::sqrt(2.0 * a_max * dist_goal));

    target = goal;
    sendVelocityTarget(false, speed * dx, speed * dy, 0.0, a_max, a_ang, goal);

    return false; // Not done
}

void DriveControl::update() {
    // Get motion and target
    packed_motion_t mot = drive_interface::get_motion();
    position = convertPackedToPosition(mot.pos);
    velocity = convertPackedToPosition(mot.vel);
    target = convertPackedToPosition(drive_interface::get_target());
}

void DriveControl::setCoordinates(position_t pos) {
    position = pos;
    velocity = {0.0, 0.0, 0.0};
    acceleration = {0.0, 0.0, 0.0};
    drive_interface::set_coordinates(convertPositionToPacked(pos));
    sendVelocityTarget(false, 0.0, 0.0, 0.0, A_MAX, A_ANG_MAX, pos);
}

void DriveControl::enable(){
    is_enabled = true;
    setCoordinates(position);
    drive_interface::enable();
}

void DriveControl::disable(){
    is_enabled = false;
    drive_interface::disable();
}

void DriveControl::setBrakeState(bool brake){
    drive_interface::set_brake_state(brake);
}

void DriveControl::setGreenLed(bool status){
    drive_interface::set_green_led(status);
}

void DriveControl::setRedLed(bool status){
    drive_interface::set_red_led(status);
}


void DriveControl::setLinearScalar(float scalar){
    drive_interface::set_linear_scalar(scalar);
}

float DriveControl::getLinearScalar(){
    return drive_interface::get_linear_scalar();
}

void DriveControl::setAngularScalar(float scalar){
    drive_interface::set_angular_scalar(scalar);
}

float DriveControl::getAngularScalar(){
    return drive_interface::get_angular_scalar();
}

void DriveControl::setOffset(position_t offset){
    drive_interface::set_offset(offset);
}

position_t DriveControl::getOffset(){
    return drive_interface::get_offset();
}

bool DriveControl::getSlip(){
    return drive_interface::get_slip();
}

void DriveControl::logStatus(){
    status_t status = drive_interface::get_status();
    if (status.is_error1)
        LOG_ERROR("Status 1 !");
    if (status.is_error2)
        LOG_ERROR("Status 2 !");
}
