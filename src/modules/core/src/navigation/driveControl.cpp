#include "navigation/driveControl.hpp"
#include "i2c/drive_interface_init.hpp"
#include "utils/logger.hpp"
#include "defs/structs.hpp"
#include <math.h>

#define MIN(a,b) (((a)<(b))?(a):(b))
#define MAX(a,b) (((a)>(b))?(a):(b))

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

void DriveControl::stopMotion() {
    target = position;
    velocity = {0,0,0};
    drive_interface::set_target(convertPositionToPacked(position));
}

void DriveControl::reset() {
    position = {0.0, 0.0, 0.0};
    velocity = {0.0, 0.0, 0.0};
    acceleration = {0.0, 0.0, 0.0};
    is_enabled = false;
    is_slow_mode = false;
    drive_interface::disable();
    drive_interface::set_target(convertPositionToPacked(target));
    drive_interface::set_coordinates(convertPositionToPacked(position));
    drive_interface::set_brake_state(false);
    drive_interface::set_max_torque(10.0);
}

// Returns true if done or point reached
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

    // Look ahead to avoid braking at every short path segment.
    int i = 0;
    double distance = position_distance(position, pos[0]);
    for (; i < n - 1 && distance < 180.0; ++i)
        distance += position_distance(pos[i], pos[i + 1]);
    position_t pos_target = pos[i];

    // Calculate position_speed with acceleration, top speed, and deceleration
    // Angular motion
    double angle_acceleration = (is_slow_mode ? 40.0 : 150.0); // deg/s
    double angle_top_speed   = (is_slow_mode ? 350.0 : 600.0); // deg/s

    double current_angular_velocity = fabs(velocity.a); // deg/s
    double angle_speed;
    
    const double final_error_heading = normalize_angle(pos[n-1].a - position.a);
    const double error_heading = normalize_angle(pos_target.a - position.a);
    
    angle_speed = MIN(current_angular_velocity + angle_acceleration, angle_top_speed);

    const double kP_ang = 10.0;  // Gain for angular speed (deg/s per deg error) (Defined in drive)
    pos_target.a = position.a + MIN(MAX(error_heading, -angle_speed/kP_ang), angle_speed/kP_ang);

    // Linear motion
    double position_acceleration = (is_slow_mode ? 60.0 : 300.0); // mm/s²
    double position_top_speed    =  (is_slow_mode ? 300.0 : 2000.0); // mm/s
    double current_linear_velocity = position_length(velocity); // mm/s
    double position_speed; // mm/s

    position_speed = MIN(current_linear_velocity + position_acceleration, position_top_speed);
    
    // Distance to final target
    double distance_to_target = position_distance(position, pos[n - 1]);

    position_t vec;
    vec.x = pos_target.x - position.x;
    vec.y = pos_target.y - position.y;
    position_normalize(vec);
    const double kP_lin = 4.0;   // Gain for linear speed (mm/s per mm error) (Defined in drive)
    vec.x *= position_speed / kP_lin;
    vec.y *= position_speed / kP_lin;
    if (position_distance(position, pos_target) > position_length(vec) && distance_to_target > 30.0) {
        pos_target.x = position.x + vec.x;
        pos_target.y = position.y + vec.y;
    }

    bool is_done_pos, is_done_ang;
    if (complete_stop){
        is_done_pos = distance_to_target < 5.0 && fabs(velocity.x) < 35.0 && fabs(velocity.y) < 35.0;
        is_done_ang = fabs(final_error_heading) < 1.0 && fabs(velocity.a) < 4.0;
    }else{
        is_done_pos = distance_to_target < 20.0 && fabs(velocity.x) < 200.0 && fabs(velocity.y) < 200.0;
        is_done_ang = fabs(final_error_heading) < 2.0 && fabs(velocity.a) < 40.0;
    }
        
    //LOG_DEBUG("Pos err: ", distance_to_target, "mm, Vel x: ", velocity.x, "mm/s, Vel y: ", velocity.y, "mm/s, Ang err: ", error_heading, "deg, Ang vel: ", fabs(velocity.a), "deg/s");
    //LOG_DEBUG("Current speed : ", position_length(velocity), "mm/s, Target speed: ", position_speed, "mm/s");
    //LOG_DEBUG("Current speed : ", fabs(velocity.a), "deg/s, Target speed: ", angle_speed, "deg/s");
    if (is_done_pos && is_done_ang){
        if (complete_stop){ // If came to a complete stop, set the robot's target to its actual position so it doesn't move more
            drive_interface::set_target(convertPositionToPacked(position));
            target = position; //Update Target
            //LOG_DEBUG("set the pos to x: ", position.x, " y: ", position.y, " a: ", position.a);
        }
        return true;
    }
    drive_interface::set_target(convertPositionToPacked(pos_target));
    target = pos_target; //Update Target

    return false; // Not done
}

void DriveControl::update() {
#ifndef __CROSS_COMPILE_ARM__
    // Desktop build: there is no drive controller, and the emulated I2C bus
    // returns zeros for every read. Refreshing here would wipe the position and
    // target set by the caller (test mode sets them to random poses), so keep
    // whatever is currently held.
    return;
#else
    // Get motion and target
    packed_motion_t mot = drive_interface::get_motion();
    position = convertPackedToPosition(mot.pos);
    velocity = convertPackedToPosition(mot.vel);
    target = convertPackedToPosition(drive_interface::get_target());
#endif
}

void DriveControl::setCoordinates(position_t pos) {
    position = pos;
    velocity = {0.0, 0.0, 0.0};
    acceleration = {0.0, 0.0, 0.0};
    drive_interface::set_coordinates(convertPositionToPacked(pos));
    drive_interface::set_target(convertPositionToPacked(pos));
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

void DriveControl::logStatus(){
    status_t status = drive_interface::get_status();
    if (status.is_error1)
        LOG_ERROR("Status 1 !");
    if (status.is_error2)
        LOG_ERROR("Status 2 !");
}