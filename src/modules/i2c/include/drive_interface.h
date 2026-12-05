#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define STRUCT_PACK __attribute__((__packed__))

typedef struct {
    bool is_error1:1;
    bool is_error2:1;
} STRUCT_PACK status_t;

typedef struct {
    double x = 0.0;
    double y = 0.0;
    double a = 0.0; // mm and degrees
} position_t;

typedef struct {
    float x, y, a; // mm and degrees
} STRUCT_PACK packed_position_t;

// Drive v2 target: global position goal and velocity target. The velocity's
// angle field is the target heading rate, allowing the heading to be ramped.
// The accel limits are Pi-chosen so the board carries no tuning constants.
typedef struct {
    packed_position_t pos; // Position target (mm, deg)
    packed_position_t vel; // Velocity target (mm/s, deg/s)
    uint16_t accel;        // Acceleration / deceleration limit (mm/s²)
    uint16_t angular_accel;// Angular acceleration limit (deg/s²)
    uint8_t arrive_mode;   // 0 = cruise, 1 = terminal capture to pos
} STRUCT_PACK target_t;

typedef struct {
    position_t pos, vel;
} motion_t;

typedef struct {
    packed_position_t pos, vel;
} STRUCT_PACK packed_motion_t;

typedef struct {
    double A, B, C;
} motor_t;

typedef struct {
    float A, B, C;
} STRUCT_PACK packed_motor_t;

// Increment this version number when the I2C protocol changes.
#define DRIVE_I2C_VERSION 0x03
#define DRIVE_I2C_ADRESS 42

#define CMD_GET_VERSION 0x01
#define CMD_SET_GREEN_LED 0x11
#define CMD_SET_RED_LED 0x12
#define CMD_GET_MOTION 0x21
#define CMD_SET_COORDINATES 0x22
#define CMD_GET_TARGET 0x23
#define CMD_SET_TARGET 0x24
#define CMD_DISABLE 0x31
#define CMD_ENABLE 0x32
#define CMD_CALIBRATE_OTOS 0x33
#define CMD_GET_CURRENT 0x41
#define CMD_GET_SPEED 0x42
#define CMD_SET_BRAKE_STATE 0x51
#define CMD_SET_MAX_TORQUE 0x52
#define CMD_GET_STATUS 0x61
#define CMD_GET_SLIP 0x62
#define CMD_GET_LINEAR_SCALAR 0x71
#define CMD_SET_LINEAR_SCALAR 0x72
#define CMD_GET_ANGULAR_SCALAR 0x73
#define CMD_SET_ANGULAR_SCALAR 0x74
#define CMD_GET_OFFSET 0x75
#define CMD_SET_OFFSET 0x76

class drive_interface
{
public:
    drive_interface();
    ~drive_interface();

    // I2C Commands
    uint8_t get_version();

    void set_green_led(bool status);
    void set_red_led(bool status);

    packed_motion_t get_motion();
    void set_coordinates(packed_position_t pos);

    packed_position_t get_target();
    void set_target(target_t target);

    void disable();
    void enable();

    // Calibrate the otos, takes around 800ms and should be called when the robot is stationary.
    void calibrate_otos();

    packed_motor_t get_current(); // in Amps
    packed_motor_t get_speed(); // in rps

    void set_brake_state(bool enable);

    void set_max_torque(double current); // in Amps

    void set_linear_scalar(float scalar);
    float get_linear_scalar();

    void set_angular_scalar(float scalar);
    float get_angular_scalar();

    void set_offset(position_t offset);
    position_t get_offset();
    
    status_t get_status();

    // True while the wheels are slipping (e.g. pushing against a wall).
    bool get_slip();
};

// Opens the drive controller I2C link. Returns false on failure; on desktop the
// drive is emulated (no-op success).
bool drive_interface_init();

// Generic pack: struct -> byte buffer
inline void pack(uint8_t* buffer, const void* src_struct, size_t size) {
    memcpy(buffer, src_struct, size);
}

// Generic unpack: byte buffer -> struct
inline void unpack(const uint8_t* buffer, void* dest_struct, size_t size) {
    memcpy(dest_struct, buffer, size);
}

inline void pack_vector_t(uint8_t* buffer, const position_t* src_struct) {
    packed_position_t packed_vector;
    packed_vector.x = src_struct->x;
    packed_vector.y = src_struct->y;
    packed_vector.a = src_struct->a;
    pack(buffer, &packed_vector, sizeof(packed_position_t));
}

inline position_t convertPackedToPosition(packed_position_t packedPos) {
    position_t pos;
    pos.x = packedPos.x;
    pos.y = packedPos.y;
    pos.a = packedPos.a;
    return pos;
}

inline packed_position_t convertPositionToPacked(position_t pos) {
    packed_position_t packedPos;
    packedPos.x = pos.x;
    packedPos.y = pos.y;
    packedPos.a = pos.a;
    return packedPos;
}

/*

    packed_motion_t motion = {
        .pos = {1.0, 2.0, 3.0},
        .vel = {4.0, 5.0, 6.0},
        .acc = {7.0, 8.0, 9.0}
    };

    uint8_t buffer[sizeof(packed_motion_t)];

    // Pack the struct into the buffer
    pack(buffer, &motion, sizeof(motion));

    // Unpack into a new struct
    packed_motion_t received;
    unpack(buffer, &received, sizeof(received));

    std::cout << "Received acc.a = " << received.acc.a << std::endl;
    
*/