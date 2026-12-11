#pragma once

#include "drive_interface.h"

class DriveControl : private drive_interface {
    public:
        DriveControl() = default;
        ~DriveControl();

        // Checks the drive protocol version and resets the state. Returns false
        // on failure.
        bool init();

        // Read only
        position_t target{};
        position_t position{};
        position_t velocity{};
        position_t acceleration{};
        bool is_enabled = false;
        bool is_slow_mode = false;

        // Follows the path, true when the goal is reached
        bool drive(position_t pos[], int n, bool is_slow_mode = false, bool complete_stop = true);

        // Updates the motion and target
        void update();

        void enable();
        void disable();
        void setBrakeState(bool brake);

        void setGreenLed(bool status);
        void setRedLed(bool status);

        void setCoordinates(position_t pos);
        position_t getPosition(){ return position; }

        void logStatus();

        // True while the wheels are slipping (e.g. pushing against a wall).
        bool getSlip();

        void stopMotion();

        void setLinearScalar(float scalar);
        float getLinearScalar();

        void setAngularScalar(float scalar);
        float getAngularScalar();

        void setOffset(position_t offset);
        position_t getOffset();

        void reset();

    private:
        void sendVelocityTarget(bool arrive_mode, double vx, double vy, double va,
                                double accel, double angular_accel, const position_t& goal);
};
