#pragma once
#include "drive_interface.h"

class Arduino;
class DriveControl;

class ActuatorsControl {
    public:
        ActuatorsControl(Arduino& arduino, DriveControl& drive);
        bool setPumpState(bool state, int pumpIdx);
        bool setElectroState(bool state, int electroIdx);
        bool moveServoAndWait(int servo, int target, int speed);
        bool moveColumnsElevator(int level);
        bool homeActuators();
        void enableActuators();
        void disableActuators();

    private:
        Arduino& arduino;
        DriveControl& drive;
        // Last command sent by moveServoAndWait(), to avoid resending it.
        int prevServo = -1;
        int prevTarget = -1;
};

// A controllable actuator face. Walls, towers and gates share the same
// stone/pump/electro/servo plumbing; each subclass only adds its homing.
class ActuatorFace {
    public:
        typedef struct {
                int pumpIdx;
                int electroIdx[3];
                int servoIdx[3];
        } actuatorsIdx_t;

        ActuatorFace(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuator)
            : offset(offset), idx(idx), actuator(actuator) {}
        virtual ~ActuatorFace() = default;

        bool stones[3] = {false, false, false}; // stones present on the face (true = present)
        // Position of this face relative to the robot centre.
        position_t offset;
        void setStone(int index, bool value) { stones[index] = value; }
        void clearStones() {
            for (int i = 0; i < 3; i++)
                stones[i] = false;
        }
        void fillStones() {
            for (int i = 0; i < 3; i++)
                stones[i] = true;
        }
        bool hasAnyStone() const {
            for (int i = 0; i < 3; i++)
                if (stones[i]) return true;
            return false;
        }

        bool releaseStone();
        bool grabStone();
        bool enableElectro();
        bool disableElectro();
        bool deployBackGripper(bool state);
        bool dropStone(int index);
        bool rotate(int position);

        virtual bool home() = 0;

    protected:
        actuatorsIdx_t idx; // pins for the servo, pump and electro of each face
        ActuatorsControl& actuator;
};

class Wall : public ActuatorFace {
    public:
        Wall(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuator)
            : ActuatorFace(idx, offset, actuator) {}
        bool home() override;
};

class Tower : public ActuatorFace {
    public:
        Tower(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuator)
            : ActuatorFace(idx, offset, actuator) {}
        bool home() override;
};

class Gate : public ActuatorFace {
    public:
        Gate(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuator)
            : ActuatorFace(idx, offset, actuator) {}
        bool home() override;
        bool flipBlock(int position);
};
