#pragma once
#include "drive_interface.h" // position_t
#include "defs/constante.h"
#include "defs/structs.hpp"

class Arduino;

// Can gripper face `face` (gate, tower, wall1-4) pick up a new stone, given
// which faces currently hold one? The face must be empty, and a back wall only
// after the gate on the same side is holding a stone (wall3 needs the tower,
// wall4 the gate).
bool gripperAvailable(int face, const bool held[GRIPPER_COUNT]);

class ActuatorsControl {
    public:
        ActuatorsControl(Arduino& arduino);
        void setPumpState(bool state, int pumpIdx);
        void setElectroState(bool state, int electroIdx);
        bool moveServoAndWait(int servo, int target, int speed);
        bool deployBackGripper(bool state);
        bool moveColumnsElevator(int level);
        bool homeActuators();
        void enableActuators();
        void disableActuators();

    private:
        Arduino& arduino;
        int lastServoTarget[SERVO_COUNT];
};

// A controllable actuator face. Walls, towers and gates share it
class ActuatorFace {
    public:
        typedef struct {
                int pumpIdx;
                int electroIdx[3];
                int servoIdx[3];
        } actuatorsIdx_t;

        ActuatorFace(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuators)
            : offset(offset), idx(idx), actuators(actuators) {}
        virtual ~ActuatorFace() = default;

        StoneObject stones[3]; // carrying marks a stone present on the face
        position_t stoneOffsets[3] = {}; // robot-frame layout offsets, set when a build rotates
        bool disabled = false; // true when the face has no actuator wired (skip it)
        position_t offset;
        void setStone(int index, bool value) { stones[index].carrying = value; }
        void clearStones() {
            for (int i = 0; i < 3; i++) {
                stones[i].carrying = false;
                stoneOffsets[i] = {0.0, 0.0, 0.0};
            }
        }
        void fillStones() {
            for (int i = 0; i < 3; i++) {
                stones[i] = StoneObject{};
                stones[i].carrying = true;
                stoneOffsets[i] = {0.0, 0.0, 0.0};
            }
        }
        bool hasAnyStone() const {
            for (int i = 0; i < 3; i++)
                if (stones[i].carrying) return true;
            return false;
        }

        bool releaseStone(int index);
        bool grabStone();
        bool enableElectro(int index);
        bool disableElectro(int index);
        bool enableAllElectro();
        bool disableAllElectro();
        bool dropStone(int index);
        bool dropAllStonesAndWait();
        bool dropOneStoneAndWait(int index);
        bool rotate(int position);

        virtual bool home() = 0;
        virtual void shapeCarriedStones() {}

    protected:
        actuatorsIdx_t idx; // pins for the servo, pump and electro of each face
        ActuatorsControl& actuators;

    private:
        static constexpr unsigned long RELEASE_WAIT_MS = 200;

        int rotateSequenceStep = 0;
        int dropAllStep = 0;
        unsigned long dropAllStartTime = 0;
};

class Wall : public ActuatorFace {
    public:
        Wall(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuators)
            : ActuatorFace(idx, offset, actuators) {}
        bool home() override;
};

class Tower : public ActuatorFace {
    public:
        Tower(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuators)
            : ActuatorFace(idx, offset, actuators) {}
        bool home() override;
        void shapeCarriedStones() override;
};

class Gate : public ActuatorFace {
    public:
        Gate(actuatorsIdx_t idx, position_t offset, ActuatorsControl& actuators)
            : ActuatorFace(idx, offset, actuators) {}
        bool home() override;
        void shapeCarriedStones() override;
};
