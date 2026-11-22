#pragma once

#include <cstdint>

class Arduino {
   
public:
    Arduino() = default;

    // Opens the I2C link and checks the protocol version. Returns false on
    // failure; on desktop the Arduino is emulated (no-op success).
    bool init();

    // Functions return true if successfully executed
    // POW_EN drives every DCDC converter at once (servos, pumps and valves).
    void enablePower();
    void disablePower();
    void moveServo(int ServoID, int position);
    void moveServoSpeed(int ServoID, int position, int speed);
    bool getServo(int ServoID, int& position);
    bool readSensor(int SensorID, bool& value);
    bool setPump(int PumpID, bool state);
    bool setElectro(int ElectroID, bool state);

    // Steppers and the DC motor are not present on the 2027 Arduino board;
    // these methods are kept for API compatibility.
    void moveStepper(int32_t absPosition, int StepperID);
    void setStepperSpeed(int StepperID, int speed);
    void setStepper(int32_t absPosition, int StepperID);
    bool getStepper(int32_t& absPosition, int StepperID);
    void enableStepper(int StepperID);
    void disableStepper(int StepperID);
    void RGB_Solid(uint8_t R, uint8_t G, uint8_t B, int LED_ID = 1);
    void RGB_Blinking(uint8_t R, uint8_t G, uint8_t B, int LED_ID = 1);
    void RGB_Rainbow(int LED_ID = 1);
    void SetLidarPWM(uint8_t val);
    void moveMotorDC(uint8_t speed, bool forward);
    void stopMotorDC();

private:
    int i2cFile = -1;
    void setPower(bool power);
    void RGB(int LED_ID, uint8_t mode, uint8_t r, uint8_t g, uint8_t b);
};