#pragma once

class Robot;

class RestAPI {
    public:
        RestAPI(Robot& robot);
        ~RestAPI() = default;

        void start();
        void stop();

    private:
        Robot& robot;
};
