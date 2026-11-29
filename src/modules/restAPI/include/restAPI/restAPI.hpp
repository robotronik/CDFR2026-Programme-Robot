#pragma once

class Robot;

class RestAPI {
    public:
        explicit RestAPI(Robot* robot);
        ~RestAPI() = default;

        void start();
        void stop();

    private:
        Robot* robot;
};
