#pragma once
#include "mat/matTypes.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

// Field mat client: polls GET /objects on a background thread and keeps the last
// table. The main loop never blocks; it only reads the latest snapshot.
class Mat {
    public:
        static const std::string MAT_OBJECTS_PATH;

        Mat() = default;
        // Joins the background thread if it is still running.
        ~Mat();

        // Owns a thread: not copyable/movable.
        Mat(const Mat&) = delete;
        Mat& operator=(const Mat&) = delete;

        // Starts the background thread (once); non-blocking. Returns true if the
        // mat is reachable right now.
        bool start();
        // Stops the background thread and sends GET /stop.
        void stop();
        // Copies the latest table received, without any network call.
        bool latest(MatTableData& data);
        // Blocking GET /objects (tests / tools).
        bool fetchTable(MatTableData& data);
        // True if the last table received is fresh, without any network call.
        bool ready();

    private:
        // Polls the mat until stop() is requested.
        void workerLoop();
        // True if the last table received is still fresh. `mutex` must be held.
        bool isFreshLocked() const;

        std::mutex mutex;
        std::condition_variable wake;   // wakes the background thread on stop()
        std::thread worker;
        bool runRequested = false;
        MatTableData lastData;          // last table received
        bool hasData = false;
        std::chrono::steady_clock::time_point stamp;
};
