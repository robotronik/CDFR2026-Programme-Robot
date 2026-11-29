#include "mat/mat.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "utils/httplib.h"
#include "utils/logger.hpp"

#ifndef MAT_HOST
#define MAT_HOST "192.168.0.135"
#endif
#ifndef MAT_PORT
#define MAT_PORT 5000
#endif
// Period at which the background thread refreshes the table.
#ifndef MAT_POLL_PERIOD_MS
#define MAT_POLL_PERIOD_MS 100
#endif
// Beyond this age, the last table received is considered stale.
#ifndef MAT_STALE_MS
#define MAT_STALE_MS 120
#endif

const std::string Mat::MAT_OBJECTS_PATH = "/objects";

namespace {

// Short timeouts: the background thread must not stay blocked if the mat is absent.
constexpr int CONNECT_TIMEOUT_US = 50 * 1000;   // 50 ms
constexpr int READ_TIMEOUT_US = 150 * 1000;     // 150 ms

const std::string MAT_URL = std::string(MAT_HOST) + ":" + std::to_string(MAT_PORT);
constexpr auto POLL_PERIOD = std::chrono::milliseconds(MAT_POLL_PERIOD_MS);
constexpr auto STALE_PERIOD = std::chrono::milliseconds(MAT_STALE_MS);

void configure(httplib::Client& cli) {
    cli.set_connection_timeout(0, CONNECT_TIMEOUT_US);
    cli.set_read_timeout(0, READ_TIMEOUT_US);
    cli.set_write_timeout(0, READ_TIMEOUT_US);
}

struct HttpGet {
        bool ok = false;
        std::string error;
};

HttpGet get(httplib::Client& cli, const std::string& path, json& response) {
    auto res = cli.Get(path.c_str());

    if (!res) {
        return {false, "no response"};
    }
    if (res->status != 200) {
        return {false, "HTTP error " + std::to_string(res->status)};
    }
    try {
        response = json::parse(res->body);
    } catch (const json::parse_error& e) {
        return {false, std::string("JSON parse error: ") + e.what()};
    }
    return {true, {}};
}

}  // namespace

Mat::~Mat() {
    stop();
}

bool Mat::isFreshLocked() const {
    return hasData && std::chrono::steady_clock::now() - stamp <= STALE_PERIOD;
}

// Only the (re)connection, the connection loss and the failure of the very
// first attempt are logged (never the later retries).
void Mat::workerLoop() {
    httplib::Client cli(MAT_URL);
    configure(cli);

    bool connected = false;
    bool firstAttemptDone = false;
    while (true) {
        json response;
        const HttpGet objects = get(cli, Mat::MAT_OBJECTS_PATH, response);

        std::unique_lock<std::mutex> lock(mutex);
        if (runRequested == false) {
            break;
        }
        if (objects.ok) {
            lastData = parseMatTableData(response);
            hasData = true;
            stamp = std::chrono::steady_clock::now();
        }
        lock.unlock();

        if (objects.ok && !connected) {
            LOG_GREEN_INFO("MAT connected");
            connected = true;
        } else if (!objects.ok && connected) {
            LOG_ERROR("MAT lost: ", objects.error);
            connected = false;
        } else if (!objects.ok && !connected && !firstAttemptDone) {
            LOG_ERROR("MAT not reachable at startup (", MAT_URL, "), retrying in background: ",
                      objects.error);
            firstAttemptDone = true;
        }

        lock.lock();
        wake.wait_for(lock, POLL_PERIOD, [this] { return !runRequested; });
    }

    // The HTTP client belongs to this thread only: /stop is sent here.
    if (connected) {
        json response;
        const HttpGet stop = get(cli, "/stop", response);
        if (stop.ok && response.is_object()) {
            LOG_INFO("MAT stopped successfully");
        } else {
            LOG_ERROR("Failed to stop MAT: ", stop.ok ? "unexpected response" : stop.error);
        }
    }
}

bool Mat::start() {
    std::lock_guard<std::mutex> lock(mutex);

    if (!worker.joinable()) {
        runRequested = true;
        worker = std::thread(&Mat::workerLoop, this);
    }
    return isFreshLocked();
}

void Mat::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex);
        runRequested = false;
    }
    wake.notify_all();

    if (worker.joinable()) {
        worker.join();
    }

    std::lock_guard<std::mutex> lock(mutex);
    hasData = false;
}

bool Mat::ready() {
    std::lock_guard<std::mutex> lock(mutex);
    return isFreshLocked();
}

bool Mat::latest(MatTableData& data) {
    std::lock_guard<std::mutex> lock(mutex);

    if (!isFreshLocked()) {
        return false;
    }
    data = lastData;
    return true;
}

bool Mat::fetchTable(MatTableData& data) {
    httplib::Client cli(MAT_URL);
    configure(cli);

    json response;
    const HttpGet result = get(cli, Mat::MAT_OBJECTS_PATH, response);
    if (!result.ok) {
        LOG_ERROR("MAT ", MAT_URL, Mat::MAT_OBJECTS_PATH, ": ", result.error);
        return false;
    }
    data = parseMatTableData(response);
    return true;
}
