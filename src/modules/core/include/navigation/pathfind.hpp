// Plans paths around the table. The path math is in PathfindEngine.hpp.

#pragma once

#include <array>
#include <chrono>
#include <vector>

#include "defs/structs.hpp" // quarry_t, wallZone_t, position_t
#include "navigation/PathfindEngine.hpp"
#include "utils/json.hpp"

class Robot;

// What an obstacle slot represents, so the JSON export can name it for the
// display. A gate is built in a wall zone and is drawn as a wall.
enum class ObstacleType { QuarryStone,
                          LooseStone,
                          Wall,
                          Tower,
                          Corner,
                          Opponent };

class Pathfind;
// Obstacles and the last planned path, for the web display.
void to_json(json& out, const Pathfind& pathfind);

class Pathfind {
    public:
        explicit Pathfind(Robot& robot);

        // Reads the table state and the carried stones and rebuilds the
        // obstacles. Call once per control tick.
        void updateWorld();

        // Plans a path, or returns 0 when unreachable. `path` holds at least
        // PATHFIND_MAX_POINTS entries; `length` is filled in millimetres.
        int plan(position_t start, position_t goal, position_t path[], double& length);
        // Best of several goals using one shared search, then refined exactly.
        int planBest(position_t start, const position_t goals[], int goalCount, position_t path[],
                     double& length, int& chosen);
        // Every goal planned exactly; `targetStones[i]` is the stone goal i takes.
        int planBestExact(position_t start, const position_t goals[], const position_t targetStones[],
                          int goalCount, position_t path[], double& length, int& chosen);
        // Drive cost used to rank goals: length plus the spin to the goal heading.
        static double goalCost(double length, double startHeading, double goalHeading);

        bool takePose(int face, position_t stone, int side, position_t& out,
                      position_t* grab = nullptr, bool check_available = true);
        void resetTakePoseRefusals() const;
        void takePoseRefusals(int& offTable, int& unreachable, int& blocked) const;

        friend void to_json(json& out, const Pathfind& pathfind);

    private:
        // Result of planning one goal with the exact footprint and heading DP.
        struct GoalPlan {
                bool have = false;
                pf::PlanOutput plan{};
                std::array<double, pf::PATHFIND_MAX_POINTS> headings{};
                double gap = -planner::kInf;
                bool goalBlocked = false;
        };

        // The shape phases planOneGoal walks: normal driving clearance (widening
        // on a graze), contact clearance, then a heading-independent disc.
        enum class Attempt { Driving,
                             Contact,
                             Disc };

        void rebuildObstacles();
        void addObstacle(position_t center, double xExtent, double yExtent, double angleDeg,
                         ObstacleType type);
        void addCornerZones();

        pf::Polygon attemptShape(Attempt kind, double goalHeading) const;
        double attemptOffset(Attempt kind, double extra) const;

        GoalPlan planOneGoal(const position_t& start, const position_t& goal,
                             std::chrono::steady_clock::time_point deadline =
                                 std::chrono::steady_clock::time_point::max());
        int planOrderedGoals(position_t start, const position_t goals[], const int order[],
                             int orderCount, position_t path[], double& length, int& chosen);

        Robot& robot_;
        // Grippers that currently hold a stone, derived from the actuator faces.
        std::array<bool, GRIPPER_COUNT> grippers_{};
        planner::PlanInput input_;
        pf::Footprint footprint_;
        std::vector<pf::Polygon> raw_;
        bool carrying_ = false;
        std::array<ObstacleType, planner::kMaxShapes> obstacleType_{};
        // Last planned path, kept for toJson().
        planner::PlanOutput last_{};
        std::array<double, pf::PATHFIND_MAX_POINTS> lastHeadings_{};
        // Take-pose refusal counters (diagnostics).
        mutable int refusedOffTable_ = 0;
        mutable int refusedUnreachable_ = 0;
        mutable int refusedBlocked_ = 0;
};
