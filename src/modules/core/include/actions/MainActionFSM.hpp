#pragma once
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "actions/VirtualAction.hpp"
#include "actions/VirtualStrategy.hpp"
#include "TableState.hpp"

class Robot;

class ActionFSM {
    public:
        ActionFSM(Robot* robot, TableState* tableState);
        ~ActionFSM();
        void Reset();
        bool RunFSM();

        bool isEndlessMode = false;

        // Active strategy (nullptr when none).
        VirtualStrategy* currentStrategy() const { return currentStrategy_; }

        // Strategy pool queries (used by the REST API).
        std::string strategyName() const;
        std::vector<std::string> strategyNames() const;
        bool hasStrategy(const std::string& name) const;

        // Thread-safe request from the API thread, applied on the main thread by
        // updateStrategyRequests().
        void requestStrategy(const std::string& name);
        void updateStrategyRequests();

    private:
        Robot* robotControl = nullptr;
        TableState* tableState = nullptr;

        // Determine and return the highest-priority action to run.
        VirtualAction* SetBestAction();
        void switchStrategy(const std::string& name);

        // The FSM owns the strategies, and through them the actions.
        std::vector<std::unique_ptr<VirtualStrategy>> strategies_;
        VirtualStrategy* currentStrategy_ = nullptr;

        // Action currently running. It belongs to currentStrategy_ (bestAction()
        // or tempAction()): the FSM does not own it and must never free it.
        VirtualAction* currentAction = nullptr;

        // Instant (_millis()) when currentAction started.
        unsigned long actionStartTime = 0;

        // Pending strategy request from the API thread (drained on the main
        // thread by updateStrategyRequests()).
        std::mutex requestMutex_;
        bool hasStrategyRequest_ = false;
        std::string requestedStrategy_;
};
