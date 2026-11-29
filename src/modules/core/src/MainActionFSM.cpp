#include <string>
#include "actions/MainActionFSM.hpp"
#include "Robot.hpp"
#include "actions/Strategy/ExempleStrat.hpp"
#include "actions/VirtualAction.hpp"
#include "actions/VirtualStrategy.hpp"
#include "utils/logger.hpp"

ActionFSM::ActionFSM(Robot* robot, TableState* tableState)
    : robotControl(robot), tableState(tableState) {
    // The FSM owns the strategies (and, through them, the actions).
    strategies_.push_back(std::make_unique<ExempleStrat>(tableState, robot));
    currentStrategy_ = strategies_.front().get();
    Reset();
}

ActionFSM::~ActionFSM() {}

void ActionFSM::Reset() {
    if (currentStrategy_ != nullptr) {
        // Resume the strategy if it had been stopped (stop()).
        // NB: if the strategy needs to rebuild its action pool (cf.
        // ExempleStrat::reset()), the caller must do it explicitly;
        // VirtualStrategy does not require this method.
        currentStrategy_->resume();
    }
    currentAction = nullptr;
}

/*
    Main loop: pick the best action to run (if none is running) then run it.
    TODO: one action at a time for now; parallelism could be considered.
*/
bool ActionFSM::RunFSM() {
    // Select a new action: at startup, or while running the temporary action
    // (the strategy is then re-polled every tick to see if it offers better).
    // Reassigning the same action does not restart the timer: it is the same
    // execution carrying on.
    if (currentAction == nullptr || currentAction == currentStrategy_->tempAction()) {
        VirtualAction* best = SetBestAction();
        if (best != currentAction) {
            currentAction = best;
            actionStartTime = _millis();
        }
    }

    if (currentAction == nullptr) {
        // No action to run: no strategy attached, or no temporary action
        // available either.
        return false;
    }

    ReturnFSM ret = currentAction->run();

    if (ret == ReturnFSM::Done) {
        // Action completed: record how long it actually took.
        // durationDB.record(currentAction->getNom(), _millis() - actionStartTime);
        currentAction = SetBestAction();
        actionStartTime = _millis();
    } else if (ret == ReturnFSM::Error) {
        currentAction = SetBestAction();
        actionStartTime = _millis();
    }

    return false;
}

/*
    Wrapper to pick the best action to run.
    Lets us add modes such as endless mode.
*/
VirtualAction* ActionFSM::SetBestAction() {
    // ENDLESSMODE
    if (isEndlessMode) {
        if (_millis() > tableState->startTime + 50000) tableState->startTime = _millis();
    }

    /************************** ASK THE CURRENT STRATEGY *************************/
    if (currentStrategy_ != nullptr) {
        // Non-owning pointer: the action stays owned by the strategy; the FSM
        // never frees it.
        VirtualAction* best = currentStrategy_->bestAction();
        if (best != nullptr) {
            LOG_GREEN_INFO("ActionFSM: running strategy action '",
                           best->getNom().c_str(), "'");
            return best;
        }
        // bestAction() returned nullptr: strategy stopped (stop()) or no action
        // available. Fall back to waiting below.
    }

    /************************** OTHERWISE, WAIT *************************/
    if (currentStrategy_ == nullptr) return nullptr;
    return currentStrategy_->tempAction();
}

std::string ActionFSM::strategyName() const {
    return currentStrategy_ ? currentStrategy_->getNom() : std::string();
}

std::vector<std::string> ActionFSM::strategyNames() const {
    std::vector<std::string> names;
    for (const auto& strategy : strategies_)
        if (strategy)
            names.push_back(strategy->getNom());
    return names;
}

bool ActionFSM::hasStrategy(const std::string& name) const {
    for (const auto& strategy : strategies_)
        if (strategy && strategy->getNom() == name)
            return true;
    return false;
}

void ActionFSM::switchStrategy(const std::string& name) {
    if (currentStrategy_ && name == currentStrategy_->getNom()) return;
    for (const auto& strategy : strategies_) {
        if (strategy && strategy->getNom() == name) {
            LOG_INFO("Strategy switch detected");
            currentStrategy_ = strategy.get();
            // Drop the running action: it belongs to the previous strategy.
            currentAction = nullptr;
            return;
        }
    }
}

void ActionFSM::requestStrategy(const std::string& name) {
    std::lock_guard<std::mutex> lock(requestMutex_);
    requestedStrategy_ = name;
    hasStrategyRequest_ = true;
}

void ActionFSM::updateStrategyRequests() {
    std::string requested;
    bool hasRequest = false;
    {
        std::lock_guard<std::mutex> lock(requestMutex_);
        hasRequest = hasStrategyRequest_;
        requested = requestedStrategy_;
        hasStrategyRequest_ = false;
    }
    if (hasRequest)
        switchStrategy(requested);
}
