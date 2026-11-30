#pragma once
#include <string>
#include <memory>
#include <vector>
#include <unordered_map>

#include "actions/VirtualAction.hpp"
#include "drive_interface.h"

class VirtualStrategy {
protected:
    bool isActive = false;

    std::unordered_map<std::string, std::pair<float, std::unique_ptr<VirtualAction>>> possible_actions;
    /* To add an action to the pool, in the constructor (or buildPossibleActions): */
    /*
    *    possible_actions.emplace(
    *        "ActionName",                            // must match action->name
    *        std::make_pair(1.0f, std::make_unique<WaitAction>())
    *    );
    */

public:
    std::string name;

    virtual ~VirtualStrategy() = default;

    /* Select the best action in the pool and return a NON-OWNING pointer to
       it: the action stays owned by the strategy (it remains in the pool) and
       can therefore be replayed several times. An action remains a candidate
       as long as available() >= 0. Returns nullptr if no action is available. */
    virtual VirtualAction* bestAction() = 0;

    virtual position_t startingPosition() = 0;
    virtual position_t finishingPosition() = 0;

    void stop(){ isActive = false; }
    void resume(){ isActive = true; }

    /* Re-arm the strategy and resume it; may rebuild (and destroy) the actions. */
    virtual void reset(){ resume(); }

    /* Temporary ("wait") action to run when the strategy has nothing left to
       offer. The action stays owned by the strategy: the FSM only gets a
       pointer and must never free it. May return nullptr if the strategy does
       not provide one. */
    virtual VirtualAction* tempAction() = 0;

    /* Look up an action in the pool by name, without removing it.
       Returns nullptr if absent. */
    VirtualAction* findAction(const std::string& name) const {
        auto it = possible_actions.find(name);
        if (it == possible_actions.end()) return nullptr;
        return it->second.second.get();
    }

    /* Remove from the pool and return (ownership transfer) the action named
       `name`, or nullptr if absent. Useful to re-offer a specific action after
       a ReturnFSM::Done, for example. */
    std::unique_ptr<VirtualAction> extractAction(const std::string& name) {
        auto it = possible_actions.find(name);
        if (it == possible_actions.end()) return nullptr;
        std::unique_ptr<VirtualAction> action = std::move(it->second.second);
        possible_actions.erase(it);
        return action;
    }

    const std::unordered_map<std::string, std::pair<float, std::unique_ptr<VirtualAction>>>& available() const {
        return possible_actions;
    }

};