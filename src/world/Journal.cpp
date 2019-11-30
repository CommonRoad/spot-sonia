//
// Singleton Journal class for debug operations
//

#include "Journal.h"
#include <iostream>
#include <string>

Journal *Journal::journal = nullptr;

Journal *Journal::getJournal() {
    if (journal == nullptr) {
        journal = new Journal();
    }
    return journal;
}

// Log operations
void Journal::clearLogsList() { logs_list.clear(); }

std::string Journal::getLog(int index) {
    std::string log;
    try {
        log = logs_list[index];
    } catch (const std::out_of_range &e) {
        addLog("Array is out of bounds when accessing with index.");
    }
    return log;
}

void Journal::addLog(const std::string &new_log, bool show) {
    if (debugMode) {
        logs_list.push_back(new_log);

        // By default, it prints the logs
        if (show) {
            std::cout << new_log << std::endl;
        }
    }
}

std::vector<std::string> Journal::getLogsList() { return logs_list; }

void Journal::displayLogs() {
    for (int i = 0; i < logs_list.size(); i++) {
        std::cout << logs_list[i] << std::endl;
    }
}

// Debug options
void Journal::setDebugMode(bool flag) { debugMode = flag; }
bool Journal::checkDebugMode() { return debugMode; }
