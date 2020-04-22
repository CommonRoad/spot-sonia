//######################################################################################################################
// DESCRIPTION: Implementation of the class "Journal"
//######################################################################################################################

#include "Journal.h"
#include <iostream>
#include <string>

using std::lock_guard;

Journal *Journal::journal = nullptr;

/// \brief Getting static Journal instance
/// \returns Journal instance
Journal *Journal::getJournal() {
    if (journal == nullptr) {
        journal = new Journal();
    }
    return journal;
}

// Log operations
/// \brief Clearing log list for further new usage
void Journal::clearLogsList() { logsList.clear(); }

/// \brief Getting log message for given index
/// \param[in] Array index
/// \returns String message
std::string Journal::getLog(int index) {
    lock_guard<std::mutex> lk(journalMutex);
    std::string log;
    try {
        log = logsList[index];
    } catch (const std::out_of_range &e) {
        addLog("Array is out of bounds when accessing with index.");
    }
    return log;
}

/// \brief Adding a new log into log vector
/// \param[in] Log to be added
/// \param[in] Show is set to be true if log wants to be printed. ('True' by default.)
void Journal::addLog(const std::string &new_log, bool show) {
    lock_guard<std::mutex> lk(journalMutex);
    if (loggingMode) {
        logsList.push_back(new_log);

        // By default, it prints the logs
        if (show) {
            std::cout << new_log << std::endl;
        }
    }
}

/// \brief Getting the log vector
/// \returns Vector logs
std::vector<std::string> Journal::getLogsList() { return logsList; }

/// \brief Displaying all the logs in the vector
void Journal::displayLogs() {
    for (const auto &i : logsList) {
        std::cout << i << std::endl;
    }
}

// Debug options
/// \brief Setting debug mode
/// \param[in] Boolean flag to set debug mode
void Journal::setLoggingMode(bool flag) {
    loggingMode = flag;
    addLog("Logging mode of Journal set to " + std::to_string(loggingMode) + '.');
}

/// \brief Getting the debug mode value
/// \returns debugMode
bool Journal::checkLoggingMode() { return loggingMode; }
