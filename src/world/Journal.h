// ######################################################################################################################
/// \file This file contains the Journal singleton class
/// \class Journal Journal.h
/// \brief Singleton-Class, that handles all log operations
///
///        An instance of Journal is created when it is requested by getJournal method.
///
///        Class has different methods for managing logs.
///
/// \author Batuhan Canlıtürk
/// \date 02.12.2019
#ifndef SPOT_JOURNAL_H
#define SPOT_JOURNAL_H

#include <mutex>
#include <string>
#include <vector>

class Journal {
  public:
    // Get singleton object Journal
    static Journal *getJournal();

    // Methods for log operations
    void clearLogsList();
    std::string getLog(int index);
    void addLog(const std::string &new_log, bool show = true);
    std::vector<std::string> getLogsList();
    void displayLogs();

    // Debug options
    void setLoggingMode(bool flag = false);
    bool checkLoggingMode();

  private:
    // mutex for access to Journal
    std::mutex journalMutex;

    // Constructor
    Journal() {
#ifdef DEBUG_CONFIG
        // Code is compiled in Debug Config
        loggingMode = true;
#endif
        addLog("Created Journal instance. Logging mode is " + std::to_string(loggingMode) + '.');
    };
    // Preventing object creation
    Journal(Journal const &);
    void operator=(Journal const &);

    static Journal *journal;
    std::vector<std::string> logsList;
    bool loggingMode{false};
};

#endif // SPOT_JOURNAL_H
