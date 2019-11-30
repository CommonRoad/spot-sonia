//
// Singleton Journal class for debug operations
//

#ifndef SPOT_JOURNAL_H
#define SPOT_JOURNAL_H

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
    void setDebugMode(bool flag = false);
    bool checkDebugMode();

  private:
    // Constructor
    Journal() { debugMode = true; };
    // Preventing object creation
    Journal(Journal const &);
    void operator=(Journal const &);

    static Journal *journal;
    std::vector<std::string> logs_list;
    bool debugMode;
};

#endif // SPOT_JOURNAL_H
