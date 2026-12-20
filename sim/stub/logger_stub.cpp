// Host-sim Logger stub: the real Logger.cpp pulls FreeRTOS portMUX. Only
// Logger::console is referenced at link time (by never-called debug printers).
#include "Logger.h"
#include <cstdarg>

void Logger::console(const char *, ...) {}
