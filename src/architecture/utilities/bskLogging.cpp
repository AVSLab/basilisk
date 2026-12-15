/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

/// \cond DO_NOT_DOCUMENT

#include "architecture/utilities/bskLogging.h"
#include <cstddef>
#include <stdarg.h>
#include <stdexcept>
#include <stdio.h>
#include <string>

logLevel_t LogLevel = BSK_DEBUG;

namespace {
#if defined(__clang__) || defined(__GNUC__)
__attribute__((format(printf, 1, 0)))
#endif
std::string formatLogMessage(const char* info, va_list args)
{
    char buffer[MAX_LOGGING_LENGTH];
    va_list firstPass;
    va_copy(firstPass, args);
    const int required = vsnprintf(buffer, sizeof(buffer), info, firstPass);
    va_end(firstPass);
    if (required < 0) {
        return "Failed to format Basilisk log message.";
    }
    const auto length = static_cast<std::size_t>(required);
    if (length < sizeof(buffer)) {
        return buffer;
    }

    // A truncated message can split a UTF-8 character and mask the original error in Python.
    std::string message(length, '\0');
    if (vsnprintf(message.data(), message.size() + 1, info, args) != required) {
        return "Failed to format Basilisk log message.";
    }
    return message;
}
}

/*! This method sets the default logging verbosity
    @param logLevel
 */
void setDefaultLogLevel(logLevel_t logLevel)
{
    LogLevel = logLevel;
}

/*! This method gets the default logging verbosity */
logLevel_t getDefaultLogLevel()
{
    return LogLevel;
}

/*! This method prints the default logging verbosity */
void printDefaultLogLevel()
{
    std::map<int, const char*> logLevelMap{
        { 0, "BSK_DEBUG" }, { 1, "BSK_INFORMATION" }, { 2, "BSK_WARNING" }, { 3, "BSK_ERROR" }, { 4, "BSK_SILENT" }
    };
    const char* defaultLevelStr = logLevelMap[LogLevel];
    printf("Default Logging Level: %s\n", defaultLevelStr);
}

/*! The constructor initialises the logger for a module and uses default verbostiy level for logging */
BSKLogger::BSKLogger()
{
    // Default print verbosity
    this->_logLevel = getDefaultLogLevel();
}

/*! The constructor initialises the logger for a module and uses a user defined verbostiy level for logging
    @param logLevel
 */
BSKLogger::BSKLogger(logLevel_t logLevel)
{
    this->_logLevel = logLevel;
}

/*! This method changes the logging verbosity after construction
 */
void BSKLogger::setLogLevel(logLevel_t logLevel)
{
    this->_logLevel = logLevel;
}

/*! This method reads the current logging verbosity */
void BSKLogger::printLogLevel()
{
    const char* currLevelStr = this->logLevelMap[this->_logLevel];
    printf("Current Logging Level: %s\n", currLevelStr);
}

/*! Get the current log level value */
int BSKLogger::getLogLevel()
{
    return this->_logLevel;
}

/*! This method logs information. The current behavior is to simply print out the message and the targeted logging
   level. This should be the main method called in user code.
    @param targetLevel
    @param info
*/
void BSKLogger::bskLog(logLevel_t targetLevel, const char* info, ...)
{
    const char* targetLevelStr = this->logLevelMap[targetLevel];
    va_list args;
    va_start(args, info);
    std::string formatMessage = formatLogMessage(info, args);
    va_end(args);

    // Raise an error that swig can pipe to python
    if (targetLevel == BSK_ERROR) {
        throw BasiliskError(formatMessage);
    }
    // Otherwise, print the message accordingly
    if (targetLevel >= this->_logLevel) {
        printf("%s: %s\n", targetLevelStr, formatMessage.c_str());
        if (targetLevel >= BSK_WARNING) {
            // Warnings (and above) are alerts, so flush immediately. When stdout
            // is not a terminal (redirected to a file or pipe, or captured by a
            // test harness) it is fully buffered, so a warning would otherwise sit
            // in the C runtime buffer until the buffer fills or the process exits
            // -- it could be lost on a crash or appear far out of order. Flushing
            // here keeps warnings visible and makes them observable to tests.
            fflush(stdout);
        }
    }
}

/*! This method logs a fatal error and raises a BasiliskError.
    This should be used in C++ code paths that do not return after the error.
    @param info
*/
BSK_NORETURN void BSKLogger::bskError(const char* info, ...)
{
    va_list args;
    va_start(args, info);
    std::string formatMessage = formatLogMessage(info, args);
    va_end(args);

    throw BasiliskError(formatMessage);
}

/*! Section contains C interfacing to C++ object */
EXTERN BSKLogger* _BSKLogger(void)
{
    return new BSKLogger();
}

EXTERN void _BSKLogger_d(BSKLogger* bskLogger)
{
    delete bskLogger;
}

/*! This method reads the current logging verbosity */
EXTERN void _printLogLevel(BSKLogger* bskLogger)
{
    bskLogger->printLogLevel();
}

/*! This method changes the logging verbosity after construction
    @param bskLogger
    @param logLevel
 */
EXTERN void _setLogLevel(BSKLogger* bskLogger, logLevel_t logLevel)
{
    bskLogger->setLogLevel(logLevel);
}

/*! This method logs information. The current behavior is to simply print out the message and the targeted logging
   level. This should be the main method called in user code.
*/
EXTERN void _bskLog(BSKLogger* bskLogger, logLevel_t logLevel, const char* info)
{
    bskLogger->bskLog(logLevel, "%s", info);
}

/*! Log through the C++ logger without allowing an exception to cross the C ABI.

    :param bskLogger: borrowed Basilisk logger; null disables logging
    :param logLevel: requested logging level
    :param info: preformatted message text
    :returns: zero on success and nonzero when the C++ logger throws
 */
EXTERN int _bskLogNoThrow(BSKLogger* bskLogger, logLevel_t logLevel, const char* info) BSK_NOEXCEPT
{
    if (bskLogger == nullptr) {
        return 0;
    }

    try {
        bskLogger->bskLog(logLevel, "%s", info == nullptr ? "" : info);
    } catch (...) {
        return -1;
    }
    return 0;
}

EXTERN_NORETURN void _bskError(BSKLogger* bskLogger, const char* info)
{
    bskLogger->bskError("%s", info == nullptr ? "" : info);
}

/// \endcond
