#ifndef _LOGGER_
#define _LOGGER_

#include <FS.h>
#include <SD.h>

#include "../kalmanFilter/KalmanFilter.hpp"

#define SD_CS 6

class Logger
{
private:
    uint8_t buffer[8192];
    size_t idx = 0;
    File logFile;

    void writeBuffer();
    String getNextFilename(const String prefix, const String ext);

public:
    void initializeSDCard();
    void closeSDCard();
    void logData(
        const kf::DataPoint &aoaData,
        const int &event = 0);
};

#endif
