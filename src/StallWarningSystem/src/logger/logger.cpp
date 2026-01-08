
#include <Arduino.h>

#include "logger.hpp"
#include "../../globalDefines.h"

void Logger::writeBuffer()
{
    logFile.write(buffer, idx);
    logFile.flush();
    idx = 0;
}

String Logger::getNextFilename(const String prefix, const String ext)
{
    for (int i = 0; i < MAX_ITER; i++)
    {
        char filename[32];
        int result = std::sprintf(filename, "%s%04d.%s", prefix, i, ext);

        if (result > 0 && !SD.exists(filename))
            return String(filename);
    }

    return "";
}

void Logger::initializeSDCard()
{
    if (!SD.begin(SD_CS))
    {
        Serial.println("SD card init failed !");
        return;
    }

    String filename = getNextFilename("/log", "csv");
    logFile = SD.open(filename, FILE_WRITE);

    if (!logFile)
    {
        Serial.printf("Error opening log file %s !\n", logFile.name());
        return;
    }

    logFile.println("t;millis;a_raw;a_disp;a_kf_lpf;w_kf;a_kf;event");
    logFile.flush();

    Serial.printf("Log file %s initialized.\n", logFile.name());
}

void Logger::closeSDCard()
{
    if (logFile)
    {
        logFile.flush();
        writeBuffer();

        String path = logFile.path();
        logFile.close();
        logFile = SD.open(path, FILE_READ);

        Serial.printf("Log file %s content :\n", logFile.name());

        while (logFile.available())
            Serial.write(logFile.read());

        logFile.close();
    }
    else
        Serial.printf("Error opening log file %s !\n", logFile.name());

    SD.end();

    Serial.println("Log file closed.");
}

void Logger::logData(
    const kf::DataPoint &aoaData,
    const int &event)
{
    time_t timestamp;
    time(&timestamp);
    tm timeinfo;

    localtime_r(&timestamp, &timeinfo);

    Serial.printf(
        "%02d:%02d:%02d;%i;%f;%f;%f;%f;%f;%i\n",
        timeinfo.tm_hour,
        timeinfo.tm_min,
        timeinfo.tm_sec,
        aoaData.millis,
        aoaData.a_raw,
        aoaData.a_disp,
        aoaData.a_kf_lpf,
        aoaData.w_kf,
        aoaData.a_kf,
        event);

    int written = snprintf(
        (char *)buffer + idx,
        sizeof(buffer) - idx,
        "%02d:%02d:%02d;%i;%f;%f;%f;%f;%f;%i\n",
        timeinfo.tm_hour,
        timeinfo.tm_min,
        timeinfo.tm_sec,
        aoaData.millis,
        aoaData.a_raw,
        aoaData.a_disp,
        aoaData.a_kf_lpf,
        aoaData.w_kf,
        aoaData.a_kf,
        event);

    if (written < 0)
        return;

    if ((size_t)written >= sizeof(buffer) - idx)
    {
        writeBuffer();

        written = snprintf(
            (char *)buffer,
            sizeof(buffer),
            "%02d:%02d:%02d;%i;%f;%f;%f;%f;%f;%i\n",
            timeinfo.tm_hour,
            timeinfo.tm_min,
            timeinfo.tm_sec,
            aoaData.millis,
            aoaData.a_raw,
            aoaData.a_disp,
            aoaData.a_kf_lpf,
            aoaData.w_kf,
            aoaData.a_kf,
            event);

        if (written < 0 || (size_t)written >= sizeof(buffer))
            return;

        idx = written;

        return;
    }

    idx += written;
}