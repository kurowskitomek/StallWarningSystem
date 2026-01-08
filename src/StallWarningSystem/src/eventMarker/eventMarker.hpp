#ifndef _EVENT_MARKER_
#define _EVENT_MARKER_

#include "../logger/logger.hpp"
#include "../sensor/aoaSensor.hpp"
#include "../kalmanFilter/KalmanFilter.hpp"

#define ANNUN_LED 8
#define EVNT_BTN 2

#define EVENT_CALIB_PRESS_DURATION 5000UL

class EventMarker
{
private:
    unsigned long evntLEDMillis = 0;

    Logger &_logger;
    AoASensor &_aoaSensor;

    friend void markEvent();
    friend void markCalibration();

public:
    EventMarker(
        Logger &logger,
        AoASensor &aoaSensor);

    void checkEvent(kf::DataPoint dataPoint);
    void checkCalibration();
    void shutDownEvntLED();
};

void eventButtonPressed();
void eventButtonReleased();

#endif