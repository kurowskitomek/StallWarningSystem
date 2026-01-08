#include "eventMarker.hpp"
#include <Arduino.h>

unsigned long btnPressMillis = ULONG_MAX;

bool markEventFlag = false;
bool calibrateFlag = false;

bool runningEventFlag = false;
bool runningCalibFlag = false;

EventMarker::EventMarker(
    Logger &logger,
    AoASensor &aoaSensor) : _logger(logger),
                            _aoaSensor(aoaSensor)
{
}

void markEvent()
{
    if (runningEventFlag || markEventFlag)
        return;

    markEventFlag = true;
}

void markCalibration()
{
    if (runningCalibFlag || calibrateFlag)
        return;

    calibrateFlag = true;
}

void eventButtonPressed()
{
    if (runningCalibFlag || runningEventFlag)
        return;

    btnPressMillis = millis();

    attachInterrupt(digitalPinToInterrupt(EVNT_BTN), eventButtonReleased, RISING);
}

void eventButtonReleased()
{
    unsigned long currentMillis = millis();

    if (currentMillis - EVENT_CALIB_PRESS_DURATION >= btnPressMillis)
        markCalibration();
    else
        markEvent();

    btnPressMillis = ULONG_MAX;
    attachInterrupt(digitalPinToInterrupt(EVNT_BTN), eventButtonPressed, FALLING);
}

void EventMarker::checkEvent(kf::DataPoint dataPoint)
{
    if (!markEventFlag)
        return;

    runningEventFlag = true;

    markEventFlag = false;
    digitalWrite(ANNUN_LED, HIGH);
    evntLEDMillis = millis();
    _logger.logData(dataPoint, 1);
}

void EventMarker::checkCalibration()
{
    if (!calibrateFlag || runningCalibFlag)
        return;

    runningCalibFlag = true;
    calibrateFlag = false;

    _aoaSensor.calibrateAoASensor();

    runningCalibFlag = false;
}

void EventMarker::shutDownEvntLED()
{
    if (markEventFlag)
        return;

    unsigned long currentMillis = millis();

    if (currentMillis - evntLEDMillis < 500)
        return;

    digitalWrite(ANNUN_LED, LOW);
    evntLEDMillis = 0;
    runningEventFlag = false;
}