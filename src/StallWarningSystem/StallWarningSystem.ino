#include <Arduino.h>

#include "./src/deviceControl/deviceControl.hpp"
#include "./src/masterSwitch/masterSwitch.hpp"
#include "./src/eventMarker/eventMarker.hpp"
#include "./src/sensor/aoaSensor.hpp"
#include "./src/logger/logger.hpp"
#include "./src/speaker/speaker.hpp"
#include "./src/display/display.hpp"
#include "./src/speaker/pitches.h"
#include "./src/kalmanFilter/KalmanFilter.hpp"
#include "./src/linAlg/Matrix.hpp"
#include "./src/linAlg/Vector.hpp"

kf::KalmanData kalmanData;
kf::DataPoint currentDataPoint;

Logger logger;
Display display;
Speaker speaker;
AoASensor aoaSensor(display);
EventMarker eventMarker(logger, aoaSensor);
DeviceControl deviceControl(logger, display, aoaSensor);
MasterSwitch masterSwitch(deviceControl);
kf::KalmanFilter kalmanFilter(kalmanData);

void setup()
{
    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);
    pinMode(ENCODER_CS, OUTPUT);
    digitalWrite(ENCODER_CS, HIGH);
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);
    pinMode(ANNUN_LED, OUTPUT);
    digitalWrite(ANNUN_LED, LOW);
    pinMode(MSTR_LED, OUTPUT);
    digitalWrite(MSTR_LED, LOW);

    pinMode(MSTR_SW, INPUT);
    pinMode(EVNT_BTN, INPUT);
    pinMode(TFT_BCKLIT, OUTPUT);
    analogWrite(TFT_BCKLIT, 0);

    attachInterrupt(digitalPinToInterrupt(EVNT_BTN), eventButtonPressed, FALLING);
}

void loop()
{
    masterSwitch.checkMasterSwitch(kalmanData);

    if (!deviceControl.getStatus())
        return;

    eventMarker.shutDownEvntLED();
    eventMarker.checkCalibration();

    kf::Measurement aoaMeasurement = {0, 0.0};

    if (aoaSensor.measureAoA(aoaMeasurement) != 0)
        return;

    kf::DataPoint dataPoint = kf::kalmanRun(kalmanFilter, aoaMeasurement);

    speaker.playAlarm(currentDataPoint.a_disp, AOA_WARN);
    eventMarker.checkEvent(currentDataPoint);

    if (std::fabs(dataPoint.a_disp - currentDataPoint.a_disp) <= AOA_TOLERANCE)
        return;

    display.showAoa(dataPoint.a_disp, AOA_WARN, AOA_CRIT);
    logger.logData(dataPoint);

    currentDataPoint = dataPoint;
}