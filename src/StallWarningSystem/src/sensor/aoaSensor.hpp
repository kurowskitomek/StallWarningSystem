#ifndef _AOA_SENSOR_
#define _AOA_SENSOR_

#include <Preferences.h>
#include "../display/display.hpp"
#include "../kalmanFilter/KalmanFilter.hpp"

#define ENCODER_CS 10
#define SPI_CLOCK_FREQ 3000000
#define AOA_CORR_DEFAULT -158.0f * PI / 180.0
#define AOA_TOLERANCE 0.1f
#define AOA_INTERVAL 20

#define AOA_CRIT 25.18f
#define SENSOR_POS_CORR 2.05f * PI / 180.0
#define AOA_WARN (0.75f * AOA_CRIT)

class AoASensor
{
private:
    uint16_t rawData = 0;
    float aoaCorrection;
    unsigned long previousAoAMillis = 0;
    Preferences preferences;
    Display &_display;

    float readSensorAngle();

public:
    AoASensor(Display &display);
    void initializeAoASensor();
    int measureAoA(kf::Measurement &measurement);
    int calibrateAoASensor();
};

#endif