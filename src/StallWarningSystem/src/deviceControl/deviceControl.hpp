#ifndef _DEVICE_CONTROL_
#define _DEVICE_CONTROL_

#include "../logger/logger.hpp"
#include "../sensor/aoaSensor.hpp"
#include "../display/display.hpp"
#include "../kalmanFilter/KalmanFilter.hpp"

void kalmanSetup(kf::KalmanData &data);

kf::DataPoint kalmanRun(
    kf::KalmanFilter &filter,
    kf::Measurement &measurement);

class DeviceControl
{
private:
    Logger &_logger;
    Display &_display;
    AoASensor &_aoaSensor;

    bool status = false;

public:
    DeviceControl(Logger &logger, Display &display, AoASensor &aoaSensor);

    void powerOn(kf::KalmanData &kalmanData);
    void shutDown();
    bool getStatus() const;
};

#endif