#define _USE_MATH_DEFINES

#include <Arduino.h>
#include <math.h>
#include "deviceControl.hpp"
#include "../masterSwitch/masterSwitch.hpp"
#include "../linAlg/Matrix.hpp"
#include "../linAlg/Vector.hpp"

float roundAngle(float angle)
{
    return std::roundf(angle * 10.0) / 10.0;
}

double radtoDeg(double rad)
{
    return rad * 180.0 / M_PI;
}

kf::DataPoint kalmanRun(
    kf::KalmanFilter &filter,
    kf::Measurement &measurement)
{
    kf::KalmanData &data = filter.getData();

    filter.kalmanPredict();
    data.z = {measurement.a};
    filter.kalmanUpdate();

    kf::DataPoint dataPoint = {
        measurement.millis,
        radtoDeg(measurement.a),
        roundAngle(radtoDeg(data.x_hat(2))),
        radtoDeg(data.x_hat(2)),
        radtoDeg(data.x_hat(1)),
        radtoDeg(data.x_hat(0))};

    return dataPoint;
}

void kalmanSetup(kf::KalmanData &data)
{
    data.I = kf::Identity(3);

    const float dt = AOA_INTERVAL / 1000.0;
    const float k_drag = 0.25;
    const float k_damp = 2.0;
    const float f_c = 2.0;
    const float tau_LPF = 1.0 / (2.0 * M_PI * f_c);
    const float sigma_xm = 5.63168e-4;
    const float sigma_omega = 2.01497e-5;

    const kf::Matrix A = {{0, 1.0, 0.0},
                          {-k_drag, -k_damp, 0},
                          {1.0 / tau_LPF, 0.0, -1.0 / tau_LPF}};

    data.F = data.I + dt * A;

    data.F_T = tp(data.F);

    data.H = {{1.0, 0.0, 0.0}};
    data.H_T = tp(data.H);
    data.R = {{sigma_xm * sigma_xm}};
    data.P = {{1.0, 0.0, 0.0},
              {0.0, 1.0, 0.0},
              {0.0, 0.0, 1.0}};

    data.P *= M_PI * M_PI / 4.0;

    kf::Matrix Qa = {{0, 0, 0},
                     {0, 1, 0},
                     {0, 0, 0}};

    Qa *= sigma_omega * sigma_omega;

    data.Q = data.F * Qa * tp(data.F);

    data.x_hat = {0.0,
                  0.0,
                  0.0};

    data.z = {0.0,
              0.0,
              0.0};
}

DeviceControl::DeviceControl(
    Logger &logger,
    Display &display,
    AoASensor &aoaSensor) : _logger(logger),
                            _display(display),
                            _aoaSensor(aoaSensor)
{
}

void DeviceControl::powerOn(kf::KalmanData &kalmanData)
{
    Serial.begin(9600);
    Serial.println("Powering on...");

    digitalWrite(MSTR_LED, HIGH);
    _logger.initializeSDCard();
    _aoaSensor.initializeAoASensor();
    _display.initializeTFT();
    kalmanSetup(kalmanData);
    status = true;
}

void DeviceControl::shutDown()
{
    _display.turnOff();
    _logger.closeSDCard();

    Serial.println("Shutting down...");
    Serial.end();
    status = false;
}

bool DeviceControl::getStatus() const
{
    return status;
}