#include <Arduino.h>

#include "deviceControl.hpp"
#include "../masterSwitch/masterSwitch.hpp"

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