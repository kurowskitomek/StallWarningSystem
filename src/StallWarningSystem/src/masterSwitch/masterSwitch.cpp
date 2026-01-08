#include "masterSwitch.hpp"
#include <Arduino.h>

MasterSwitch::MasterSwitch(DeviceControl &deviceControl) : _deviceControl(deviceControl)
{
}

void MasterSwitch::checkMasterSwitch(kf::KalmanData &kalmanData)
{
    unsigned long currentMillis = millis();

    if (currentMillis - mstrSwMillis < 1000)
        return;

    mstrSwMillis = currentMillis;

    digitalWrite(MSTR_LED, LOW);

    int switchState = digitalRead(MSTR_SW);

    if (_deviceControl.getStatus() == 0 && switchState == LOW)
        return;

    if (_deviceControl.getStatus() == 1 && switchState == LOW)
    {
        _deviceControl.shutDown();
        return;
    }

    if (_deviceControl.getStatus() == 0 && switchState == HIGH)
    {
        _deviceControl.powerOn(kalmanData);
        return;
    }

    digitalWrite(MSTR_LED, HIGH);
}
