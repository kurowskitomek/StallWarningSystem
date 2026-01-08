#ifndef _MASTER_SWITCH_
#define _MASTER_SWITCH_

#include "../kalmanFilter/KalmanFilter.hpp"
#include "../deviceControl/deviceControl.hpp"

#define MSTR_LED 5
#define MSTR_SW 3

class MasterSwitch
{
private:
    unsigned long mstrSwMillis = 0;

    DeviceControl &_deviceControl;

public:
    MasterSwitch(DeviceControl &deviceControl);

    void checkMasterSwitch(kf::KalmanData &kalmanData);
};

#endif