#ifndef _SPEAKER_
#define _SPEAKER_

#include "pitches.h"

#define SPKR_INTERVAL 100
#define SPKR_PIN 4

class Speaker
{
private:
    unsigned long previousSpeakerMillis = 0;
    unsigned long previousToneMillis = 0;

public:
    void playAlarm(
        const float &aoa,
        const float &aoaWarn);
};

#endif