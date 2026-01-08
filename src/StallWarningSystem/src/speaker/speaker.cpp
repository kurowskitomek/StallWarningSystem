#include "speaker.hpp"
#include <Arduino.h>

const int stallAlarm[] = {NOTE_G3};
const int noteDurations[] = {8};
const int spkrInterval = SPKR_INTERVAL;

void Speaker::playAlarm(
    const float &aoa,
    const float &aoaWarn)
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousSpeakerMillis < spkrInterval)
        return;

    previousSpeakerMillis = currentMillis;

    if (aoa < aoaWarn)
        return;

    int noteDuration = 1000 / noteDurations[0];
    int pauseBetweenNotes = noteDuration * 1.30;

    if (currentMillis - previousToneMillis < pauseBetweenNotes)
        return;

    previousToneMillis = currentMillis;

    tone(SPKR_PIN, stallAlarm[0], noteDuration);
    noTone(SPKR_PIN);
}