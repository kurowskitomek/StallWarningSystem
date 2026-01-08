#include <Arduino.h>
#include <SPI.h>

#include "aoaSensor.hpp"

#include "../eventMarker/eventMarker.hpp"
#include "../../globalDefines.h"

const uint16_t SPI_COMMAND = 0xFFFF;
const char *PREF_NAMESPACE = "aoaSensor";
const char *PREF_CALIB_KEY = "aoaCorr";

AoASensor::AoASensor(Display &display) : _display(display)
{
}

void AoASensor::initializeAoASensor()
{
    preferences.begin(PREF_NAMESPACE, true);
    aoaCorrection = preferences.getFloat(PREF_CALIB_KEY, AOA_CORR_DEFAULT);
    Serial.printf("Read fin angle correction: %f\n", aoaCorrection * 180.0 / PI);
    preferences.end();

    SPI.begin(ENCODER_CS);
    Serial.println("AS5048A - Magnetic Position Encoder initialized.");
}

/// @brief Method for reading SPI data from AS5048A magnetic encoder and converting it to angle in radians.
/// @return Angle in radians.
float AoASensor::readSensorAngle()
{
    SPI.beginTransaction(SPISettings(SPI_CLOCK_FREQ, MSBFIRST, SPI_MODE1));
    digitalWrite(ENCODER_CS, LOW);
    SPI.transfer(SPI_COMMAND);
    digitalWrite(ENCODER_CS, HIGH);

    digitalWrite(ENCODER_CS, LOW);
    rawData = SPI.transfer16(SPI_COMMAND);
    digitalWrite(ENCODER_CS, HIGH);

    SPI.endTransaction();

    rawData = rawData & 0x3FFF;

    float angle = (float)rawData * 2 * PI / 16384.0;

    return angle;
}

int AoASensor::measureAoA(kf::Measurement &measurement)
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousAoAMillis < AOA_INTERVAL)
        return -1;

    previousAoAMillis = currentMillis;

    float aoa = readSensorAngle() + aoaCorrection + SENSOR_POS_CORR;

    measurement.millis = currentMillis;
    measurement.a = aoa;

    return 0;
}

void waitForButtonPress()
{
    for (int i = 0; i < MAX_ITER && digitalRead(EVNT_BTN) == HIGH; i++)
        ;
}

int AoASensor::calibrateAoASensor()
{
    _display.showCalibrationScreen();
    delay(1000);
    _display.showCalibrationCommand("+90 ");
    waitForButtonPress();

    float positiveStop = readSensorAngle();

    delay(1000);
    _display.showCalibrationCommand("-90 ");
    waitForButtonPress();

    float negativeStop = readSensorAngle();

    float correction = -(positiveStop + negativeStop) / 2.0;
    Serial.printf(
        "Calculated fin angle correction: %f\n",
        correction * 180.0 / PI);

    aoaCorrection = correction;

    preferences.begin(PREF_NAMESPACE, false);
    preferences.putFloat(PREF_CALIB_KEY, aoaCorrection);
    preferences.end();

    delay(1000);
    _display.showCalibrationEnd(aoaCorrection);
    delay(1000);
    _display.initializeAoA();

    return 0;
}
