#include "display.hpp"
#include "Arduino.h"

void Display::showCalibrationScreen()
{
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(10, 10);
    tft.setTextColor(ST77XX_BLUE, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.println("AoA FIN ANGLE CALIBRATION");
}

void Display::showCalibrationCommand(String command)
{
    tft.setCursor(5, 50);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.println("ROTATE TO ");
    tft.println();
    tft.print(command);
    tft.setTextSize(1);
    tft.print('*');
    tft.setTextSize(2);
    tft.print(' ');
    tft.println();
    tft.println();
    tft.println("AND PRESS EVENT BUTTON.");
}

void Display::showCalibrationEnd(float correction)
{
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(20, 80);
    tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.println("CALIBRATION COMPLETE");
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.printf("CORRECTION: %f", correction * 180.0 / PI);
    delay(1000);
    tft.fillScreen(ST77XX_BLACK);
}

void Display::tftPrintTest()
{
    tft.setTextWrap(false);
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(40, 80);
    tft.setTextColor(ST77XX_RED);
    tft.setTextSize(3);
    tft.println("AoA SYSTEM");
    delay(1000);
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(20, 64);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);

    delay(100);

    tft.setTextColor(ST77XX_GREEN);
    tft.fillScreen(ST77XX_BLACK);
    tft.setTextSize(3);
    tft.setCursor(130, 80);
    tft.println("READY");

    delay(1000);
}

void Display::initializeAoA()
{
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(100, 60);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(3);
    tft.println("AoA = ");
    tft.setCursor(90, 85);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(4);
}

void Display::initializeTFT()
{
    tft.init(172, 320);
    analogWrite(TFT_BCKLIT, 255);
    tft.enableDisplay(1);
    tft.setRotation(3);
    tftPrintTest();
    initializeAoA();
}

void Display::turnOff()
{
    tft.fillScreen(ST77XX_BLACK);
    analogWrite(TFT_BCKLIT, 0);
    tft.enableDisplay(0);
}

uint16_t Display::getAoAColor(
    const float &aoa,
    const float &aoaWarn,
    const float &aoaCrit)
{
    return aoa < aoaWarn ? ST77XX_WHITE : (aoa < aoaCrit ? ST77XX_YELLOW : ST77XX_RED);
}

void Display::showAoa(
    const float &aoa,
    const float &aoaWarn,
    const float &aoaCrit)
{
    tft.setTextColor(getAoAColor(aoa, aoaWarn, aoaCrit), ST77XX_BLACK);
    tft.setCursor(90, 85);

    if (!signbit(aoa))
        tft.print('+');

    tft.print(aoa);
    tft.print(' ');
    tft.setTextSize(1);
    tft.print('*');
    tft.setTextSize(4);
    tft.print(' ');
}