#ifndef _DISPLAY_
#define _DISPLAY_

#include <Adafruit_ST7789.h>

#define TFT_CS 7
#define TFT_DC 9
#define TFT_RST -1

#define TFT_BCKLIT A6

class Display
{
private:
    Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

    uint16_t getAoAColor(
        const float &aoa,
        const float &aoaWarn,
        const float &aoaCrit);

public:
    void showCalibrationScreen();
    void showCalibrationCommand(String command);
    void showCalibrationEnd(float correction);
    void turnOff();
    void tftPrintTest();
    void initializeTFT();
    void initializeAoA();
    void showAoa(
        const float &aoa,
        const float &aoaWarn,
        const float &aoaCrit);
};

#endif