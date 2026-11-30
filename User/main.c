#include "CarBoard.h"
#include "Key.h"
#include "Menu.h"
#include "OLED.h"
#include "PanelIO.h"
#include "Serial.h"

int main(void)
{
    Serial_Init();
    CarBoard_Init();
    OLED_Init();
    Key_Init();
    Panel_Init();

    for (;;) {
        Menu_Main();
    }
}
