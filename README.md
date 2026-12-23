# 4S Battery Management System on an ESP32

A battery management system (BMS) prototype for a 4S lithium-ion pack salvaged from a cordless vacuum cleaner. It measures each cell, shows everything on a small screen, and can disconnect the pack when a limit is reached.

![Full setup](Photos/01_Full_setup/01-1_Full_setup_top_view.jpg)

**Full report:** [English](BMS_report_EN.pdf) | [Français](BMS_rapport_FR.pdf)

## Features

- Voltage of each of the four cells
- Pack current, in charge and discharge
- Two temperature sensors on the pack
- Protection with two back-to-back MOSFETs
- Active balancing with a shared capacitor
- State of charge and pack health
- Four screen pages, one button for each

| Limit | Value |
|---|---|
| Cell voltage | 2.80 V to 4.25 V |
| Temperature | 60 °C |
| Current | 5 A |

## Screen

| | |
|---|---|
| ![Pack overview](Photos/03_Screen/03-1_Screen_1_pack_overview.jpg) | ![Cell voltages](Photos/03_Screen/03-2_Screen_2_cell_voltages.jpg) |
| ![Power and current](Photos/03_Screen/03-3_Screen_3_power_and_current.jpg) | ![Temperature and status](Photos/03_Screen/03-4_Screen_4_temperature_and_status.jpg) |

## Main parts

| Part | Role |
|---|---|
| ESP32 DevKit (38 pins) | Control |
| 4 Li-ion 18650 cells, 2500 mAh | Battery pack |
| 4 resistor dividers + 100 nF | Cell voltage measurement |
| ACS712 | Current measurement |
| 2 NTC modules | Temperature measurement |
| 2 x IRLZ44N | Protection |
| 4 x IRLZ44N, 4 x IRF9540N, 47 µF | Balancing |
| 4 x PC817 | P-channel gate drive |
| ST7789 240x240 screen | Display |

## Schematic

![Schematic](Photos/06_Schematic_and_simulation/06-1_Schematic_labelled.png)

The LTspice file is in the [LTspice](LTspice) folder.

## Pins

| Function | GPIO |
|---|---|
| Cell taps B1 to B4 | 36, 39, 34, 35 |
| Thermistors | 32, 33 |
| Current sensor | 2 |
| Buttons | 4 |
| Balancing, N-channel | 12, 13, 14, 15 |
| Balancing, P-channel | 16, 17, 18, 19 |
| Load switch | 21 |
| Protection MOSFETs | 22, 23 |
| Screen SCLK, MOSI, RST, DC | 25, 26, 27, 5 |

## Build and flash

1. Install the ESP32 boards and the **TFT_eSPI** library in the Arduino IDE.
2. In the `User_Setup.h` file of TFT_eSPI, use these settings and comment out `TFT_BL` and `TFT_MISO`:

   ```cpp
   #define ST7789_DRIVER
   #define TFT_WIDTH  240
   #define TFT_HEIGHT 240
   #define TFT_MOSI 26
   #define TFT_SCLK 25
   #define TFT_CS   -1
   #define TFT_DC    5
   #define TFT_RST  27
   ```

3. Wire the screen backlight to 3.3 V.
4. Open `Code/BMS_4S/BMS_4S.ino`, select your ESP32 board and upload.

In the Serial Monitor (115200 baud), `L` toggles the test load and `R` resets an overcurrent fault.

## Safety

This is a breadboard prototype, not a finished product. Lithium cells can catch fire: do not leave it unattended or use it as the only protection of a pack. Read the *Limits and improvements* section of the report before reusing the balancing circuit.

## Credits

Abdelhak Benmesbah, Younes Khaled and Yanis Belal, Licence SPI EEA students at Université de Lorraine.

AI was used to help with writing the code.

Released under the MIT License.
