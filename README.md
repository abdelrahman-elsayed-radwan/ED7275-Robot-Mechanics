# ED-7275 | Autonomous square motion

**Robot Mechanics Practical · Faculty of Engineering, Tanta University**

The ED-7275 travels along four sides of a square while keeping its front panel facing approximately the same direction. The robot changes its direction of travel by adjusting the three omni wheels independently. A single power-on starts one run. The LCD reports the current side, and the firmware disables the motors after the fourth side.

## Contributors

1. عبدالرحمن السيد السيد عقل رضوان
2. عمرو خالد عبدالمطلب الشويخ
3. سعد محمد عبدالسلام شحاته
4. فتحي وائل المتولي

## Hardware and software

- ED Corporation ED-7275 with an ATmega128, three omni wheels spaced 120° apart, motor controllers and encoder feedback
- Front LCD and four yellow keys
- Embedded C, AVR-GCC, AVR Objcopy, AVRISP mkII and AVRDUDESS

[Square_V7.c](Square_V7.c) contains the complete firmware for the filmed run. [Build_Square_V7.cmd](Build_Square_V7.cmd) builds the Intel HEX file on Windows.

## How the robot moves sideways

Each row gives the relative encoder targets for one side. A negative sign reverses the wheel direction. Zero leaves the axis inactive.

| LCD side | Direction in robot coordinates | Axis 0 | Axis 1 | Axis 2 |
| --- | --- | ---: | ---: | ---: |
| 1/4 | +A | 1157 | −1157 | 0 |
| 2/4 | +B | 668 | 668 | −1336 |
| 3/4 | −A | −1157 | 1157 | 0 |
| 4/4 | −B | −668 | −668 | 1336 |

The two perpendicular translations use different combinations of wheel travel. On side 2, the two wheels with half the travel receive half the velocity and acceleration settings. Reversing the first two commands closes the planned path. The wheel targets sum to zero on each side, which avoids commanding a chassis rotation in the ideal three-wheel model.

The controller checks progress and final encoder positions before continuing. It pauses at each corner. Encoder counts measure wheel travel, so wheel slip and cable tension can shift the final position on the floor. The demonstration shows the LCD changing from `V7 SIDE 1/4` to `SQUARE DONE` and `4/4 MOTORS OFF`.

## Build

On Windows, extract all files together. With the AVR toolchain in `C:\avr-gcc\bin`, run `Build_Square_V7.cmd`. It creates a fresh build directory and selects the new HEX file in Explorer. It does not flash the robot.

Alternatively, with AVR-GCC and AVR Libc installed, run these commands from the repository root.

```sh
avr-gcc -mmcu=atmega128 -std=gnu11 -Os -Wall -Wextra -o Square_V7.elf Square_V7.c
avr-objcopy -O ihex -R .eeprom Square_V7.elf Square_V7.hex
```

## Program and run

1. Confirm that the controller matches the lab unit. Its peripheral addresses and timer calibration are specific to this setup. Back up and verify the existing Flash and EEPROM before writing.
2. Secure the robot on a stand with the wheels clear. A countdown can begin as soon as programming ends. Keep the power switch accessible.
3. Connect the AVRISP mkII to ISP. In AVRDUDESS select `avrisp2`, `usb` and `ATmega128`. Select the freshly built `Square_V7.hex` in Flash, choose Write and use the Flash Go button. Confirm verification succeeds. Leave fuses and lock bits unchanged.
4. Power off before moving the robot. Clear a level floor area and keep cables out of the wheel path. Power on with the keys released. The nominal five-second countdown precedes the first side.
5. Press any yellow key to cancel. The firmware also inhibits the drive on a timeout, position fault or lack of progress. It has no obstacle or edge detection. If the LCD shows `V7 RESET LOCK`, check the setup and use a full power cycle only when ready for another run.
