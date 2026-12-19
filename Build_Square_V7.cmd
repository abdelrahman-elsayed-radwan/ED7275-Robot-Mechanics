@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist "Square_V7.c" goto extract
set "TOOL=C:\avr-gcc\bin"
if not exist "%TOOL%\avr-gcc.exe" goto missing
if not exist "%TOOL%\avr-objcopy.exe" goto missing
set "PATH=%TOOL%;%PATH%"
set "OUT=build_square_v7_%RANDOM%_%RANDOM%"
mkdir "%OUT%" || goto fail
"%TOOL%\avr-gcc.exe" -mmcu=atmega128 -std=gnu11 -Os -Wall -Wextra -o "%OUT%\Square_V7.elf" Square_V7.c || goto fail
"%TOOL%\avr-objcopy.exe" -O ihex -R .eeprom "%OUT%\Square_V7.elf" "%OUT%\Square_V7.hex" || goto fail
echo SUCCESS - no upload performed.
echo "%CD%\%OUT%\Square_V7.hex"
echo WARNING - countdown may start as soon as programming ends.
echo Place the robot on a stable stand with wheels clear BEFORE flashing.
start "" explorer.exe /select,"%CD%\%OUT%\Square_V7.hex"
popd
pause
exit /b 0
:extract
echo Extract ALL files from the ZIP first. Keep Square_V7.c next to this CMD.
goto fail
:missing
echo AVR-GCC or avr-objcopy is missing in C:\avr-gcc\bin.
goto fail
:fail
echo BUILD FAILED. Do not use a partial or old HEX file.
popd
pause
exit /b 1
