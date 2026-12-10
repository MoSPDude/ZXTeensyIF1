#!/bin/bash
arduino-cli compile --clean --fqbn "teensy:avr:teensy41:usb=serial,speed=720,opt=oslto,keys=en-us" --build-path ".\build\ZXTeensyIF1" ZXTeensyIF1
arduino-cli compile --clean --fqbn "rp2040:rp2040:rpipico2:arch=arm,freq=150,usbstack=tinyusb,flash=4194304_0" --build-path ".\build\Pico2Hdmi" "Pico2Hdmi"

cp .\build\ZXTeensyIF1\ZXTeensyIF1.ino.hex .\ZXTEENSY.hex
cp .\build\Pico2Hdmi\Pico2Hdmi.ino.uf2 .\PICOHDMI.uf2

cd .\Menu
sjasmplus .\menu.asm
rm -f ..\ZXTEENSY\MENU.ROM
mv .\MENU.ROM ..\ZXTEENSY\MENU.ROM
cd ..
