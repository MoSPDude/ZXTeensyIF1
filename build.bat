arduino-cli.exe compile --clean --fqbn "teensy:avr:teensy41:usb=serial,speed=720,opt=oslto,keys=en-us" --build-path ".\build\ZXTeensyIF1" ZXTeensyIF1
arduino-cli.exe compile --clean --fqbn "rp2040:rp2040:rpipico2:arch=arm,freq=150,usbstack=tinyusb,flash=4194304_0" --build-path ".\build\Pico2Hdmi" "Pico2Hdmi"

copy .\build\ZXTeensyIF1\ZXTeensyIF1.ino.hex .\ZXTEENSY.hex
copy .\build\Pico2Hdmi\Pico2Hdmi.ino.uf2 .\PICOHDMI.uf2

cd .\Menu
sjasmplus menu.asm
del ..\ZXTEENSY\MENU.ROM
move .\MENU.ROM ..\ZXTEENSY\MENU.ROM
cd ..
