# R6-Drone
Land-based reconnaissance drone based on Tom Clancy's Rainbow Six® Siege — Ubisoft®. Purely a project, and not affiliated.

so we not droning? Watch the demo [here](https://youtu.be/uXdHUrfGkAs)

<img width="220" height="220" alt="junkofalling" src="https://github.com/user-attachments/assets/caf40860-0740-4bf0-89da-f0afe9f2be47" />

## Features
 
- Live first-person video over WiFi
- Tank-style (differential) steering
- FreeRTOS tasks pinned to specific cores
- Two web server instances running on the ESP32
- LiPo powered, no tether
- 3D-printed cylindrical shell modelled on the in-game drone (CAD complete)
- 
## Hardware
 
| Part | Purpose |
| --- | --- |
| ESP32-CAM | Camera, WiFi and main firmware |
| DRV8833 | Dual H-bridge motor driver |
| 6V 200RPM N20 gearmotors | Left and right drive |
| 3.7V 500mAh 25C 1S LiPo battery | Power |
| Boost converter | Steps up battery voltage for ESP-32CAM, Motors|

## Wiring Diagram
<img width="2148" height="1145" alt="image" src="https://github.com/user-attachments/assets/185c7d2f-64b6-46e2-bdb8-2d4c5674a69f" />

| ESP32-CAM | DRV8833 |
| --- | --- |
| GPIO12 | IN1 |
| GPIO13 | IN2 |
| GPIO15 | IN3 |
| GPIO14 | IN4 |
| 3.3V | Sleep |
| GND | GND |
 
| Supply | VOUT+ | VOUT- |
| --- | --- | --- |
| 5 V MT3608 | ESP32-CAM 5V | ESP32-CAM GND |
| 6 V MT3608 | DRV8833 VCC | DRV8833 GND |
 
OUT1 and OUT2 drive one motor, OUT3 and OUT4 drive the other.
 
Set each MT3608's output voltage with a multimeter before connecting anything to it. Connect the grounds of both supplies together, but keep the 5 V and 6 V outputs separate. The DRV8833 can be connected directly to one of the LiPo batteries, as its operating voltage can be as low as 2.7V.

## Getting started
 
1. Clone this repo and open the firmware in your ESP32 development environment (Arduino IDE was used for this project).
2. Set your WiFi credentials in the firmware (can be WiFi, Hotspot connection) just don't commit them.
3. Select your ESP32-CAM board and flash it. Most ESP32-CAM boards need a USB-to-serial adapter, with GPIO0 held to GND during upload.
4. Disconnect GPIO0 from GND and reset the board.
5. Open the rover's IP address in a browser on the same network.
 
Test with the wheels off the ground first.
 
## Known limitations
 
- **Range:** the ESP32-CAM's onboard PCB antenna is the main bottleneck. An external antenna would help, but this build keeps the original antenna because there is no good place to mount one.
- **Video:** stream performance depends on WiFi signal quality.
- **Direction Change:** The current CAD places too little weight on the balancing tail, causing the drone to flip over when switching from front to reverse movement.
 
## Disclaimer
 
This is an unofficial fan project, not affiliated with or endorsed by Ubisoft.
