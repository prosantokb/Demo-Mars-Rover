# Demo Mars Rover

ESP32-S3 firmware for a skid-steer rover with a six-axis arm, HuskyLens 2 camera, ultrasonic obstacle sensing, and a Wi-Fi control dashboard.

[Watch the project video](https://lnkd.in/p/gBJiNqi5)

## Run the sketch

1. Copy `rover/rover_secrets.h.example` to `rover/rover_secrets.h`. Set `ROVER_SETUP_PASSWORD` to a unique 8–63 character password for the rover’s setup hotspot. Git ignores this local file.
2. Open `rover/rover.ino` in Arduino IDE. Select the ESP32-S3 board and install the ESP32 board package, WiFiManager, NewPing, LiquidCrystal_I2C, Adafruit PWM Servo Driver Library, and DFRobot_HuskylensV2. The sketch header lists the pin assignments.
3. Upload the sketch. If the rover has no saved Wi-Fi connection, join **MarsRover-Setup** using your setup password and select your local network in the portal.
4. Connect your browser to the same network and open the rover’s IP from its status LCD using HTTP. For live video, enter your own HuskyLens stream URL in the dashboard and select **View Live**.

## Semi-auto driving

The rover drives forward when front clearance exceeds 100 cm. With one side closer than 60 cm and the front clear, it curves away from that side. When blocked ahead it pivots toward an open side, or stops when both sides are blocked. Two clear front pings confirm when to resume after a pivot. Semi-auto treats a no-echo reading (`-1`) as clear and uses only the front, left, and right sensors.

The control dashboard is intended for a trusted local network. Anyone who can reach it can send drive and arm commands.
