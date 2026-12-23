<img width="540" src="https://github.com/user-attachments/assets/b6f9dac2-7c2c-4fd1-8755-d3d484458647" />

Multimeter measurments:
```
T5 - RESET
T12 - CLK
T13 - DATA
T22 - +5v
T23 - GND
```
This touchpad uses 5V logic levels. Use level shifters to connect the 3.3V GPIO to the 5V touchpad.

I connected it using the same pin configuration as the TrackPoint (DATA first, CLK second, and RESET last). I'm not sure whether it will work with a different pin assignment.

TrackPoint connections (do not connect):
```
T10 - tp4datapad
T11 - tp4clkpad
```
