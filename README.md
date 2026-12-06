# Gesture-controlled robotic hand

A webcam tracks one hand with MediaPipe. Python estimates a bend angle for each finger, smooths the readings and sends five values over serial to an Arduino. The Arduino sketch maps those values to five servo motors.

This repository contains the control code. It does not include a measured recognition-accuracy study or a hardware demo yet.

## How it fits together

`webcam → MediaPipe landmarks → finger angles → serial messages → Arduino → servos`

The Python code is in `python/hand_gesture_control.py`; calibration is in `python/calibration.py`; the Arduino sketch is in `arduino/prosthetic_hand_servo_control.ino`.

## Run it

You need a webcam, a compatible Arduino, five servos and an external supply suitable for the servos. Check the servo pin assignments in the sketch before wiring; do not power five servos directly from the Arduino's 5V pin.

```sh
python -m pip install -r python/requirements.txt
```

Upload `arduino/prosthetic_hand_servo_control.ino`. Then set `ARDUINO_PORT` near the top of `python/hand_gesture_control.py` for your computer and run:

```sh
python python/calibration.py
python python/hand_gesture_control.py
```

The script keeps running its camera overlay when the serial connection fails, but it cannot move the hardware without an Arduino connection. The default serial port is `COM3`.

## Next evidence to add

A short video showing the camera view and the physical hand in the same shot, plus a photo of the wiring, would make the result easier to judge. I have not included a performance number because this repo does not contain a test protocol or measurements for one.
