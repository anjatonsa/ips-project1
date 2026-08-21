# Ubiquitous Computing - Project 1

## Overview
The firmware runs on an **Arduino Nano 33 BLE Sense Lite** and uses:

* Built-in microphone for voice command recognition
* Built-in APDS9960 light sensor
* LEDs as actuators
* Edge Impulse machine learning model for keyword spotting

---

## Project Goal
The system continuously listens for predefined voice commands and reacts accordingly:

1. Detects voice commands using an Edge Impulse model.
2. Activates sensor monitoring when the command **"Let`s start"** is recognized.
    * Turns on a status blinking blue LED.
3. Reads ambient light values.
4. If sufficient light is detected:
   * Turns on a status red LED.
5. Stops monitoring when the command **"Finish"** is recognized.
---

## Voice Commands

The Edge Impulse model was trained with three classes:

| Class      | Purpose                                  |
| ---------- | ---------------------------------------- |
| Lets_start | Starts sensor acquisition                |
| Finish     | Stops sensor acquisition                 |
| Noise      | Background sounds and non-command speech |

---

## Sensors Used

### Microphone

Used for keyword spotting and voice command recognition through the Edge Impulse inference library.

### Light Sensor (APDS9960)

Measures ambient light intensity.

---

## Actuators

### Blue LED

Indicates that the system is actively listening and monitoring.

### Red LED

Turns on when the required environmental conditions are met (sufficient light detected).


## Edge Impulse Integration

The firmware includes an Edge Impulse generated inference library.
