# CPE-301-Final-Project
# Temperature-Controlled Fan System

## Project Description

This project is an Arduino Mega 2560 temperature-controlled fan system. It monitors surrounding temperature and humidity using a DHT11 sensor and automatically controls a DC fan based on temperature measurements.

The system uses four operating states (OFF, IDLE, ACTIVE, and ERROR), an OLED display, status LEDs, user buttons, and an RTC module for timestamped Serial Monitor logging.

## Features

- Automatic fan activation when temperature exceeds 30°C.
- Fan deactivation when temperature falls below 28°C.
- Adjustable fan speed using a potentiometer.
- Four operating states: OFF, IDLE, ACTIVE, and ERROR.
- Temperature and humidity monitoring.
- OLED display for sensor readings and system status.
- Four LEDs indicating the current operating state.
- ON, OFF, and RESET button controls.
- External interrupt for the ON button.
- RTC based timestamped Serial Monitor logging.
- Sensor error detection and recovery through the RESET button.
- Timer based operations using direct register programming.

## Hardware Components

- Arduino Mega 2560
- DHT11 Temperature and Humidity Sensor
- SSD1306 OLED Display (128 × 64)
- DS1307 Real-Time Clock Module
- TB6612FNG Motor Driver
- DC Fan Motor
- Potentiometer
- Four LEDs
- ON, OFF, and RESET Push Buttons
- External Battery Supply

The project uses direct register-level programming for GPIO, ADC, timers, PWM, UART, and external interrupt configuration. Restricted Arduino functions such as `pinMode()`, `digitalRead()`, `digitalWrite()`, `delay()`, `analogRead()`, and Serial library functions are not used.

## System States

- OFF | System is inactive and the fan is off. 
- IDLE | System monitors sensor readings while the fan remains off. 
- ACTIVE | Fan operates based on temperature and potentiometer settings. 
- ERROR | Fan is disabled until the system is reset. 

## Repository Contents

- `README.md` – Project overview, features, components, and team information.
- `CPE301FinalProject_Registers.ino` – Complete Arduino source code.
- `CPE Final Project Part 3.pdf` – Final project report, including the circuit schematic, state diagram, full circuit image, operating-state images, and Serial Monitor screenshots.
- Demonstration video – Link to the narrated system demonstration (included in the README).

## Team Information

**Group Name:** Group 6

**Team Members:**
- Joseph Garcia Cruz 

## Demonstration Video

https://drive.google.com/file/d/1jv5J5844b9wFCTNLRdix2kjkExkyWY6U/view?usp=sharing

The demonstration video shows the system operating and explains its functionality, including its four states, sensor readings, fan control, and user controls.
