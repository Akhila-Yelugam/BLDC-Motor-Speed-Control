# Speed Control of BLDC Motor Using ATmega2560

This repository contains the source code for a final year Electrical and Electronics Engineering project titled "SPEED CONTROL OF BLDC MOTOR USING ATMEGA2560".

## Project Overview
This project presents the design and implementation of a closed-loop speed regulation system for a Brushless DC (BLDC) motor under varying load conditions. The system utilizes electronic commutation and feedback to maintain stable operation, offering a highly adaptable alternative to conventional hardware-based PI/PID controllers.

## Hardware Components
* **Main Controller:** ATmega2560 (Runs the closed-loop PID control algorithm)
* **PWM Generator:** Arduino UNO (Performs six-step commutation logic and switching)
* **Motor:** 3-Phase BLDC Motor
* **Sensors:** Hall Effect sensors for rotor position feedback
* **Motor Driver:** Custom PCB with IR2104 gate drivers and STP75NF75 N-Channel MOSFETs

## File Structure
1. `ATmega2560_PID_Control.ino`: The main controller code. It reads the desired speed from a potentiometer, measures the actual motor RPM from the Hall sensor, runs the PID algorithm, and sends speed adjustment commands to the UNO.
2. `Arduino_UNO_Driver.ino`: The motor driver code. It receives commands from the ATmega2560, generates the required PWM signals, and handles the back-EMF analog comparator logic to switch the MOSFET driver circuit.
