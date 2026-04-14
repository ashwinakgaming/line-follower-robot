# line-follower-robot
Autonomous line follower robot using IR sensors and motor driver for path tracking and navigation

## Overview

This project is an autonomous robot that follows a predefined path using IR sensors and motor control.

## Objective

* Detect and follow a line path
* Control motor movement based on sensor input
* Implement autonomous navigation

## Components Used

* Arduino UNO
* IR Sensors
* Motor Driver (L298N / L293D)
* DC Motors
* Chassis

## Working Principle

* IR sensors detect the line (black/white contrast)
* Sensor outputs determine robot movement:

  * Both sensors on line → move forward
  * Left sensor off → turn left
  * Right sensor off → turn right

## Features

* Autonomous navigation
* Real-time path correction
* Simple control logic

## Applications

* Industrial automation
* Warehouse robots
* Delivery robots

## Future Improvements

* PID control for smooth movement
* Speed optimization
* Obstacle detection
