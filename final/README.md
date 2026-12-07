# Final Demonstration

## Overview

This assignment aims to demonstrate and implement the final working solution for the system. The computer vision detects a marker and sends commands so the Arduino drives to it and then turns based on the arrow. The robot then continues along the path of markers.

## Purpose

The main purpose of this project is to complete and test the overall goal of the class of tightly integrating subsystems to achieve an automatic driving robot using ArUco markers as navigation.

## Modules

The following is the general description for each module used in the system.

### Python

In addition to previous parts of the Raspberry Pi code, the arrow detection system had to be modified as it started failing during some lighting conditions due to the camera not having time to adjust the color saturation and thus mistaking colors for other ones and green looking grey. This problem was solved by using a saturation approach to detect colors based on the difference compared to the white background and not original HSV values.

### Arduino

The tuning values were calculated through 2 wheel odometry, and the controller parameters were found mostly through Simulink. The control subsystem's position-based driving calculates the target velocity and then starts the velocity-based drive function. Moreover, multiple variables are used for updating velocity based on several averages. 

Additional syncing controllers where added to allow the wheel to adjust and catch up to each other when they get behind. This allows the robot to go straight. The controllers also get updated info from the CV which is used to adjust during in the middle of the drive function without stuttering.
