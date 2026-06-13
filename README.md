# Control-System-for-a-Self-balancing-Lego-Robot
This project implements and tests a control system for a two-wheeled self-balancing LEGO robot using MATLAB and Simulink.

The work was completed as a two-person coursework project over four days as part of a coursework module at the University of Oxford. The project involved modelling the robot as a two-wheeled inverted pendulum, designing feedback controllers, tuning control gains, running simulations, and deploying the controller to the hardware.

## Project Overview

The robot is modelled as a two-wheeled inverted pendulum with DC motor actuation. The control system is designed to stabilise the robot around its upright equilibrium while allowing forward/backward motion and yaw control.

The project covers:

* State-space modelling of the self-balancing robot
* Linearised dynamics for pitch and forward/backward motion
* Yaw dynamics modelling
* PI controller design for pitch stabilisation
* PID controller design for forward/backward motion
* Proportional control for yaw motion
* MATLAB implementation of model parameters and controller gains
* Simulink simulation
* Hardware deployment on the LEGO robot

## Technical Features

### Modelling

The robot dynamics are represented using state-space models. The pitch and forward/backward motion are modelled using a four-state system, while the yaw motion is represented using a separate two-state model.

The MATLAB scripts define the physical parameters, state-space matrices, transfer functions, controller gains, and reference signals used in simulation and hardware testing.

### Controller Design

The control architecture includes:

* A PI controller for stabilising the pitch dynamics
* A PID controller for tracking forward/backward motion references
* A yaw controller for turning control
* Reference signal generation for simulation and hardware experiments

### Simulation and Hardware Testing

The control system was first tested in Simulink simulation before being deployed to the robot. Hardware implementation required processing sensor signals, applying discrete-time controllers, and sending voltage commands to the motors.

## Skills Demonstrated

* MATLAB
* Simulink
* Control systems
* State-space modelling
* Feedback control
* PI/PID controller design
* Root locus analysis
* Stability analysis
* Hardware-in-the-loop testing
* Robotic hardware deployment
* Team-based engineering project work

## Disclaimer

This project was developed as part of a university coursework module. Some Simulink framework components were based on course-provided templates. The MATLAB implementation, controller calculations, parameter tuning, simulations, and project analysis were completed by the student team.

Original course handouts, lab instructions, assessment materials, and confidential teaching resources are not included in this repository.
