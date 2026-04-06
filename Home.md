# Laboratory Report for BAE 305 Lab 8

## Lab 8. Take Control: The PID Feedback Controller

By: Gretchen Wahoff and Jasmyne Huynh


Date: 4/6/26

## Introduction

The goal of this lab is to implement a control system that allows a robot to drive around and maintain a set distance from objects. This was done through the use of an ultrasonic sensor and motors. In order to create a robot that functions in this way, a proportional-integral-derivative (PID) controller is used on Arduino IDE. After tuning the PID, the robot was able to successfully maintain a specific distance from an object. If it got too close, it then moved backwards to create the correct distance. 

## Methods/ Tests
```cpp

```

## Results
```cpp
double measurement = 0;
double setpoint = 20;
double output = 0;
double Kp = 10;
double Ki = 5;
double Kd = 0;

PID myPID (&measurement, &output, &setpoint, Kp, Ki, Kd, REVERSE);

myPID.Compute();
```

## Discussion


## Conclusion

