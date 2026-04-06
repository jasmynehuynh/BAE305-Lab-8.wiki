# Laboratory Report for BAE 305 Lab 8

## Lab 8. Take Control: The PID Feedback Controller

By: Gretchen Wahoff and Jasmyne Huynh


Date: 4/6/26

## Introduction

The goal of this lab is to implement a control system that allows a robot to drive around and maintain a set distance from objects. This was done through the use of an ultrasonic sensor and motors. In order to create a robot that functions in this way, a proportional-integral-derivative (PID) controller is used on Arduino IDE. After tuning the PID, the robot was able to successfully maintain a specific distance from an object. If it got too close, it then moved backwards to create the correct distance. 

## Methods/ Tests


## Results
### Part 1- PID Use

For this part, we added code into our original code from Lab 6. We first included the PID library which was installed. Then we created variables for Setpoint, Measurement, Output, Kp, Ki, and Kd. We put our Setpoint value at 15 cm, the Kp value at 3, and then set the rest at zero. This was done to set up our code at a baseline. 

The first addition to our code was "PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, REVERSE)" this line of code is how the PID controller is created. This paired with the Kp, Ki, Kd variables allows us to change the motor function by proportion, integral, and derivative. There is an option to put DIRECT instead of REVERSE. We did REVERSE in ours because the measuremenrt was lower than the setpoint. Each one is adjusted for separate reasons. 

After adding this to our function we included "myPID.SetTunings(Kp, Ki, Kd)" and "myPID.SetMode(AUTOMATIC)" in the setup function to initialize our PID. The first one allows us to adjust the PID values while the code is running. The second one is what turns the PID on. 

Finally we added "myPID.Compute()" this is what actually runs the PID controller in our system. Below is our code with the added lines in it. 

```cpp
#include <SoftwareSerial.h>
#include <PID_v2.h>

SoftwareSerial mySerial(2, 3); // HC-05 Tx connected to Arduino #2 & HC-05 Rx to Arduino #3

const byte numChars = 16;       
char receivedChars[numChars];  // an array to store the received data
char tempChars[numChars];

char botDir[numChars] = {0};         // char type variable for the direction of the robot
int Speed = 0;           //stores the speed of the whole robot
boolean newData = false;
int botSpeed = 0;
//Code for part 1 of lab.



//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor

//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor

int switchPin = 7;             //switch to turn the robot on and off

const int driveTime = 20;      //this is the number of milliseconds that it takes the robot to drive 1 inch
                               //it is set so that if you tell the robot to drive forward 25 units, the robot drives about 25 inches

const int turnTime = 8;        //this is the number of milliseconds that it takes to turn the robot 1 degree
                               //it is set so that if you tell the robot to turn right 90 units, the robot turns about 90 degrees

                               //Note: these numbers will vary a little bit based on how you mount your motors, the friction of the
                               //surface that your driving on, and fluctuations in the power to the motors.
                               //You can change the driveTime and turnTime to make them more accurate

String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
String speed ; // the speed input 
//Code for part 1 of lab.

const int trigPin = 7; // initilizes the trig pin
const int echoPin = 6;// initilized the echo pin

double measurement = 0;
double setpoint = 15;
double output = 0;
double Kp = 0;
double Ki = 3;
double Kd = 0;



PID myPID (&measurement, &output, &setpoint, Kp, Ki, Kd, REVERSE); //how the PID controller is created
 
void setup() { // set up portion of the code. 
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
//set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  Serial.begin(9600);
   mySerial.begin(9600);       //Default Baud Rate for software serial communications

  //prompt the user to enter a command
  Serial.println("Enter a direction followed by a speed (23-200 from slow to fast) followed by a space ");
  Serial.println(" L = turn left, R = turn right, B = backward, F = forward, X= stop ");
  Serial.println("Example command: B 50 ");
  myPID.SetTunings(Kp, Ki, Kd);//allows us to adjust the PID values while the code is running
  myPID.SetMode(AUTOMATIC);//what turns the PID on. 

}
 
void loop() {

  digitalWrite(trigPin, LOW); // trig pin/ set it to a low voltage to turn off the ultrasonic signal allowing for it to reset.
  delayMicroseconds(2); // delays the function of the circuit to let the sensor read/ function. 
  digitalWrite(trigPin, HIGH); // turn on 
  delayMicroseconds(10); // delays the function of the circuit to let the sensor read/ function.
  digitalWrite(trigPin, LOW); // turn off trig pin/ set it to a low voltage to turn off the ultrasonic signal allowing for it to reset.
  myPID.Compute(); //runs the PID controller in our system
```

For this part we used this code to verify that the PID was functioning with the initial values we chose. There was some minor adjustments needed to make the robot work, we needed to increase our setpoint value a little higher and also fix some of the code we had because it was driving backwards when it was supposed to drive forwards. Once we got the bugs fixed in the code, our system functioned properly. 

### Part 2- Keep Your Distance

For this part, we implemented the function "(map(output, 0, 255, -255, 255)" This moves the robot forward or backward depending on the objects distance and speed from the robot. This had our robot moving fast backwards if the object moved towards it fast. We chose to do the highest value our motor could function at which was 255. This was done because we wanted it to have full capability. 

Once the map function was added, we then modified our Kp, KI, and Kd values in our system to create a smooth movement for the robot depending on the location of the object placed infront of it. The final values for our PID was, Kp = 10, Ki = 5, and Kd = 0. The setpoint was adjusted to 20 cm. 

The code with the map function is below. 
```cpp
  float duration, distance;
 
 duration = pulseIn(echoPin, HIGH); // starts the ultra sonic sound wave
  distance = (duration*.0343)/2; // speed of sound conversion
  measurement = distance; 

  Serial.print("Setpoint =");
  Serial.print (setpoint);
  Serial.print(", Measurement = ");
  Serial.print(measurement);
  Serial.print(", Output = ");
  Serial.print(output);
 
  myPID.Compute();//runs the PID controller in the system.

 Speed = (map(output, 0, 255, -255, 255));// assigns the speed of the motors.
  rightMotor (-Speed);
  leftMotor (Speed);
  Serial.print(", Speed = ");
  Serial.println(Speed);
```

For this part, we had to adjust the Kp, Ki, Kd values multiple times to get the right motor control. The code in Part 1 shows the values that were used for the functioning robot. 

## Discussion


## Conclusion

The most important things derived from this lab is how to use a PID to create steady motor function. This was done through adjusting Kp, Ki, and Kd until the "sweet spot" was reached and the robot functioned properly. The function of each is important to understand due to the way they can change the motor function. In addition to this, we also learned how to code a PID function properly. All in all, this lab was very insightful and we were able to apply the knowledge of a PID controller, learned in class and through simulations, to a real life application.
