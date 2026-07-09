Basic function:
Introduction:
	To commence with, we need to get our sensor input in jetson nano and activate the motor and servo. As it is necessary for both open challenge and obstacle challenge, we created a program named “function.py” which consists of the basic functions of the robot. 

Sensor input: 
	To get the distance between the robot and walls, we used 3 HC-SR04 ultrasonic sensors located at left, right and the front of our robot. We send a signal to the trig pin to emit an ultrasound wave. Then, we wait for the wave to arrive back to the receiving part and record our time duration (Δ t). After that, we calculate the distance travelled (s) by s = v*Δ t, v is the velocity of the ultrasound wave, 340 m/s. Next, we calculated the distance between the robot and the wall (d) by d = s/2. Finally, we calculated the perpendicular distance (pd) between the robot and the wall by pd = d*cos(heading) (figure 5.1)




	To get our heading, we initialize our heading at 0 degree, then we updated our heading using formula new heading = old heading + angular velocity * Δ t. Moreover, after turning 90 degrees, we will set our heading to 0 again to let the following coding more convenient. 

	To actuate our 12V motor, we use a L298N to connect with both motor and the jetson nano. The jetson nano will first send a 3.3V signal current to L298N and the L298N will control the 12V current pass through L298N to the motor. Therefore, we can control both the speed and the direction of the motor.

	To actuate our 5V servo, we directly connect the servo to the pin of the jetson nano and send the signal current to the servo.

	For the LED and the button, we also simply connect it to the pin of the jetson nano and get its state using GPIO pin.

Open Challenge:

	First, our robot uses the back ultrasonic sensor to detect where we start. Then, our robot starts by running a PID centering algorithm and moving forward only. As the wall distances vary among rounds, we calculate the wall distance by adding two readings of the ultrasonic sensors, d = d_left + d_right. Next, we calculate the middle of the wall, also our setpoint,setpoint = d/2. Then we calculate the error by the formula, error = setpoint - d_left. Next, we compute the target heading by KP * error + KI * integral + KD * derivative. Then, we use another PID algorithm to compute how much we steer, error = target heading - current heading. Finally, we compute the servo position and steer to make sure our robot is driving forward. To conclude, we run 2 PID algorithms to make sure our robot moves forward in the middle of the field.

	During moving forward by the PID centering algorithm, we limit our heading from -15 to +15 degrees to prevent our robot from colliding with the wall.

	Next, when one of the ultrasonic sensors detect the distance is more than 60cm, we can determine that we are going to turn to that side. Therefore, the servo will rotate to steer and the robot will turn to that side. Meanwhile, we use the 9-axis imu to check our heading, once the heading reach 90 degrees, we stop the turning action and continue to run with the PID centering algorithm, 

	Lastly, the above procedures will repeat for 12 times to run for 3 full laps and the robot will continue to drive forwards until it reaches the original position which we measured at the beginning of the round. 


Obstacle Challenge:

	First, our robot will not start in the parking zone as we don’t want to make our program more complicated and difficult to maintain. When our robot starts, our robot will use the camera image to detect the red or green traffic light. We use OpenCV as it is simple and user-friendly. We apply a HSV mark on the image to find out the red and green object in the image. Next, we compare the y-coordinates of the traffic lights as lower y-coordinates means a closer distance from the robot. Then, our robot will drive to the corresponding side of the traffic light. For example, our robot will first steer to the left and drive straight until the red traffic light is on the left hand side of our camera image. Then, our robot will turn back to 0 degrees which is parallel to the side walls. After the traffic light completely disappears from the camera image, we continue with another traffic light or run the same PID centering algorithm as the open challenge.

	Next, when one of the ultrasonic sensors detect the distance is more than 60cm, we determine we need to turn for 90 degrees and do the same as the open challenge.

	Lastly, the above procedures will repeat for 12 times to run for 3 full laps and stop after that.
