# Project Overview
Welcome to the robotic_vision_final_project wiki!

The goal of this project was to build a simple robot that could balance a ball on a platform while simultaneously controlling the ball's position, using a raspberry pi, an Arduino Pro Mini, and two servo motors.  The RPi 3 is used to run the computer vision and control algorithms, while the RPi camera would be used for position feedback for the controller. The Arduino is only used to generate PWM for the servo motors. The RPi computes position using the camera feedback, runs the feedback through a PID or LQR controller, and sends out servo commands to the Arduino Pro Mini which controls the servo positions.

### Control Architecture

![control architecture](https://github.com/natd89/robotic_vision_final_project/blob/master/bb_robot_architecture.png)

### Build Images

[Link to Images](https://github.com/natd89/robotic_vision_final_project/tree/master/Build%20Images%20for%20BB%20Robot)

### List of Materials

1. [Raspberry Pi 3](https://www.amazon.com/Vilros-Raspberry-Clear-Power-Supply/dp/B01D92SSX6/ref=sr_1_9?s=pc&ie=UTF8&qid=1523636281&sr=1-9&keywords=raspberry+pi+3) 
2. [2 X Servo Motors](https://hobbyking.com/en_us/hxt-5010-twin-bearing-digital-servo-6-9kg-0-16sec-39-2g.html) 
3. [Raspberry Pi Camera](https://www.amazon.com/gp/product/B01ER2SKFS/ref=oh_aui_detailpage_o03_s00?ie=UTF8&psc=1)
4. [Arduino Pro Mini](https://www.sparkfun.com/products/11113) 
5. [DXF for Platform Build](https://github.com/natd89/robotic_vision_final_project/blob/master/ballBallancingJig.dxf)
6. [Universal Joint (table top pivot)](https://www.homedepot.com/p/Husky-1-4-in-Drive-Universal-Joint-H4DUNIV/202911953)
7. Miscellaneous Electronics Stuff
   * jumper wires
   * breadboard
   * capacitors
   * LEDs

# Robot Dynamics
A note before I discuss the dynamics of the system. The only reason to develop dynamic equations is to come up with a model that can be used for model based control or simulation. Simulating the robot was out of the scope of this project, so I ignore that, but I was interested in using LQR for the controller. Since LQR is model based control I needed the dynamics of the system which were relatively straight forward.

I first split up the dynamics into two equations: 1) the XZ plane and 2) the YZ plane.The image below shows a free body diagram of the two side views.

![ball balancing robot](https://github.com/natd89/robotic_vision_final_project/blob/master/fbd_bb_robot.png)

This of course is a very broad simplification of the actual dynamics. When the _full_ equations of motion are linearized they simplify quite nicely, and the separate 2-D views are an appropriate approximation. ![theta](https://latex.codecogs.com/gif.latex?%5Ctheta) and ![phi](https://latex.codecogs.com/gif.latex?%5CPhi) are defined as positive rotations about the x and y axes respectively. Thus the forces acting on the ball in the x and y directions are:

![force in x](https://latex.codecogs.com/gif.latex?F_%7Bx%7D%20%3D%20mgsin%28%5Ctheta%29)    and   ![force in y](https://latex.codecogs.com/gif.latex?F_%7By%7D%20%3D%20-mgsin%28%5Cphi%29)

Using these two equations the state space representation is shown below as:

![ball balancing robot equations of motion](https://latex.codecogs.com/gif.latex?%7B%5Cbegin%7Bbmatrix%7D%20%5Cdot%7Bx%7D%5C%5C%20%5Cdot%7By%7D%5C%5C%20%5Cddot%7Bx%7D%5C%5C%20%5Cddot%7By%7D%7D%20%5Cend%7Bbmatrix%7D%7D%3D%7B%5Cbegin%7Bbmatrix%7D%200%26%200%26%201%26%200%5C%5C%200%26%200%26%200%26%201%5C%5C%200%26%200%26%200%26%200%5C%5C%200%26%200%26%200%26%200%20%5Cend%7Bbmatrix%7D%5Cbegin%7Bbmatrix%7D%20x%5C%5C%20y%5C%5C%20%5Cdot%7Bx%7D%5C%5C%20%5Cdot%7By%7D%20%5Cend%7Bbmatrix%7D&plus;%5Cbegin%7Bbmatrix%7D%200%20%26%200%5C%5C%200%26%200%5C%5C%20g%26%200%5C%5C%20-g%260%20%5Cend%7Bbmatrix%7D%5Cbegin%7Bbmatrix%7D%20u_%7B1%7D%5C%5C%20u_%7B2%7D%20%5Cend%7Bbmatrix%7D)

# Robot Vision

Using OpenCV on the RPi was not as straight forward as it usually is in Linux. The first obstacle is downloading it on the RPi, but there are some good helps online if you google 'how to install OpenCV on Raspberry Pi 3'. The second obstacle was figuring out how to access and get information from the RPi camera. The link that helped me the most in overcoming this obstacle is below:

 https://www.pyimagesearch.com/2015/03/30/accessing-the-raspberry-pi-camera-with-opencv-and-python/

I had to modify the image size in order to get the frame rate I wanted. I wanted more than 30 frames per second, but when I first turned on the camera and ran my code, I was getting frames at about 5hz. I needed more so I had to shrink my image size down quite a bit. The lowest resolution I used was 160x128. This still gave me a good enough resolution for positioning. A length of 128 pixels was equivalent to about 6 inches, which meant that my position resolution was about 0.047 inches. This was most likely another cause for noisy position estimates which ultimately affected the noise in the servo motors.

Once I had camera data, I was able to do use the CamShift algorithm to track the position of the ball. The only thing that CamShift needs to create a bounding box is a mask, or a binary image. I found it difficult to get a good mask using HSV images. I found the most effective method for creating a mask was to place a white piece of paper on the platform and use a black ball to obtain a high contrast between the platform and the ball. I then thresholded the image so that only black colors would be seen in the binary image. There was still some noise due to shadows from the camera support frame, so I had to use OpenCV's erode and dilate functions to get rid of noise. This cleared up the image enough to allow for good position estimation. 

![cam shift and mask](https://github.com/natd89/robotic_vision_final_project/blob/master/ball_and_mask.png)

A link to the vision code for the project is listed below:

https://github.com/natd89/robotic_vision_final_project/blob/master/video_cam_shift.py

# Robot Control 

We can now use the equations of motion to form an LQR controller. In order to do this I had to install the python control systems library found at http://python-control.readthedocs.io/en/latest/intro.html. The function to use is the `K = control.lqr(A,B,Q,R)`. The Q matrix is a waiting matrix on the states and is the same size as A. R is an input waiting matrix that is a square matrix with dimensions matching the total number of inputs _u_. The input _u_ is calculated as follows, `u=K*x`, where _x_ equals your state vector. The following link shows the code for my LQR controller.

https://github.com/natd89/robotic_vision_final_project/blob/master/lqr_control.py 

Here's a video of the LQR controller in action (I didn't spend a lot of time on tuning it):

https://youtu.be/3-jmWaUG50Y

LQR wasn't working as well as I had hoped, and I'm pretty sure its due to errors from manufacturing (this was handmade, so errors can be expected). Because of errors introduced by manufacturing the ball just couldn't get to the 0 position without trying to really fidget with tuning parameters and servo motor offsets, etc. I decided to move to a PID controller since it wouldn't send specific servo positions but would just tell the servos if they needed to change by a certain amount. The code for the PID controller can be found below:

https://github.com/natd89/robotic_vision_final_project/blob/master/pid_control.py

Here's a video to show that the PID controller does perform better...probably because it was much easier for me to tune than the LQR controller. 

https://youtu.be/inSCLm25QR0

### PWM Issues and Solution
Most of the performance improvement was due to the integrator getting rid of most of the steady state error. The servos jitter more than I would like them to, but this doesn't seem to be an issue with the PWM signal. Because the position feedback is noisy (even though I low-pass filtered it), the servo commands are noisy. The servos were doing what they were told to do. I initially had the PWM generated by the RPi, but the PWM generated by the RPi is software PWM and not hardware PWM. The difference is that hardware PWM has consistent timing, but software PWM can be interrupted if running multiple programs at a time on the RPi. I overcame this by outsourcing the PWM generation with an Arduino Pro Mini. I would send servo commands to the Arduino via I2C (pins 3 and 5 on the Raspberry Pi, and pins A4 and A5 on the Arduino), where an interrupt would detect the commands and generate hardware PWM signals. This dramatically improved the servo control.

![](https://docs.microsoft.com/en-us/windows/iot-core/media/pinmappingsrpi/rp2_pinout.png)
![](https://img00.deviantart.net/8f5c/i/2015/233/1/a/_arduino_r___like_pro_mini_pinout_diagram_by_adlerweb-d96h91k.png)

Here's the servo command code used on the Arduino: 

https://github.com/natd89/robotic_vision_final_project/blob/master/arduiono_i2c.ino

