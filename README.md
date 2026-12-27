# Autonomous-Repair-System
This project develops a vision-guided robotic system for automated crack detection, localization, measurement, and targeted repair. The system integrates computer vision, inertial sensing, ultrasonic distance measurement, robotic arm control, and fluid dispensing to create an automated inspection and repair pipeline.

The vision system uses OpenCV's Structured Edge Detection to identify prominent edges and potential crack regions in captured images. The input image is resized and preprocessed using Gaussian blurring and normalization before edge detection. Morphological opening and closing operations are then applied to reduce noise and improve the continuity of detected edge regions. Temporal smoothing is also implemented to provide more stable edge information across consecutive frames.

An ultrasonic sensor is used to estimate the distance between the camera and the inspected surface. This distance, together with the detected pixel width of the crack region and a predefined focal length, is used to estimate the physical crack width. The detected image coordinates are subsequently mapped into a three-dimensional coordinate representation using the measured distance and sensor orientation.

An MPU6050 IMU provides acceleration and gyroscope measurements for estimating the system's roll and pitch. A complementary-style filtering approach combines accelerometer-based orientation estimates with integrated gyroscope measurements to obtain smoother orientation data. The resulting orientation information is incorporated into the spatial mapping process.

The system then uses inverse kinematics to calculate the required yaw, pitch, and roll angles for a three-axis robotic arm. Servo motors controlled through a Raspberry Pi and the pigpio library position the arm toward the detected region. Once positioned, a pump controlled through a BTS7960 driver is activated to dispense the repair material onto the targeted location.

The complete system is implemented using a multithreaded architecture consisting of separate camera-capture, image-processing, and display threads. Queue-based communication is used between the processing stages to support continuous real-time operation.

The project demonstrates the integration of computer vision, sensor fusion, 3D spatial mapping, robotic kinematics, embedded systems, and automated actuation for intelligent inspection and targeted repair. It provides a foundation for developing autonomous robotic systems capable of identifying surface defects and performing localized maintenance operations.


## ROS 2 simulation

The folder [auv_repair_sim](auv_repair_sim) contains a ROS 2 and Gazebo simulation that combines this repair system with my [AUV](https://github.com/SagnikMitra023/AUV-System).
