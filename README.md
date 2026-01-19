For safety and the avoidance of NDA breach this package has been simplified to remove all noticable connections to the compagny and its internal project, this includes hardware connections given those are also confidential.
This workspace serves only as an example for the Fontys Adaptive Robotics minor as a handin for ROS Level III.

The my_bot pkg:
  Information:
    This pkg simulates an electric vehicle with a mechanical rear differential and ackermann steering on the front axle.
    The vehicle the simulation is based on does not have any suspension and has solid front an rear axles.
    The pkg has a custom gz sim and corresponding ackermann controller to drive the sim
    Given that the hardware connections have been removed for the NDA the input will be simulated using a xbox controller. 

  Using the pkg:
    All needed variables to reconfigure this package to another ackermann robot are listed in my_bot/config/parameters.yaml. The only other thing that needs to be changed is the robot model. 
    The model is split up into serveral files to make it easier to alter. All variables that could need changing are listed in args.xacro. Colours need to be manually edited for each link.
    
  Sensors:
    The system uses a 360 degree sensor array. Physically the system it consist of 2 lidars and 8 ultrasonic sensors. 
    The pkg only uses the Lidars given that the ultrasonic sensors are only used for emergency stops.
    When an emergency stop is triggered the complete car shuts down, the sensors are fully hardwired outside the ros environment for dual channel safety. This means that the sensors are not included in the pkg
    The ros system does know when an emergency stop is triggered, it has a hardware connection but for the NDA its removed.

  Lidar:
    The front lidar needs to publish to /front_scan.
    The rear lidar needs to publish to /rear_scan.
  
  Input_controller:
    This controller acts as the simulation input. It uses the joy nodes to get information from a xbox controller. It gets the lidar input from the topics mentionded above. it computes the lidar data with the input from the xbox controller to dedermine the nececarry action to take: Emergency stop or Avoidance of an obstacle

  Vehicle_controller:
    This is the actual ros_controller used to calculate the ackermann steering angles for each wheel and the needed odometry.
    It also calculated individual rear wheel speeds, this way it is possible to use 2 rear motors instead of a mechanical differential. 
    If not using a differential, use the velocity topic as output for the hardware abstraction layer.
    For the steering, this controller was specifically hardcoded for the steering system that is used in all the compagny's robots.
    There are 2 posibilities for usage for a different robot, have a seperate actuator for each front wheel or calculate the exact system dynamics of your vehicle so steering_angle can be used.
    
Launching:
  You can either induvidually launch the seperate controller with the sim or use complete.launch.py to launch everything at once


    
    
             
  
  
    
