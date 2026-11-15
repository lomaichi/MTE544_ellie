import sys

from utilities import Logger

from rclpy.time import Time

from utilities import euler_from_quaternion, calculate_angular_error, calculate_linear_error
from rclpy.node import Node
from geometry_msgs.msg import Twist

from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry as odom

from sensor_msgs.msg import Imu
from kalman_filter import kalman_filter

from rclpy import init, spin, spin_once

import numpy as np
import message_filters

rawSensors=0
kalmanFilter=1
odom_qos=QoSProfile(reliability=2, durability=2, history=1, depth=10)
imu_qos=QoSProfile(reliability=2, durability=2, history=1, depth=10)
# loggerHeaders_loc=["imu_ax", "imu_ay", "kf_ax", "kf_ay","kf_vx","kf_w","kf_x", "kf_y","stamp"]
# loggerHeaders_odom=["imu_ax", "imu_ay", "kf_ax", "kf_ay","kf_vx","kf_w","kf_x", "kf_y","stamp"]

class localization(Node):
    
    def __init__(self, type, dt, loggerName="robotPose.csv", loggerHeaders=["imu_ax", "imu_ay", "kf_ax", "kf_ay","kf_vx","kf_w","kf_x", "kf_y","stamp"]):

        super().__init__("localizer")

        self.loc_logger=Logger( loggerName , loggerHeaders)
        self.odom_logger=Logger("odom.csv", loggerHeaders)
        self.pose=None
        
        if type==rawSensors:
            self.initRawSensors()
        elif type==kalmanFilter:
            self.initKalmanfilter(dt)
        else:
            print("We don't have this type for localization", sys.stderr)
            return  

    def initRawSensors(self):
        self.create_subscription(odom, "/odom", self.odom_callback, qos_profile=odom_qos)
        
    def initKalmanfilter(self, dt):
        
        # TODO Part 3: Set up the quantities for the EKF (hint: you will need the functions for the states and measurements)
        
        x= np.array([0, 0, 0, 0, 0, 0]) #initial state; must be 6x1 (x, y, th, w, v, vdot); 
                                        #same dimension as in kalman filter
        
        Q= 0.1*np.eye(6) #arbitrary initial value; 6x6 because state x is 6x1
 
        # R= 0.4*np.eye(4) #arbitrary initial value; be 4x4 because measurement z is 4x1 (v, w, ax, ay)
        R= np.diag([0.1, 0.1, 0.6, 0.7]) # same as above but with different values for each measurement
        
        P= 0.2*np.eye(6) # initial covariance; 6x6 because state x is 6x1
        
        self.kf=kalman_filter(P,Q,R, x, dt)
        
        # TODO Part 3: Use the odometry and IMU data for the EKF
        self.odom_sub=message_filters.Subscriber(self, odom, "/odom", qos_profile=odom_qos)
        self.imu_sub=message_filters.Subscriber(self, Imu, "/imu", qos_profile=imu_qos)
        
        time_syncher=message_filters.ApproximateTimeSynchronizer([self.odom_sub, self.imu_sub], queue_size=10, slop=0.1)
        time_syncher.registerCallback(self.fusion_callback)
    
    def fusion_callback(self, odom_msg: odom, imu_msg: Imu):
        
        # TODO Part 3: Use the EKF to perform state estimation
        # Take the measurements
        # your measurements are the linear velocity and angular velocity from odom msg
        # and linear acceleration in x and y from the imu msg
        # the kalman filter should do a proper integration to provide x,y and filter ax,ay
        v=odom_msg.twist.twist.linear.x
        w=odom_msg.twist.twist.angular.z
        ax=imu_msg.linear_acceleration.x
        ay=imu_msg.linear_acceleration.y
        z= np.array([v, w, ax, ay])
        
        # Implement the two steps for estimation
        self.kf.predict()
        self.kf.update(z)
        
        # Get the estimate
        xhat=self.kf.get_states()

        # Update the pose estimate to be returned by getPose
        self.pose=[xhat[0], xhat[1], xhat[2], odom_msg.header.stamp]
                                      #self.pose should only consist of x, y, th; because that's the output of odom
                                      #not the same as in the kalman filter (which has 6 states)
                                      #add the stamp too to retain original structure

        # TODO Part 4: log your data
        # headers: imu_ax, imu_ay, kf_ax, kf_ay, kf_vx, kf_w, kf_x, kf_y, stamp
        # state xhat = (x, y, th, w, v, vdot); kf_ax = vdot, kf_ay = v*w
        self.loc_logger.log_values([ax, ay, xhat[5], xhat[4]*xhat[3], xhat[4], xhat[3],
                                    xhat[0], xhat[1], Time.from_msg(odom_msg.header.stamp).nanoseconds])

        self.odom_logger.log_values([ax, ay, ax, ay, v, w, odom_msg.pose.pose.position.x, 
                                     odom_msg.pose.pose.position.y, Time.from_msg(odom_msg.header.stamp).nanoseconds])
      
    def odom_callback(self, pose_msg):
        
        self.pose=[ pose_msg.pose.pose.position.x,
                    pose_msg.pose.pose.position.y,
                    euler_from_quaternion(pose_msg.pose.pose.orientation),
                    pose_msg.header.stamp]

        self.loc_logger.log_values([0, 0, 0, 0, pose_msg.twist.twist.linear.x, pose_msg.twist.twist.angular.z,
                                    pose_msg.pose.pose.position.x, pose_msg.pose.pose.position.y,
                                    Time.from_msg(pose_msg.header.stamp).nanoseconds])

    # Return the estimated pose
    def getPose(self):
        return self.pose


if __name__=="__main__":
    
    init()
    
    LOCALIZER=localization()
    
    spin(LOCALIZER)
