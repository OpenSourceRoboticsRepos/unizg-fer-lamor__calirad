#!/usr/bin/env python

import rospy
import time
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from radar_interface.msg import RadarTargetArray
from radar_interface.msg import RadarTarget
from sensor_msgs.msg import Image
from std_msgs.msg import String
import message_filters
from visualization_msgs.msg import Marker
from std_msgs.msg import Empty
from apriltags2_ros.msg import AprilTagDetectionArray
import math
#from test.msg import dat


class Track_Filtering:

     def track_callback(self,AllTargets):
            radar_target=[]
            
            print (  self.tag_position_recieved)
            if(self.tag_position_recieved):
                for target in AllTargets.targets:

                    self.x_target_position=target.range*math.cos(target.azimuth)
                    self.y_target_position=target.range*math.sin(target.azimuth)


                    #print ( self.x_target_position, self.y_target_position)

                
             
                    if(np.linalg.norm([self.z_camera_position-self.x_target_position,-self.x_camera_position-self.y_target_position]) <1.5 and self.z_camera_position!=0 and self.x_target_position!=0 and self.x_camera_position!=0 and self.y_target_position!=0):

                        radar_target.append(target)


                        print (self.z_camera_position,-self.x_camera_position,self.x_target_position,self.y_target_position)
                try:
                 
                    self.filtred_targets.header=AllTargets.header
                    self.filtred_targets.targets=radar_target[:]
                except:
                    print "problem coppying header info "

                


                self.radar_targets_recieved=True
                self.tag_position_recieved=False
                return "done filtering "


     def camera_callback(self,msg):
        try:
                
            self.x_camera_position=msg.detections[0].pose.pose.pose.position.x
            self.y_camera_position=msg.detections[0].pose.pose.pose.position.y
            self.z_camera_position=msg.detections[0].pose.pose.pose.position.z
            self.tag_position_recieved=True
            self.tag=msg
            self.tag_position_recieved=True
         

            return "tags recieved"
        except:
            return


        
   
     def __init__(self):

    
        self.filtred_targets=RadarTargetArray()
        self.tag=AprilTagDetectionArray()
        

        self.tag_position_recieved=False
        self.radar_targets_recieved=False

        self.x_camera_position=0.0
        self.y_camera_position=0.0
        self.z_camera_position=0.0

        self.x_target_position=0.0
        self.y_target_position=0.0
       
        

        rospy.Subscriber("/srr2/targets_right",RadarTargetArray,self.track_callback)
        rospy.Subscriber("/tag_detections",AprilTagDetectionArray,self.camera_callback)

        pub = rospy.Publisher("radar_filtred_targets",RadarTargetArray, queue_size=1000)
        pub_tags = rospy.Publisher("tag",AprilTagDetectionArray, queue_size=1000)
        while not rospy.is_shutdown():
            
          
             if  (self.radar_targets_recieved):
               
                pub.publish(self.filtred_targets)
                pub_tags.publish(self.tag)
        
              
                self.radar_targets_recieved = False

   
   

if __name__ == '__main__':
    rospy.init_node('targets_filtering', anonymous=True)
    track_filtering=Track_Filtering()





