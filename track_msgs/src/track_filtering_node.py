#!/usr/bin/env python

import rospy
import time
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from radar_interface.msg import RadarTrackArray
from radar_interface.msg import RadarTrack
from sensor_msgs.msg import Image
from std_msgs.msg import String
import message_filters
from visualization_msgs.msg import Marker
from std_msgs.msg import Empty
from apriltags2_ros.msg import AprilTagDetectionArray
#from test.msg import dat


class Track_Filtering:

     def track_callback(self,AllTracks):
            radar_track=[]
            self.filtred_tracks.tracks=[]

            if(self.tag_position_recieved):
                for track in AllTracks.tracks:

                    self.x_track_position=track.pos.x
                    self.y_track_position=track.pos.y

                
                    #if(abs(self.z_camera_position-self.x_track_position) <1 and abs(-self.x_camera_position-self.y_track_position) <1 and self.z_camera_position!=0 and self.x_track_position!=0 and self.x_camera_position!=0 and self.y_track_position!=0):
                    if(np.linalg.norm([self.z_camera_position-self.x_track_position,-self.x_camera_position-self.y_track_position]) <1.5 and self.z_camera_position!=0 and self.x_track_position!=0 and self.x_camera_position!=0 and self.y_track_position!=0):
			track.id = 0
                        radar_track.append(track)


                        #print (self.z_camera_position,-self.x_camera_position,self.x_track_position,self.y_track_position)
                
                self.filtred_tracks.header.seq=AllTracks.header.seq
                self.filtred_tracks.header.stamp=AllTracks.header.stamp
                self.filtred_tracks.header.frame_id=AllTracks.header.frame_id

                self.filtred_tracks.tracks=radar_track[:]

                self.filtred_tracks.vehicle_info=AllTracks.vehicle_info



                self.radar_tracks_recieved=True
                self.tag_position_recieved=False
                return "done filtering "


     def camera_callback(self,msg):
        try:
                
            self.x_camera_position=msg.detections[0].pose.pose.pose.position.x
            self.y_camera_position=msg.detections[0].pose.pose.pose.position.y
            self.z_camera_position=msg.detections[0].pose.pose.pose.position.z
            self.tag_position_recieved=True
            self.tag=msg

            return "tags recieved"
        except:
            return


        
   
     def __init__(self):

    
        self.filtred_tracks=RadarTrackArray()
        self.tag=AprilTagDetectionArray()
        

        self.tag_position_recieved=False
        self.radar_tracks_recieved=False

        self.x_camera_position=0.0
        self.y_camera_position=0.0
        self.z_camera_position=0.0

        self.x_track_position=0.0
        self.y_track_position=0.0
        self.z_track_position=0.0
        

        rospy.Subscriber("/esr/tracks",RadarTrackArray,self.track_callback)
        rospy.Subscriber("tag_detections",AprilTagDetectionArray,self.camera_callback)

        pub = rospy.Publisher("radar_filtred_tracks",RadarTrackArray, queue_size=1000)
        pub_tags = rospy.Publisher("tag",AprilTagDetectionArray, queue_size=1000)
        while not rospy.is_shutdown():
            
          
             if  (self.radar_tracks_recieved):
                pub.publish(self.filtred_tracks)
                pub_tags.publish(self.tag)
        
              
                self.radar_tracks_recieved = False

   
   

if __name__ == '__main__':
    rospy.init_node('tracks_filtering', anonymous=True)
    track_filtering=Track_Filtering()





