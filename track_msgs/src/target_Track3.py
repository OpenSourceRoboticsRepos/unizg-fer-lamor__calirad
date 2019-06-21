#!/usr/bin/env python
import rospy
from track_msgs.msg import Track3Array
from track_msgs.msg import Track3
from geometry_msgs.msg import PoseStamped
from apriltags2_ros.msg import AprilTagDetectionArray
from radar_interface.msg import RadarTargetArray
from radar_interface.msg import RadarTarget
import math

pub = rospy.Publisher('track3_array_radar_target', Track3Array, queue_size=10)

def callback(radarTargets):
    global pub

    
    if (len(radarTargets.targets) == 0):
	return

    # rospy.loginfo(rospy.get_caller_id() + "I heard %s", data.data)
    try:
        track_array = Track3Array()
        track_array.header = radarTargets.header
        track = Track3()

        track.pos.x = radarTargets.targets[0].range * math.cos(radarTargets.targets[0].azimuth)
        track.pos.y = radarTargets.targets[0].range * math.sin(radarTargets.targets[0].azimuth)
        track.pos.z = 0

        track.id = 0
        track.status =1
        track.extras.append(radarTargets.targets[0].rcs)
        track.extras.append(radarTargets.targets[0].range)
        track.extras.append(radarTargets.targets[0].azimuth)
        track_array.tracks.append(track)
        pub.publish(track_array)
    except Exception as e: print(e)

def listener():

    rospy.Subscriber("/radar_filtred_targets", RadarTargetArray, callback)
    rospy.spin()

if __name__ == '__main__':

    rospy.init_node('radar_targets_to_track3_array', anonymous=True)
    listener()
