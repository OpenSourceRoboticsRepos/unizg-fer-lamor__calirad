#!/usr/bin/env python
import rospy
from track_msgs.msg import Track3Array
from track_msgs.msg import Track3
from geometry_msgs.msg import PoseStamped
from apriltags2_ros.msg import AprilTagDetectionArray

pub = rospy.Publisher('track3_arrayalpha', Track3Array, queue_size=10)

def callback(tag):
    global pub
    # rospy.loginfo(rospy.get_caller_id() + "I heard %s", data.data)
    track_array = Track3Array()
    track_array.header = tag.header
    track = Track3()
    track.pos.x = tag.detections[0].pose.pose.pose.position.x
    track.pos.y = tag.detections[0].pose.pose.pose.position.y
    track.pos.z = tag.detections[0].pose.pose.pose.position.z
    track.id = 0
    track.status = 1
    track_array.tracks.append(track)
    pub.publish(track_array)
    print(track.pos.x)

def listener():

    rospy.Subscriber("tag_detections", AprilTagDetectionArray, callback)
    rospy.spin()

if __name__ == '__main__':

    rospy.init_node('pose_stamped_to_track3_array', anonymous=True)
    listener()
