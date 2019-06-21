#!/usr/bin/env python
import rospy
from track_msgs.msg import Track3Array
from track_msgs.msg import Track3
from geometry_msgs.msg import PoseStamped
from apriltags2_ros.msg import AprilTagDetectionArray
from radar_interface.msg import RadarTrackArray
from radar_interface.msg import RadarTrack

pub = rospy.Publisher('track3_array_radar', Track3Array, queue_size=10)

def callback(radarTracks):
    global pub

    
    if (len(radarTracks.tracks) == 0):
	return

    # rospy.loginfo(rospy.get_caller_id() + "I heard %s", data.data)
    track_array = Track3Array()
    track_array.header = radarTracks.header
    track = Track3()

    track.pos.x = radarTracks.tracks[0].pos.x
    track.pos.y = radarTracks.tracks[0].pos.y
    track.pos.z = 0
    track.id = radarTracks.tracks[0].id
    track.status =1
    track.extras.append(radarTracks.tracks[0].amplitude)
    track_array.tracks.append(track)
    pub.publish(track_array)


def listener():

    rospy.Subscriber("radar_filtred_tracks", RadarTrackArray, callback)
    rospy.spin()

if __name__ == '__main__':

    rospy.init_node('radar_tracks_to_track3_array', anonymous=True)
    listener()
