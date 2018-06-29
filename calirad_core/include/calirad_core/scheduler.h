#ifndef CALRAD_SCHEDULER_H
#define CALRAD_SCHEDULER_H

#include "calirad_core/matching.h"
#include "calirad_core/optimization.h"
#include "calirad_core/track_log.h"
#include "ros/ros.h"
#include <geometry_msgs/TransformStamped.h>
#include <memory>
#include <string>
#include <tf2/LinearMath/Transform.h>
#include <tf2/buffer_core.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace calirad {
#define CALIRAD_OPTIMIZATION_RATE 1

class Scheduler {
public:
  Scheduler(ros::NodeHandle nh, std::string subscribed_topic_sensor1,
            std::string subscribed_topic_sensor2);
  // void setTrackLogs(std::shared_ptr<TrackLog> track_log_1,
  // std::shared_ptr<TrackLog> track_log_2);
  void setTimerDuration(ros::Duration duration);
  void broadcastEstimatedTransform();

private:
  void timerCallback(const ros::TimerEvent &event);
  void matchesToNonLinRotationOpt();
  ros::Timer _timer;
  ros::NodeHandle _nh;
  TrackLog _log_sensor1;
  TrackLog _log_sensor2;
  MatchedSegments _matched_segments;
  tf2::Transform _s1_to_s2_transform;
  tf2_ros::Buffer _tfBuffer;
  
};
} // namespace calirad

#endif