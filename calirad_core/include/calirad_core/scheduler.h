#ifndef CALRAD_SCHEDULER_H
#define CALRAD_SCHEDULER_H

#include "calirad_core/track_log.h"
#include "calirad_core/matching.h"
#include "calirad_core/optimization.h"
#include "ros/ros.h"
#include <memory>
#include <string>

namespace calirad {
#define CALIRAD_OPTIMIZATION_RATE 1

class Scheduler {
public:
  Scheduler(ros::NodeHandle nh, std::string subscribed_topic_sensor1,
            std::string subscribed_topic_sensor2);
  // void setTrackLogs(std::shared_ptr<TrackLog> track_log_1,
  // std::shared_ptr<TrackLog> track_log_2);
  void setTimerDuration(ros::Duration duration);

private:
  void timerCallback(const ros::TimerEvent &event);
  void matchesToNonLinRotationOpt();
  ros::Timer _timer;
  ros::NodeHandle _nh;
  TrackLog _log_sensor1;
  TrackLog _log_sensor2;
  MatchedSegments _matched_segments;
};
} // namespace calirad

#endif