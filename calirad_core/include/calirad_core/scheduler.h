/**
 *  This file is a part of calirad.
 *
 *  Copyright (C) 2018 Juraj Persic, University of Zagreb Faculty of Electrical
 Engineering and Computing

 *  calirad is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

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