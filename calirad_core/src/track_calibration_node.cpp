#include "calirad_core/scheduler.h"
#include "calirad_core/track_log.h"
#include <memory>
#include <ros/ros.h>
#include <string>

int main(int argc, char *argv[]) {

  ros::init(argc, argv, "track_calibration_node");

  ros::NodeHandle nh(""), nh_param("~");

  std::shared_ptr<calirad::TrackLog> log_sensor1 =
      std::make_shared<calirad::TrackLog>(calirad::TrackLog("/tracks_sensor1"));

  std::shared_ptr<calirad::TrackLog> log_sensor2 =
      std::make_shared<calirad::TrackLog>(calirad::TrackLog("/tracks_sensor2"));

  calirad::Scheduler scheduler(nh,"/tracks_sensor1","/tracks_sensor2");

  // scheduler.setTrackLogs(log_sensor1, log_sensor2);

  scheduler.setTimerDuration(ros::Duration(1));

  ros::spin();
  ros::waitForShutdown();
}