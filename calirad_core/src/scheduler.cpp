#include "calirad_core/scheduler.h"

using namespace calirad;

Scheduler::Scheduler(ros::NodeHandle nh, std::string subscribed_topic_sensor1,
                     std::string subscribed_topic_sensor2)
    : _log_sensor1(subscribed_topic_sensor1),
      _log_sensor2(subscribed_topic_sensor2) {
  _nh = nh;
  //   ;
  //   _log_sensor2(subscribed_topic_sensor2);
};

// void Scheduler::setTrackLogs(std::shared_ptr<TrackLog> track_log_1,
//                   std::shared_ptr<TrackLog> track_log_2) {
//                       std::cout <<1  << std::endl;
//   _track_log_1 = track_log_1;
//   _track_log_2 = track_log_2;
//   std::cout <<2  << std::endl;
// }

void Scheduler::setTimerDuration(ros::Duration duration) {
  _timer = _nh.createTimer(duration, &Scheduler::timerCallback, this);
}

void Scheduler::timerCallback(const ros::TimerEvent &event) {
  //   std::cout << _log_sensor1.getFrameNumber() << std::endl;
  int last_frame_index = _log_sensor1.getFrameNumber() - 1;
  std::shared_ptr<TrackFrame> last_frame =
      _log_sensor1.getFramePtr(last_frame_index);

  _matched_segments.clearMatches();
  _matched_segments.simpleMatching(_log_sensor1, _log_sensor2);
  
  std::cout << "Number of matches: " << _matched_segments._matches.size() << std::endl;
  matchesToNonLinRotationOpt();

  //   std::cout << last_frame->getTrackPtr(0)->getPos() << std::endl;

  // std::cout << 1 << std::endl;
  // std::cout << _track_log_1->getFrameNumber() << std::endl;
  // std::cout << 2 << std::endl;
};

void Scheduler::matchesToNonLinRotationOpt() {

  NonLinRotationOpt non_lin_rotation_opt;

  for (size_t i = 0; i < _matched_segments._matches.size(); i++) {
    std::pair<int, int> index_sensor1 =
        _matched_segments._matches[i].getIndexSensor1();
    std::pair<int, int> index_sensor2 =
        _matched_segments._matches[i].getIndexSensor2();

    Eigen::Vector3d vel_sensor1 =
        (_log_sensor1.getTrackPtr(index_sensor1))->getVel();
    Eigen::Vector3d vel_sensor2 =
        (_log_sensor2.getTrackPtr(index_sensor2))->getVel();
    // std::cout << vel_sensor1[0] << "," << vel_sensor1[1] << ","
    //           << vel_sensor1[2] << std::endl;
    // std::cout << vel_sensor2[0] << "," << vel_sensor2[1] << ","
    //           << vel_sensor2[2] << std::endl
    //           << std::endl;

    non_lin_rotation_opt.addCorrespondence(vel_sensor1, vel_sensor2);
  }
  non_lin_rotation_opt.solve();
  Eigen::Vector3d euler_angles = non_lin_rotation_opt.getEulerAngles();
}
