#include "calirad_core/scheduler.h"

using namespace calirad;

Scheduler::Scheduler(ros::NodeHandle nh, std::string subscribed_topic_sensor1,
                     std::string subscribed_topic_sensor2)
    : _log_sensor1(subscribed_topic_sensor1),
      _log_sensor2(subscribed_topic_sensor2) {
  _s1_to_s2_transform.setIdentity();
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

  std::cout << "Number of matches: " << _matched_segments._matches.size()
            << std::endl;
  matchesToNonLinRotationOpt();

  broadcastEstimatedTransform();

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
  tf2::Quaternion q;
  q.setEuler(euler_angles[0], euler_angles[1], euler_angles[2]);
  std::cout << euler_angles[0] << ","
            << euler_angles[1] << ","
            << euler_angles[2] << "," << std::endl;
  _s1_to_s2_transform.setRotation(q);
}

// forward-declaration of functions since they are defined in buffer_core.cpp,
// but
// not declared in buffer_core.h
namespace tf2 {
void transformMsgToTF2(const geometry_msgs::Transform &msg,
                       tf2::Transform &tf2);
void transformTF2ToMsg(const tf2::Transform &tf2,
                       geometry_msgs::TransformStamped &msg, ros::Time stamp,
                       const std::string &frame_id,
                       const std::string &child_frame_id);
}

void Scheduler::broadcastEstimatedTransform() {
  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);

  std::string frame_id_sensor1 = _log_sensor1.getFrameId();
  std::string frame_id_sensor2 = _log_sensor2.getFrameId();

  geometry_msgs::TransformStamped bl_to_s1_transform_stamped;
  std::cout << frame_id_sensor1 << std::endl;

  // // problem with lookupTransform
  // try {

  //   bl_to_s1_transform_stamped =
  //       tfBuffer.lookupTransform("sensor1", "base_link", ros::Time(0));
  // } catch (tf2::TransformException &ex) {
  //   ROS_WARN("%s", ex.what());
  //   return;
  // }

  // tf2::Transform bl_to_s1_transform;
  // tf2::transformMsgToTF2(bl_to_s1_transform_stamped.transform,
  //                        bl_to_s1_transform);

  // tf2::Transform bl_to_s2_transform = bl_to_s1_transform *
  // _s1_to_s2_transform;

  // end of problem

  tf2::Transform bl_to_s2_transform = _s1_to_s2_transform;
  std::cout << bl_to_s2_transform.getRotation().x() << ","
            << bl_to_s2_transform.getRotation().y() << ","
            << bl_to_s2_transform.getRotation().z() << ","
            << bl_to_s2_transform.getRotation().getW() << "," << std::endl;
  static tf2_ros::TransformBroadcaster br;
  geometry_msgs::TransformStamped bl_to_s2_transform_stamped;

  frame_id_sensor2 = "sensor2_est";
  tf2::transformTF2ToMsg(bl_to_s2_transform, bl_to_s2_transform_stamped,
                         ros::Time::now(), "base_link", frame_id_sensor2);

  // bl_to_s2_transform_stamped.child_frame_id = frame_id_sensor2;
  std::cout << bl_to_s2_transform_stamped.child_frame_id << std::endl;

  br.sendTransform(bl_to_s2_transform_stamped);
}