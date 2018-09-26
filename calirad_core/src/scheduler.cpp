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

  int number_of_matches = _matched_segments._matches.size();
  std::cout << "Number of matches: " << _matched_segments._matches.size()
            << std::endl;
  if (number_of_matches) {
    matchesToNonLinRotationOpt();
  }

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

  // double quaternion[4];
  // non_lin_rotation_opt.getQuaternion(quaternion);

  Eigen::Vector3d angle_axis = non_lin_rotation_opt.getAngleAxis();
  double angle = angle_axis.norm();
  Eigen::Vector3d axis;
  if (angle != 0.0) {
    axis = angle_axis.normalized();
  } else {
    axis << 0, 0, 1;
  }

  

  tf2::Vector3 tf2_axis(axis[0], axis[1], axis[2]);

  std::cout << angle_axis[0] << "," << angle_axis[1] << "," << angle_axis[2]
            << " , " << angle << " , " << tf2_axis[0] << "," << tf2_axis[1] << ","
            << tf2_axis[2] << std::endl;

  tf2::Quaternion tf2_quaternion(tf2_axis, angle);

  _s1_to_s2_transform.setRotation(tf2_quaternion);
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
  tf2_ros::TransformListener tfListener(_tfBuffer);

  std::string frame_id_sensor1 = _log_sensor1.getFrameId();
  std::string frame_id_sensor2 = _log_sensor2.getFrameId();

  geometry_msgs::TransformStamped bl_to_s1_transform_stamped;
  std::cout << frame_id_sensor1 << std::endl;

  // // problem with lookupTransform
  try {
    // tfListener.waitForTransform('sensor1',"base_link", ros::Time(0),
    // ros::Duration(10.0) );
    bl_to_s1_transform_stamped = _tfBuffer.lookupTransform(
        "base_link", "sensor1", ros::Time(0), ros::Duration(0.5));
    // std::cout << "BU" << std::endl;
  } catch (tf2::TransformException &ex) {
    ROS_WARN("%s", ex.what());
    return;
  }

  tf2::Transform bl_to_s1_transform;
  tf2::transformMsgToTF2(bl_to_s1_transform_stamped.transform,
                         bl_to_s1_transform);

  tf2::Transform bl_to_s2_transform = bl_to_s1_transform * _s1_to_s2_transform;

  // end of problem

  // tf2::Transform bl_to_s2_transform = _s1_to_s2_transform;

  std::cout << "base link to s2: "
            << bl_to_s2_transform.getRotation().getAxis().x() << ","
            << bl_to_s2_transform.getRotation().getAxis().y() << ","
            << bl_to_s2_transform.getRotation().getAxis().z() << ",   "
            << bl_to_s2_transform.getRotation().getAngle() << "," << std::endl;

  std::cout << "base link to s1: "
            << bl_to_s1_transform.getRotation().getAxis().x() << ","
            << bl_to_s1_transform.getRotation().getAxis().y() << ","
            << bl_to_s1_transform.getRotation().getAxis().z() << ",   "
            << bl_to_s1_transform.getRotation().getAngle() << "," << std::endl;

  std::cout << "s1 to s2: " << _s1_to_s2_transform.getRotation().getAxis().x()
            << "," << _s1_to_s2_transform.getRotation().getAxis().y() << ","
            << _s1_to_s2_transform.getRotation().getAxis().z() << ",   "
            << _s1_to_s2_transform.getRotation().getAngle() << "," << std::endl;

  static tf2_ros::TransformBroadcaster br;
  geometry_msgs::TransformStamped bl_to_s2_transform_stamped;

  frame_id_sensor2 = "sensor2_est";
  tf2::transformTF2ToMsg(bl_to_s2_transform, bl_to_s2_transform_stamped,
                         ros::Time::now(), "base_link", frame_id_sensor2);

  // bl_to_s2_transform_stamped.child_frame_id = frame_id_sensor2;
  std::cout << bl_to_s2_transform_stamped.child_frame_id << std::endl;

  br.sendTransform(bl_to_s2_transform_stamped);
}