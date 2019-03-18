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
                     std::string subscribed_topic_sensor2) {
  s1_to_s2_transform_.setIdentity();
  nh_ = nh;
  time_delay_lower_bound_ = -1.0;
  time_delay_upper_bound_ = 1.0;
  time_delay_ = 0.5;
  log_sensor1_ = std::make_shared<TrackLog>(subscribed_topic_sensor1);
  log_sensor2_ = std::make_shared<TrackLog>(subscribed_topic_sensor2);
  matched_segments_ =
      std::make_shared<MatchedSegments>(log_sensor1_, log_sensor2_);
  matched_segments_->setTimeDelayBounds(time_delay_lower_bound_,
                                        time_delay_upper_bound_);
};

void Scheduler::setTimerDuration(ros::Duration duration) {
  timer_ = nh_.createTimer(duration, &Scheduler::timerCallback, this);
}

void Scheduler::timerCallback(const ros::TimerEvent &event) {

  matched_segments_->clearMatches();
  matched_segments_->simpleGPMatching();
  matched_segments_->interpolateMatchesGP();

  // int number_of_matches = matched_segments_->matches_.size();
  // std::cout << "Number of matches: " << matched_segments_->matches_.size()
  //           << std::endl;
  // if (number_of_matches) {
  //   matchesToNonLinRotationOpt();
  // }
  int number_of_interpolated_matches =
      matched_segments_->interpolated_matches_.size();
  std::cout << "Number of matches: " << number_of_interpolated_matches
            << std::endl;
  if (number_of_interpolated_matches) {
    TimeDelayOpt time_delay_optimization(matched_segments_);
    time_delay_optimization.setBounds(time_delay_lower_bound_,
                                      time_delay_upper_bound_);
    time_delay_optimization.setInitialTimeDelay(time_delay_);
    time_delay_optimization.addCorrespondence();
    time_delay_optimization.solve();
    time_delay_ = time_delay_optimization.getTimeDelay();
    std::cout << "Estimated time delay: " << time_delay_ << std::endl;
    // matchesToPositionRotTransOpt();
  }
  broadcastEstimatedTransform();
};

void Scheduler::matchesToNonLinRotationOpt() {

  NonLinRotationOpt non_lin_rotation_opt;

  for (size_t i = 0; i < matched_segments_->matches_.size(); i++) {
    std::pair<int, int> index_sensor1 =
        matched_segments_->matches_[i].getIndexSensor1();
    std::pair<int, int> index_sensor2 =
        matched_segments_->matches_[i].getIndexSensor2();

    Eigen::Vector3d vel_sensor1 =
        (log_sensor1_->getTrackPtr(index_sensor1))->getVel();
    Eigen::Vector3d vel_sensor2 =
        (log_sensor2_->getTrackPtr(index_sensor2))->getVel();

    non_lin_rotation_opt.addCorrespondence(vel_sensor1, vel_sensor2);
  }
  non_lin_rotation_opt.solve();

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
            << " , " << angle << " , " << tf2_axis[0] << "," << tf2_axis[1]
            << "," << tf2_axis[2] << std::endl;

  tf2::Quaternion tf2_quaternion(tf2_axis, angle);

  s1_to_s2_transform_.setRotation(tf2_quaternion);
}

void Scheduler::matchesToPositionRotTransOpt() {

  PositionRotTransOpt optimization;

  for (size_t i = 0; i < matched_segments_->interpolated_matches_.size(); i++) {
    Eigen::Vector3d position_sensor1, position_sensor2;
    matched_segments_->interpolated_matches_[i].getPositions(&position_sensor1,
                                                             &position_sensor2);

    optimization.addCorrespondence(position_sensor1, position_sensor2);
  }

  optimization.solve();
  Eigen::Vector3d angle_axis, translation;
  optimization.getTranslation(&translation);
  optimization.getAngleAxis(&angle_axis);

  double angle = angle_axis.norm();
  Eigen::Vector3d axis;
  if (angle != 0.0) {
    axis = angle_axis.normalized();
  } else {
    axis << 0, 0, 1;
  }

  tf2::Vector3 tf2_axis(axis[0], axis[1], axis[2]);

  // std::cout << angle_axis[0] << "," << angle_axis[1] << "," << angle_axis[2]
  //           << " , " << angle << " , " << tf2_axis[0] << "," << tf2_axis[1]
  //           << "," << tf2_axis[2] << std::endl;

  tf2::Quaternion tf2_quaternion(tf2_axis, angle);

  s1_to_s2_transform_.setRotation(tf2_quaternion);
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
} // namespace tf2

void Scheduler::broadcastEstimatedTransform() {
  tf2_ros::TransformListener tfListener(tf_buffer_);

  std::string frame_id_sensor1 = log_sensor1_->getFrameId();
  std::string frame_id_sensor2 = log_sensor2_->getFrameId();

  geometry_msgs::TransformStamped bl_to_s1_transform_stamped;
  std::cout << frame_id_sensor1 << std::endl;

  // // problem with lookupTransform
  try {
    // tfListener.waitForTransform('sensor1',"base_link", ros::Time(0),
    // ros::Duration(10.0) );
    bl_to_s1_transform_stamped = tf_buffer_.lookupTransform(
        "base_link", "sensor1", ros::Time(0), ros::Duration(0.5));
    // std::cout << "BU" << std::endl;
  } catch (tf2::TransformException &ex) {
    ROS_WARN("%s", ex.what());
    return;
  }

  tf2::Transform bl_to_s1_transform;
  tf2::transformMsgToTF2(bl_to_s1_transform_stamped.transform,
                         bl_to_s1_transform);

  tf2::Transform bl_to_s2_transform = bl_to_s1_transform * s1_to_s2_transform_;

  // end of problem

  // tf2::Transform bl_to_s2_transform = s1_to_s2_transform_;

  // std::cout << "base link to s2: "
  //           << bl_to_s2_transform.getRotation().getAxis().x() << ","
  //           << bl_to_s2_transform.getRotation().getAxis().y() << ","
  //           << bl_to_s2_transform.getRotation().getAxis().z() << ",   "
  //           << bl_to_s2_transform.getRotation().getAngle() << "," <<
  //           std::endl;

  // std::cout << "base link to s1: "
  //           << bl_to_s1_transform.getRotation().getAxis().x() << ","
  //           << bl_to_s1_transform.getRotation().getAxis().y() << ","
  //           << bl_to_s1_transform.getRotation().getAxis().z() << ",   "
  //           << bl_to_s1_transform.getRotation().getAngle() << "," <<
  //           std::endl;

  // std::cout << "s1 to s2: " <<
  // s1_to_s2_transform_.getRotation().getAxis().x()
  //           << "," << s1_to_s2_transform_.getRotation().getAxis().y() << ","
  //           << s1_to_s2_transform_.getRotation().getAxis().z() << ",   "
  //           << s1_to_s2_transform_.getRotation().getAngle() << "," <<
  //           std::endl;

  static tf2_ros::TransformBroadcaster br;
  geometry_msgs::TransformStamped bl_to_s2_transform_stamped;

  frame_id_sensor2 = "sensor2_est";
  tf2::transformTF2ToMsg(bl_to_s2_transform, bl_to_s2_transform_stamped,
                         ros::Time::now(), "base_link", frame_id_sensor2);

  // bl_to_s2_transform_stamped.child_frame_id = frame_id_sensor2;
  // std::cout << bl_to_s2_transform_stamped.child_frame_id << std::endl;

  br.sendTransform(bl_to_s2_transform_stamped);
}