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

#include <calirad_core/optimization.h>

using namespace calirad;

#define CALIRAD_DEG_TO_RAD 0.0174532925

NonLinRotationOpt::NonLinRotationOpt() {
  roll_ = 0.0;
  pitch_ = 0.0;
  yaw_ = 0.0;
  angle_axis_[0] = 0.0;
  angle_axis_[1] = 0.0;
  angle_axis_[2] = 0.1;
}

void NonLinRotationOpt::addCorrespondence(Eigen::Vector3d vector_sensor1,
                                          Eigen::Vector3d vector_sensor2) {
  ceres::CostFunction *cost_function =
      new ceres::AutoDiffCostFunction<VectorResidual, 3, 3>(
          new VectorResidual(vector_sensor1, vector_sensor2));

  problem_.AddResidualBlock(cost_function, NULL, angle_axis_);
}

void NonLinRotationOpt::solve() {
  options_.minimizer_progress_to_stdout = true;
  ceres::Solve(options_, &problem_, &summary_);
}

Eigen::Vector3d NonLinRotationOpt::getEulerAngles() { // deprecated
  Eigen::Vector3d euler_angles;
  euler_angles[0] = roll_ * CALIRAD_DEG_TO_RAD;
  euler_angles[1] = pitch_ * CALIRAD_DEG_TO_RAD;
  euler_angles[2] = yaw_ * CALIRAD_DEG_TO_RAD;
  std::cout << "Roll:" << roll_ << " , Pitch: " << pitch_ << " , Yaw: " << yaw_
            << std::endl;
  return euler_angles;
}

Eigen::Vector3d NonLinRotationOpt::getAngleAxis() {
  Eigen::Vector3d angle_axis;
  angle_axis[0] = angle_axis_[0];
  angle_axis[1] = angle_axis_[1];
  angle_axis[2] = angle_axis_[2];
  return angle_axis;
}

void NonLinRotationOpt::getQuaternion(double *q) {
  ceres::AngleAxisToQuaternion(angle_axis_, q);
};

PositionRotTransOpt::PositionRotTransOpt() {
  roll_ = 0.0;
  pitch_ = 0.0;
  yaw_ = 0.0;
  angle_axis_[0] = 0.0;
  angle_axis_[1] = 0.0;
  angle_axis_[2] = 0.1;
  translation_[0] = 0.0;
  translation_[1] = 0.0;
  translation_[2] = 0.0;
}

void PositionRotTransOpt::addCorrespondence(Eigen::Vector3d point_sensor1,
                                            Eigen::Vector3d point_sensor2) {
  ceres::CostFunction *cost_function =
      new ceres::AutoDiffCostFunction<PointResidual, 3, 3, 3>(
          new PointResidual(point_sensor1, point_sensor2));

  problem_.AddResidualBlock(cost_function, NULL, angle_axis_);
}

void PositionRotTransOpt::solve() {
  options_.minimizer_progress_to_stdout = true;
  ceres::Solve(options_, &problem_, &summary_);
}

Eigen::Vector3d PositionRotTransOpt::getEulerAngles() { // deprecated
  Eigen::Vector3d euler_angles;
  euler_angles[0] = roll_ * CALIRAD_DEG_TO_RAD;
  euler_angles[1] = pitch_ * CALIRAD_DEG_TO_RAD;
  euler_angles[2] = yaw_ * CALIRAD_DEG_TO_RAD;
  std::cout << "Roll:" << roll_ << " , Pitch: " << pitch_ << " , Yaw: " << yaw_
            << std::endl;
  return euler_angles;
}

void PositionRotTransOpt::getAngleAxis(Eigen::Vector3d *angle_axis) {
  (*angle_axis)(0, 0) = angle_axis_[0];
  (*angle_axis)(1, 0) = angle_axis_[1];
  (*angle_axis)(2, 0) = angle_axis_[2];
}
void PositionRotTransOpt::getTranslation(Eigen::Vector3d *translation) {
  (*translation)(0, 0) = translation_[0];
  (*translation)(1, 0) = translation_[1];
  (*translation)(2, 0) = translation_[2];
}

void PositionRotTransOpt::getQuaternion(double *q) {
  ceres::AngleAxisToQuaternion(angle_axis_, q);
};

///////// TimeDelayOpt member functions
TimeDelayOpt::TimeDelayOpt(std::shared_ptr<MatchedSegments> matched_segments)
    : matched_segments_(matched_segments) {
  time_delay_ = 0.0;
  lower_bound_ = -1.0;
  upper_bound_ = 1.0;
}

void TimeDelayOpt::setInitialTimeDelay(const double &initial_time_delay) {
  time_delay_ = initial_time_delay;
  time_delay_analytical_ = initial_time_delay;
}

void TimeDelayOpt::setBounds(double &lower_bound, double &upper_bound) {
  lower_bound_ = lower_bound;
  upper_bound_ = upper_bound;
}

void TimeDelayOpt::addCorrespondence() {
  // ceres::CostFunction *cost_function =
  //     new ceres::AutoDiffCostFunction<PointResidual, 3, 3, 3>(
  //         new PointResidual(point_sensor1, point_sensor2));

  auto number_of_correspondences =
      matched_segments_->interpolated_matches_.size();

  problem_analytical_.AddResidualBlock(
      new AnalyticalTimeDelayCostFunction(matched_segments_), NULL,
      &time_delay_analytical_);

  // ceres::CostFunction *cost_function =
  //    new ceres::NumericDiffCostFunction<VelocityDelayResidual,
  //    ceres::RIDDERS,
  //                                       ceres::DYNAMIC, 1>(
  //        new VelocityDelayResidual(matched_segments_), ceres::TAKE_OWNERSHIP,
  //        number_of_correspondences);
  // problem_.AddResidualBlock(cost_function, NULL, &time_delay_);
}

void TimeDelayOpt::solve() {
  // options_.minimizer_progress_to_stdout = false;
  // ceres::Solve(options_, &problem_, &summary_);
  // std::cout << summary_.FullReport() << std::endl;
  ceres::Solve(options_, &problem_analytical_, &summary_);
  std::cout << summary_.FullReport() << std::endl;
  // std::cout << "\n\n\n\n\n\n\nEstimated time delay: " << time_delay_
  //          << std::endl;
  std::cout << "Estimated time delay analytical: " << time_delay_analytical_
            << std::endl;
}

double TimeDelayOpt::getTimeDelay() { return time_delay_; }

AnalyticalTimeDelayCostFunction::AnalyticalTimeDelayCostFunction(
    std::shared_ptr<MatchedSegments> matched_segments)
    : matched_segments_(matched_segments) {
  // The first parameter is the preimage position.
  mutable_parameter_block_sizes()->push_back(1);
  set_num_residuals(matched_segments_->interpolated_matches_.size());
}

bool AnalyticalTimeDelayCostFunction::Evaluate(const double *const *time_delay,
                                               double *residuals,
                                               double **jacobians) const {
  // Convert the preimage position `t` into a segment index `i0` and the
  // line segment interpolation parameter `u`. `i1` is the index of the next
  // control point.
  if (*time_delay[0] != matched_segments_->getTimeDelay()) {
    matched_segments_->setTimeDelay(*time_delay[0]);
    matched_segments_->interpolateMatchesGP();
  }

  for (size_t i = 0; i < matched_segments_->interpolated_matches_.size(); i++) {
    residuals[i] =
        matched_segments_->interpolated_matches_[i].getVelocityNormResidual();
  }

  if (jacobians != NULL) {
    for (size_t i = 0; i < matched_segments_->interpolated_matches_.size();
         i++) {
      jacobians[0][i] =
          matched_segments_->interpolated_matches_[i].getVelocityNormJacobian();
    }
  }
  // std::cout << *time_delay << " , "
  //           << matched_segments_->interpolated_matches_.size() << std::endl;
  return true;
};
