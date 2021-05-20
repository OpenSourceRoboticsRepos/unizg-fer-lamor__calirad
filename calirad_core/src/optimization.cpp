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

///////// Extrinsic calibration member functions
ExtrinsicCalibration::ExtrinsicCalibration(
    std::shared_ptr<MatchedSegments> matched_segments)
    : matched_segments_(matched_segments) {}

void ExtrinsicCalibration::getTranslation(std::vector<double> *translation) {
  translation->resize(translation_.size());
  *translation = translation_;
}

void ExtrinsicCalibration::getAngleAxis(std::vector<double> *angle_axis) {
  angle_axis->resize(angle_axis_.size());
  *angle_axis = angle_axis_;
};

void ExtrinsicCalibration::getAngleAxisEigen(
    Eigen::AngleAxis<double> *angle_axis_eigen) {
  *angle_axis_eigen = angle_axis_eigen_;
};
void ExtrinsicCalibration::solveSVD() {
  if (matched_segments_->interpolated_matches_.size() <= 3) {
    return;
  }
  int correspondence_number = matched_segments_->interpolated_matches_.size();
  Eigen::Vector3d center_sensor1(0, 0, 0), center_sensor2(0, 0, 0);
  Eigen::MatrixXd state_sensor1, state_sensor2;

  for (int i = 0; i < correspondence_number; ++i) {
    matched_segments_->interpolated_matches_[i].getStates(&state_sensor1,
                                                          &state_sensor2);
    center_sensor1 += state_sensor1.block(0, 0, 3, 1);
    center_sensor2 += state_sensor2.block(0, 0, 3, 1);
  }

  center_sensor1 /= (double)correspondence_number;
  center_sensor2 /= (double)correspondence_number;

  Eigen::MatrixXd S(correspondence_number, 3), D(correspondence_number, 3);
  for (int i = 0; i < correspondence_number; ++i) {
    matched_segments_->interpolated_matches_[i].getStates(&state_sensor1,
                                                          &state_sensor2);
    for (int j = 0; j < 3; ++j) {
      S(i, j) = state_sensor2(j, 0) - center_sensor2(j);
    }
    for (int j = 0; j < 3; ++j) {
      D(i, j) = state_sensor1(j, 0) - center_sensor1(j);
    }
  }

  Eigen::MatrixXd St = S.transpose();
  Eigen::Matrix3d H = St * D;
  Eigen::Matrix3d W, U, V;

  Eigen::JacobiSVD<Eigen::MatrixXd> svd;
  Eigen::MatrixXd H_alt(3, 3);

  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      H_alt(i, j) = H(i, j);
  svd.compute(H_alt, Eigen::ComputeThinU | Eigen::ComputeThinV);
  if (!svd.computeU() || !svd.computeV()) {
    std::cerr << "decomposition error" << std::endl;
    return;
  }

  Eigen::Matrix3d Ut = svd.matrixU().transpose();
  Eigen::Matrix3d R = svd.matrixV() * Ut;
  if (R.determinant() < 0.0) {
    for (int i = 0; i < 3; ++i) {
      R(i, 2) = -R(i, 2);
    }
    std::cout << "Special case Det(R) = -1. Changed the sign of the R's third "
                 "column. Check the result!\n";
  }
  Eigen::Vector3d t = center_sensor1 - R * center_sensor2;

  std::cout << "Estimated rotation matrix:\n" << R << "\n\n";
  std::cout << "Estimated translation vector:\n" << t.transpose() << "\n\n";

  angle_axis_eigen_.fromRotationMatrix(R);
  angle_axis_.resize(angle_axis_eigen_.axis().size());
  Eigen::VectorXd::Map(&angle_axis_[0], angle_axis_eigen_.axis().size()) =
      angle_axis_eigen_.axis() * angle_axis_eigen_.angle();

  translation_.resize(t.size());
  Eigen::VectorXd::Map(&translation_[0], t.size()) = t;
}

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

void TimeDelayOpt::setOptimizationParameters(double function_tolerance,
                                             double gradient_tolerance,
                                             double parameter_tolerance) {
  std::cout << options_.function_tolerance << "," << options_.gradient_tolerance
            << "," << options_.parameter_tolerance << "\n";
  options_.minimizer_progress_to_stdout = false;
  options_.function_tolerance = function_tolerance;
  options_.gradient_tolerance = gradient_tolerance;
  options_.parameter_tolerance = parameter_tolerance;
  std::cout << options_.function_tolerance << "," << options_.gradient_tolerance
            << "," << options_.parameter_tolerance << "\n";
}

void TimeDelayOpt::addCorrespondence() {
  auto number_of_correspondences =
      matched_segments_->interpolated_matches_.size();

  problem_analytical_.AddResidualBlock(
      new AnalyticalTimeDelayCostFunction(matched_segments_), NULL,
      &time_delay_analytical_);
}

void TimeDelayOpt::solve() {
  ceres::Solve(options_, &problem_analytical_, &summary_);
}

double TimeDelayOpt::getTimeDelay() { return time_delay_analytical_; }

double TimeDelayOpt::getFinalCost() { return summary_.final_cost; }

AnalyticalTimeDelayCostFunction::AnalyticalTimeDelayCostFunction(
    std::shared_ptr<MatchedSegments> matched_segments)
    : matched_segments_(matched_segments) {
  mutable_parameter_block_sizes()->push_back(1);
  set_num_residuals(matched_segments_->interpolated_matches_.size());
}

bool AnalyticalTimeDelayCostFunction::Evaluate(const double *const *time_delay,
                                               double *residuals,
                                               double **jacobians) const {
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
  return true;
};

///////// JointOpt member functions
JointOpt::JointOpt(std::shared_ptr<MatchedSegments> matched_segments)
    : matched_segments_(matched_segments) {
  time_delay_ = 0.0;
  lower_bound_ = -1.0;
  upper_bound_ = 1.0;
  final_chi_ = -1.0;
  to_estimate_delay_ = true;
}

void JointOpt::setInitialTimeDelay(const double &initial_time_delay) {
  time_delay_ = initial_time_delay;
}

void JointOpt::setInitialExtrinsics(const double &initial_time_delay) { // TODO
  time_delay_ = initial_time_delay;
}

void JointOpt::setBounds(double &lower_bound, double &upper_bound) {
  lower_bound_ = lower_bound;
  upper_bound_ = upper_bound;
}

void JointOpt::setOptimizationParameters(double function_tolerance,
                                         double gradient_tolerance,
                                         double parameter_tolerance,
                                         int max_iterations) {
  function_tolerance_ = function_tolerance;
  gradient_tolerance_ = gradient_tolerance;
  parameter_tolerance_ = parameter_tolerance;
  max_iterations_ = max_iterations;
}

void JointOpt::solve() {
  int parameter_number = 6;
  if (to_estimate_delay_ == true) {
    parameter_number = 7;
  }

  Eigen::MatrixXd H, b, J, e, z_hat_i, z_hat_f, f_pos, i_pos, f_vel, i_vel,
      i2f_R, i2f_tr, chi, dx;

  z_hat_i = Eigen::MatrixXd::Zero(3, 1);
  z_hat_f = Eigen::MatrixXd::Zero(3, 1);
  f_pos = Eigen::MatrixXd::Zero(3, 1);
  i_pos = Eigen::MatrixXd::Zero(3, 1);
  f_vel = Eigen::MatrixXd::Zero(3, 1);
  i_vel = Eigen::MatrixXd::Zero(3, 1);
  i2f_R = Eigen::MatrixXd::Identity(3, 3);
  i2f_tr = Eigen::MatrixXd::Zero(3, 1);
  

  double old_chi = 0;
  auto start = std::chrono::steady_clock::now();
  for (size_t opt_iter = 0; opt_iter < max_iterations_; opt_iter++) {
    // std::cout << i2f_R << "\n";
    // std::cout << i2f_tr << "\n";
    
   
    matched_segments_->setTimeDelay(time_delay_);
    matched_segments_->interpolateMatchesGP();

    H = Eigen::MatrixXd::Zero(parameter_number, parameter_number);
    b = Eigen::MatrixXd::Zero(parameter_number, 1);
    J = Eigen::MatrixXd::Zero(3, parameter_number);
    e = Eigen::MatrixXd::Zero(3, 1);
    dx = Eigen::MatrixXd::Zero(7, 1);
    chi = Eigen::MatrixXd::Zero(1, 1);
    old_chi = chi(0, 0);

    for (size_t i = 0; i < matched_segments_->interpolated_matches_.size();
         i++) {
      matched_segments_->interpolated_matches_[i].getPositions(&f_pos, &i_pos);
      matched_segments_->interpolated_matches_[i].getVelocities(&f_vel, &i_vel);
      z_hat_i = i2f_R * i_pos + i2f_tr;
      e = z_hat_i - f_pos;

      Eigen::MatrixXd skew_p(3, 3);
      skew_p << 0, z_hat_i(2, 0), -z_hat_i(1, 0), -z_hat_i(2, 0), 0,
          z_hat_i(0, 0), z_hat_i(1, 0), -z_hat_i(0, 0), 0;

      J.block<3, 3>(0, 0) = skew_p;
      J.block<3, 3>(0, 3) = Eigen::MatrixXd::Identity(3, 3);

      J.block<3, 1>(0, 6) = i2f_R * i_vel;

      H = H + J.transpose() * J;
      b = b + J.transpose() * e;
      chi = chi + e.transpose() * e;
    }
    
    // dx = -H.colPivHouseholderQr().solve(b);
    dx = -H.inverse() * b;
    time_delay_ += dx(6, 0);

    // std::cout << opt_iter << " , " << time_delay_ << " , " << max_iterations_
    //           << "\n";

    Eigen::MatrixXd T_curr, T_new, T_delta;
    T_curr = Eigen::MatrixXd::Zero(4, 4);
    T_curr.block<3, 3>(0, 0) = i2f_R;
    T_curr.block<3, 1>(0, 3) = i2f_tr;
    T_curr.block<1, 4>(3, 0) << 0, 0, 0, 1;
    T_new = Eigen::MatrixXd::Zero(4, 4);
    T_delta = Eigen::MatrixXd::Zero(4, 4);
    v2t(dx, &T_delta);
    T_new = T_delta * T_curr;

    // std::cout << T_curr << T_new << T_delta << "\n";

    i2f_R = T_new.block<3, 3>(0, 0);
    i2f_tr = T_new.block<3, 1>(0, 3);
    // std::cout << std::setprecision(8) << opt_iter << ".  " << dx.transpose() << " -  " << time_delay_
    //           << " , " << chi(0, 0) << " , " << old_chi - chi(0, 0) << "\n";
    // old_chi = chi(0, 0);
    // T_curr = [obj.calib(i,1).R,obj.calib(i,1).t;0,0,0,1];
    //             T_new = obj.v2t([dr;dt]') * T_curr;
  }
  auto finish = std::chrono::steady_clock::now();
  double elapsed_seconds = std::chrono::duration_cast<
  std::chrono::duration<double> >(finish - start).count();
  std::cout << "ELAPSED TIME: " << elapsed_seconds << "\n";
  std::cout << std::setprecision(8) << time_delay_
              << " , " << chi(0, 0) << " , " << old_chi - chi(0, 0) << "\n";
  Eigen::AngleAxis<double> angle_axis_eigen;
  std::vector<double> angle_axis;
  Eigen::Matrix3d R;
  R = i2f_R;
  angle_axis_eigen.fromRotationMatrix(R);
  angle_axis.resize(angle_axis_eigen.axis().size());
  Eigen::VectorXd::Map(&angle_axis[0], angle_axis_eigen.axis().size()) =
      angle_axis_eigen.axis() * angle_axis_eigen.angle();
  std::cout << time_delay_ << "," << i2f_tr(0, 0) << "," << i2f_tr(1, 0) << ","
            << i2f_tr(2, 0) << "," << angle_axis[0] << "," << angle_axis[1]
            << "," << angle_axis[2] << "\n";
}

double JointOpt::getTimeDelay() { return time_delay_; }

double JointOpt::getFinalCost() { return final_chi_; }

void JointOpt::v2t(Eigen::MatrixXd &vect, Eigen::MatrixXd *trans) {
  double cx = cos(vect(0, 0));
  double cy = cos(vect(1, 0));
  double cz = cos(vect(2, 0));
  double sx = sin(vect(0, 0));
  double sy = sin(vect(1, 0));
  double sz = sin(vect(2, 0));
  trans->block<3, 3>(0, 0) << cy * cz, -cy * sz, sy, cx * sz + cz * sx * sy,
      cx * cz - sx * sy * sz, -cy * sx, sx * sz - cx * cz * sy,
      cz * sx + cx * sy * sz, cx * cy;
  trans->block<3, 1>(0, 3) = vect.block<3, 1>(3, 0);
  trans->block<1, 4>(3, 0) << 0, 0, 0, 1;
}
