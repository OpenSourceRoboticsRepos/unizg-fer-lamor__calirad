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

#define  CALIRAD_DEG_TO_RAD 0.0174532925

NonLinRotationOpt::NonLinRotationOpt() {
  _roll = 0.0;
  _pitch = 0.0;
  _yaw = 0.0;
  _angle_axis[0] = 0.0;
  _angle_axis[1] = 0.0;
  _angle_axis[2] = 0.1;
}

void NonLinRotationOpt::addCorrespondence(Eigen::Vector3d vector_sensor1,
                                          Eigen::Vector3d vector_sensor2) {
  ceres::CostFunction *cost_function =
      new ceres::AutoDiffCostFunction<VectorResidual, 3, 3>(
          new VectorResidual(vector_sensor1, vector_sensor2));

  _problem.AddResidualBlock(cost_function, NULL, _angle_axis);
}

void NonLinRotationOpt::solve() {
  _options.minimizer_progress_to_stdout = true;
  ceres::Solve(_options, &_problem, &_summary);
}

Eigen::Vector3d NonLinRotationOpt::getEulerAngles() { //deprecated
  Eigen::Vector3d euler_angles;
  euler_angles[0] = _roll * CALIRAD_DEG_TO_RAD;
  euler_angles[1] = _pitch * CALIRAD_DEG_TO_RAD;
  euler_angles[2] = _yaw * CALIRAD_DEG_TO_RAD;
  std::cout << "Roll:" << _roll << " , Pitch: " << _pitch << " , Yaw: " << _yaw
            << std::endl;
            return euler_angles;
}

Eigen::Vector3d NonLinRotationOpt::getAngleAxis(){
  Eigen::Vector3d angle_axis;
  angle_axis[0] = _angle_axis[0];
  angle_axis[1] = _angle_axis[1];
  angle_axis[2] = _angle_axis[2];
  return angle_axis;
}

void NonLinRotationOpt::getQuaternion(double *q){
  ceres::AngleAxisToQuaternion(_angle_axis,q);
};

