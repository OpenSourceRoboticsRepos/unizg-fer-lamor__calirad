#include <calirad_core/optimization.h>

using namespace calirad;

#define  CALIRAD_DEG_TO_RAD 0.0174532925

NonLinRotationOpt::NonLinRotationOpt() {
  _roll = 0.0;
  _pitch = 0.0;
  _yaw = 0.0;
}

void NonLinRotationOpt::addCorrespondence(Eigen::Vector3d vector_sensor1,
                                          Eigen::Vector3d vector_sensor2) {
  ceres::CostFunction *cost_function =
      new ceres::AutoDiffCostFunction<VectorResidual, 3, 1, 1, 1>(
          new VectorResidual(vector_sensor1, vector_sensor2));

  _problem.AddResidualBlock(cost_function, NULL, &_roll, &_pitch, &_yaw);
}

void NonLinRotationOpt::solve() {
  _options.minimizer_progress_to_stdout = true;
  ceres::Solve(_options, &_problem, &_summary);
}

Eigen::Vector3d NonLinRotationOpt::getEulerAngles() {
  Eigen::Vector3d euler_angles;
  euler_angles[0] = _roll * CALIRAD_DEG_TO_RAD;
  euler_angles[1] = _pitch * CALIRAD_DEG_TO_RAD;
  euler_angles[2] = _yaw * CALIRAD_DEG_TO_RAD;
  std::cout << "Roll:" << _roll << " , Pitch: " << _pitch << " , Yaw: " << _yaw
            << std::endl;
            return euler_angles;
}

