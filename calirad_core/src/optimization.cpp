#include <calirad_core/optimization.h>

using namespace calirad;

NonLinRotation::NonLinRotation(){
    _roll = _pitch = _yaw = 0.0;
};

void NonLinRotation::addCorrespondence(Eigen::Vector3d vector_sensor1,
                                       Eigen::Vector3d vector_sensor2) {
  ceres::CostFunction *cost_function =
      new AutoDiffCostFunction<VectorResidual, 1, 1, 1>(
          new VectorResidual(vector_sensor1, vector_sensor2));
  problem.AddResidualBlock(cost_function, NULL, &_roll, &_pitch, &_yaw);

}