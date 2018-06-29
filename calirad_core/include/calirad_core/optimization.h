#ifndef CALRAD_OPTIMIZATION_H
#define CALRAD_OPTIMIZATION_H

#include <Eigen/Dense>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <memory>
#include <string>

namespace calirad {

class NonLinRotationOpt {
public:
  NonLinRotationOpt();
  void setInitialParameters(std::vector<double> &initial_params);
  void setLowerBounds(std::vector<double> &lower_bounds);
  void setUpperBounds(std::vector<double> &upper_bounds);
  void addCorrespondence(Eigen::Vector3d vector_sensor1,
                         Eigen::Vector3d vector_sensor2);
  void solve();
  Eigen::Vector3d getEulerAngles();
  Eigen::Vector3d getAngleAxis();
  void getQuaternion(double *q);
  //    getRotationMatrix();

private:
  ceres::Problem _problem;
  ceres::Solver::Options _options;
  ceres::Solver::Summary _summary;
  double _roll;
  double _pitch;
  double _yaw;
  double _angle_axis[3];

  struct VectorResidual {
    VectorResidual(Eigen::Vector3d vector_sensor1,
                   Eigen::Vector3d vector_sensor2)
        : _vector_sensor1(vector_sensor1), _vector_sensor2(vector_sensor2) {}

    template <typename T>
    bool operator()(const T *const angle_axis, T *residual) const {
      T R[9];
      // T euler_angles[3];
      // T angle_axis[3];
      T s1_vector_sensor2[3];
      T s2_vector_sensor2[3];
      T s1_vector_sensor1[3];

      s1_vector_sensor1[0] = T(_vector_sensor1[0]);
      s1_vector_sensor1[1] = T(_vector_sensor1[1]);
      s1_vector_sensor1[2] = T(_vector_sensor1[2]);

      s2_vector_sensor2[0] = T(_vector_sensor2[0]);
      s2_vector_sensor2[1] = T(_vector_sensor2[1]);
      s2_vector_sensor2[2] = T(_vector_sensor2[2]);

      ceres::AngleAxisRotatePoint(angle_axis, s2_vector_sensor2,
                                  s1_vector_sensor2);

      // std::cout << "----------------\n";
      // std::cout << "angle_axis: " << angle_axis[0] << "," << angle_axis[1]
      //           << "," << angle_axis[2] << std::endl;
      // std::cout << "s1_vector_sensor1: " << s1_vector_sensor1[0] << ","
      //           << s1_vector_sensor1[1] << "," << s1_vector_sensor1[2]
      //           << std::endl;
      // std::cout << "s2_vector_sensor2: " << s2_vector_sensor2[0] << ","
      //           << s2_vector_sensor2[1] << "," << s2_vector_sensor2[2]
      //           << std::endl;
      // std::cout << "s1_vector_sensor2: " << s1_vector_sensor2[0] << ","
      //           << s1_vector_sensor2[1] << "," << s1_vector_sensor2[2]
      //           << std::endl;

      residual[0] = s1_vector_sensor2[0] - s1_vector_sensor1[0];
      residual[1] = s1_vector_sensor2[1] - s1_vector_sensor1[1];
      residual[2] = s1_vector_sensor2[2] - s1_vector_sensor1[2];
      return true;
    }

  private:
    // Observations for a sample.
    const Eigen::Vector3d _vector_sensor1;
    const Eigen::Vector3d _vector_sensor2;
  };
};
}

#endif