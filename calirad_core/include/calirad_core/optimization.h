#ifndef CALRAD_SCHEDULER_H
#define CALRAD_SCHEDULER_H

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
//    getRotationMatrix();

private:
  ceres::Problem _problem;
  ceres::Solver::Options _options;
  ceres::Solver::Summary _summary;
  double _roll;
  double _pitch;
  double _yaw;

  struct VectorResidual {
    VectorResidual(Eigen::Vector3d vector_sensor1,
                        Eigen::Vector3d vector_sensor2)
        : _vector_sensor1(vector_sensor1), _vector_sensor1(vector_sensor1) {}

    template <typename T>
    bool operator()(const T *const r, const T *const p, const T *const y,
                    T *residual) const {
      T[9] R;
      T[3] euler_angles;
      T[3] angle_axis;
      T[3] s1_vector_sensor2;
      T[3] s2_vector_sensor2;
      T[3] s1_vector_sensor1;

      s1_vector_sensor1[0] = T(_vector_sensor1[0]);
      s1_vector_sensor1[1] = T(_vector_sensor1[1]);
      s1_vector_sensor1[2] = T(_vector_sensor1[2]);

      s2_vector_sensor2[0] = T(_vector_sensor2[0]);
      s2_vector_sensor2[1] = T(_vector_sensor2[1]);
      s2_vector_sensor2[2] = T(_vector_sensor2[2]);

      euler_angles[0] = pitch;
      euler_angles[1] = roll;
      euler_angles[2] = yaw;

      ceres::EulerAnglesToRotationMatrix(euler_angles, 3, R);
      ceres::RotationMatrixToAngleAxis(R, angle_axis);
      ceres::AngleAxisRotatePoint(angle_axis, s2_vector_sensor2,
                                  s1_vector_sensor2);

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

// ceres::Problem problem;
// double toRad = 3.14 / 180;
// double lowerBounds[6] = {
//     triangleParameters[0] - 15,  triangleParameters[1] - 15,
//     triangleParameters[2] - 15,  triangleParameters[3] - 0.3,
//     triangleParameters[4] - 0.3, triangleParameters[5] - 0.6};
// double uppperBounds[6] = {
//     triangleParameters[0] + 15,  triangleParameters[1] + 15,
//     triangleParameters[2] + 15,  triangleParameters[3] + 0.3,
//     triangleParameters[4] + 0.3, triangleParameters[5]};

// ceres::CostFunction *cost_function =
//     new ceres::NumericDiffCostFunction<triangleLeftBorderError, ceres::RIDDERS,
//                                        1, 6>(new triangleLeftBorderError(
//         cloud_AllLines->points[i].x, cloud_AllLines->points[i].y,
//         cloud_AllLines->points[i].z));
// problem.AddResidualBlock(cost_function, NULL, &triangleParameters[0]);

// ceres::Solver::Options options;
// options.minimizer_progress_to_stdout = true;
// ceres::Solver::Summary summary;
// Solve(options, &problem, &summary);

// cout << summary.final_cost << "zasto" << endl;
// cout << triangleParameters[0] << " , " << triangleParameters[1] << " , "
//      << triangleParameters[2] << " , " << triangleParameters[3] << " , "
//      << triangleParameters[4] << " , " << triangleParameters[5] << " , "
//      << endl;

// double R[9];

// ceres::EulerAnglesToRotationMatrix(&triangleParameters[0], 1, &R[0]);

// struct triangleLeftBorderError {

//   triangleLeftBorderError(double x, double y, double z) : x_(x), y_(y), z_(z) {}
//   bool operator()(const double *const triangle, double *residual) const {

//     double p[3];
//     double point[3];
//     point[0] = x_ - triangle[3];
//     point[1] = y_ - triangle[4];
//     point[2] = z_ - triangle[5];

//     double R[9]; // rotation matrix
//     double triangle_axis_angles[3];

//     ceres::EulerAnglesToRotationMatrix(triangle, 3, R);
//     ceres::RotationMatrixToAngleAxis(R, triangle_axis_angles);
//     ceres::AngleAxisRotatePoint(triangle_axis_angles, point, p);

//     Eigen::Vector4f point2evaluate;
//     point2evaluate << p[0], p[1], p[2], 0.0f;

//     Eigen::Vector4f point_triangleDL;
//     point_triangleDL << 0.0f, TRIANGLE_HALFWIDTH, 0.0f, 0.0f;
//     Eigen::Vector4f point_triangleDR;
//     point_triangleDR << 0.0f, -TRIANGLE_HALFWIDTH, 0.0f, 0.0f;

//     Eigen::Vector4f direction_triangleDL_U;
//     direction_triangleDL_U << 0.0f, -TRIANGLE_HALFWIDTH, -TRIANGLE_HEIGHT, 0.0f;

//     Eigen::Vector4f direction_triangleDL_DR;
//     direction_triangleDL_DR << 0.0f, -1.0f, 0.0f, 0.0f;

//     Eigen::Vector4f direction_triangleDR_U;
//     direction_triangleDR_U << 0.0f, TRIANGLE_HALFWIDTH, -TRIANGLE_HEIGHT, 0.0f;
//     double dist;

//     dist = pcl::sqrPointToLineDistance(point2evaluate, point_triangleDL,
//                                        direction_triangleDL_U);

//     double dist2bottom;
//     dist2bottom = pcl::sqrPointToLineDistance(point2evaluate, point_triangleDL,
//                                               direction_triangleDL_DR);

//     residual[0] = dist;
//     return true;
//   }


}

#endif