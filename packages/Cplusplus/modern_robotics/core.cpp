#include "core.h"

namespace mr {

/*
 * Example Input:
 *   R = [[0, 0, 1],
 *        [1, 0, 0],
 *        [0, 1, 0]]
 * Output:
 *   [[0, 1, 0],
 *    [0, 0, 1],
 *    [1, 0, 0]]
 */
Eigen::Matrix3d RotInv(const Eigen::Matrix3d& R) {
    return R.transpose();
}


Eigen::Matrix3d VecToso3(const Eigen::Vector3d& omg) {
    Eigen::Matrix3d so3mat;
    so3mat << 0, -omg(2), omg(1),
              omg(2), 0, -omg(0),
              -omg(1), omg(0), 0;
    return so3mat;  


} 

Eigen::Vector3d so3ToVec(const Eigen::Matrix3d& so3mat) {
    Eigen::Vector3d v;
    v << so3mat(2, 1), so3mat(0, 2), so3mat(1, 0);
    return v;
}

std::pair<Eigen::Vector3d, double> AxisAng3(const Eigen::Vector3d& expc3) {
    double theta = expc3.norm();
    Eigen::Vector3d omega;
    if (theta < 1e-6) {
        omega = Eigen::Vector3d::Zero();
    } else {
        omega = expc3 / theta;
    }
    return std::make_pair(omega, theta);
}

}  // namespace mr
