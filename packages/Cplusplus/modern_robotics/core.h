#pragma once

#include <Eigen/Dense> 
#include <utility>

namespace mr {

/*
 * Function: Inverts a rotation matrix
 * Input:
 *   R: Rotation matrix (3x3, orthonormal with det(R) = 1)
 * Returns:
 *   invR: The inverse of R
 *
 * For efficiency, the inverse is calculated as the transpose rather than a
 * general matrix inverse, since R^-1 = R^T for any R in SO(3).
 */
Eigen::Matrix3d RotInv(const Eigen::Matrix3d& R);

Eigen::Matrix3d VecToso3(const Eigen::Vector3d& omg);

Eigen::Vector3d so3ToVec(const Eigen::Matrix3d& so3mat);

std::pair<Eigen::Vector3d, double> AxisAng3(const Eigen::Vector3d& expc3) ;

}  // namespace mr
