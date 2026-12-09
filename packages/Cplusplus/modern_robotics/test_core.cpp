#include <gtest/gtest.h>

#include "core.h"

TEST(RotInvTest, BasicAssertions) {
    Eigen::Matrix3d R;
    R << 0, 0, 1,
         1, 0, 0,
         0, 1, 0;

    Eigen::Matrix3d invR = mr::RotInv(R);
    EXPECT_TRUE((R * invR).isIdentity());
}

TEST(VecToso3Test, Example) {
    Eigen::Vector3d omg(1, 2, 3);
    Eigen::Matrix3d expected;
    expected <<  0, -3,  2,
                 3,  0, -1,
                -2,  1,  0;
    EXPECT_TRUE(mr::VecToso3(omg).isApprox(expected));
}

TEST(so3ToVecTest, InverseOfVecToso3) {
    Eigen::Vector3d omg(1, 2, 3);
    EXPECT_TRUE(mr::so3ToVec(mr::VecToso3(omg)).isApprox(omg));
}
