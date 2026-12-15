/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "pose_local_parameterization.h"

bool PoseLocalParameterization::Plus(const double *x, const double *delta, double *x_plus_delta) const
{
    Eigen::Map<const Eigen::Vector3d> _p(x);
    Eigen::Map<const Eigen::Quaterniond> _q(x + 3);

    Eigen::Map<const Eigen::Vector3d> dp(delta);

    Eigen::Quaterniond dq = Utility::deltaQ(Eigen::Map<const Eigen::Vector3d>(delta + 3));

    Eigen::Map<Eigen::Vector3d> p(x_plus_delta);
    Eigen::Map<Eigen::Quaterniond> q(x_plus_delta + 3);

    p = _p + dp;
    q = (_q * dq).normalized();

    return true;
}

bool PoseLocalParameterization::PlusJacobian(const double *x, double *jacobian) const
{
    (void)x;
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> j(jacobian);
    j.topRows<6>().setIdentity();
    j.bottomRows<1>().setZero();

    return true;
}

bool PoseLocalParameterization::Minus(const double *y, const double *x, double *y_minus_x) const
{
    Eigen::Map<const Eigen::Vector3d> py(y);
    Eigen::Map<const Eigen::Vector3d> px(x);
    Eigen::Map<const Eigen::Quaterniond> qy(y + 3);
    Eigen::Map<const Eigen::Quaterniond> qx(x + 3);

    Eigen::Map<Eigen::Vector3d> dp(y_minus_x);
    dp = py - px;

    Eigen::Quaterniond dq = qx.inverse() * qy;
    dq.normalize();
    if (dq.w() < 0.0)
        dq.coeffs() *= -1.0;
    const double sin_half_angle = dq.vec().norm();
    const double w = std::max(-1.0, std::min(1.0, dq.w()));
    Eigen::Vector3d dtheta = Eigen::Vector3d::Zero();
    if (sin_half_angle > 1e-12)
    {
        const double angle = 2.0 * std::atan2(sin_half_angle, w);
        dtheta = dq.vec() * (angle / sin_half_angle);
    }
    Eigen::Map<Eigen::Vector3d>(y_minus_x + 3) = dtheta;

    return true;
}

bool PoseLocalParameterization::MinusJacobian(const double *x, double *jacobian) const
{
    // Derivative of Minus(y, x) with respect to y at y = x.
    // q_x is stored in Eigen order [x, y, z, w]; write it as (w, v).
    const double w = x[6];
    const Eigen::Vector3d v(x[3], x[4], x[5]);
    Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> j(jacobian);
    j.setZero();
    j.block<3, 3>(0, 0).setIdentity();
    // d(theta)/d(q_y.xyz) = 2 * (w I - [v]_x), d(theta)/d(q_y.w) = -2 * v.
    j.block<3, 3>(3, 3) = 2.0 * (w * Eigen::Matrix3d::Identity() - Utility::skewSymmetric(v));
    j.block<3, 1>(3, 6) = -2.0 * v;
    return true;
}
