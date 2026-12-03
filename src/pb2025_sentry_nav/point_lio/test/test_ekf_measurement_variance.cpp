// Copyright 2026 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include "common_lib.h"

namespace
{
int measurement_count;

Eigen::Matrix<double, 24, 1> noMotion(state_input &, const input_ikfom &)
{
  return Eigen::Matrix<double, 24, 1>::Zero();
}

Eigen::Matrix<double, 24, 24> noMotionJacobian(state_input &, const input_ikfom &)
{
  return Eigen::Matrix<double, 24, 24>::Zero();
}

void onePositionMeasurement(
  state_input &, Eigen::Matrix3d, Eigen::Matrix3d,
  esekfom::dyn_share_modified<double> & measurement)
{
  measurement.valid = true;
  measurement.M_Noise = 0.001;
  measurement.h_x = Eigen::MatrixXd::Zero(measurement_count, 12);
  measurement.h_x.col(0).setOnes();
  measurement.z = Eigen::VectorXd::Ones(measurement_count);
}
}  // namespace

TEST(KalmanVariance, ManyPointsAgreeWithMeasurementSpaceFormula)
{
  for (int count : {1, 23, 24, 32, 128}) {
    measurement_count = count;
    esekfom::esekf<state_input, 24, input_ikfom> filter;
    filter.init_dyn_share_modified_2h(noMotion, noMotionJacobian, onePositionMeasurement);
    ASSERT_TRUE(filter.update_iterated_dyn_share_modified());
    const double expected = count / (count + 0.001);
    EXPECT_NEAR(filter.get_x().pos.x(), expected, 1e-9) << "points=" << count;
    EXPECT_NEAR(filter.get_P()(0, 0), 1.0 - expected, 1e-9) << "points=" << count;
  }
}
