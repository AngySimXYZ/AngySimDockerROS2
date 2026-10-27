// Copyright 2025 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.

#include <rclcpp/rclcpp.hpp>

#include "angy_docking/candidate_trajectory_generator.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<angy_docking::CandidateTrajectoryGenerator>());
  rclcpp::shutdown();
  return 0;
}
