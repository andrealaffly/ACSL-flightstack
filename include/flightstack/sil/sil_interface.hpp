#pragma once
#ifdef SIL_MODE

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include "uav_interfaces/srv/compute_control.hpp"

class MultiThreadedNode; // forward declaration

class SilInterface
{
public:
  explicit SilInterface(MultiThreadedNode & node);

private:
  void computeControlCallback(
    const uav_interfaces::srv::ComputeControl::Request::SharedPtr  req,
    uav_interfaces::srv::ComputeControl::Response::SharedPtr       res);

  void populateVehicleState(
    const uav_interfaces::srv::ComputeControl::Request::SharedPtr & req);

  // Runs the real flightstack control pipeline (PID/MRAC/etc., whichever
  // ControlType is selected at compile time) for one step and returns the
  // resulting per-motor thrust in Newtons (8 motors, X8 layout).
  Eigen::Matrix<double, 8, 1> runFlightstackController();

  MultiThreadedNode & node_;
  rclcpp::Service<uav_interfaces::srv::ComputeControl>::SharedPtr service_;
};

#endif // SIL_MODE
