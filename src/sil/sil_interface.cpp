/***********************************************************************************************************************
 * Copyright (c) 2026 Giorgio A. Orlando, Mattia Gramuglia, Giri M. Kumar, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        sil_interface.cpp
 * Author:      Giorgio A. Orlando
 * Date:        July 14, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 **********************************************************************************************************************/


#ifdef SIL_MODE

#include <array>
#include <algorithm>
#include "sil_interface.hpp"
#include "multi_threaded_node.hpp"  // brings in VehicleState, ControlType, etc.

// -----------------------------------------------------------------------------
SilInterface::SilInterface(MultiThreadedNode & node)
: node_(node)
{
  service_ = node_.create_service<uav_interfaces::srv::ComputeControl>(
    "/sil/compute_control",
    std::bind(&SilInterface::computeControlCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(node_.get_logger(),
    "SilInterface ready — advertising /sil/compute_control");
}

// -----------------------------------------------------------------------------
void SilInterface::populateVehicleState(
  const uav_interfaces::srv::ComputeControl::Request::SharedPtr & req)
{
  auto & vs = *node_.vehicle_state_;

  // Inject simulator time directly - bypasses wall-clock updateCurrentTimeInSeconds()
  node_.time_current_ = req->time;

  // Build a fake microsecond timestamp consistent with the initial timestamp
  uint64_t sim_us = node_.timestamp_initial_.load() +
                    static_cast<uint64_t>(req->time * 1e6);
  vs.setTimestamp(sim_us);

  // On the first call, capture the drone's actual initial pose as the offset —
  // exactly as the hardware path does in pixhawk_vehicle_odometry.cpp.
  // This ensures the controller sees position = (0,0,0) and yaw = 0 at t=0,
  // i.e. zero initial error against the trajectory reference.
  if (vs.getIsOffsetOdometryMsg()) {
    vs.setIsOffsetOdometryMsg(false);
    // Capture initial position as offset
    vs.setPositionOffset(Eigen::Vector3d(req->px, req->py, req->pz));
    // Capture initial orientation as offset (for yaw removal)
    Eigen::Quaterniond q_init(req->qw, req->qx, req->qy, req->qz);
    vs.setQuaternionOffset(q_init);
    vs.setEulerAnglesRPYOffset(q_init);
    vs.setYawQuaternionInverseOffset();
  }

  // Position: subtract initial offset so controller sees relative position (0,0,0 at start)
  vs.setPosition(Eigen::Vector3d(req->px - vs.getPositionOffset()(0),
                                  req->py - vs.getPositionOffset()(1),
                                  req->pz - vs.getPositionOffset()(2)));
  vs.setVelocity(Eigen::Vector3d(req->vx, req->vy, req->vz));

  // Attitude - remove initial yaw bias, matching hardware behaviour
  // request uses scalar-last (qx,qy,qz,qw); Eigen uses scalar-first (w,x,y,z)
  Eigen::Quaterniond q(req->qw, req->qx, req->qy, req->qz);
  Eigen::Quaterniond yaw_unbiased_q = vs.getYawQuaternionInverseOffset() * q;
  vs.setQuaternion(yaw_unbiased_q);
  vs.setEulerAnglesRPY(yaw_unbiased_q);

  // Angular velocity - body frame (no offset needed)
  vs.setAngularVelocity(Eigen::Vector3d(req->wx, req->wy, req->wz));

  // Sync the odometry time field
  vs.setTimeOdometryInSeconds();
}

// -----------------------------------------------------------------------------
// Runs one step of the real flightstack control pipeline (whichever
// ControlType is selected at compile time - PID, MRAC, TwoLayerMRAC, ...)
// via MultiThreadedNode::controller_callback() (SilInterface is a friend of
// MultiThreadedNode), then reads back the resulting per-motor thrust vector.
// -----------------------------------------------------------------------------
Eigen::Matrix<double, 8, 1> SilInterface::runFlightstackController()
{
  node_.controller_callback();

  // OBSERVE that thrusts is used instead of its normalized signal, because rescaling is not linear
  // The Polynomial function for rescaling is present only in the flighstasck and not in the simulator
  // Therefore, we employ physical trhust direclty

  Eigen::Matrix<double, 8, 1> thrusts =
    node_.control_->getControlInternalMembers().thrust_vector;

  for (int i = 0; i < 8; ++i) {
    thrusts(i) = std::clamp(thrusts(i), 0.0, 9.5);
  }

  return thrusts;
}

// -----------------------------------------------------------------------------
void SilInterface::computeControlCallback(
  const uav_interfaces::srv::ComputeControl::Request::SharedPtr  req,
  uav_interfaces::srv::ComputeControl::Response::SharedPtr       res)
{
  // 1. Inject simulator state into VehicleState
  populateVehicleState(req);

  // 2. Run the real flightstack control pipeline
  Eigen::Matrix<double, 8, 1> thrusts = runFlightstackController();

  // 3. Pack per-motor thrust [N] into response (Python bridge applies them directly)
  //
  // mixer_matrix (vehicle_info.hpp) row k assumes a specific (front/back,
  // left/right, CW/CCW) motor at position k. The simulator's X8_config.yaml
  // motor_index_map + force_positions + spin_directions place
  // controller.motor_thrusts[m] at a DIFFERENT (position, spin) for each m.
  // Remap row k's output to the index m whose (position, spin) matches what
  // row k was designed for, so the mixer's roll/pitch/yaw decoupling is
  // physically correct in the X8 layout.
  static constexpr std::array<int, 8> kMixerRowToX8Motor = {6, 5, 4, 7, 1, 2, 3, 0};

  res->motor_commands.resize(8);
  for (int i = 0; i < 8; ++i) {
    res->motor_commands[kMixerRowToX8Motor[i]] = thrusts(i);
  }
}

#endif // SIL_MODE
