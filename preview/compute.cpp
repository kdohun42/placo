#include <placo/humanoid/footsteps_planner_repetitive.h>
#include <placo/humanoid/walk_pattern_generator.h>
#include <placo/humanoid/walk_tasks.h>
#include <placo/kinematics/joints_task.h>
#include <placo/tools/utils.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <Eigen/Geometry>
#include <stdexcept>
#include <string>

using placo::humanoid::FootstepsPlanner;
using placo::humanoid::FootstepsPlannerRepetitive;
using placo::humanoid::HumanoidParameters;
using placo::humanoid::HumanoidRobot;
using placo::humanoid::WalkPatternGenerator;
using placo::humanoid::WalkTasks;
using placo::kinematics::KinematicsSolver;

int main(int argc, char** argv)
{
  if (argc != 4)
  {
    std::cerr << "usage: placo_compute URDF XML TRACE\n";
    return 2;
  }

  try
  {
    std::ifstream xml_file(argv[2]);
    std::ofstream trace(argv[3]);
    if (!xml_file || !trace)
      throw std::runtime_error("cannot open model or preview file");

    const std::string xml{std::istreambuf_iterator<char>(xml_file), {}};
    HumanoidRobot robot(argv[1], 0, xml);
    auto names = robot.joint_names();
    if (names.size() != 13)
      throw std::runtime_error("expected 13 ROBIT joints");
    std::sort(names.begin(), names.end());
    constexpr double radians = M_PI / 180.0;
    for (const std::string side : {"left", "right"})
    {
      robot.set_joint(side + "_hip_pitch_joint", -23.39 * radians);
      robot.set_joint(side + "_knee_pitch_joint", 46.77 * radians);
      robot.set_joint(side + "_ankle_pitch_joint", -23.39 * radians);
    }
    robot.ensure_on_floor();

    HumanoidParameters parameters;
    parameters.single_support_duration = 0.9;
    parameters.single_support_timesteps = 10;
    parameters.double_support_ratio = 0.25;
    parameters.startend_double_support_ratio = 1.5;
    parameters.planned_timesteps = 48;
    parameters.walk_foot_height = 0.012;
    parameters.walk_trunk_pitch = 0.0;
    parameters.walk_foot_rise_ratio = 0.2;
    parameters.foot_length = 0.1447;
    parameters.foot_width = 0.0901;
    parameters.zmp_margin = 0.02;
    parameters.foot_zmp_target_x = 0.05;
    parameters.foot_zmp_target_y = 0.0;
    parameters.walk_max_dtheta = 1;
    parameters.walk_max_dy = 0.04;
    parameters.walk_max_dx_forward = 0.08;
    parameters.walk_max_dx_backward = 0.03;
    // Derive these from the C++ robot at the same point as walk.py.
    parameters.walk_com_height = robot.com_world().z();
    parameters.feet_spacing = robot.get_T_world_left().translation().y() -
                              robot.get_T_world_right().translation().y();

    KinematicsSolver solver(robot);
    solver.dt = 0.005;
    solver.enable_velocity_limits(true);
    WalkTasks tasks;
    tasks.initialize_tasks(&solver, &robot);
    auto& waist = solver.add_joints_task();
    waist.set_joint("waist_yaw_joint", 0.0);
    waist.configure("joints", "soft", 1.0);
    tasks.reach_initial_pose(Eigen::Affine3d::Identity(), parameters.feet_spacing,
                             parameters.walk_com_height, parameters.walk_trunk_pitch);

    FootstepsPlannerRepetitive planner(parameters);
    planner.configure(0.02, 0.0, 0.0, 6);
    const auto footsteps = planner.plan(
        HumanoidRobot::Left, placo::tools::flatten_on_floor(robot.get_T_world_left()),
        placo::tools::flatten_on_floor(robot.get_T_world_right()));
    auto supports = FootstepsPlanner::make_supports(
        footsteps, 0.0, true, parameters.has_double_support(), true);
    WalkPatternGenerator walk(robot, parameters);
    auto trajectory = walk.plan(supports, robot.com_world(), 0.0);
    const double dt = solver.dt;

    trace << std::setprecision(17);
    for (const auto& name : names)
      trace << name << ' ';
    trace << '\n';

    // Match walk.py's Viser warm-up. Integer ticks keep both sample grids aligned.
    const auto first = std::llround(-2.0 / dt);
    const auto last = static_cast<long long>(std::floor(trajectory.t_end / dt + 1e-9));
    for (auto tick = first; tick <= last; ++tick)
    {
      const double t = tick * dt;
      tasks.update_tasks(trajectory, t);
      robot.update_kinematics();
      solver.solve(true);
      const bool both = trajectory.support_is_both(t);
      if (!both)
      {
        robot.update_support_side(trajectory.support_side(t));
        robot.ensure_on_floor();
      }
      if (tick < 0)
        continue;

      robot.update_kinematics();
      trace << tick;
      for (const auto& name : names)
        trace << ' ' << robot.get_joint(name);
      // FK poses in world coordinates, quaternion order x y z w.
      for (const auto& frame : {robot.get_T_world_frame("base_link"),
                                robot.get_T_world_left(), robot.get_T_world_right()})
      {
        const Eigen::Quaterniond rotation(frame.linear());
        trace << ' ' << frame.translation().transpose() << ' '
              << rotation.normalized().coeffs().transpose();
      }
      trace << '\n';
    }
    trace.close();
    if (!trace)
      throw std::runtime_error("failed to write trace");
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
