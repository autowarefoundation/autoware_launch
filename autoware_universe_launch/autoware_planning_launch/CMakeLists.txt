cmake_minimum_required(VERSION 3.14)
project(autoware_planning_launch)

find_package(autoware_cmake REQUIRED)
autoware_package()

if(BUILD_TESTING)
  # planning.launch.xml in closed loop through Autoware's evaluation scenarios.
  # The test gets the simulator and SCENARIO_PACKAGE with `pipx run`; skipped without pipx.
  find_package(colcon_minicarla_test REQUIRED)
  # The planners are exec_depend, which this repository's CI does not install.
  ament_index_has_resource(planners_installed packages autoware_behavior_path_planner)
  if(planners_installed)
    add_planning_scenario_test(rule_based_stop_sign
      SCENARIO_PACKAGE
        "stop-sign-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios@fccf949031b13df219eb5d2e85d566dad8ee258f"
      SCENARIO stop_sign
      MAP town10hd_opt
      LAUNCH_FILE planning.launch.xml
      LAUNCH_ARGS is_simulation:=true
      GLOBAL_PARAM_FILES
        "$(find-pkg-share sample_vehicle_description)/config/vehicle_info.param.yaml"
      EXCLUDE_NODES
        # The scenario gives the route.
        manual_lane_change_handler
        mission_planner
        route_selector
        goal_pose_visualizer
        # The scenarios are lane driving.
        costmap_generator
        freespace_planner
        # They only observe.
        planning_evaluator
        remaining_distance_time_calculator
      TIMEOUT 300
    )
  else()
    message(STATUS "The planners are not installed: rule_based_stop_sign is not tested")
  endif()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
