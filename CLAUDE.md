# CLAUDE.md

## What this is

`pfcbf_ros2` is the ROS 2 package for *Risk-aware Control for Robots with Non-Gaussian Belief
Spaces* (Vahs and Tumova, ICRA 2024). It is a safety filter: it takes a reference velocity
(`/cmd_vel_ref`, e.g. from Nav2) and the particle cloud of a particle-filter localiser
(`/particle_cloud`, `nav2_msgs/ParticleCloud`, e.g. AMCL), computes an upper bound on the
CVaR of a control barrier function over the particle belief, and solves a small QP (OSQP via
osqp-eigen) for the minimally modified velocity, published on `/cmd_vel`. The avoid region is
a circle defined by two `/clicked_point` messages (centre, then a point on the boundary).

## Build

ROS 2 package `pfcbf` (ament_cmake). Dependencies: rclcpp, nav2_msgs, tf2_geometry_msgs,
visualization_msgs, std_srvs, Eigen3, OSQP 0.6.x and osqp-eigen 0.8.x.
`CMakeLists.txt` hard-codes `OsqpEigen_DIR=/home/matti/...`; CMake ignores it when no config
file is there and finds osqp-eigen installed in `/usr/local`.

    colcon build --parallel-workers 3

## Run

    ros2 run pfcbf pfcbf_node
    # then publish two points on /clicked_point (RViz "Publish Point"), feed /particle_cloud
    # and /cmd_vel_ref; the node publishes /cmd_vel at 30 Hz once the region is defined.
    ros2 service call /reset_safeset std_srvs/srv/Empty   # clear the region

The README's full example uses TurtleBot3 Gazebo + Nav2 (cmd_vel remapped to cmd_vel_ref).

## Architecture

- `src/pfcbf_node.cpp` - ROS node `PFCBFNode`: subscriptions, clicked-point region definition,
  dynamic parameters (alpha, delta, b_max, d, r_robot), 30 Hz main loop (control, then particle
  propagation between filter updates). Hard-coded defaults: single-integrator model
  (`use_SI=true`), reciprocal stochastic CBF (`use_RSCBF=true`), no input bounds.
- `src/pfcbf.cpp` - class `pfcbf`: CBF h(x) (distance to circle minus radii), its gradient and
  Hessian, reciprocal CBF B=1/h, orientation-aware CBF, CVaR upper bound from sorted particle
  samples (confidence delta, level alpha), Ito-correction trace term, QP setup/solve,
  Euler-Maruyama particle propagation.
- `src/helper_functions.cpp` - unicycle and single-integrator vector fields f, g, sigma.
- `config/pfcbf_params.yaml` - example parameters (not loaded by default).

## Docker (replication)

- `Dockerfile` - `ros:humble-ros-base` + OSQP v0.6.3 + osqp-eigen v0.8.1 built from source,
  colcon build of the package, non-root user `demo`, default CMD runs the demo.
- `docker/run_demo.sh` - starts `pfcbf_node`, runs the simulator, stops the node, prints
  `[demo] RESULT: PASS|FAIL`. Outputs (node log, `trajectory.csv`) go to `$DEMO_OUT` or a
  `mktemp` directory.
- `docker/pfcbf_demo_sim.py` - headless closed-loop simulator: single-integrator robot,
  bimodal (non-Gaussian) particle cloud at 10 Hz, goal-seeking reference whose straight path
  crosses the region; checks that the filtered robot stays outside and gets past the region
  while the unfiltered reference would enter it.

    docker build -t osrr/mattivahs__pfcbf_ros2:demo .
    docker run --rm -e ROS_DOMAIN_ID=93 osrr/mattivahs__pfcbf_ros2:demo
