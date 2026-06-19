# Risk-Adaptive Dynamic Window Approach

MATLAB implementation accompanying the IEEE Access paper **"Risk-Adaptive Dynamic Window Approach for Mobile Robot Navigation"**.

This repository provides a risk-adaptive Dynamic Window Approach (RA-DWA) for 2D mobile robot navigation with 360 degree LiDAR perception. It includes a MATLAB simulation of the proposed method, a static-weight DWA baseline, and TurtleBot3 Burger experiment scripts using ROS 2 topics.

![Combined environment](media/combined_environment.jpg)

## Demonstration

![TurtleBot3 U-shape map demonstration](media/turtlebot3_u_shape_map.gif)

Full-quality video: [turtlebot3_u_shape_map.mp4](media/turtlebot3_u_shape_map.mp4)

## Citation

If you use this repository in academic work, please cite our paper:

```bibtex
@ARTICLE{11556100,
  author={Abdullah, Mohamed H. and Jaradat, Mohammad A. and Emran, Bara J.},
  journal={IEEE Access},
  title={Risk-Adaptive Dynamic Window Approach for Mobile Robot Navigation},
  year={2026},
  volume={14},
  number={},
  pages={88610-88621},
  keywords={Modeling;Windows;Robots;Optimization;Mobile robots;Navigation;Planning;Collision avoidance;Path planning;Schedules;Adaptive dynamic window approach;path planning;autonomous robot navigation;real-time motion control;collision avoidance;environmental perception;gain scheduling},
  doi={10.1109/ACCESS.2026.3701771}
}
```

## Repository Contents

```text
src/ra_dwa_simulation.m              Proposed risk-adaptive DWA simulation
src/static_dwa_simulation.m          Static-weight DWA baseline simulation
src/initialize_simulation_scenario.m Shared simulation parameters and maps
src/animate_simulation.m             Simulation visualization helper
turtlebot3/turtlebot3_ra_dwa.m       TurtleBot3 Burger RA-DWA experiment
turtlebot3/turtlebot3_static_dwa.m   TurtleBot3 Burger static DWA experiment
turtlebot3/animate_turtlebot3.m      TurtleBot3 visualization helper
media/combined_environment.jpg       Environment preview image
media/turtlebot3_u_shape_map.gif     TurtleBot3 U-shape map demonstration GIF
media/turtlebot3_u_shape_map.mp4     TurtleBot3 U-shape map experiment video
```

## Requirements

For MATLAB simulation:

- MATLAB R2025b or compatible release
- MATLAB plotting support

For TurtleBot3 experiments:

- MATLAB with ROS Toolbox / ROS 2 support
- ROS 2 Humble
- TurtleBot3 Burger publishing `/scan` and `/odom`
- Velocity command topic `/cmd_vel`

The TurtleBot3 scripts use `ROS_DOMAIN_ID = 33` by default. Update this value if your robot uses a different ROS domain.

## Quick Start

Run the proposed RA-DWA simulation:

```matlab
addpath('src')
ra_dwa_simulation
```

Run the static-weight DWA baseline:

```matlab
addpath('src')
static_dwa_simulation
```

Run the TurtleBot3 RA-DWA experiment after ROS 2 communication is available:

```matlab
addpath('turtlebot3')
turtlebot3_ra_dwa
```

Run the TurtleBot3 static-weight DWA experiment:

```matlab
addpath('turtlebot3')
turtlebot3_static_dwa
```

## Notes

- The simulation scripts use predefined 2D obstacle maps from `initialize_simulation_scenario.m`.
- The RA-DWA simulation includes a moving obstacle and adapts the DWA objective weights from LiDAR-based risk signals.
- The TurtleBot3 scripts are intended for controlled experiments. Verify the robot, map frame, goal, safety margins, and emergency stop procedure before running on hardware.

## Authors

| Author | Profiles |
| --- | --- |
| Mohamed H. Abdullah | [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0009-0006-9253-5994) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?hl=en&user=ynpcFeQAAAAJ&view_op=list_works&sortby=pubdate) |
| Mohammad A. Jaradat | [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0000-0002-5655-0664) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?user=N5u3XKQAAAAJ&hl=en) |
| Bara J. Emran | [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0000-0002-2927-2689) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?user=kMAXFDUAAAAJ&hl=en) |

## License

This project is released under the BSD-3-Clause License. See [LICENSE](LICENSE) for details.
