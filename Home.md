# NiFT Autonomous Shuttle: Engineering Wiki

This wiki documents the engineering behind the autonomy stack of the NiFT autonomous shuttle, from the CAN bus up to the planner, and the simulators that test it. It is written for engineers who are new to autonomous vehicles. Each page explains its part of the stack with diagrams first, and links to the [source code](https://github.com/Kane-Weng/NiFT-AV-shuttle).

Every package of the stack is published and has its own pages. Use the sidebar to browse them all.

## 1. Where to start

- New to the project? Read [[System Architecture]] for the big picture, then [[Getting Started]] to build the stack and drive the shuttle in simulation on a laptop.
- Want to know how the ROS 2 workspace is organized? Read [[ROS Workspace Design]].
- Every diagram uses the same shapes and colours. [[Reading the Diagrams]] is the key.
- Looking for one node? Go to its package in the sidebar.
- Want the theory behind a node? Each node page links its background pages in the appendix.

## 2. How the wiki is organized

The wiki follows the layout of the code repo. Each ROS 2 package has a page, and each node in it has its own page.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://github.com/Kane-Weng/NiFT-AV-shuttle/wiki/images/diagrams/home-sections-dark.svg">
  <img alt="The wiki in four sections, read left to right: Overview, ROS, Packages, Appendix" src="images/diagrams/home-sections-light.svg">
</picture>

<sub>Read the sections from left to right, or jump straight to a package. The sidebar lists the rest of the packages.</sub>

| Section | What it covers |
|---|---|
| **Overview** | How the whole stack fits together, and how to build and run it |
| **ROS** | How the workspace is organized, the design principles behind it, and what the stack depends on from outside |
| **Packages** | One page per package and per node: the shared vehicle facts, sensing and localization, planning, control, the launch, the simulators, the robot model and the operator tools. What each node does, its inputs and outputs, how it works, how to configure it and what happens when things fail |
| **Appendix** | Background that is true outside this project. The CAN bus and GNSS, algorithms such as Pure Pursuit, ADRC and DBSCAN, and tools such as Docker, URDF and CARLA |

Each node page ends with links to the appendix pages it builds on, and each appendix page lists the nodes that use it. A node page explains how our code works. An appendix page explains how the idea works in general.
