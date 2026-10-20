# NiFT Autonomous Shuttle: Engineering Wiki

This wiki documents the engineering behind the autonomy stack of the NiFT autonomous shuttle, from the CAN bus up to the planner. It is written for engineers who are new to autonomous vehicles. Each page explains its part of the stack with diagrams first, and links to the exact [source code](https://github.com/Kane-Weng/NiFT-AV-shuttle).

Pages are added as each part of the stack is published. Use the sidebar to browse what's there so far.

## 1. Where to start

- New to the project? Read [[System Architecture]] for the big picture, then [[Getting Started]] to build and run it.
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

<sub>Read the sections from left to right, or jump straight to a package.</sub>

| Section            | What it covers                                                                                                                                         |
| ------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Overview** | How the whole stack fits together, and how to build and run it                                                                                         |
| **ROS**      | How the workspace is organized, the design principles behind it, and what the stack depends on from outside                                            |
| **Packages** | One page per package and per node. What the node does, its inputs and outputs, how it works, how to configure it and what happens when things fail     |
| **Appendix** | Background that is true outside this project. The CAN bus and GNSS, algorithms such as Bezier smoothing and DBSCAN, and tools such as Docker and CARLA |

Each node page ends with links to the appendix pages it builds on, and each appendix page lists the nodes that use it. A node page explains how our code works. An appendix page explains how the idea works in general.
