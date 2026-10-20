# NiFT Autonomous Shuttle: Engineering Wiki

This wiki documents the engineering behind the autonomy stack of the NiFT autonomous shuttle, from the CAN bus up to the planner. It is written for engineers who are new to autonomous vehicles. Each page explains its part of the stack with diagrams first, and links to the exact [source code](https://github.com/Kane-Weng/NiFT-AV-shuttle).

Pages are added as each part of the stack is published. Use the sidebar to browse what's there so far.

## Where to start

- New to the project? Read [[System Architecture]] for the big picture, then [[Getting Started]] to build and run it.
- Want to know how the ROS 2 workspace is organized? Read [[ROS Workspace Design]].
- Looking for one node? Go to its package in the sidebar.
- Want the theory behind a node? Each node page links its background pages in the appendix.

## How the wiki is organized

The wiki follows the layout of the code repo. Each ROS 2 package has a page, and each node in it has its own page.

```mermaid
flowchart LR
    O["Overview<br/>big picture, getting started"] --> R["ROS<br/>workspace design, external dependencies"]
    R --> P["Packages<br/>one page per package and per node"]
    P -- "Background" --> A["Appendix<br/>hardware, algorithms, tooling"]
    A -- "Used by" --> P
```

| Section            | What it covers                                                                                                                                         |
| ------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Overview** | How the whole stack fits together, and how to build and run it                                                                                         |
| **ROS**      | How the workspace is organized, the design principles behind it, and what the stack depends on from outside                                            |
| **Packages** | One page per package and per node. What the node does, its inputs and outputs, how it works, how to configure it and what happens when things fail     |
| **Appendix** | Background that is true outside this project. The CAN bus and GNSS, algorithms such as Bezier smoothing and DBSCAN, and tools such as Docker and CARLA |

A node page explains how our code works. An appendix page explains how the idea works in general. They link to each other, so you can go from the code to the theory and back.
