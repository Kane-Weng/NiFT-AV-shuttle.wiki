# NiFT Autonomous Shuttle: Engineering Wiki

This wiki collects what I learned building the autonomy stack for the NiFT autonomous shuttle, from the CAN bus up to the controllers. It is written for engineers who are new to autonomous vehicles, so each page explains the concept first and then shows how the shuttle actually does it, with links into the [source code](https://github.com/Kane-Weng/NiFT-AV-shuttle).

Pages are added as each part of the stack is published. Use the sidebar to browse what's there so far.

## How the wiki is organized

| Layer | What it covers |
|---|---|
| **Hardware** | The vehicle's interfaces: CAN bus and the drive-by-wire protocol, GNSS RTK, LiDAR and camera drivers |
| **Middleware** | What the software runs on: ROS 2 (nodes, topics, launch, TF), colcon, Linux, Docker |
| **Software** | The autonomy stack: localization, mapping and routing, path smoothing, control, safety filters, perception, simulation |
| **Meta** | Roadmap, lessons learned, glossary |

## How each page is structured

1. **Functionality:** the problem this piece solves.
2. **Concepts:** the background, independent of this project.
3. **Design:** software, with links to the exact code.
4. **References:** papers, docs and talks worth reading next.
