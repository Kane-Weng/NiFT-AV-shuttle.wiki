# Docker and GPU

> How we run ROS 2 Humble and CARLA in Docker containers that still reach the GPU, the display, the network and the CAN bus. Used by: [[Kvaser CAN Adapter]], the CARLA simulation

## 1. Concepts

<details>
<summary><b>Images and containers</b></summary>

A Docker **image** is a frozen file system plus a few settings: which program to start, which user to run as, which environment variables to set. It is built from a `Dockerfile`, a list of steps such as "start from this base image, install these packages, copy this file". Each step becomes a cached layer. When a step's inputs don't change, the next build reuses its layer and skips the work.

A **container** is a running instance of an image. It gets its own process tree, its own file system view and, by default, its own network. It is not a virtual machine. All containers share the host's Linux kernel, so a container starts in about a second and uses no memory for a second operating system.

That is why a container can give a program a different Ubuntu release than the host. The libraries, `apt` packages and tools come from the image. The kernel, its drivers and the hardware come from the host.

</details>

<details>
<summary><b>Opening the container to the host</b></summary>

Isolation is the default, and a robot needs to punch a few holes in it. Each hole is a `docker run` option.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/docker_and_gpu-share-dark.svg">
  <img alt="The container shares the host kernel and reaches the network, GPU, display and workspace through four openings" src="images/diagrams/docker_and_gpu-share-light.svg">
</picture>

- **Host network** (`--network host`). The container uses the host's network interfaces directly. ROS 2 discovery (DDS) works with other machines, web servers are reachable, and CAN interfaces such as `can0` are visible. With `--cap-add NET_ADMIN` the container may also configure links, so `ip link set can0 up` works inside.
- **Shared memory** (`--ipc host`). DDS can use shared memory between processes on one machine. Sharing the host's IPC namespace keeps that working between the container and anything outside it.
- **Bind mount** (`-v host_path:container_path`). A host folder appears inside the container. Files written there stay on the host when the container is removed.
- **X socket** (`-v /tmp/.X11-unix:/tmp/.X11-unix` plus `DISPLAY`). Lets graphical programs draw on the host's screen.
- **GPU** (the NVIDIA runtime). Explained next.

</details>

<details>
<summary><b>GPU access and the NVIDIA Container Toolkit</b></summary>

An NVIDIA GPU needs two halves of a driver. The kernel module runs on the host. The user-space libraries (`libcuda`, the OpenGL and Vulkan libraries) must match that module's exact version. An image can't ship those libraries, because it doesn't know which driver the host will have.

The **NVIDIA Container Toolkit** solves this. It adds a runtime to Docker. When a container starts with it, the toolkit mounts the GPU device files and the host's matching driver libraries into the container. Two environment variables control what is passed in.

| Variable | Meaning |
|---|---|
| `NVIDIA_VISIBLE_DEVICES` | Which GPUs the container sees, e.g. `all` |
| `NVIDIA_DRIVER_CAPABILITIES` | Which driver parts are mounted. The default is `compute,utility`, enough for CUDA. Rendering needs `graphics` too, and `all` covers everything |

There are two ways to ask for it. `--gpus all` is the newer Docker option. `--runtime nvidia` selects the toolkit's runtime by name, which is how some machines have it set up.

> [!WARNING]
> A program that renders, such as CARLA's Unreal Engine server or RViz with hardware OpenGL, fails or falls back to slow software rendering when `NVIDIA_DRIVER_CAPABILITIES` lacks `graphics`. Set it to `all` for any container that draws.

</details>

<details>
<summary><b>X display forwarding</b></summary>

On a Linux desktop with X11, the **X server** owns the screen. Programs are clients. They connect to it through a Unix socket in `/tmp/.X11-unix/`, and the `DISPLAY` variable names which one (`:0` means `/tmp/.X11-unix/X0`). A client in a container can do the same, once the socket folder is mounted and `DISPLAY` is set.

The X server also checks who is allowed in. One way is a secret cookie in an `Xauthority` file. The other is an access list managed with `xhost`. The command `xhost +SI:localuser:<name>` admits local processes of one user only. That is much narrower than `xhost +`, which admits everyone, and it fits containers that run as the same user ID as the desktop.

Over SSH there is a catch. `DISPLAY` is usually unset in an SSH session, and the session has no cookie for the desktop. To open a window on the machine's own screen, a script must find the local display and use the desktop session's cookie to grant access. Someone must also be logged in on that screen.

</details>

<details>
<summary><b>Files owned by the right user</b></summary>

By default, a container runs as root, so files it writes into a bind-mounted folder end up owned by root on the host. A common fix is to build the image with a user that has the same name, user ID and group ID as the host user. Then a build inside the container leaves files that the host user owns, and the container user gets `sudo` like on a normal machine.

</details>

## 2. In our stack

We use Docker in two places. The **Humble container** runs our ROS 2 stack on machines that don't have Ubuntu 22.04, mainly the shuttle's onboard computer. The **CARLA server container** runs the simulator on a workstation with an NVIDIA GPU.

### 2.1 The Humble image

The image holds only the dependencies of our packages, never the code. The workspace stays on the host and is bind-mounted into the container at the same path, so paths in logs, launch files and error messages match on both sides.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/docker_and_gpu-build-dark.svg">
  <img alt="A first stage copies only the dependency manifests, a second installs them on ros:humble" src="images/diagrams/docker_and_gpu-build-light.svg">
</picture>

The build has two stages. The first stage copies the repository and keeps only the dependency lists: every `package.xml` and every `requirements.txt`. The second stage starts from `ros:humble` and copies in just those lists. So editing a Python file doesn't change the second stage's input, and Docker reuses its cached install layers. A `.dockerignore` keeps bags and private folders out of the build context.

The second stage adds a few shell tools and `can-utils`, then installs the dependencies the same way the workspace bootstrap script does: `rosdep install` for the ROS and system packages, then `pip install` for each `requirements.txt`. Last, it creates the host user with the same IDs and passwordless `sudo`. Every shell sources ROS and, once it is built, the workspace overlay. The prompt shows `(humble)`, so it is always clear which side a shell is on.

### 2.2 The run script

One script on the host does everything around the container. `build` builds the image with the host user's name and IDs. With no argument it opens a shell. With a command it runs that command inside, e.g. `ros2 topic list`. `stop` and `rm` stop or remove the container, and the workspace is untouched.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/docker_and_gpu-run-dark.svg">
  <img alt="The run script builds, creates or starts only what is missing, then opens a shell" src="images/diagrams/docker_and_gpu-run-light.svg">
</picture>

The container itself only sleeps. It runs with the restart policy `unless-stopped`, so it comes back after a reboot. Each call of the script opens one more shell in it with `docker exec`. When the container is created, the script passes host networking, host IPC, `NET_ADMIN`, the workspace mount and the X socket. It adds the NVIDIA runtime only when `docker info` lists one, so the same script works on a laptop without an NVIDIA GPU.

Before each shell, the script picks a display. It uses the shell's `DISPLAY` when set, otherwise the machine's own screen, and grants the user access with `xhost`. So RViz and the launcher open on the machine's own screen even when started over SSH. The shell starts in the same folder as on the host. If the image was rebuilt after the container was created, the script says so, because the old container still runs the old image.

<details>
<summary><b>Troubleshooting the Humble container</b></summary>

| Symptom | Cause and fix |
|---|---|
| `permission denied ... docker.sock` | The user isn't in the `docker` group yet. Add it with `sudo usermod -aG docker $USER`, then log out and in again |
| `qt.qpa.xcb: QXcbConnection: XCB error: 148` when RViz starts | Harmless. An X extension the container can't use. The window works with hardware OpenGL |
| `cannot open display` | Nobody is logged in on the machine's screen, or `DISPLAY` is wrong in the calling shell |
| `ros2` finds none of our packages | The workspace isn't built yet. Run the bootstrap script inside |
| New dependencies vanished | They were installed into a running container, which was then recreated. Rebuild the image after any `package.xml` or `requirements.txt` change |
| Old `~/.ros` logs are gone | They live inside the container and go with `rm`. Keep what matters in a bag on the workspace mount |

</details>

### 2.3 The CARLA server container

The simulator runs from its own image, built from CARLA's release with the digital twin map added ([CARLA docker scripts](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_simulation/nift_carla/docker)). It asks for the GPUs in `CARLA_GPUS` (all by default) with `NVIDIA_DRIVER_CAPABILITIES=all` and host networking, so the ROS bridge reaches its port on `localhost`. By default the Unreal Engine server renders off screen, which saves GPU memory. A window mode mounts the X socket and passes `DISPLAY`, for flying a free camera around the world.

A viewer script on the simulation workstation ties it together. It starts the server if it doesn't answer yet and warns when free memory is low. It runs the stack's simulation profile through the Humble container, unless ROS is installed natively. Once the bridge publishes `/clock`, it opens a chase camera window that follows the shuttle. On <kbd>Ctrl</kbd>+<kbd>C</kbd> it stops the stack first, so the bridge can put the server back in asynchronous mode, then the camera. The server keeps running for the next session.

## 3. References

- Docker documentation, "Docker overview": https://docs.docker.com/get-started/docker-overview/
- Docker documentation, "Multi-stage builds": https://docs.docker.com/build/building/multi-stage/
- NVIDIA Container Toolkit: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/index.html
- NVIDIA Container Toolkit, environment variables: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/docker-specialized.html
- `xhost(1)` and `Xsecurity(7)` man pages: https://www.x.org/releases/current/doc/man/man1/xhost.1.xhtml
- ROS Docker images (`ros:humble`): https://hub.docker.com/_/ros
- CARLA documentation, "CARLA in Docker": https://carla.readthedocs.io/en/latest/build_docker/
