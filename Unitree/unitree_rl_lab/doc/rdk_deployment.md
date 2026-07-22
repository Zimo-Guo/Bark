# Renesas RDK Deployment Guide

This guide covers deploying the Unitree Go2 controller on the **Renesas RDK (ARM64)** platform, supporting both **sim-to-sim** (MuJoCo → controller) and **sim-to-real** (controller → physical robot) workflows.

The same instructions also work on **x86_64** development PCs — architecture-specific differences are noted inline.

---

## Prerequisites

### System Dependencies

```bash
sudo apt update
sudo apt install -y cmake g++ build-essential git \
  libyaml-cpp-dev libeigen3-dev libboost-all-dev \
  libspdlog-dev libfmt-dev libglfw3-dev
```

### Git Access

All repositories are hosted on the Renesas partner GitLab. Ensure you can access:

```
https://partnergitlab.renesas.solutions
```

### Repository Overview

| Repository | Renesas URL | Branch |
|---|---|---|
| `unitree_sdk2` | `https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_sdk2.git` | `main` |
| `unitree_mujoco` | `https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_mujoco.git` | `kaylor` |
| `unitree_rl_lab` | `https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_rl_lab.git` | `kaylor` |

---

## Step 1 — Install Unitree SDK2

The Unitree SDK2 provides DDS communication libraries and the prebuilt `libunitree_sdk2.a` for both `x86_64` and `aarch64`.

### 1.1 Clone

```bash
git clone --depth 1 -b main \
  https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_sdk2.git
```

### 1.2 Build and Install

Install to `/opt/unitree_robotics` (required — the other components expect this path):

```bash
cd unitree_sdk2
mkdir build && cd build
cmake .. \
  -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics \
  -DBUILD_EXAMPLES=OFF
sudo make install
```

| CMake Option | Value | Notes |
|---|---|---|
| `CMAKE_INSTALL_PREFIX` | `/opt/unitree_robotics` | Required by `unitree_mujoco` and `go2_ctrl` |
| `BUILD_EXAMPLES` | `OFF` | Skips example compilation to save time |

### 1.3 What Gets Installed

```
/opt/unitree_robotics/
  include/           # C++ headers (unitree_sdk2, ddscxx)
  lib/
    libunitree_sdk2.a   # Static SDK library (prebuilt per arch)
    libddsc.so          # CycloneDDS C core
    libddscxx.so        # CycloneDDS C++ bindings
  lib/cmake/         # CMake find_package config
```

The SDK ships prebuilt libraries for both architectures under `lib/x86_64/` and `lib/aarch64/`. CMake automatically selects the correct one based on `CMAKE_SYSTEM_PROCESSOR`.

### 1.4 Verify

```bash
ls /opt/unitree_robotics/lib/libunitree_sdk2.a
ls /opt/unitree_robotics/lib/libddsc.so
```

---

## Step 2 — Install MuJoCo Simulation

The `unitree_mujoco` repository provides a MuJoCo-based simulation environment for Unitree robots.

### 2.1 Clone

```bash
git clone --depth 1 -b kaylor \
  https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_mujoco.git
```

### 2.2 Download MuJoCo 3.9.0

The simulation requires MuJoCo 3.9.0. Download the tarball for your architecture:

**ARM64 (RDK):**
```bash
wget https://github.com/google-deepmind/mujoco/releases/download/3.9.0/mujoco-3.9.0-linux-aarch64.tar.gz
```

**x86_64 (Development PC):**
```bash
wget https://github.com/google-deepmind/mujoco/releases/download/3.9.0/mujoco-3.9.0-linux-x86_64.tar.gz
```

Extract and create the expected symlink:

```bash
cd unitree_mujoco/simulate
tar xf mujoco-3.9.0-linux-*.tar.gz
ln -s mujoco-3.9.0 mujoco
```

> The CMakeLists.txt references `mujoco/include` and `mujoco/lib`, so the symlink `simulate/mujoco → mujoco-3.9.0` is required.

### 2.3 Build

```bash
cd unitree_mujoco/simulate
mkdir build && cd build
cmake ..
make -j$(nproc)
```

This builds two binaries:
- `unitree_mujoco` — the main simulator
- `jstest` — joystick test utility

### 2.4 Configure

Edit `simulate/config.yaml`:

```yaml
robot: "go2"
robot_scene: "scene.xml"
domain_id: 0            # Must match the controller (go2_ctrl uses 0)
interface: "eth0"       # DDS network interface ("lo" for sim2sim on same machine)
use_joystick: 1         # Enable gamepad (set to 0 if no controller)
joystick_type: "xbox"   # "xbox" or "switch"
joystick_device: "/dev/input/js0"
joystick_bits: 16
print_scene_information: 1
enable_elastic_band: 0
```

| Field | Same-Machine Sim | Cross-Machine Sim | Real Robot | Notes |
|---|---|---|---|---|
| `domain_id` | `0` | `0` | `0` | Must match `go2_ctrl` (hardcoded to 0) |
| `interface` | `lo` | `eth0` | N/A | See [Interface Selection](#interface-selection) below |
| `use_joystick` | `1` | `1` | N/A | Set to `1` if using Xbox/Switch controller |

#### Interface Selection

The `interface` field in `config.yaml` sets the network interface that the simulation uses for DDS discovery. The correct value depends on your deployment topology:

| Topology | Simulation `interface` | Controller `--network` | Description |
|---|---|---|---|
| **Same machine** (both on x86 PC) | `lo` | (none, default) | DDS communicates over loopback — no physical network needed |
| **Cross-machine** (sim on x86 PC, ctrl on RDK) | `eth0` (PC's NIC) | `--network eth0` (RDK's NIC) | DDS must use physical network interfaces so the two machines can discover each other |
| **Real robot** (ctrl on RDK → Go2) | N/A | `--network eth0` (or `wlan0`) | Controller connects directly to the robot's onboard DDS via wired or wireless interface |

> **Cross-machine sim-to-sim example**: Run MuJoCo on an x86 development PC with `interface: "eth0"`, and run `go2_ctrl` on the RDK with `--network eth0`. Both machines must be on the same LAN and the RDK must have `unitree_mujoco` built (to provide the prebuilt DDS libraries, even though the simulation itself runs on the PC). Ensure no firewall blocks DDS discovery traffic (UDP multicast).

### 2.5 Launch

```bash
cd unitree_mujoco
./run_sim.sh
```

Or with custom robot/scene:

```bash
./simulate/build/unitree_mujoco -r go2 -s scene_terrain_highfriction.xml
```

> **Headless (no display)**: If running on RDK without a monitor, start a virtual display first:
> ```bash
> Xvfb :1 -screen 0 1024x768x24 &
> export DISPLAY=:1
> ```

### 2.6 Verify

The MuJoCo window should appear showing the Go2 robot. If using a gamepad, run `./simulate/build/jstest` to verify button/axis input.

---

## Step 3 — Build and Run Go2 Controller

The Go2 controller is a C++ program that communicates with the simulation (or real robot) via DDS, runs an ONNX RL policy, and accepts gamepad input for FSM state transitions.

### 3.1 Clone

```bash
git clone --depth 1 -b kaylor \
  https://partnergitlab.renesas.solutions/leggedrobot/unitree/unitree_rl_lab.git
```

### 3.2 Build

The CMakeLists.txt auto-detects the ONNX Runtime platform:

```cmake
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    set(ONNX_PLATFORM "linux-aarch64")
else()
    set(ONNX_PLATFORM "linux-x64")
endif()
```

Both ONNX Runtime packages are vendored under `deploy/thirdparty/` — no extra download needed.

```bash
cd unitree_rl_lab/deploy/robots/go2
mkdir build && cd build
cmake ..
make -j$(nproc)
```

> To verify the detected platform:
> ```bash
> cmake --log-level=STATUS .. 2>&1 | grep "ONNX Runtime"
> ```

### 3.3 Launch (Sim-to-Sim)

```bash
cd unitree_rl_lab/deploy/robots/go2
./run_ctrl.sh
```

The script sets the correct `LD_LIBRARY_PATH` and executes `build/go2_ctrl`.

### 3.4 Launch (Sim-to-Real)

On the RDK companion computer, connected to the real Go2 robot:

```bash
cd unitree_rl_lab/deploy/robots/go2
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib
./build/go2_ctrl --network eth0
```

Replace `eth0` with the network interface connected to the robot (e.g., `wlan0` for Wi-Fi).

> Before running on the real robot, ensure the onboard motion control service is stopped:
> ```bash
> sudo systemctl stop unitree_motion_control
> ```

### 3.5 Verify

The controller outputs:

```
--- Unitree Robotics ---
     Go2 Controller
[info] Waiting for connection to robot...
[info] Connected to robot.
[info] Initializing State_Passive ...
[info] Initializing State_FixStand ...
[info] Initializing State_Velocity ...
[info] FSM: Start Passive
```

---

## End-to-End Workflow

### Sim-to-Sim

Two terminals on the same machine (or simulation on PC, controller on RDK):

**Terminal 1** — Start simulation:

```bash
cd unitree_mujoco && ./run_sim.sh
```

**Terminal 2** — Start controller:

```bash
cd unitree_rl_lab/deploy/robots/go2 && ./run_ctrl.sh
```

Then operate via gamepad (see [Gamepad Reference](#gamepad-reference) for all button mappings):

| Button | Action |
|---|---|
| **LT + A** | Enter FixStand (stand up) |
| **Start** | Enter Velocity mode (RL policy active) |
| **LT + B** | Return to Passive (safe fall) |

### Sim-to-Real

1. Ensure the Go2 robot is powered on and network is configured
2. Kill onboard motion control if running
3. On the RDK, launch the controller:

```bash
cd unitree_rl_lab/deploy/robots/go2
./run_ctrl.sh --network eth0
```

4. Use the same gamepad sequence: L2+A → Start → (L2+B to stop)

---

## Notes and Troubleshooting

### Xbox 360 / Xbox Controller

- Set `use_joystick: 1` and `joystick_type: "xbox"` in `simulate/config.yaml`
- Verify the device exists: `ls /dev/input/js0`
- Use `jstest` (built alongside the simulator) to test button mapping
- For Switch Pro controller: set `joystick_type: "switch"`
- Without a gamepad: set `use_joystick: 0` (FSM transitions via joystick won't work, but the simulation still runs)

### Gamepad Reference

The FSM uses a DSL to define button combinations for state transitions (defined in `config/config.yaml` under each FSM state's `transitions`). The button names follow Xbox controller conventions.

**DSL syntax examples:**
- `LT + A` — both buttons held simultaneously
- `A.on_pressed` — button just pressed (edge-triggered, single frame)
- `A.on_released` — button just released
- `LT(2s) + A` — LT held for 2+ seconds AND A pressed
- `A | B` — either A or B
- `!A + B` — B pressed while A is NOT pressed

#### Button Name Reference

| DSL Name | Xbox 360 Button | Type | Notes |
|---|---|---|---|
| `A` | A | Button | Face button (bottom) |
| `B` | B | Button | Face button (right) |
| `X` | X | Button | Face button (left) |
| `Y` | Y | Button | Face button (top) |
| `LB` | Left Bumper (L1) | Button | Shoulder button |
| `RB` | Right Bumper (R1) | Button | Shoulder button |
| `LT` | Left Trigger (L2) | Axis→Button | Trigger pressed past 50% threshold |
| `RT` | Right Trigger (R2) | Axis→Button | Trigger pressed past 50% threshold |
| `LS` | Left Stick (click) | Button | Thumbstick press |
| `RS` | Right Stick (click) | Button | Thumbstick press |
| `start` | Start | Button | Menu button (right) |
| `back` | Back / Select | Button | Menu button (left) |
| `up` | D-Pad Up | Button | Directional pad |
| `down` | D-Pad Down | Button | Directional pad |
| `left` | D-Pad Left | Button | Directional pad |
| `right` | D-Pad Right | Button | Directional pad |
| `F1` | (reserved) | Button | Extra function key |
| `F2` | (reserved) | Button | Extra function key |
| `lx` | Left Stick X | Axis→Button | Horizontal, pressed when exceeds 50% |
| `ly` | Left Stick Y | Axis→Button | Vertical, pressed when exceeds 50% |
| `rx` | Right Stick X | Axis→Button | Horizontal, pressed when exceeds 50% |
| `ry` | Right Stick Y | Axis→Button | Vertical, pressed when exceeds 50% |

> **Trigger/Axis thresholds**: `LT` and `RT` are analog triggers treated as buttons (pressed when value > 50%). Stick axes (`lx`, `ly`, `rx`, `ry`) are pressed when their absolute value exceeds a 50% deadzone threshold (`Axis::threshold = 0.5` in `unitree_joystick.hpp`).

#### Default FSM Button Combinations

| State | Combination | Target State | Description |
|---|---|---|---|
| **Passive** | `LT + A.on_pressed` | FixStand | Stand up — hold LT, press A |
| **Passive** | (timeout) | Passive | Auto-returns to Passive if DDS connection lost |
| **FixStand** | `LT + B.on_pressed` | Passive | Lie down — hold LT, press B |
| **FixStand** | `start.on_pressed` | Velocity | Activate RL policy — press Start |
| **Velocity** | `LT + B.on_pressed` | Passive | Stop and lie down — hold LT, press B |

> `.on_pressed` means the condition triggers on the **rising edge** only — holding the button won't repeatedly re-trigger the transition.

### LD_LIBRARY_PATH and DDS Libraries

Unitree SDK2 ships its own CycloneDDS shared libraries (`libddsc.so`, `libddscxx.so`) installed to `/opt/unitree_robotics/lib`. These **must** be found before any system DDS libraries (e.g., from ROS 2 Humble).

Both `run_sim.sh` and `run_ctrl.sh` set `LD_LIBRARY_PATH` with `/opt/unitree_robotics/lib` first. Mixing Unitree's C++ DDS wrapper (`libddscxx.so`) with a different version of the C core (`libddsc.so`) from ROS Humble causes heap corruption (segfault / `free(): invalid pointer`). If you see this, verify:

```bash
ldd ./build/go2_ctrl | grep ddsc
# Both libddsc.so and libddscxx.so should resolve to /opt/unitree_robotics/lib/
```

### DDS Domain ID

The controller hardcodes `domain_id = 0` (`main.cpp` line: `ChannelFactory::Instance()->Init(0, ...)`).

The simulation must use the **same domain ID**. The `config.yaml` default (`domain_id: 0`) has been set to match. For isolated testing, any value works as long as both sides agree.

### ROS 2 Humble Paths in Launch Scripts

`run_sim.sh` and `run_ctrl.sh` include ROS 2 Humble paths in `LD_LIBRARY_PATH`:

```
/opt/ros/humble/lib/x86_64-linux-gnu
/opt/ros/humble/lib
```

These directories don't exist on RDK (which has no ROS 2 installation). The dynamic linker silently ignores missing paths, so this is harmless. If you want to clean up the scripts for RDK-only use, remove those entries.

### Headless Display

MuJoCo requires an OpenGL context even without rendering. On headless RDK:

```bash
sudo apt install -y xvfb
Xvfb :1 -screen 0 1024x768x24 &
export DISPLAY=:1
```

### ONNX Runtime Platform Override

If `CMAKE_SYSTEM_PROCESSOR` doesn't match the expected patterns (e.g., `armv8l` on some kernel configs), manually override:

```bash
cmake .. -DONNX_PLATFORM=linux-aarch64
```

Then in `CMakeLists.txt`, change the platform variable to use a cache variable instead. The current auto-detection regex is `aarch64|arm64|ARM64`.

### Thread Frequencies

The Go2 control stack involves multiple threads running at different rates. Understanding these helps with performance tuning and debugging timing-related issues.

#### Thread Architecture

```
┌─ policy 线程 ────────────────────────────────────┐
│  env->step():  observation → ONNX → action        │
│  周期: 20 ms, 频率: 50 Hz                          │
└──────────────────────────────────────────────────┘
                    ↓ (写入缓存 action)

┌─ FSM 线程 ────────────────────────────────────────┐
│  pre_run() → run() → post_run()                   │
│  周期: 1 ms, 频率: 1000 Hz                         │
│  CtrlFSM.h:80 — const double dt = 0.001            │
│  CtrlFSM.h:55 — RecurrentThread("FSM", 0, dt*1e6) │
└──────────────────────────────────────────────────┘
                    ↓ DDS LowCmd (每次 run() 发布)

┌─ 仿真 Bridge 线程 ───────────────────────────────┐
│  unitree_sdk2_bridge.h:171                        │
│  RecurrentThread("unitree_bridge", ..., 1000)      │
│  周期: 1 ms, 频率: 1000 Hz                         │
│  · 读 LowCmd → mj_data_->ctrl (阻塞锁，必定读到)    │
│  · 发 LowState (trylock, ≤1000 Hz)                │
└──────────────────────────────────────────────────┘
                    ↓

┌─ 仿真 Physics mj_step ───────────────────────────┐
│  MuJoCo 默认 m->opt.timestep = 0.002s             │
│  周期: 2 ms, 频率: 500 Hz                          │
│  · 每步消费一次 ctrl，桥写了2次才被物理用1次         │
│  · 渲染 refresh_rate = 60 Hz (simulate.h:291)     │
└──────────────────────────────────────────────────┘
```

#### Frequency Summary

| Thread | Period | Frequency | Code Location |
|---|---|---|---|
| **go2_ctrl ONNX 推理** | 20 ms | **50 Hz** | `State_RLBase.h:31` — `desiredDuration(env->step_dt)` |
| **go2_ctrl FSM** | 1 ms | **1000 Hz** | `CtrlFSM.h:80` — `dt = 0.001` |
| **go2_ctrl LowCmd 发布** | 1 ms | **1000 Hz** | `FSMState.h:64` — 每次 `post_run()` |
| **仿真 Bridge** | 1 ms | **1000 Hz** | `unitree_sdk2_bridge.h:171` — `RecurrentThread(..., 1000)` |
| **仿真 LowState 发布** | ≤1 ms | **≤1000 Hz** | `bridge.h:190` — `trylock()`，受 DDS 写锁限制 |
| **仿真 Physics mj_step** | 2 ms | **500 Hz** | MuJoCo 默认 `m->opt.timestep = 0.002` |
| **仿真 Render** | ~16.7 ms | **60 Hz** | `simulate.h:291` — `refresh_rate = 60` |

> **关键点**: ONNX 推理 50 Hz，但 FSM 线程以 1000 Hz 重复发布同一个缓存 action（每两次推理之间发布约 20 次相同指令），直到下一次推理更新缓存。桥线程 1000 Hz 读取 LowCmd 写入 `mj_data_->ctrl`，但物理引擎 500 Hz 只消费了其中一半的写入。
