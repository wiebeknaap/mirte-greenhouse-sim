# mirte-greenhouse-sim

ROS2 (Humble) package that builds a Gazebo greenhouse world for the [Mirte Master](https://docs.mirte.org/) robot. The world is generated at launch time from a layout edited with the [mdp-greenhouse](https://pypi.org/project/mdp-greenhouse/) GUI, so flower boxes, walls, and AprilTags can be moved around without rebuilding.

Originally written for the RO47007 Multidisciplinary Project at TU Delft.

## What this is

A single ROS2 package, `mdp_greenhouse_gazebo`, that:

- reads `greenhouse_config.yaml` + `tag_locations.json` from `config/`
- generates a `.world` file and a set of AprilTag Gazebo models into `/tmp`
- launches Gazebo via the upstream `mirte_gazebo` launch, then spawns the Mirte Master URDF into the generated world

The spawn step replaces the upstream `spawn_mirte_master.launch.xml` to avoid a `gazebo_ros2_control` race on `-unpause` (the URDF spawns into an already-running world instead).

## Requirements

- Ubuntu 22.04
- ROS2 Humble (`ros-humble-desktop`)
- The Mirte ROS stack installed and built in the same workspace, in particular:
  - `mirte_gazebo`
  - `mirte_master_description`
  - the Mirte controllers
- `pip3 install mdp-greenhouse` (the layout editor)

See the Mirte simulation install guide for the base stack: https://docs.mirte.org/0.2.0/doc/simulation/install_simulation.html

## Install

Clone into the `src/` folder of a Mirte ROS2 workspace next to the rest of the Mirte packages:

```bash
cd <your_ws>/src
git clone git@github.com:wiebeknaap/mirte-greenhouse-sim.git
cd ..
colcon build --symlink-install --packages-select mdp_greenhouse_gazebo
source install/setup.bash
```

## Launch

```bash
ros2 launch mdp_greenhouse_gazebo greenhouse_sim.launch.py
```

Mirte spawns in a corner of the generated greenhouse room.

### Launch arguments

| Arg | Default | Description |
|---|---|---|
| `config_path` | bundled `greenhouse_config.yaml` | YAML layout from the mdp-greenhouse GUI |
| `tags_path` | bundled `tag_locations.json` | AprilTag positions and IDs |
| `gui` | `true` | Set to `false` to run `gzserver` headless |

Example with a custom layout and no GUI:

```bash
ros2 launch mdp_greenhouse_gazebo greenhouse_sim.launch.py \
  config_path:=/path/to/greenhouse_config.yaml \
  tags_path:=/path/to/tag_locations.json \
  gui:=false
```

## Editing the layout

The world is regenerated from the config files on every launch, so editing and relaunching is enough.

```bash
mdp-greenhouse --edit src/mirte-greenhouse-sim/mdp_greenhouse_gazebo/config
```

**AprilTag rotation note:** new tags added in the GUI default to 0°. If a tag appears sideways in Gazebo, add `"rotation_deg": 90` (or `-90`) to that entry in `tag_locations.json`. Positive = clockwise looking at the tag face-on.

## Known issue: gzserver SIGSEGV on launch

Sometimes `gzserver` segfaults right after spawning the robot:

```
[gzserver-1]: process has died [pid ..., exit code -11, ...]
[spawner-X] Could not contact service /controller_manager/list_controllers
```

This is a race between `gazebo_ros2_control` joint registration and the first ODE physics step. Ctrl-C and relaunch; one retry usually succeeds.

If it fails *every* attempt, clear the Gazebo Fuel cache:

```bash
rm -rf ~/.ignition/fuel ~/.gazebo/models
```

The first launch after that is slow while Gazebo re-downloads `ground_plane` and `sun`.

## Layout

```
mdp_greenhouse_gazebo/
├── config/
│   ├── greenhouse_config.yaml   # room + flower boxes
│   └── tag_locations.json       # AprilTag IDs + poses
├── launch/
│   └── greenhouse_sim.launch.py
├── mdp_greenhouse_gazebo/
│   ├── world_generator.py       # YAML/JSON → .world
│   └── apriltag_generator.py    # builds AprilTag Gazebo models
├── package.xml
└── setup.py
```

## License

Apache-2.0.
