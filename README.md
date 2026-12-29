# gz_double_v_bridge

A standalone Gazebo Harmonic system plugin that turns normalized actuator commands into Gazebo actuator messages.

The plugin is attached to a model and

1. subscribes to `/<model>/<input_subtopic>` as `gz::msgs::Double_V`,
2. applies a per-channel `scale` and `offset`, and
3. publishes the result as
   * `gz::msgs::Actuators` on `/<model>/<output_subtopic>` for the rotors, and
   * one `gz::msgs::Double` per configured position channel on `/model/<model>/servo_<i>`.

It is the counterpart of a flight-controller bridge that sends normalized actuator outputs into the simulator: one message layer for motor speeds, another for position-controlled joints such as a servo or gimbal.

```
                 gz.msgs.Double_V                    gz.msgs.Actuators
 /<model>/<input_subtopic>  ---> DoubleVBridge ---> /<model>/<output_subtopic>
                                      |
                                      +---> gz.msgs.Double  /model/<model>/servo_0
                                      +---> gz.msgs.Double  /model/<model>/servo_1
                                                             ...
```

| Artifact | Name |
| --- | --- |
| Repository | `gz_double_v_bridge` |
| Library | `libpendarlab-gz_double_v_bridge.so` |
| SDF plugin name | `pendarlab::plugin::gz::DoubleVBridge` |
| Plugin class | `pendarlab::plugin::gz::DoubleVBridge` |

## Requirements

* Gazebo Harmonic: `gz-sim8`, `gz-msgs10`, `gz-transport13`, `gz-plugin2` (with the `register` component), `gz-common5`, and `gz-cmake3`.
* A C++17 compiler and CMake 3.16 or newer.

Gazebo Garden (`gz-sim7`) and older releases are not supported: the plugin is built and tested against the Harmonic package set.

## Build and install

Build out of tree:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

This produces `build/libpendarlab-gz_double_v_bridge.so`.

Install into a prefix (default `/usr/local`):

```sh
cmake --install build --prefix /opt/gz_double_v_bridge
```

The install rule places the library in `<prefix>/lib` and the header in `<prefix>/include/gz_double_v_bridge/`.

### Plugin discovery

Gazebo resolves the `filename` of an SDF plugin through `GZ_PLUGIN_PATH`. Either point it at the directory that holds the library, for example the build tree:

```sh
export GZ_PLUGIN_PATH=$PWD/build
```

or at `<prefix>/lib` after installing:

```sh
export GZ_PLUGIN_PATH=/opt/gz_double_v_bridge/lib
```

An absolute `filename` in the SDF also works, but `GZ_PLUGIN_PATH` keeps the world file portable.

## SDF usage

```xml
<model name="quadrotor">
  <!-- ... links and joints ... -->

  <plugin
    filename="libpendarlab-gz_double_v_bridge.so"
    name="pendarlab::plugin::gz::DoubleVBridge">
    <input_subtopic>command/raw_actuators</input_subtopic>
    <output_subtopic>command/motor_speed</output_subtopic>
    <scale>1000 1000 1000 1000 1</scale>
    <offset>0 0 0 0 0</offset>
    <vel_cmd_map>0 1 2 3</vel_cmd_map>
    <pos_cmd_map>4</pos_cmd_map>
  </plugin>
</model>
```

With this configuration the plugin subscribes to `/quadrotor/command/raw_actuators`, publishes rotor velocities on `/quadrotor/command/motor_speed`, and republishes input channel 4 on `/model/quadrotor/servo_0`.

### Parameters

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `input_subtopic` | string | `actuator_commands/original_val` | Subtopic of the input `gz.msgs.Double_V`. The full topic is `/<model>/<input_subtopic>`. |
| `output_subtopic` | string | `actuator_commands/scaled_val` | Subtopic of the output `gz.msgs.Actuators`. The full topic is `/<model>/<output_subtopic>`. |
| `scale` | space-separated doubles | `1.0` for every channel | Per-input-channel multiplier. |
| `offset` | space-separated doubles | `0.0` for every channel | Per-input-channel additive offset. |
| `vel_cmd_map` | space-separated ints | empty | Input channel feeding each `Actuators.velocity` slot. |
| `pos_cmd_map` | space-separated ints | empty | Input channel feeding each `/model/<model>/servo_<i>` topic. |

A leading `/` in `input_subtopic` or `output_subtopic` is ignored, so both `command/raw_actuators` and `/command/raw_actuators` resolve to the same topic.

### Conversion

For an incoming message with channels `data[0..n-1]`:

```text
scaled[k] = data[k] * scale[k] + offset[k]
```

`scale` and `offset` are indexed by incoming channel. If their lists are shorter than the message, the missing entries default to `1.0` and `0.0`, so a configuration only has to mention the channels it changes.

Then:

```text
Actuators.velocity[i] = scaled[vel_cmd_map[i]]      for i in 0..len(vel_cmd_map)-1
servo_<i>             = scaled[pos_cmd_map[i]]      for i in 0..len(pos_cmd_map)-1
```

### Index semantics

Three different indices appear in the configuration, and mixing them up is the most common mistake:

* `scale`/`offset` are indexed by **input channel**.
* `vel_cmd_map` entries are **input channels**. Their **position** in the list is the slot in `Actuators.velocity`, which is what motor consumers read.
* `pos_cmd_map` entries are **input channels**. Their **position** in the list is the **servo number** in the output topic. The channel number is not part of the topic name.

For example, with `pos_cmd_map` set to `4 2`:

| Topic | Value |
| --- | --- |
| `/model/<model>/servo_0` | `scaled[4]` |
| `/model/<model>/servo_1` | `scaled[2]` |

and with `vel_cmd_map` set to `2 0 3 1`:

| Slot | Value |
| --- | --- |
| `Actuators.velocity[0]` | `scaled[2]` |
| `Actuators.velocity[1]` | `scaled[0]` |
| `Actuators.velocity[2]` | `scaled[3]` |
| `Actuators.velocity[3]` | `scaled[1]` |

Worked example, using the fixture configuration `scale = 1000 2000 3000 4000`, `offset = 0 1 2 3`, `vel_cmd_map = 2 0 3 1`, `pos_cmd_map = 1 3` and `data = 0.1 0.2 0.3 0.4`:

```text
scaled              = 100 401 902 1603
Actuators.velocity  = 902 100 1603 401
servo_0             = 401      (channel 1)
servo_1             = 1603     (channel 3)
```

### Why scale by 1000

PX4 sends normalized motor outputs, typically in `0..1`. Gazebo motor consumers such as `gz::sim::systems::MulticopterMotorModel` interpret `Actuators.velocity` as a target angular velocity in rad/s and clamp it to their `maxRotVelocity`. Configuring `maxRotVelocity` as 1000 and `scale = 1000` therefore maps the full normalized PX4 range onto the full rotor range: `1.0` becomes the maximum rotor speed and the relative ordering of the flight-controller command is preserved, so `0.1 0.2 0.3 0.4` becomes `100 200 300 400` rad/s. Offsets let the same mechanism map a symmetric servo range (for example `-1..1`) onto the joint range.

### Position outputs and JointPositionController

`pos_cmd_map` publishes one `gz.msgs.Double` per entry on `/model/<model>/servo_<list position>`. Gazebo's stock `gz::sim::systems::JointPositionController` can consume that topic directly, but it must be told the topic explicitly:

```xml
<plugin
  filename="gz-sim-joint-position-controller-system"
  name="gz::sim::systems::JointPositionController">
  <joint_name>servo_joint</joint_name>
  <sub_topic>servo_0</sub_topic>
</plugin>
```

`<sub_topic>` is resolved as `/model/<model>/<sub_topic>`, so `<sub_topic>servo_0</sub_topic>` matches the plugin's first position output. The servo number is the position in `pos_cmd_map`, not the channel it carries: if `pos_cmd_map` is `4 2`, then a `JointPositionController` for the joint that should follow channel 4 must use `<sub_topic>servo_0</sub_topic>`.

## Validation and failure behaviour

The plugin is deliberately defensive:

* **Not attached to a model** – the plugin logs an error and returns without creating topics. The same happens if the model name cannot be resolved.
* **Malformed numeric token** – the token is replaced by the documented default (`1.0` for `scale`, `0.0` for `offset`, `0` for the maps) and a warning is logged. The rest of the configuration stays in effect.
* **Negative map entry** – logged at configure time; the entry produces no output.
* **Map entry beyond the incoming message** – at run time the entry is skipped with a one-time warning instead of reading out of bounds: the affected `Actuators.velocity` slot stays `0.0`, and the affected `servo_<i>` topic receives no message for that command.
* **Empty `vel_cmd_map`** – logged at configure time; incoming commands still produce an `Actuators` message, but with no velocity entries.

At configure time the plugin logs the resolved model, input topic, output topic, scale, offset, and channel maps, so a wrong configuration is visible in the server log. Run the server with `-v 4` if the log level hides it.

## Fixtures

Two runnable worlds live in `worlds/`:

* `double_v_bridge_fixture.sdf` – the normal path, with four rotor joints driven by `MulticopterMotorModel` and two position-controlled joints driven by `JointPositionController`.
* `double_v_bridge_edge_cases.sdf` – fallbacks and out-of-range channels.

### Automated check

After building:

```sh
test/run_fixture.sh
```

The script starts both worlds headless, publishes known commands, reads the output topics and checks the values. It exits non-zero if any check fails. Pass the library directory as the first argument if the plugin is not in `build/`, for example `test/run_fixture.sh /opt/gz_double_v_bridge/lib`.

### Manual check

```sh
export GZ_PLUGIN_PATH=$PWD/build
gz sim -r worlds/double_v_bridge_fixture.sdf      # add -s for a headless server
```

In a second terminal, with the same `GZ_PLUGIN_PATH`, watch the outputs:

```sh
gz topic -e -t /bridge_test/command/motor_speed
gz topic -e -t /model/bridge_test/servo_0
gz topic -e -t /model/bridge_test/servo_1
```

and publish one command:

```sh
gz topic -t /bridge_test/command/raw_actuators -m gz.msgs.Double_V \
  -p 'data: [0.1, 0.2, 0.3, 0.4]'
```

Expected results:

| Topic | Message |
| --- | --- |
| `/bridge_test/command/motor_speed` | `velocity: [902, 100, 1603, 401]` |
| `/model/bridge_test/servo_0` | `data: 401` |
| `/model/bridge_test/servo_1` | `data: 1603` |

The rotors follow the Actuators slots through `gz::sim::systems::MulticopterMotorModel` with `rotorVelocitySlowdownSim = 10`, so

```sh
gz topic -e -t /world/double_v_bridge_fixture/model/bridge_test/joint_state
```

shows `rotor_0_joint` .. `rotor_3_joint` velocities near `90.2`, `10.0`, `160.3` and `40.1` rad/s. Because `vel_cmd_map` is permuted, those numbers only appear when each channel reaches its intended rotor.

The edge-case world is exercised the same way, with `edge_model` as the model name and `data: [4, 5, 6]`; it produces `velocity: [18, 0, 5]` and `data: 5` on `/model/edge_model/servo_0`, no message on `/model/edge_model/servo_1`, and warnings for the malformed `scale` token and the out-of-range channels.

## Limitations

* Parameters are read once at configure time and cannot be changed while the simulation runs.
* `scale`, `offset`, `vel_cmd_map` and `pos_cmd_map` are whitespace-separated strings, not arrays or structured values.
* The position output names are positional: `servo_0`, `servo_1`, ... are list positions in `pos_cmd_map`. There is no per-joint topic name and the plugin does not look up joint names.
* Only `Actuators.velocity` is filled; `Actuators.position` is not used.
* Channels not named by a map are scaled but not forwarded anywhere.
* The plugin publishes on the transport layer only; it does not expose `gz::sim` components or services.

## Origin

This repository is a standalone rewrite of a Double_V-to-actuator converter used in an internal simulation setup. It targets Gazebo Harmonic, keeps one name for the repository, library and plugin, and does not depend on that internal setup at build or run time.

## License

This repository is released under the BSD 3-Clause License (SPDX: `BSD-3-Clause`). The full terms are in [`LICENSE`](./LICENSE).
