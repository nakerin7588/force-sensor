# force_sensor

This package provides a ROS 2 driver for communicating with a force sensor over a CAN interface. It listens for specific CAN frames, converts raw voltage data into force vectors, applies a coordinate rotation, and publishes the results.

## Usage

### 1. Setup the CAN Interface

Before running the node, ensure your CAN interface is up and running. If you are using a physical CAN-to-USB adapter on canx (x is your can adapter) at 1M bitrate, run:

```bash
sudo ip link set <your can adapter> up type can bitrate 1000000
```

### 2. Configure Parameters

The node uses two main parameters to find the sensor on the bus. You can change these in a launch file or via the command line:

| Parameter | Type | Default | Description |
| ---- | ---- | ---- | ---- |
| `can_interface` | `string` | `can0` | The name of the socketCAN interface. |
| `can_id` | `int` | `0x127` | The specific CAN ID the sensor transmits on. |
| `sensor_link` | `string` | `base_link` | The TF frame ID assigned to the message header. |

### 3. Run the Node

>[!WARNING]
>Clone this package into `src` folder it will look like `<your_ws>/src/force_sensor`.

Clone the package:

```bash
cd <path_to_your_ws>/src
git clone https://github.com/nakerin7588/force_sensor.git
```

Build package:

```bash
colcon build --packages-select force_sensor
source install/setup.bash
```

Run the node with default settings:

```bash
ros2 run force_sensor force_sensor
```

To run with custom settings (e.g., for a specific leg on a quadruped):

```bash
ros2 run force_sensor force_sensor --ros-args \
  -p can_interface:="can1" \
  -p can_id:=295 \
  -p sensor_link:="leg_front_left" \
  -r __ns:=/left/leg_1
```

>[!NOTE]
>0x127 hex is 295 decimal

### 4. Verify Output

To see the processed force data in real-time, open a new terminal and echo the wrench topic:

```bash
ros2 topic echo /left/leg_1/wrench
```

>[!NOTE]
>As per the code remarks, it is recommended to push this node into a namespace corresponding to the foot/leg position (e.g., left/leg_1) to avoid topic collisions if using multiple sensors (Topic will be namespace/wrench).

```bash
ros2 run force_sensor force_sensor --ros-args -r __ns:=/left/leg_1
```

## Logic Overview

### Data Processing
#### 1. Bit Unpacking: The node extracts three 21-bit signed integers from the 8-byte CAN payload.

#### 2. Voltage Conversion: Raw values are mapped to a 5.0V scale.

#### 3. Coordinate Transformation: A rotation matrix is applied to the (Vx​,Vy​,Vz​) vector:

$$
R_z(135^\circ) = \begin{bmatrix} 
-0.707 & -0.707 & 0 \\ 
0.707 & -0.707 & 0 \\ 
0 & 0 & 1 
\end{bmatrix}
$$

#### 4. Publishing: Data is sent at the frequency of the CAN bus arrival using `geometry_msgs/msg/WrenchStamped`.

### Threading

The node uses `boost::asio` and a detached thread to handle CAN socket I/O without blocking the main ROS executor (spin), ensuring low-latency data acquisition.
