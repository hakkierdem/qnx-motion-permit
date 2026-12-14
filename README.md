# QNX Motion Permit

QNX Motion Permit tests how a simulated UR5e arm responds when communication with its motion supervisor stops. A C++ process on QNX 8.0 in QEMU renews a motion permit over UDP every 200 ms. A ROS 2 Jazzy node on Ubuntu starts a test trajectory in Gazebo after receiving a permit. If renewals stop for 600 ms while the trajectory is active, the node requests cancellation.

## Results

In Gazebo, the elbow reached the stop threshold **608 ms after the last QNX packet** with automatic cancellation enabled. At that point in the trial with cancellation disabled, the elbow was still moving at **0.1001 rad/s**. The controller eventually completed that trajectory normally.

| Measurement | Automatic cancellation enabled | Automatic cancellation disabled |
| --- | ---: | ---: |
| Goal acceptance to last QNX packet | 4,899 ms | 4,599 ms |
| Elbow speed in the sample nearest the last packet | 0.1008 rad/s | 0.1003 rad/s |
| Last packet to permit expiry | 600 ms | 700 ms |
| Last packet to cancel request | 600 ms | No request |
| Controller result and time after the last packet | `CANCELED` at 602 ms | `SUCCEEDED` at 6,052 ms |
| **Last packet to measured stop** | **608 ms** | **6,085 ms** |

Each column reports one trial with a manual interruption of the QNX sender. These Gazebo trials were recorded before the UDP sender and receiver were updated. For elapsed times after the interruption, time zero is when the ROS 2 bridge processed the last UDP packet before permit expiry. The bridge timestamps events and incoming `/joint_states` samples using the same monotonic clock on Ubuntu. The measured stop is the first sample in a period of at least 200 ms during which every recorded `elbow_joint` speed stayed below 0.01 rad/s in magnitude. Times are rounded to the nearest millisecond.

## Build and run

The experiment uses an x86-64 QEMU guest running QNX 8.0, the QNX SDP 8.0 C++ cross-compiler, and an Ubuntu host with ROS 2 Jazzy, `colcon`, `rosdep`, and the [Universal Robots Gazebo simulation](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation/tree/jazzy). The guest uses QEMU user-mode networking. The sender targets the host at `10.0.2.2:5000/udp`.

### Build the QNX sender

From the repository root on the host, adjust the SDP setup path if you installed it elsewhere.

```bash
source ~/qnx800/qnxsdp-env.sh
q++ -Vgcc_ntox86_64 -std=gnu++17 qnx/permit_sender.cpp -o permit_sender -lsocket
```

Copy `permit_sender` into the QNX guest. If guest SSH is enabled and QEMU forwards host TCP port 2222 to guest port 22, run the following on the host, replacing `qnxuser` with your guest username.

```bash
scp -O -P 2222 permit_sender qnxuser@127.0.0.1:/tmp/
```

### Build the bridge and launch Gazebo

Run these commands from the repository root on Ubuntu.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-ur-simulation-gz
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select motion_permit_bridge
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e
```

### Record both trials

In a second Ubuntu terminal at the repository root, source the environments and start the bridge with automatic cancellation enabled.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run motion_permit_bridge motion_permit_node --ros-args -p auto_cancel:=true -p measurement_csv:=with_cancel.csv
```

In the QNX guest terminal, go to the directory containing the executable and start the sender. The example above copies it to `/tmp`.

```sh
cd /tmp
chmod +x permit_sender
./permit_sender
```

After `Goal accepted` appears in the bridge log, let the elbow move for several seconds, then press `Ctrl+C` in the QNX sender terminal. Keep Gazebo and the bridge running. The bridge saves the CSV 10 seconds after permit expiry. Wait for `Saved ... measurements` before ending the trial.

Return the arm to the same starting pose and restart the bridge for the second trial. Run the sender again and interrupt it at a similar point in the motion.

```bash
ros2 run motion_permit_bridge motion_permit_node --ros-args -p auto_cancel:=false -p measurement_csv:=without_cancel.csv
```

Use `since_last_packet_ms` to align the two recordings at `last_qnx_packet`. Check the elbow speed near zero time in both files to confirm that both interruptions occurred while the joint was moving.

## License

The project source is available under the [MIT License](LICENSE). The QNX SDK, ROS 2, and Universal Robots simulator are installed separately and are subject to their respective license terms.
