# raph_bringup

`raph_bringup` starts the core ROS 2 nodes on a physical Raph Rover: the
controller bridge, OAK camera, RPLIDAR and scan filter, robot state publisher,
and web interfaces.

## RaphOS startup

On RaphOS, the `ros-nodes.service` systemd user unit starts
`/etc/ros/robot.launch.xml` at boot. That file includes
[raph_bringup.launch.xml](launch/raph_bringup.launch.xml) and is where you can
configure which additional nodes start at boot. See the
[RaphOS ROS startup documentation](https://docs.fictionlab.pl/raph-rover/documentation/user-manual/raphos#ros-startup)
for details.

To list the package launch options without starting a second instance, run:

```sh
source /etc/ros/setup.bash
ros2 launch raph_bringup raph_bringup.launch.xml --show-args
```

## Fast DDS Discovery Server

On RaphOS, export `ROS_DISCOVERY_SERVER` in `/etc/ros/setup.bash`, which
configures both `ros-nodes.service` and `uros-agent.service`. Run `ros-restart`
to apply the environment change to both services.

[The UI launch file](launch/ui.launch.xml) sets `ROS_SUPER_CLIENT=true` for
nodes that need discovery information beyond their own matching endpoints:

| Node | Why it needs Super Client discovery |
| --- | --- |
| `web_video_server` | Lists available image topics and checks for the requested topic before the stream subscription is established. |
| `rosbridge_server` | Looks up message types when WebSocket clients omit them and resolves service types before creating service clients. |
| `rosapi` | Answers graph queries about nodes, topics, and services it does not use directly. |

The other bringup processes can use ordinary discovery clients.
