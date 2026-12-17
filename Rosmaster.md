# Rosmaster

![Rosmaster A1](https://openelab.de/cdn/shop/files/ROSMASTER-A1-RobotCar_e1c78973-feab-4049-b5ac-1170c005d5c2.jpg?v=1786513822)

## About

As part of its research on automated, connected vehicles, the DLR Institute of Transportation Systems operates several different vehicles as test platforms. 
These are used to develop and test the automation software ADORe. The platforms are based on street-legal vehicles and have been heavily modified for automated driving research. 
Configuring the additionally installed systems—including those for localization, environment perception, and control—is complex and essential to ensure proper functionality. 
As a result, using ADORe involves high costs and, due to the proprietary hardware, is not accessible for research outside the DLR, such as at universities. 
Furthermore, correspondingly large areas are required for experiments with the vehicles.

To solve these issues and make ADORe more accessible to establish the foundation for improved usability of ADORe for internal research, 
while also enabling external parties to integrate ADORe into their own research an additional platform with smaller dimensions and a completely new interface to ADORe has been implemented. 
The platform is capable of realistically representing the other test vehicles with comparable driving characteristics, under certain conditions. This project was done as part of a bachelor thesis.

## End-to-End Stack

A full End-to-End Stack is provided in this branch, with a configured Zenoh Router and Bridge. A Translator Node is processing the data of the Rosmaster Platform and converts them to the ADORe standard, as well as translating ADORe commands for the Rosmaster to receive.

## Tutorial

The following Chapter gives a detailed tutorial on different Tasks on processes that are neccessary to set up the Rosmaster and connect it with ADORe and the Zenoh Network. For further instructions and tutorials, check out the [Documentation][Rosmaster Official Documentation] by the manufacturer.

### Steps after assembly

If you never used the Rosmaster before and you just finished assembling it, you should first configure the WiFi, to properly work with the Rosmaster from now on. First turn on the Rosmaster and wait until the display in the front becomes active. Now you should see a Rosmaster-A1 Network in your WiFi settings. The correct password is printed in the user manual. Once you are connected establish an SSH Connection with this command

```
ssh -Y jetson@yahboom.local
```

Now go to the `/etc/NetworkManager/system-connections/` directory and add a `.nmconnection` file for the network you want to connect the Rosmaster to connect to in the future

```    
[connection]
id=
uuid=
type=wifi
interface-name=wlP1p1s0

[wifi]
mode=
ssid=

[wifi-security]
auth-alg=open
key-mgmt=wpa-psk
psk=

[ipv4]
method=auto

[ipv6]
addr-gen-mode=stable-privacy
method=auto

[proxy]
```

Because NetworkManager ignores keyfiles that are group-readable, we need to move the permissions

```
sudo chown root:root /etc/NetworkManager/system-connections/my-wifi.nmconnection
sudo chmod 600 /etc/NetworkManager/system-connections/my-wifi.nmconnection
```

Next, reload the profiles.

```
sudo nmcli connection reload
```

Once this is done, you should see your network in the list.

```
nmcli connection show
```

To test the connection close your SSH Connection and turn the Rosmaster off and back on. Now the Rosmaster will connect to your defined network and you can connect with SSH again.

Before proceeding you can also check if the system time is set correctly. If not change it to your region.

### Setting up Zenoh

To enable ADORe to communicate with the Rosmaster and publish/subscribe to the Rosmaster ROS2 Topics you need to change the standard RMW config. For that we are going to create a new directory for all our neccessary files

```
mkdir -p zenoh
```

In this directory create a `zenoh.env` and paste this code:

```
SCRIPT_DIRECTORY="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

pkill -9 -f "ros2cli.daemon.daemonize import" || true

source /opt/ros/humble/setup.bash
source /home/jetson/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
source /home/jetson/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash

export ZENOH_SESSION_CONFIG_URI="${SCRIPT_DIRECTORY}/config.json5"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

The next file will be `config.json5`. Complete the code with the address of your zenoh router in ADORe

```
{
    mode: "client",
    connect: {
        endpoints: [
            "tcp/zenoh_router_adress",
        ],
    },
}
```

After this we will create a few more files to test the Connection between ADORe and the Rosmaster. The first will publish Messages on the Topic `zenoh_chatter` for ADORe to receive. 

```
source zenoh.env
ros2 topic pub /zenoh_chatter std_msgs/msg/String "data: 'Hello, World'"
```

In the ADORe CLI now try to print the Messages with this command:

```
ros2 topic echo /zenoh_chatter
```

The second test file will first source the zenoh environment and then start up the controller Node. 

```
source zenoh.env
ros2 run yahboomcar_bringup Ackman_driver_A1
```

Once this is running you can go back into your ADORe CLI and execute the following command. This will make the Rosmaster start to drive forward.

```
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once
```

To stop the Rosmaster use this command:

```
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once
```

### Running a scenario

If you have done all the steps above, you are now ready to run your first scenario with the Rosmaster. First make sure the Zenoh Router and Bridge are running. 
Then open 3 new terminals and connect to the Rosmaster (you need to be connected to the same Network in order to do that) by entering the following command:

```
ssh -Y jetson@yahboom.local
```

In each terminal navigate to your directory where zenoh, the previously created scripts and configs are located. There you need to source your zenoh environment

```
source zenoh.env
```

Once this is done you can then start up these 3 ROS Nodes, one in each terminal, in the specified order.

```
ros2 launch yahboomcar_nav laser_bringup_launch.py
```

```
ros2 launch yahboomcar_nav display_nav_launch.py
```

```
ros2 launch yahboomcar_nav navigation_teb_launch.py
```

If everything is starting up correctly, the last terminal will promt you to set an initial pose. 
To do that, go to the now open Rviz Window and press the Button and select the place on the map the Rosmaster roughly located. 
You should quickly see the features of the LiDAR scan become visible.
Use them to correct the initial pose of neccessary.
Once the initial pose is set, you can go back to the ADORe CLI and launch a scenario by executing this command.

```
ros2 launch scenario.py
```

The Translator Node will start together with the scneario. SHortly after the launch the Rosmaster will begin to drive the scenario.

## Useful Links:
- [Rosmaster Official Documentation]: [https://www.yahboom.net/study/ROSMASTER-A1]
- 