# Rosmaster

## About

## End-to-End Stack

## Tutorial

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

The second one will first source the zenoh environment and then start up the controller Node. 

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

If you have done all the steps above, you are now ready to run your first scenario with the Rosmaster. First make sure the Zenoh Router and Bridge are running. Then open 3 new terminals and connect to the Rosmaster (you need to be connected to the same Network in order to do that) by entering the following command:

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


## Useful Links:
- Rosmaster Official Documentation: [https://www.yahboom.net/study/ROSMASTER-A1 🔗]
- 