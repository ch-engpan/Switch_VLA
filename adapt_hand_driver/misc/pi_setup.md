# This is the setup on the Pi

## General setup for ubuntu
sudo apt update
sudo apt upgrade

sudo adduser $USER dialout
- restart system (sudo reboot now)

sudo apt install git
sudo apt install python3-pip

sudo apt install openssh-server

- Add sshkey to github so you can push from the pi

- Install usbctl to control the usb power
sudo apt-get install libusb-1.0-0-dev
sudo apt install uhubctl

## Installing ROS
- follow ros2 install guide 

- install other packages:
sudo apt install ros-humble-xacro
sudo apt install ros-humble-joint-state-publisher
sudo apt install ros-humble-rosbridge-server

make ros_ws and src dirctories

- install colcon
sudo apt install python3-colcon-common-extensions

## Add relevant stuff to bashrc
- add to .bashrc: 
### ROS stuff
source /opt/ros/humble/setup.bash
source /home/adapt-rpi/ros_ws/install/setup.bash
source /home/adapt-rpi/microros_ws/install/setup.bash
export ROS_DOMAIN_ID=10

### (optional) showing git branch names
# git branch coloring
function parse_git_branch {
  git branch --no-color 2> /dev/null | sed -e '/^[^*]/d' -e 's/* \(.*\)/ \[\1\]/'
}
function proml {
   local            BLUE="\[\033[1;34m\]"
   local            RED="\[\033[1;31m\]"
   local            LIGHT_RED="\[\033[1;31m\]"
   local            GREEN="\[\033[1;32m\]"
   local            LIGHT_GREEN="\[\033[1;32m\]"
   local            WHITE="\[\033[1;37m\]"
   local            LIGHT_GRAY="\[\033[0;37m\]"
   local            DEFAULT="\[\033[0m\]"
     #PS1="$BOLD$LIGHT_GREEN\u@\h $BLUE\w$RED\$(parse_git_branch) $BLUE\$$DEFAULT "
     PS1="${debian_chroot:+($debian_chroot)}\[\033[01;32m\]\u@$(hostname -f)\[\033[00m\]:\[\033[01;34m\]\w$RED\$(parse_git_branch) $BLUE\$$DEFAULT "
}
proml


## Clone repo
- clone the adapt_hand_driver ros2 package under ros_ws/src/
git clone git@gitlab.epfl.ch:create-lab/bio-inspired-robot-hand/adapt-hand/ros_ws/adapt_hand_driver.git

- you should be on branch 'hand_v2.1'

## Dynamixel setup
- clone the dynamixel sdk repo to the home directory
git clone https://github.com/ROBOTIS-GIT/DynamixelSDK.git
cd DynamixelSDk

- go to the python directory
cd python

- install the dynamixel-sdk library
python3 setup.py install

- test if the dynamixel connection works by running
adapt_hand_driver/dynamixel/dynamixel_torque_on.py

## Setting the robot id
- Set a robot ID for this raspberry pi
- First cd into the adapt_hand_driver/robot_config directory
nano robot_id.txt
- Write a free ID here

- Copy the default robot_config files for the chosen id
cp -r 0 [your chosen id]

## Building ros workspace
- build and source the ros workspace 
- cd to the ros_ws, then run:
colcon build --symlink-install
source install/setup.bash

## Microros agent ---- DEPRECATED!!
install rosdep
sudo apt install python3-rosdep2

- setup microros with the follwing commands (referenced from : https://micro.ros.org/docs/tutorials/core/teensy_with_arduino/)

mkdir microros_ws
cd microros_ws
git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/setup.bash

- test the agent with 
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0

## Microcontroller setup (optional, if you want multiple teensys for example)
- Make udev rules so we have consistent usb names for multiple microcontroller device
make a file '99-teensy.rules' in /etc/udev/rules.d/ and include
SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{serial}=="xxxxxxx", SYMLINK+="teensy0"

- replace the xxxxxx with the serial number which you can find after executing
udevadm info -a -n /dev/ttyACM0 | grep '{serial}\|{idVendor}\|{idProduct}'

- Then relode the udevadm by running the two commands
sudo udevadm control --reload-rules
sudo udevadm trigger

- Do the same for other devices with other rules -- such as: 99-u2d2.rules (if needed)

- Remove this package to be able to detect a ch341 driver (Originally for Selina's FSR sensors)
sudo apt remove brltty

## Network settings
- change the netplan configuration so the ethernet port (eth0) has a static and dynamic ip address

cd /etc/netplan/
sudo nano 01-network-manager-all.yaml

- Copy this into this file

network:
  version: 2
  renderer: NetworkManager
  ethernets:
    eth0:
      dhcp4: true
      addresses:
        - 192.168.1.100/24
      # gateway4: 192.168.1.1
      nameservers:
        addresses:
          - 8.8.8.8
          - 1.1.1.1

- apply these rules
sudo netplan apply

## Zerotier
- When copying the sd card completely you need to undo the zerotier id. To do this run the following commands
sudo systemctl stop zerotier-one
sudo rm -rf /var/lib/zerotier-one/identity.*
sudo systemctl start zerotier-one

- This should make the new pi appear as a new device on your ZT terminal screen
