第一步启动小车gazebo仿真（实机启动可代替）
roslaunch robot_bringup xiaoqiang_bringup.launch

如果需要先建图
1.rosrun robot_bringup ct_Client.py
然后输入数字1，进行手动遥控建图
2.rosrun teleop_twist_keyboard teleop_twist_keyboard.py
进行遥控控制，i前进，u左转，o右转，k停止等等
等建图差不多就运行：roslaunch learning_navigation map_save.launch 进行保存map地图信息
保存的地图路径在learning_navigation下的map下


如果已经有了地图。在learning_navigation下的launch的map_go.launch中加载的map地图

在第一个终端  rosrun robot_bringup ct_Client.py
然后输入数字2，进行给点导航
根据提示输入第一次规划的初始位置 一般为 x=0 y=0 theta=0
目标位置 根据需求 分别为 x y theta
即可直接生成规划路径完成导航
在完成之后仅需要再次输入下一个目标点即可

在第二个终端  rosrun robot_bringup ct_Server.py
----------------------------------------------------------------------------
sudo apt install ros-noetic-navigation
sudo apt install ros-noetic-serial
sudo apt install ros-noetic-gmapping
sudo apt install libpcap-dev
sudo apt-get install ros-noetic-octomap-ros
sudo apt-get install ros-noetic-tf2-sensor-msgs
sudo apt-get install ros-noetic-gtsam

***小车接入 /dev/ttyUSB0      
sudo chmod 777 /dev/ttyUSB*

