import rospy
import numpy as np
import cv2 # type: ignore
from geometry_msgs.msg import Twist,TwistStamped
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import PoseStamped
import math
from robot_bringup.srv import C_pose,C_poseResponse,C_poseRequest
import roslaunch
import time
import multiprocessing
import subprocess
RED = '\033[91m'
PINK = '\033[95m'
BLUE = '\033[94m'
ENDC = '\033[0m'
YELLOW  = '\033[33m'
YELLOW_BOLD   = '\033[33;1m'
GREEN_BOLD = '\033[92;1m'
GREEN = '\033[92m'

flag = 1
flag1 = 1
last_tx,last_ty,last_th = 0,0,0
def launch_gmapping():
    # 定义你要启动的 launch 文件路径
    launch_file = "/home/roszkx20/robot_all/ct_ws/src/learning_navigation/launch/gmapping.launch"  # 替换为你自己的 .launch 文件路径
    # 获取 UUID
    uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)  # 获取唯一的 UUID
    # 使用 roslaunch API 启动 launch 文件
    launch = roslaunch.parent.ROSLaunchParent(uuid, [launch_file])
    # 启动 launch 文件
    launch.start()
    try:
        # 保持脚本运行，直到手动终止
        launch.spin()
    except KeyboardInterrupt:
        # 停止 launch 文件
        launch.shutdown()

def launch_move_base():
    # 定义你要启动的 launch 文件路径
    launch_file = "/home/roszkx20/robot_all/ct_ws/src/learning_navigation/launch/map_go.launch"  # 替换为你自己的 .launch 文件路径
    # 获取 UUID
    uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)  # 获取唯一的 UUID
    # 使用 roslaunch API 启动 launch 文件
    launch = roslaunch.parent.ROSLaunchParent(uuid, [launch_file])
    # 启动 launch 文件
    launch.start()
    try:
        # 保持脚本运行，直到手动终止
        launch.spin()
    except KeyboardInterrupt:
        # 停止 launch 文件
        launch.shutdown()

def send_param(first_a,first_b,first_c,target_a,target_b,target_c):
    car_first_pose = [first_a,first_b,first_c]
    car_target_pose = [target_a,target_b,target_c]
    print(GREEN+"初始坐标和角度:{}".format(car_first_pose)+ENDC)
    print(GREEN+"目标坐标和角度:{}".format(car_target_pose)+ENDC)
    req = C_poseRequest()
    req.first_x,req.first_y,req.first_theta =car_first_pose[0],car_first_pose[1],car_first_pose[2]
    req.pose_x,req.pose_y,req.theta = car_target_pose[0],car_target_pose[1],car_target_pose[2]
    result = client.call(req)

def get_param():
    global flag1,last_tx,last_ty,last_th
    if flag1 == 1:
        print(BLUE+"输入初始坐标点"+ENDC)
        first_x = float(input("请输入初始的 x 坐标: "))
        first_y = float(input("请输入初始的 y 坐标: "))
        first_theta = float(input("请输入初始的方向角 theta (弧度制): "))
        first_pose =[first_x,first_y,first_theta]
        print(BLUE+"输入目标坐标点"+ENDC)
        target_x = float(input("请输入目标的 x 坐标: "))
        target_y = float(input("请输入目标的 y 坐标: "))
        target_theta = float(input("请输入目标的方向角 theta (弧度制): "))
        target_pose =[target_x,target_y,target_theta]
        flag1 = flag1 + 1
        last_tx = target_x
        last_ty = target_y
        last_th = target_theta
        return first_pose,target_pose
    else:
        first_x = last_tx
        first_y = last_ty
        first_theta = last_th
        first_pose =[first_x,first_y,first_theta]
        print(BLUE+"输入目标坐标点"+ENDC)
        target_x = float(input("请输入目标的 x 坐标: "))
        target_y = float(input("请输入目标的 y 坐标: "))
        target_theta = float(input("请输入目标的方向角 theta (弧度制): "))
        target_pose =[target_x,target_y,target_theta]
        return first_pose,target_pose

def choose_way():
    global flag
    print(BLUE+"手动遥控建图输入:1,导航功能输入:2"+ENDC)
    choose_number = float(input("请输入数字: "))
    if choose_number == 1:#手动遥控建图
        launch_gmapping()
    elif choose_number == 2:#导航
        first_Pose,target_Pose =get_param()
        print(GREEN+"初始坐标和角度:{}".format(first_Pose)+ENDC)
        launch_process = multiprocessing.Process(target=launch_move_base)
        client_process = multiprocessing.Process(target=send_param, args=(first_Pose[0],first_Pose[1],first_Pose[2],target_Pose[0],target_Pose[1],target_Pose[2]))
        if flag == 1:
            # 启动进程
            launch_process.start()
            client_process.start()
            flag = flag + 1
            client_process.join()  # 等待client_process完成
        else:
            # 等待进程结束
            client_process.start()
            client_process.join()

if __name__ == '__main__':
    while True:
        rospy.init_node("Ct_client")
        client = rospy.ServiceProxy("control_Ct", C_pose)
        print(RED+"等待服务端开启"+ENDC)
        rospy.wait_for_service("control_Ct")
        print(GREEN+"服务端开启"+ENDC)
        choose_way()#选择方式
        if cv2.waitKey(1) == ord('c'):
            break