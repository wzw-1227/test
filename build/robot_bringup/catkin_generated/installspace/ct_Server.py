import rospy
from robot_bringup.srv import C_pose,C_poseResponse
from math import pi
import math
from geometry_msgs.msg import Twist,TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import PoseStamped,PointStamped
from tf.transformations import quaternion_from_euler
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Point, Quaternion
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import time
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA
RED = '\033[91m'
PINK = '\033[95m'
BLUE = '\033[94m'
ENDC = '\033[0m'
YELLOW  = '\033[33m'
YELLOW_BOLD   = '\033[33;1m'
GREEN_BOLD = '\033[92;1m'
GREEN = '\033[92m'

def create_target_marker(x, y, z, action=Marker.ADD):
    marker = Marker()
    marker.type = Marker.SPHERE  # 设置类型为球体
    marker.action = action  # 设置动作，ADD表示添加，DELETE表示删除
    marker.pose.position.x = x
    marker.pose.position.y = y
    marker.pose.position.z = z
    marker.scale.x = 0.5  # 设置球体的大小
    marker.scale.y = 0.5
    marker.scale.z = 0.5
    marker.color = ColorRGBA(1.0, 0.0, 0.0, 1.0)  # 设置颜色为红色
    marker.header.frame_id = "map"  # 设置参考坐标系为map
    marker.header.stamp = rospy.Time.now()
    marker.lifetime = rospy.Duration(0)  # 永久显示
    return marker

# 欧拉角转四元数的转换函数
def quaternion_from_euler(roll, pitch, yaw):
    from math import sin, cos
    q = Quaternion()
    q.x = sin(roll / 2) * cos(pitch / 2) * cos(yaw / 2) - cos(roll / 2) * sin(pitch / 2) * sin(yaw / 2)
    q.y = cos(roll / 2) * sin(pitch / 2) * cos(yaw / 2) + sin(roll / 2) * cos(pitch / 2) * sin(yaw / 2)
    q.z = cos(roll / 2) * cos(pitch / 2) * sin(yaw / 2) - sin(roll / 2) * sin(pitch / 2) * cos(yaw / 2)
    q.w = cos(roll / 2) * cos(pitch / 2) * cos(yaw / 2) + sin(roll / 2) * sin(pitch / 2) * sin(yaw / 2)
    return q

def set_initial_pose(a,b,c):

    # 创建一个 Publisher，发布到 /initialpose 主题
    pub_initialpose = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=10)
    print(GREEN+"发布initialpose"+ENDC)
    # 创建一个 PoseWithCovarianceStamped 消息对象
    initial_pose = PoseWithCovarianceStamped()
    # 设置机器人的初始位置和姿态
    initial_pose.header.frame_id = "map"  # 相对于地图坐标系
    initial_pose.header.stamp = rospy.Time.now()  # 当前时间戳
    # 设置初始位置（x, y, theta）
    initial_pose.pose.pose.position = Point(x=a, y=b, z=0.0)  # 1 1 0 
    initial_pose.pose.pose.orientation = quaternion_from_euler(0, 0, c)
    # 更新协方差矩阵，这里只是一个简单示例，你可以根据需要自定义
    initial_pose.pose.covariance = [
            0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.25, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.1, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.1, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05]  # 这里是一个假设的协方差矩阵，代表位置和朝向的不确定性
    pose_init = [initial_pose.pose.pose.position.x, initial_pose.pose.pose.position.y, initial_pose.pose.pose.orientation.z]
    # 发布初始位置信息
    print(PINK+"初始位置信息发布:{}".format(pose_init)+ENDC)
    pub_initialpose.publish(initial_pose)

def done_callback(state, result):
    if state == actionlib.GoalStatus.SUCCEEDED:
        rospy.loginfo("Goal reached!")
    else:
        rospy.loginfo("Failed to reach goal. State: %d", state)

def send_goal(target_x, target_y,target_theta):

    marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)
    # 创建 Action 客户端
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    print(BLUE+"等待 move_base 服务器"+ENDC)
    client.wait_for_server()
    print(BLUE+"连接 move_base 服务器"+ENDC)
    # 创建目标并设置目标位置和朝向
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"  # 目标坐标系为 "map"
    goal.target_pose.header.stamp = rospy.Time.now()  # 当前时间戳
    quaternion_yaw = tf.transformations.quaternion_from_euler(0, 0, target_theta)
    goal.target_pose.pose.position = Point(x=target_x,y=target_y, z=0.0)  # 目标位置
    goal.target_pose.pose.orientation = Quaternion(*quaternion_yaw)  # 目标朝向
    # 发送目标并指定回调函数
    print(GREEN+"发送目标点"+ENDC)
    marker = create_target_marker(target_x, target_y, 0.5)
    marker_pub.publish(marker)  # 发布目标点
    client.send_goal(goal, done_cb=done_callback)
    # 等待目标完成
    client.wait_for_result()
    marker = create_target_marker(target_x, target_y, 0.5, action=Marker.DELETE)  # 设置为删除动作
    marker_pub.publish(marker)  # 发布删除消息

def C_pose_callback(req):
    print(GREEN+"接收到客户端请求"+ENDC)
    first_pose = [req.first_x,req.first_y,req.first_theta]
    target_pose = [req.pose_x,req.pose_y,req.theta]
    print(PINK+"收到初始坐标与角度:{}".format(first_pose)+ENDC)
    print(PINK+"收到目标坐标与角度:{}".format(target_pose)+ENDC)
    time.sleep(3)#给初始化缓冲时间
    set_initial_pose(first_pose[0],first_pose[1],first_pose[2])#设定初始位置
    send_goal(target_pose[0], target_pose[1],target_pose[2])
    response = C_poseResponse()
    response.success = True
    return response

if __name__ == "__main__":
    rospy.init_node('Ct_server')
    server = rospy.Service("control_Ct",C_pose,C_pose_callback )
    print(RED+"等待客户端请求"+ENDC)
    rospy.spin()