#!/usr/bin/env python3
import rospy
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
import threading
import tf_conversions
import sensor_msgs.point_cloud2 as pc2
from visualization_msgs.msg import Marker
import tf2_ros
import std_msgs.msg
import sys
import time
import math
import copy

# ==============================================
# 配置参数
# ==============================================
FITNESS_THRESHOLD = 0.85
MAX_ITERATION = 300
VOXEL_SIZE = 0.08
MAX_CORRESPONDENCE_DISTANCE = 0.2
MAX_POINT_DISTANCE = 20.0

# 旋转扫描参数
ROTATION_SPEED = 0.25  # rad/s
TARGET_ANGLE = 360.0
MIN_SCAN_FRAMES = 40
SCAN_TIMEOUT = 40.0  # 最大扫描时间（秒）

# 坐标系
MAP_FRAME = "map"
ODOM_FRAME = "odom_combined"
CAMERA_FRAME = "d435_link"
BASE_FRAME = "base_footprint"

# 话题
POINT_CLOUD_TOPIC = "/d435/depth/color/points_downsampled"
MAP_CLOUD_TOPIC = "/octomap_point_cloud_centers"
RELOC_TOPIC = "/initialpose"
CMD_VEL_TOPIC = "/cmd_vel"

# ==============================================
# 全局缓存
# ==============================================
class DataCache:
    def __init__(self):
        self.map_pcd = None
        self.map_received = False
        self.lock = threading.Lock()
        self.tf_buffer = None
        self.reloc_success = False
        self.T_map_odom = None
        self.T_camera_base = None
        self.T_base_camera = None
        
        # 旋转扫描相关
        self.scanning = False
        self.point_cloud_buffer = []
        self.scan_start_time = None
        self.cmd_vel_pub = None

g = DataCache()

# ==============================================
# TF工具函数
# ==============================================
def get_transform(source_frame, target_frame, timeout=1.0):
    try:
        transform = g.tf_buffer.lookup_transform(target_frame, source_frame, rospy.Time(0), rospy.Duration(timeout))
        
        T = np.eye(4)
        T[0, 3] = transform.transform.translation.x
        T[1, 3] = transform.transform.translation.y
        T[2, 3] = transform.transform.translation.z
        
        q = transform.transform.rotation
        rotation = tf_conversions.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        T[:3, :3] = rotation[:3, :3]
        
        return T, True
    except Exception as e:
        return np.eye(4), False

def get_odom_to_base_transform():
    try:
        transform = g.tf_buffer.lookup_transform(BASE_FRAME, ODOM_FRAME, rospy.Time(0), rospy.Duration(0.1))
        
        T = np.eye(4)
        T[0, 3] = transform.transform.translation.x
        T[1, 3] = transform.transform.translation.y
        T[2, 3] = transform.transform.translation.z
        
        q = transform.transform.rotation
        rotation = tf_conversions.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        T[:3, :3] = rotation[:3, :3]
        
        return T, True
    except Exception as e:
        return np.eye(4), False

def get_current_yaw():
    """获取当前偏航角（度），范围0-360"""
    try:
        T_odom_base, success = get_odom_to_base_transform()
        if success:
            yaw = np.arctan2(T_odom_base[1, 0], T_odom_base[0, 0])
            yaw_deg = math.degrees(yaw)
            if yaw_deg < 0:
                yaw_deg += 360.0
            return yaw_deg, True
        return 0.0, False
    except:
        return 0.0, False

def get_camera_to_base_transform():
    try:
        transform = g.tf_buffer.lookup_transform(BASE_FRAME, CAMERA_FRAME, rospy.Time(0), rospy.Duration(1.0))
        
        T = np.eye(4)
        T[0, 3] = transform.transform.translation.x
        T[1, 3] = transform.transform.translation.y
        T[2, 3] = transform.transform.translation.z
        
        q = transform.transform.rotation
        rotation = tf_conversions.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        T[:3, :3] = rotation[:3, :3]
        
        return T, True
    except Exception as e:
        return np.eye(4), False

def publish_transform(T, parent_frame, child_frame):
    t = TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame
    
    t.transform.translation.x = T[0, 3]
    t.transform.translation.y = T[1, 3]
    t.transform.translation.z = T[2, 3]
    
    q = tf_conversions.transformations.quaternion_from_matrix(T)
    t.transform.rotation.x = q[0]
    t.transform.rotation.y = q[1]
    t.transform.rotation.z = q[2]
    t.transform.rotation.w = q[3]
    
    br = tf2_ros.TransformBroadcaster()
    br.sendTransform(t)

def extract_2d_transform(T):
    T_2d = np.eye(4)
    T_2d[0, 3] = T[0, 3]
    T_2d[1, 3] = T[1, 3]
    
    yaw = np.arctan2(T[1, 0], T[0, 0])
    cos_yaw = np.cos(yaw)
    sin_yaw = np.sin(yaw)
    T_2d[0, 0] = cos_yaw
    T_2d[0, 1] = -sin_yaw
    T_2d[1, 0] = sin_yaw
    T_2d[1, 1] = cos_yaw
    
    return T_2d

# ==============================================
# 点云处理函数
# ==============================================
def preprocess_pointcloud(pcd):
    if pcd is None or len(pcd.points) == 0:
        return pcd
    
    points = np.asarray(pcd.points)
    
    # 去除远距离点
    distances = np.linalg.norm(points[:, :2], axis=1)
    mask = distances < MAX_POINT_DISTANCE
    points = points[mask]
    
    if len(points) < 30:
        return pcd
    
    # 保留有效高度
    mask_height = (points[:, 2] > 0.2) & (points[:, 2] < 2.0)
    points = points[mask_height]
    
    if len(points) < 30:
        return pcd
    
    pcd_filtered = o3d.geometry.PointCloud()
    pcd_filtered.points = o3d.utility.Vector3dVector(points)
    pcd_filtered = pcd_filtered.voxel_down_sample(VOXEL_SIZE)
    
    return pcd_filtered

def transform_pointcloud(pcd, T):
    if pcd is None or len(pcd.points) == 0:
        return None
    
    points = np.asarray(pcd.points)
    points_h = np.hstack([points, np.ones((points.shape[0], 1))])
    points_transformed = (T @ points_h.T).T[:, :3]
    
    pcd_transformed = o3d.geometry.PointCloud()
    pcd_transformed.points = o3d.utility.Vector3dVector(points_transformed)
    
    return pcd_transformed

def merge_pointclouds_3d(point_cloud_buffer):
    """拼接点云到odom坐标系"""
    if not point_cloud_buffer:
        return None
    
    all_points = []
    
    for pcd_camera, T_odom_camera in point_cloud_buffer:
        pcd_odom = transform_pointcloud(pcd_camera, T_odom_camera)
        if pcd_odom is not None and len(pcd_odom.points) > 0:
            points = np.asarray(pcd_odom.points)
            all_points.append(points)
    
    if not all_points:
        return None
    
    merged_points = np.vstack(all_points)
    rospy.loginfo(f"拼接总点数: {len(merged_points)}")
    
    merged_pcd = o3d.geometry.PointCloud()
    merged_pcd.points = o3d.utility.Vector3dVector(merged_points)
    merged_pcd = merged_pcd.voxel_down_sample(VOXEL_SIZE)
    
    rospy.loginfo(f"滤波后点数: {len(merged_pcd.points)}")
    
    return merged_pcd

# ==============================================
# 旋转扫描控制（修复版 - 基于时间）
# ==============================================
def start_rotation_scan():
    """开始旋转扫描"""
    rospy.loginfo("🔄 开始360度旋转扫描...")
    
    g.scanning = True
    g.point_cloud_buffer = []
    g.scan_start_time = time.time()
    
    # 发布旋转命令
    twist = Twist()
    twist.angular.z = ROTATION_SPEED
    g.cmd_vel_pub.publish(twist)
    
    rospy.loginfo(f"旋转速度: {ROTATION_SPEED:.2f} rad/s, 预计时间: {TARGET_ANGLE / (ROTATION_SPEED * 57.3):.1f}秒")
    return True

def check_rotation_complete():
    """检查旋转是否完成（基于时间）"""
    if g.scan_start_time is None:
        return False
    
    # 计算预计旋转时间
    # 360度 = 2π rad，时间 = 2π / 角速度
    expected_time = (2 * math.pi) / ROTATION_SPEED
    
    elapsed_time = time.time() - g.scan_start_time
    
    # 增加10%的余量
    completed = elapsed_time >= expected_time * 1.1
    
    return completed

def stop_rotation_scan():
    """停止旋转扫描"""
    rospy.loginfo("🛑 停止旋转扫描")
    
    twist = Twist()
    twist.angular.z = 0.0
    g.cmd_vel_pub.publish(twist)
    
    g.scanning = False
    rospy.sleep(0.5)

# ==============================================
# 回调函数
# ==============================================
def pointcloud_callback(msg):
    """点云回调 - 采集点云"""
    if g.reloc_success:
        return
    
    try:
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        
        if len(points) < 50:
            return
        
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd = preprocess_pointcloud(pcd)
        
        if len(pcd.points) < 30:
            return
        
        # 如果在扫描模式，收集点云
        if g.scanning:
            # 获取 odom -> camera 变换
            T_odom_base, success1 = get_odom_to_base_transform()
            T_base_camera, success2 = get_transform(CAMERA_FRAME, BASE_FRAME)
            
            if success1 and success2:
                # T_odom_camera = T_odom_base @ T_base_camera
                # 正确
                T_odom_camera = np.linalg.inv(T_odom_base) @ T_base_camera
                g.point_cloud_buffer.append((pcd, T_odom_camera))
                
                if len(g.point_cloud_buffer) % 20 == 0:
                    rospy.loginfo(f"已采集 {len(g.point_cloud_buffer)} 帧")
        else:
            # 非扫描模式，保存当前点云
            with g.lock:
                g.current_pcd = pcd
                g.current_received = True
                
    except Exception as e:
        rospy.logwarn(f"点云回调错误: {e}")

def map_cloud_callback(msg):
    if g.reloc_success:
        return
        
    try:
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        
        if len(points) < 100:
            return
        
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd = pcd.voxel_down_sample(VOXEL_SIZE)
        
        with g.lock:
            g.map_pcd = pcd
            g.map_received = True
            rospy.loginfo(f"✅ 地图点云: {len(pcd.points)} 点")
    except Exception as e:
        rospy.logwarn(f"地图点云回调错误: {e}")

# ==============================================
# FPFH 粗匹配
# ==============================================
def preprocess_point_cloud(pcd, voxel_size):
    """降采样、计算法线并提取 FPFH 特征"""
    rospy.loginfo("正在提取点云 FPFH 特征...")
    # 1. 降采样
    pcd_down = pcd.voxel_down_sample(voxel_size)
    
    # 2. 估计法线 (FPFH 极其依赖法线)
    radius_normal = voxel_size * 3.0
    pcd_down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=radius_normal, max_nn=30))
    
    # 3. 计算 FPFH 特征 (生成 33 维特征直方图)
    radius_feature = voxel_size * 10.0
    pcd_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
        pcd_down,
        o3d.geometry.KDTreeSearchParamHybrid(radius=radius_feature, max_nn=100))
        
    return pcd_down, pcd_fpfh

def execute_global_registration(source_down, target_down, source_fpfh, target_fpfh, voxel_size):
    """基于 FPFH 特征的 RANSAC 全局粗配准"""
    distance_threshold = voxel_size * 3
    rospy.loginfo("开始 RANSAC 全局特征匹配...")
    
    result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        source_down, target_down, source_fpfh, target_fpfh,
        True,
        distance_threshold,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
        3, [
            # 校验边缘长度，确保几何结构相似
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
            # 校验距离
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(distance_threshold)
        ], o3d.pipelines.registration.RANSACConvergenceCriteria(400000, 0.999))
        
    return result.transformation, result.fitness





# ==============================================
# ICP匹配函数
# ==============================================
def icp_match_3d(source_pcd, target_pcd, initial_guess=np.eye(4)):
    source_transformed = transform_pointcloud(source_pcd, initial_guess)
    
    if source_transformed is None or len(source_transformed.points) == 0:
        return np.eye(4), 0.0, 1.0
    
    criteria = o3d.pipelines.registration.ICPConvergenceCriteria()
    criteria.max_iteration = MAX_ITERATION
    
    reg = o3d.pipelines.registration.registration_icp(
        source_transformed, target_pcd, MAX_CORRESPONDENCE_DISTANCE, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        criteria
    )
    
    T_corrected = reg.transformation @ initial_guess
    
    return T_corrected, reg.fitness, reg.inlier_rmse



def fpfh_icp_pipeline(merged_pcd, map_pcd):
    """FPFH 粗配准 + ICP 精配准的完整流水线"""
    
    # 这里的体素大小非常关键，过小会导致计算量爆炸，过大会丢失特征
    # 建议全局变量 VOXEL_SIZE 设置为 0.1 到 0.2 之间
    global_voxel_size = VOXEL_SIZE 
    
    # ================= 阶段一：FPFH + RANSAC 全局粗配准 =================
    # 提取当前扫描点云特征
    source_down, source_fpfh = preprocess_point_cloud(merged_pcd, global_voxel_size)
    # 提取全局地图点云特征
    target_down, target_fpfh = preprocess_point_cloud(map_pcd, global_voxel_size)
    
    # RANSAC 特征匹配，获得初始猜测矩阵
    initial_guess, global_fitness = execute_global_registration(
        source_down, target_down, source_fpfh, target_fpfh, global_voxel_size)
        
    rospy.loginfo(f"粗配准完成! 初始 Fitness: {global_fitness:.3f}")
    
    # ================= 阶段二：局部 ICP 精配准 =================
    rospy.loginfo("开始局部 ICP 精配准...")
    # 直接将 RANSAC 算出的矩阵喂给 ICP，只做一次收敛！
    final_T, final_fitness, rmse = icp_match_3d(merged_pcd, map_pcd, initial_guess)
    
    rospy.loginfo(f"精配准完成! 最终 Fitness={final_fitness:.3f}, 位置=({final_T[0,3]:.1f}, {final_T[1,3]:.1f})")
    
    return final_T, final_fitness

# def try_multiple_guesses_3d(merged_pcd, map_pcd):

#     points = np.asarray(merged_pcd.points)
#     center = points.mean(axis=0)[:2]
#     extent = points[:, :2].max(axis=0) - points[:, :2].min(axis=0)
    
#     rospy.loginfo(f"点云中心: ({center[0]:.2f}, {center[1]:.2f})")
#     rospy.loginfo(f"点云范围: ({extent[0]:.2f}, {extent[1]:.2f})")
    
#     guesses = []
    
#     # 网格搜索
#     search_range = max(12.0, extent[0] * 2, extent[1] * 2)
#     search_range = min(search_range, 20.0)
#     step = 2.5
    
#     for x in np.arange(-search_range, search_range + 0.1, step):
#         for y in np.arange(-search_range, search_range + 0.1, step):
#             guess = np.eye(4)
#             guess[0, 3] = x
#             guess[1, 3] = y
#             guesses.append(guess)
    
#     # 旋转猜测
#     for yaw in [-np.pi/2, -np.pi/4, 0, np.pi/4, np.pi/2]:
#         guess = np.eye(4)
#         cos_yaw = np.cos(yaw)
#         sin_yaw = np.sin(yaw)
#         guess[0, 0] = cos_yaw
#         guess[0, 1] = -sin_yaw
#         guess[1, 0] = sin_yaw
#         guess[1, 1] = cos_yaw
#         guesses.append(guess)
    
#     rospy.loginfo(f"生成 {len(guesses)} 个猜测")
    
#     best_fitness = 0
#     best_T = None
    
#     for i, guess in enumerate(guesses):
#         if i % 50 == 0:
#             rospy.loginfo(f"ICP进度: {i}/{len(guesses)}")
        
#         T, fitness, rmse = icp_match_3d(merged_pcd, map_pcd, guess)
        
#         if fitness > best_fitness:
#             best_fitness = fitness
#             best_T = T
#             rospy.loginfo(f"新最佳: Fitness={fitness:.3f}, 位置=({T[0,3]:.1f}, {T[1,3]:.1f})")
        
#         # if best_fitness > FITNESS_THRESHOLD:
#         #     break
    
#     return best_T, best_fitness
 

 
# ==============================================
# 发布函数
# ==============================================
def publish_reloc_pose(pub, T_map_base):
    msg = PoseWithCovarianceStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = MAP_FRAME
    
    msg.pose.pose.position.x = T_map_base[0, 3]
    msg.pose.pose.position.y = T_map_base[1, 3]
    msg.pose.pose.position.z = 0.0
    
    yaw = np.arctan2(T_map_base[1, 0], T_map_base[0, 0])
    q = tf_conversions.transformations.quaternion_from_euler(0, 0, yaw)
    msg.pose.pose.orientation.x = q[0]
    msg.pose.pose.orientation.y = q[1]
    msg.pose.pose.orientation.z = q[2]
    msg.pose.pose.orientation.w = q[3]
    
    msg.pose.covariance = np.diag([0.01, 0.01, 0.01, 0.01, 0.01, 0.01]).flatten()
    pub.publish(msg)
    rospy.loginfo(f"✅ 发布位姿: x={msg.pose.pose.position.x:.2f}, y={msg.pose.pose.position.y:.2f}, yaw={yaw*180/np.pi:.1f}°")

def publish_visual_marker(T_map_base):
    marker_pub = rospy.Publisher("/reloc_result_marker", Marker, queue_size=1, latch=True)
    
    marker = Marker()
    marker.header.frame_id = MAP_FRAME
    marker.header.stamp = rospy.Time.now()
    marker.ns = "reloc"
    marker.id = 0
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    
    marker.pose.position.x = T_map_base[0, 3]
    marker.pose.position.y = T_map_base[1, 3]
    marker.pose.position.z = 0.0
    
    yaw = np.arctan2(T_map_base[1, 0], T_map_base[0, 0])
    q = tf_conversions.transformations.quaternion_from_euler(0, 0, yaw)
    marker.pose.orientation.x = q[0]
    marker.pose.orientation.y = q[1]
    marker.pose.orientation.z = q[2]
    marker.pose.orientation.w = q[3]
    
    marker.scale.x = 1.0
    marker.scale.y = 0.2
    marker.scale.z = 0.2
    marker.color.a = 1.0
    marker.color.g = 1.0
    
    marker_pub.publish(marker)

def publish_debug_pcd(merged_pcd, T_map_odom):
    """发布调试点云"""
    if merged_pcd is None:
        return
    
    transformed = transform_pointcloud(merged_pcd, T_map_odom)
    if transformed is not None and len(transformed.points) > 0:
        points = np.asarray(transformed.points)
        msg = pc2.create_cloud_xyz32(
            std_msgs.msg.Header(frame_id=MAP_FRAME, stamp=rospy.Time.now()),
            points
        )
        pub = rospy.Publisher("/debug_merged_pcd", PointCloud2, queue_size=1, latch=True)
        pub.publish(msg)
        rospy.loginfo("✅ 发布拼接点云到 /debug_merged_pcd")

def publish_map_odom_transform():
    rate = rospy.Rate(50)
    while not rospy.is_shutdown():
        if g.reloc_success and g.T_map_odom is not None:
            T_2d = extract_2d_transform(g.T_map_odom)
            publish_transform(T_2d, MAP_FRAME, ODOM_FRAME)
        rate.sleep()

# ==============================================
# 主函数
# ==============================================
if __name__ == "__main__":
    rospy.init_node("relocalization_node", anonymous=False)
    rospy.loginfo("🚀 启动三维点云拼接重定位节点")
    
    # 初始化
    g.tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(g.tf_buffer)
    g.cmd_vel_pub = rospy.Publisher(CMD_VEL_TOPIC, Twist, queue_size=1)
    
    pose_pub = rospy.Publisher(RELOC_TOPIC, PoseWithCovarianceStamped, queue_size=1)
    
    rospy.Subscriber(POINT_CLOUD_TOPIC, PointCloud2, pointcloud_callback, queue_size=1)
    rospy.Subscriber(MAP_CLOUD_TOPIC, PointCloud2, map_cloud_callback, queue_size=1)
    
    # 等待TF
    rospy.loginfo("等待TF树...")
    timeout = 10.0
    start_time = rospy.Time.now()
    
    while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < timeout:
        try:
            if g.tf_buffer.can_transform(BASE_FRAME, CAMERA_FRAME, rospy.Time(0)):
                rospy.loginfo("✅ TF树就绪")
                break
        except:
            pass
        rospy.sleep(0.5)
    
    # 获取相机到基座变换
    T_camera_base, success = get_camera_to_base_transform()
    if success:
        g.T_camera_base = T_camera_base
        g.T_base_camera = np.linalg.inv(T_camera_base)
        rospy.loginfo(f"✅ 相机到基座: x={T_camera_base[0,3]:.2f}, y={T_camera_base[1,3]:.2f}")
    else:
        rospy.logwarn("⚠️ 无法获取相机到基座变换，使用单位矩阵")
        g.T_camera_base = np.eye(4)
        g.T_base_camera = np.eye(4)
    
    # 等待地图数据
    rospy.loginfo("等待地图点云...")
    timeout = 20.0
    start_time = rospy.Time.now()
    
    while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < timeout:
        if g.map_received:
            rospy.loginfo("✅ 地图点云已接收")
            break
        rospy.sleep(0.5)
    
    if not g.map_received:
        rospy.logerr("❌ 未收到地图点云")
        sys.exit(1)
    
    # 开始旋转扫描
    rospy.sleep(1.0)
    if not start_rotation_scan():
        sys.exit(1)
    
    # 等待旋转完成
    expected_time = (2 * math.pi) / ROTATION_SPEED
    rospy.loginfo(f"等待旋转扫描完成 (预计 {expected_time:.1f} 秒)...")
    
    # 等待旋转完成或超时
    start_wait = time.time()
    last_frame_count = 0

    rot_twist = Twist()
    rot_twist.angular.z = ROTATION_SPEED
    
    while not rospy.is_shutdown() and (time.time() - start_wait) < SCAN_TIMEOUT:

        g.cmd_vel_pub.publish(rot_twist)

        if check_rotation_complete():
            rospy.loginfo(f"✅ 旋转时间完成，采集 {len(g.point_cloud_buffer)} 帧")
            break
        
        # 显示进度
        current_count = len(g.point_cloud_buffer)
        if current_count != last_frame_count:
            elapsed = time.time() - start_wait
            progress = min(100, elapsed / expected_time * 100)
            rospy.loginfo(f"旋转进度: {progress:.0f}%, 已采集: {current_count} 帧")
            last_frame_count = current_count
        
        rospy.sleep(0.5)
    
    # 停止旋转
    stop_rotation_scan()
    rospy.sleep(1.0)
    
    # 检查采集帧数
    rospy.loginfo(f"最终采集帧数: {len(g.point_cloud_buffer)}")
    
    if len(g.point_cloud_buffer) < MIN_SCAN_FRAMES:
        rospy.logerr(f"❌ 采集帧数不足: {len(g.point_cloud_buffer)} < {MIN_SCAN_FRAMES}")
        sys.exit(1)
    
    # 三维点云拼接
    rospy.loginfo("开始三维点云拼接...")
    merged_pcd = merge_pointclouds_3d(g.point_cloud_buffer)
    
    if merged_pcd is None or len(merged_pcd.points) < 300:
        rospy.logerr(f"❌ 拼接点云点数不足: {len(merged_pcd.points) if merged_pcd else 0}")
        sys.exit(1)
    
    rospy.loginfo(f"✅ 三维点云拼接完成: {len(merged_pcd.points)} 点")
    
    # 执行三维ICP匹配
    with g.lock:
        map_pcd = g.map_pcd
    
    rospy.loginfo("开始三维ICP匹配...")
    # T_map_odom, fitness = try_multiple_guesses_3d(merged_pcd, map_pcd)
    T_map_odom, fitness = fpfh_icp_pipeline(merged_pcd, map_pcd)
    
    # 发布调试点云
    publish_debug_pcd(merged_pcd, T_map_odom)
    
    rospy.loginfo(f"\n{'='*50}")
    rospy.loginfo(f"三维ICP匹配结果: Fitness={fitness:.3f}")
    
    # if fitness > FITNESS_THRESHOLD:
    #     rospy.loginfo("✅ 重定位成功！")
        
    #     # 计算 map -> base_footprint
    #     T_map_base = T_map_odom @ g.T_base_camera
    #     T_map_odom_final = extract_2d_transform(T_map_odom)
        
    #     with g.lock:
    #         g.reloc_success = True
    #         g.T_map_odom = T_map_odom_final

    if fitness > FITNESS_THRESHOLD:
        rospy.loginfo("✅ 重定位成功！")
        
        # 【逻辑修正】：计算 map -> base_footprint
        # 1. 获取当前时刻最新的 odom -> base_footprint 变换矩阵
        T_odom_base, success = get_odom_to_base_transform()
        if not success:
            rospy.logwarn("⚠️ 无法获取 odom 到 base_footprint 的变换，使用单位矩阵替代，可能导致位姿偏差！")
            T_odom_base = np.eye(4)
            
        # 2. 正确计算矩阵乘法： T_map_base = T_map_odom * T_odom_base
        T_map_base = T_map_odom @ T_odom_base
        
        # 3. 提取用于后续发布的 2D 平面 TF 变换
        T_map_odom_final = extract_2d_transform(T_map_odom)
        
        with g.lock:
            g.reloc_success = True
            g.T_map_odom = T_map_odom_final  

        publish_reloc_pose(pose_pub, T_map_base)
        publish_visual_marker(T_map_base)
        
        # 启动动态TF发布线程
        tf_thread = threading.Thread(target=publish_map_odom_transform)
        tf_thread.daemon = True
        tf_thread.start()
        
        rospy.loginfo(f"\n✅ 重定位完成")
        rospy.loginfo(f"   map -> base_footprint 位姿:")
        rospy.loginfo(f"   位置: x={T_map_base[0,3]:.2f}, y={T_map_base[1,3]:.2f}")
        yaw = np.arctan2(T_map_base[1, 0], T_map_base[0, 0])
        rospy.loginfo(f"   朝向: {yaw*180/np.pi:.1f}度")
        
        rospy.spin()
    else:
        rospy.logerr(f"❌ 重定位失败 (Fitness={fitness:.3f})")
        sys.exit(1)