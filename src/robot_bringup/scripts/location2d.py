#!/usr/bin/env python3
import rospy
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import threading
import tf_conversions
import sensor_msgs.point_cloud2 as pc2
from visualization_msgs.msg import Marker
import tf2_ros
import tf2_geometry_msgs
import std_msgs.msg
import sys

# ==============================================
# 配置参数
# ==============================================
FITNESS_THRESHOLD = 0.20  # ICP匹配度阈值
MAX_ITERATION = 200
VOXEL_SIZE = 0.1
MAX_CORRESPONDENCE_DISTANCE = 0.3  # 对应点距离阈值
MAX_POINT_DISTANCE = 5.0  # 最大点云距离（米）
GROUND_HEIGHT_THRESHOLD = 0.1  # 地面高度阈值

# 坐标系
MAP_FRAME = "map"
ODOM_FRAME = "odom_combined"
CAMERA_FRAME = "d435_link"
BASE_FRAME = "base_footprint"  # 机器人基座坐标系

# 话题
POINT_CLOUD_TOPIC = "/d435/depth/color/points_downsampled"
ODOM_TOPIC = "/odom"
MAP_CLOUD_TOPIC = "/octomap_point_cloud_centers"
RELOC_TOPIC = "/initialpose"

# ==============================================
# 全局缓存
# ==============================================
class DataCache:
    def __init__(self):
        self.current_pcd = None  # 相机坐标系下的点云
        self.current_received = False
        self.odom_pose = np.eye(4)  # odom -> camera
        self.odom_received = False
        self.map_pcd = None  # map坐标系下的地图点云
        self.map_received = False
        self.lock = threading.Lock()
        self._debug_current = False
        self.tf_buffer = None
        self.tf_listener = None
        self.reloc_success = False
        self.T_map_odom = None  # 重定位结果 map -> odom (2D)

g = DataCache()

# ==============================================
# TF工具函数
# ==============================================
def get_transform(source_frame, target_frame, timeout=1.0):
    """获取两个坐标系之间的变换矩阵"""
    try:
        # 等待变换可用
        g.tf_buffer.can_transform(target_frame, source_frame, rospy.Time(0), rospy.Duration(timeout))
        
        # 获取变换
        transform = g.tf_buffer.lookup_transform(target_frame, source_frame, rospy.Time(0), rospy.Duration(timeout))
        
        # 转换为4x4变换矩阵
        T = np.eye(4)
        T[0, 3] = transform.transform.translation.x
        T[1, 3] = transform.transform.translation.y
        T[2, 3] = transform.transform.translation.z
        
        q = transform.transform.rotation
        rotation = tf_conversions.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        T[:3, :3] = rotation[:3, :3]
        
        return T, True
    except Exception as e:
        rospy.logwarn(f"获取TF变换失败 ({source_frame} -> {target_frame}): {e}")
        return np.eye(4), False

def publish_dynamic_transform_2d(T, parent_frame, child_frame):
    """发布2D动态变换（只包含XY平移和偏航角）"""
    t = TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame
    
    # 只使用XY平移
    t.transform.translation.x = T[0, 3]
    t.transform.translation.y = T[1, 3]
    t.transform.translation.z = 0.0  # Z轴固定为0
    
    # 从旋转矩阵中提取偏航角（只使用Z轴旋转）
    yaw = np.arctan2(T[1, 0], T[0, 0])
    q = tf_conversions.transformations.quaternion_from_euler(0, 0, yaw)
    t.transform.rotation.x = q[0]
    t.transform.rotation.y = q[1]
    t.transform.rotation.z = q[2]
    t.transform.rotation.w = q[3]
    
    br = tf2_ros.TransformBroadcaster()
    br.sendTransform(t)

def extract_2d_transform(T):
    """从4x4变换矩阵中提取2D变换（XY平移和偏航角）"""
    T_2d = np.eye(4)
    T_2d[0, 3] = T[0, 3]  # X平移
    T_2d[1, 3] = T[1, 3]  # Y平移
    # Z平移保持为0
    
    # 提取偏航角
    yaw = np.arctan2(T[1, 0], T[0, 0])
    cos_yaw = np.cos(yaw)
    sin_yaw = np.sin(yaw)
    T_2d[0, 0] = cos_yaw
    T_2d[0, 1] = -sin_yaw
    T_2d[1, 0] = sin_yaw
    T_2d[1, 1] = cos_yaw
    
    return T_2d

# ==============================================
# 辅助函数
# ==============================================
def debug_pointcloud(pcd, name, frame=""):
    """调试函数：打印点云信息"""
    if pcd is None or len(pcd.points) == 0:
        rospy.logwarn(f"{name} 点云为空")
        return
    
    points = np.asarray(pcd.points)
    min_xyz = points.min(axis=0)
    max_xyz = points.max(axis=0)
    center = points.mean(axis=0)
    
    rospy.loginfo(f"=== {name} 点云信息 ({frame}) ===")
    rospy.loginfo(f"点数: {len(points)}")
    rospy.loginfo(f"X范围: [{min_xyz[0]:.2f}, {max_xyz[0]:.2f}], 中心: {center[0]:.2f}")
    rospy.loginfo(f"Y范围: [{min_xyz[1]:.2f}, {max_xyz[1]:.2f}], 中心: {center[1]:.2f}")
    rospy.loginfo(f"Z范围: [{min_xyz[2]:.2f}, {max_xyz[2]:.2f}], 中心: {center[2]:.2f}")

def preprocess_pointcloud(pcd, max_distance=MAX_POINT_DISTANCE):
    """预处理点云：去除地面和远距离点"""
    if pcd is None or len(pcd.points) == 0:
        return pcd
    
    points = np.asarray(pcd.points)
    original_count = len(points)
    
    # 1. 去除远距离点
    distances = np.linalg.norm(points[:, :2], axis=1)  # 只使用XY平面距离
    mask = distances < max_distance
    points = points[mask]
    
    if len(points) < 10:
        rospy.logwarn("点云预处理后点数过少")
        return pcd
    
    # 2. 去除地面点（保留一定高度的点，用于2D定位）
    # 保留Z轴在一定范围内的点（例如0.1米到1.5米之间）
    mask_height = (points[:, 2] > 0.2) & (points[:, 2] < 1.5)
    points = points[mask_height]
    
    if len(points) < 10:
        rospy.logwarn("去除高度范围后点数过少")
        return pcd
    
    # 3. 重新创建点云
    pcd_filtered = o3d.geometry.PointCloud()
    pcd_filtered.points = o3d.utility.Vector3dVector(points)
    
    # 4. 体素滤波
    pcd_filtered = pcd_filtered.voxel_down_sample(VOXEL_SIZE)
    
    rospy.loginfo(f"点云预处理: {original_count} -> {len(pcd_filtered.points)} 点")
    
    return pcd_filtered

def project_to_2d(pcd):
    """将点云投影到2D平面（忽略Z轴）"""
    if pcd is None or len(pcd.points) == 0:
        return pcd
    
    points = np.asarray(pcd.points)
    points_2d = points.copy()
    points_2d[:, 2] = 0.0  # 将所有点的Z坐标设为0
    
    pcd_2d = o3d.geometry.PointCloud()
    pcd_2d.points = o3d.utility.Vector3dVector(points_2d)
    
    return pcd_2d

# ==============================================
# 回调函数
# ==============================================
def pointcloud_callback(msg):
    """当前相机点云回调（相机坐标系）"""
    # 如果已经重定位成功，不再处理点云
    if g.reloc_success:
        return
        
    try:
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        
        if len(points) < 30:
            rospy.logwarn_throttle(2.0, f"当前点云点数不足: {len(points)}")
            return
        
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        
        # 应用预处理
        pcd = preprocess_pointcloud(pcd)
        
        if len(pcd.points) < 20:
            rospy.logwarn_throttle(2.0, f"预处理后点数不足: {len(pcd.points)}")
            return
        
        # 投影到2D平面
        pcd = project_to_2d(pcd)
        
        with g.lock:
            g.current_pcd = pcd
            g.current_received = True
            
            # 第一次收到时打印调试信息
            if not g._debug_current:
                debug_pointcloud(pcd, "当前点云(2D投影)", CAMERA_FRAME)
                g._debug_current = True
    except Exception as e:
        rospy.logwarn(f"点云回调错误: {e}")

def odom_callback(msg):
    """里程计回调 - odom -> base_link 变换，然后通过TF获取 camera 变换"""
    # 如果已经重定位成功，不再处理里程计
    if g.reloc_success:
        return
        
    try:
        # 获取 odom -> base_link 变换
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z
        q = msg.pose.pose.orientation
        
        T_odom_base = tf_conversions.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        T_odom_base[0, 3] = x
        T_odom_base[1, 3] = y
        T_odom_base[2, 3] = z
        
        # 通过TF获取 base_link -> camera 变换
        T_base_camera, success = get_transform(CAMERA_FRAME, BASE_FRAME)
        
        if not success:
            rospy.logwarn_throttle(2.0, "无法获取相机到基座的变换，使用单位矩阵")
            T_base_camera = np.eye(4)
        
        # 计算 odom -> camera = odom->base * base->camera
        T_odom_camera = T_odom_base @ T_base_camera
        
        with g.lock:
            g.odom_pose = T_odom_camera
            g.odom_received = True
    except Exception as e:
        rospy.logwarn(f"里程计回调错误: {e}")

def map_cloud_callback(msg):
    """地图点云回调（map坐标系）"""
    # 如果已经重定位成功，不再处理地图点云
    if g.reloc_success:
        return
        
    try:
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        
        if len(points) < 100:
            rospy.logwarn(f"地图点云点数不足: {len(points)}")
            return
        
        rospy.loginfo(f"收到地图点云: {len(points)} 个点")
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        
        # 投影到2D平面（地图也投影到2D）
        pcd = project_to_2d(pcd)
        
        # 体素滤波降采样
        pcd = pcd.voxel_down_sample(VOXEL_SIZE)
        rospy.loginfo(f"体素滤波后: {len(pcd.points)} 个点")
        
        with g.lock:
            g.map_pcd = pcd
            g.map_received = True
            debug_pointcloud(pcd, "地图点云(2D投影)", MAP_FRAME)
    except Exception as e:
        rospy.logwarn(f"地图点云回调错误: {e}")

# ==============================================
# 点云变换函数
# ==============================================
def transform_pointcloud(pcd, T):
    """将点云应用变换矩阵T"""
    if pcd is None or len(pcd.points) == 0:
        return None
    
    points = np.asarray(pcd.points)
    # 添加齐次坐标
    points_h = np.hstack([points, np.ones((points.shape[0], 1))])
    # 应用变换
    points_transformed = (T @ points_h.T).T[:, :3]
    
    pcd_transformed = o3d.geometry.PointCloud()
    pcd_transformed.points = o3d.utility.Vector3dVector(points_transformed)
    
    return pcd_transformed

# ==============================================
# ICP 匹配函数（2D优化）
# ==============================================
def icp_match_2d(source_pcd_camera, target_pcd_map, T_odom_camera, T_map_odom_guess):
    """
    执行2D ICP匹配（只优化XY平移和偏航角）
    """
    # 计算初始的 map -> camera 变换
    T_map_camera_guess = T_map_odom_guess @ T_odom_camera
    
    # 将当前点云从相机坐标系转换到map坐标系
    source_pcd_map = transform_pointcloud(source_pcd_camera, T_map_camera_guess)
    
    if source_pcd_map is None or len(source_pcd_map.points) == 0:
        return np.eye(4), 0.0, 1.0
    
    # 执行ICP
    criteria = o3d.pipelines.registration.ICPConvergenceCriteria()
    criteria.max_iteration = MAX_ITERATION
    
    reg = o3d.pipelines.registration.registration_icp(
        source_pcd_map, target_pcd_map, MAX_CORRESPONDENCE_DISTANCE, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        criteria
    )
    
    # 修正后的 T_map_camera
    T_map_camera_corrected = reg.transformation @ T_map_camera_guess
    
    # 提取2D部分（忽略Z轴和翻滚俯仰）
    T_map_camera_2d = extract_2d_transform(T_map_camera_corrected)
    
    return T_map_camera_2d, reg.fitness, reg.inlier_rmse

# ==============================================
# 多初始猜测尝试
# ==============================================
def try_multiple_initial_guesses(current_pcd, map_pcd, T_odom_camera):
    """尝试多种初始猜测来找到最佳匹配（2D）"""
    
    guesses = []
    
    # 1. 单位矩阵（假设map和odom重合）
    guesses.append(np.eye(4))
    rospy.loginfo("添加单位矩阵作为猜测")
    
    # 2. 添加一些偏移猜测（XY平面）
    offsets = [(5, 0), (-5, 0), (0, 5), (0, -5), (10, 0), (-10, 0), (0, 10), (0, -10)]
    for dx, dy in offsets:
        guess = np.eye(4)
        guess[0, 3] = dx
        guess[1, 3] = dy
        guesses.append(guess)
        rospy.loginfo(f"添加偏移猜测: ({dx}, {dy})")
    
    # 3. 添加旋转猜测（偏航角）
    yaw_offsets = [-np.pi/4, -np.pi/6, np.pi/6, np.pi/4]
    for yaw in yaw_offsets:
        guess = np.eye(4)
        cos_yaw = np.cos(yaw)
        sin_yaw = np.sin(yaw)
        guess[0, 0] = cos_yaw
        guess[0, 1] = -sin_yaw
        guess[1, 0] = sin_yaw
        guess[1, 1] = cos_yaw
        guesses.append(guess)
        rospy.loginfo(f"添加旋转猜测: {yaw*180/np.pi:.0f}度")
    
    best_fitness = 0
    best_T_map_camera = None
    best_T_map_odom = None
    
    for i, guess in enumerate(guesses):
        rospy.loginfo(f"尝试初始猜测 {i+1}/{len(guesses)}: 偏移({guess[0,3]:.1f}, {guess[1,3]:.1f}), 角度={np.arctan2(guess[1,0], guess[0,0])*180/np.pi:.0f}度")
        
        T_map_camera, fitness, rmse = icp_match_2d(
            current_pcd, map_pcd, T_odom_camera, guess
        )
        
        rospy.loginfo(f"  Fitness: {fitness:.3f}, RMSE: {rmse:.3f}")
        
        if fitness > best_fitness:
            best_fitness = fitness
            best_T_map_camera = T_map_camera
            # 计算 map -> odom
            best_T_map_odom = T_map_camera @ np.linalg.inv(T_odom_camera)
            best_T_map_odom = extract_2d_transform(best_T_map_odom)  # 确保是2D
            rospy.loginfo(f"  -> 新的最佳匹配")
    
    return best_T_map_camera, best_T_map_odom, best_fitness

# ==============================================
# 发布重定位结果（2D）
# ==============================================
def publish_reloc_pose_2d(pub, T_map_camera):
    """发布2D重定位位姿（map -> camera）"""
    msg = PoseWithCovarianceStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = MAP_FRAME
    
    # 只使用XY平移
    msg.pose.pose.position.x = T_map_camera[0, 3]
    msg.pose.pose.position.y = T_map_camera[1, 3]
    msg.pose.pose.position.z = 0.0  # Z轴固定为0
    
    # 从旋转矩阵中提取偏航角
    yaw = np.arctan2(T_map_camera[1, 0], T_map_camera[0, 0])
    q = tf_conversions.transformations.quaternion_from_euler(0, 0, yaw)
    msg.pose.pose.orientation.x = q[0]
    msg.pose.pose.orientation.y = q[1]
    msg.pose.pose.orientation.z = q[2]
    msg.pose.pose.orientation.w = q[3]
    
    msg.pose.covariance = np.diag([0.01, 0.01, 0.01, 0.01, 0.01, 0.01]).flatten()
    pub.publish(msg)
    rospy.loginfo(f"✅ 发布重定位位姿(2D): x={msg.pose.pose.position.x:.2f}, y={msg.pose.pose.position.y:.2f}, yaw={yaw*180/np.pi:.1f}度")

def publish_visual_marker_2d(T_map_camera):
    """发布2D可视化标记"""
    marker_pub = rospy.Publisher("/reloc_result_marker", Marker, queue_size=1, latch=True)
    
    marker = Marker()
    marker.header.frame_id = MAP_FRAME
    marker.header.stamp = rospy.Time.now()
    marker.ns = "reloc"
    marker.id = 0
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    
    marker.pose.position.x = T_map_camera[0, 3]
    marker.pose.position.y = T_map_camera[1, 3]
    marker.pose.position.z = 0.0
    
    yaw = np.arctan2(T_map_camera[1, 0], T_map_camera[0, 0])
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
    rospy.loginfo("✅ 发布2D可视化标记")

# ==============================================
# 动态发布map->odom变换的线程（2D）
# ==============================================
def publish_map_odom_transform_2d():
    """动态发布 map -> odom 变换（2D）"""
    rate = rospy.Rate(50)  # 50Hz发布频率
    
    while not rospy.is_shutdown():
        if g.reloc_success and g.T_map_odom is not None:
            # 动态发布 map -> odom 2D变换
            publish_dynamic_transform_2d(g.T_map_odom, MAP_FRAME, ODOM_FRAME)
        rate.sleep()

# ==============================================
# 主函数
# ==============================================
if __name__ == "__main__":
    rospy.init_node("relocalization_node", anonymous=False)
    rospy.loginfo("🚀 启动3D重定位节点（2D定位模式）")
    
    # 初始化TF2
    g.tf_buffer = tf2_ros.Buffer()
    g.tf_listener = tf2_ros.TransformListener(g.tf_buffer)
    
    # 创建发布器
    pose_pub = rospy.Publisher(RELOC_TOPIC, PoseWithCovarianceStamped, queue_size=1)
    
    # 订阅话题
    rospy.Subscriber(POINT_CLOUD_TOPIC, PointCloud2, pointcloud_callback, queue_size=1)
    rospy.Subscriber(ODOM_TOPIC, Odometry, odom_callback, queue_size=1)
    rospy.Subscriber(MAP_CLOUD_TOPIC, PointCloud2, map_cloud_callback, queue_size=1)
    
    # 等待TF就绪
    rospy.loginfo("等待TF树建立...")
    timeout = 10.0
    start_time = rospy.Time.now()
    tf_ready = False
    
    while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < timeout:
        try:
            if g.tf_buffer.can_transform(BASE_FRAME, CAMERA_FRAME, rospy.Time(0)):
                tf_ready = True
                rospy.loginfo(f"✅ TF树已就绪: {BASE_FRAME} -> {CAMERA_FRAME}")
                break
        except:
            pass
        rospy.sleep(0.5)
    
    if not tf_ready:
        rospy.logwarn("⚠️ TF树未完全就绪，将使用单位矩阵作为相机到基座的变换")
    
    # 等待数据
    rospy.loginfo("等待数据...")
    timeout = 20.0
    start_time = rospy.Time.now()
    
    while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < timeout:
        with g.lock:
            data_ready = (g.current_received and g.odom_received and g.map_received)
        if data_ready:
            break
        rospy.sleep(0.5)
        rospy.loginfo_throttle(5.0, f"等待数据: 点云={g.current_received}, 里程计={g.odom_received}, 地图={g.map_received}")
    
    if not g.current_received:
        rospy.logerr(f"❌ 未收到点云数据")
        sys.exit(1)
    if not g.odom_received:
        rospy.logerr(f"❌ 未收到里程计数据")
        sys.exit(1)
    if not g.map_received:
        rospy.logerr(f"❌ 未收到地图点云数据")
        sys.exit(1)
    
    rospy.loginfo("✅ 所有数据接收完成，开始2D定位...")
    
    # 执行重定位
    with g.lock:
        current_pcd = g.current_pcd
        map_pcd = g.map_pcd
        T_odom_camera = g.odom_pose.copy()
    
    if current_pcd is None or len(current_pcd.points) < 20:
        rospy.logerr(f"❌ 当前点云无效，点数: {len(current_pcd.points) if current_pcd else 0}")
        sys.exit(1)
    
    rospy.loginfo(f"\n{'='*50}")
    rospy.loginfo(f"开始2D重定位")
    rospy.loginfo(f"当前点云: {len(current_pcd.points)} 个点")
    rospy.loginfo(f"地图点云: {len(map_pcd.points)} 个点")
    rospy.loginfo(f"当前里程计位姿: x={T_odom_camera[0,3]:.2f}, y={T_odom_camera[1,3]:.2f}")
    rospy.loginfo(f"{'='*50}\n")
    
    # 尝试多个初始猜测
    T_map_camera, T_map_odom, fitness = try_multiple_initial_guesses(
        current_pcd, map_pcd, T_odom_camera
    )
    
    rospy.loginfo(f"\n{'='*50}")
    rospy.loginfo(f"2D重定位结果:")
    rospy.loginfo(f"最佳匹配 - Fitness: {fitness:.3f}")
    
    if fitness > FITNESS_THRESHOLD:
        rospy.loginfo(f"✅ 重定位成功！")
        
        # 保存重定位结果
        with g.lock:
            g.reloc_success = True
            g.T_map_odom = T_map_odom
        
        # 发布重定位位姿
        publish_reloc_pose_2d(pose_pub, T_map_camera)
        publish_visual_marker_2d(T_map_camera)
        
        # 启动动态发布 map->odom 变换的线程
        tf_thread = threading.Thread(target=publish_map_odom_transform_2d)
        tf_thread.daemon = True
        tf_thread.start()
        
        rospy.loginfo(f"\n✅ 2D重定位完成，开始动态发布 {MAP_FRAME} -> {ODOM_FRAME} 变换")
        rospy.loginfo(f"   map -> odom 变换(2D):")
        rospy.loginfo(f"   平移: x={T_map_odom[0,3]:.2f}, y={T_map_odom[1,3]:.2f}")
        yaw = np.arctan2(T_map_odom[1, 0], T_map_odom[0, 0])
        rospy.loginfo(f"   角度: {yaw*180/np.pi:.1f}度")
        rospy.loginfo(f"   map -> camera 位姿: x={T_map_camera[0,3]:.2f}, y={T_map_camera[1,3]:.2f}")
        
        # 保持节点运行，持续发布动态TF
        rospy.loginfo("节点持续运行中，动态发布 map -> odom 2D变换...")
        rospy.spin()
        
    else:
        rospy.logerr(f"❌ 重定位失败")
        rospy.loginfo(f"匹配度不足: {fitness:.3f} < {FITNESS_THRESHOLD}")
        rospy.loginfo("\n提示：请检查以下问题：")
        rospy.loginfo("  1. 机器人是否在地图范围内？")
        rospy.loginfo("  2. 当前点云和地图点云是否有重叠区域？")
        rospy.loginfo("  3. 点云是否有足够特征（墙壁、柱子等）？")
        rospy.loginfo("  4. 可以尝试调整以下参数：")
        rospy.loginfo(f"     - FITNESS_THRESHOLD: 当前 {FITNESS_THRESHOLD}，可以降低到 0.1")
        rospy.loginfo(f"     - MAX_CORRESPONDENCE_DISTANCE: 当前 {MAX_CORRESPONDENCE_DISTANCE}")
        rospy.loginfo("  5. 检查地图点云是否完整加载")
        sys.exit(1)