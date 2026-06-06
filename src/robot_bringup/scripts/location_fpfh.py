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

# ==============================================
# 配置参数
# ==============================================
FITNESS_THRESHOLD = 0.4
RMSE_THRESHOLD = 0.25
MAX_ITERATION = 120
COARSE_MAX_ITERATION = 35
VOXEL_SIZE = 0.1
MAX_CORRESPONDENCE_DISTANCE = 0.25
COARSE_CORRESPONDENCE_DISTANCE = 0.45
MAX_POINT_DISTANCE = 20.0
COARSE_VOXEL_SIZE = 0.25
COARSE_TRANSLATION_STEP = 6.0
COARSE_YAW_GUESSES_DEG = [-90.0, 0.0, 90.0, 180.0]
TOP_K_CANDIDATES = 3
FINE_TRANSLATION_OFFSETS = [-1.0, 0.0, 1.0]
FINE_YAW_OFFSETS_DEG = [-12.0, 0.0, 12.0]
COARSE_EARLY_STOP_MIN_EVALS = 60
COARSE_EARLY_STOP_FITNESS = 0.72
COARSE_EARLY_STOP_RMSE = 0.14

# 旋转扫描参数
ROTATION_SPEED = 0.45  # rad/s
TARGET_ANGLE = 150.0  # deg
MIN_SCAN_FRAMES = 8
SCAN_TIMEOUT = 20.0  # 最大扫描时间（秒）
KEYFRAME_ANGLE_STEP = 12.0  # deg
ANGLE_STOP_TOLERANCE = 3.0  # deg

# 坐标系
MAP_FRAME = "map"
ODOM_FRAME = "odom_combined"
CAMERA_FRAME = "d435_depth_optical_frame"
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
        self.scan_use_yaw = False
        self.scan_start_yaw = None
        self.last_yaw_for_accum = None
        self.accumulated_scan_angle = 0.0
        self.next_keyframe_angle = 0.0

g = DataCache()

# ==============================================
# TF工具函数
# ==============================================
def get_transform(source_frame, target_frame, timeout=1.0):
    try:
        source_frame = normalize_frame_id(source_frame, CAMERA_FRAME)
        target_frame = normalize_frame_id(target_frame, BASE_FRAME)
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

def get_base_from_odom_transform():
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

def get_odom_to_base_transform():
    """返回真正的 odom -> base_footprint 变换。"""
    T_base_odom, success = get_base_from_odom_transform()
    if not success:
        return np.eye(4), False
    return np.linalg.inv(T_base_odom), True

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

def normalize_angle_deg(angle_deg):
    return (angle_deg + 180.0) % 360.0 - 180.0

def get_expected_scan_time():
    return math.radians(TARGET_ANGLE) / ROTATION_SPEED

def update_scan_progress():
    """基于 odom/base 的当前偏航角累计扫描角度。"""
    if not g.scanning or not g.scan_use_yaw:
        with g.lock:
            return g.accumulated_scan_angle, False
    
    current_yaw, success = get_current_yaw()
    if not success:
        with g.lock:
            return g.accumulated_scan_angle, False
    
    with g.lock:
        if g.last_yaw_for_accum is None:
            g.last_yaw_for_accum = current_yaw
            return g.accumulated_scan_angle, True
        
        delta_yaw = normalize_angle_deg(current_yaw - g.last_yaw_for_accum)
        if delta_yaw > 0.0:
            g.accumulated_scan_angle += delta_yaw
        
        g.last_yaw_for_accum = current_yaw
        return g.accumulated_scan_angle, True

def should_store_keyframe(scan_angle):
    """按角度间隔只保留关键帧，减少拼接和ICP输入规模。"""
    with g.lock:
        if len(g.point_cloud_buffer) == 0:
            g.next_keyframe_angle = KEYFRAME_ANGLE_STEP
            return True
        
        if scan_angle + 1e-6 < g.next_keyframe_angle:
            return False
        
        while g.next_keyframe_angle <= scan_angle + 1e-6:
            g.next_keyframe_angle += KEYFRAME_ANGLE_STEP
        
        return True

def normalize_frame_id(frame_id, fallback=""):
    frame_id = (frame_id or fallback).strip()
    if frame_id.startswith("/"):
        frame_id = frame_id[1:]
    return frame_id or fallback

def get_camera_to_base_transform(camera_frame=None):
    try:
        camera_frame = normalize_frame_id(camera_frame or CAMERA_FRAME, CAMERA_FRAME)
        transform = g.tf_buffer.lookup_transform(BASE_FRAME, camera_frame, rospy.Time(0), rospy.Duration(1.0))
        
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

def preprocess_map_pointcloud(pcd):
    """地图点云已经在 map 系下，只做与源点云一致的高度裁剪和降采样。"""
    if pcd is None or len(pcd.points) == 0:
        return pcd
    
    points = np.asarray(pcd.points)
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

def downsample_for_search(pcd, voxel_size):
    if pcd is None or len(pcd.points) == 0:
        return None
    if voxel_size <= VOXEL_SIZE + 1e-6:
        return pcd
    return pcd.voxel_down_sample(voxel_size)

def merge_pointclouds_3d(point_cloud_buffer):
    """拼接点云到odom坐标系"""
    if not point_cloud_buffer:
        return None
    
    all_points = []
    
    for item in point_cloud_buffer:
        if isinstance(item, tuple):
            pcd_camera, T_odom_camera = item
            pcd_odom = transform_pointcloud(pcd_camera, T_odom_camera)
        else:
            pcd_odom = item
        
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
# 旋转扫描控制（短时版 - 基于yaw）
# ==============================================
def start_rotation_scan():
    """开始旋转扫描"""
    rospy.loginfo(f"🔄 开始短时旋转扫描，目标角度: {TARGET_ANGLE:.1f}度")
    
    current_yaw, yaw_ok = get_current_yaw()
    with g.lock:
        g.scanning = True
        g.point_cloud_buffer = []
        g.scan_start_time = time.time()
        g.scan_use_yaw = yaw_ok
        g.scan_start_yaw = current_yaw if yaw_ok else None
        g.last_yaw_for_accum = current_yaw if yaw_ok else None
        g.accumulated_scan_angle = 0.0
        g.next_keyframe_angle = 0.0
    
    # 发布旋转命令
    twist = Twist()
    twist.angular.z = ROTATION_SPEED
    g.cmd_vel_pub.publish(twist)
    
    expected_time = get_expected_scan_time()
    rospy.loginfo(f"旋转速度: {ROTATION_SPEED:.2f} rad/s, 预计时间: {expected_time:.1f}秒")
    if yaw_ok:
        rospy.loginfo(f"使用 yaw 累计停止扫描，每 {KEYFRAME_ANGLE_STEP:.1f} 度保留一帧关键帧")
    else:
        rospy.logwarn("⚠️ 当前无法读取 yaw，将退回时间控制扫描")
    return True

def check_rotation_complete():
    """优先基于累计 yaw 停止；失败时退回时间停止。"""
    if g.scan_start_time is None:
        return False
    
    scan_angle, yaw_ok = update_scan_progress()
    if yaw_ok:
        return scan_angle >= max(0.0, TARGET_ANGLE - ANGLE_STOP_TOLERANCE)
    
    expected_time = get_expected_scan_time()
    elapsed_time = time.time() - g.scan_start_time
    return elapsed_time >= expected_time * 1.05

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
        sensor_frame = normalize_frame_id(msg.header.frame_id, CAMERA_FRAME)
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        
        if len(points) < 50:
            return
        
        raw_pcd = o3d.geometry.PointCloud()
        raw_pcd.points = o3d.utility.Vector3dVector(points)
        
        # 如果在扫描模式，收集点云
        if g.scanning:
            # 先把点云转到 base_footprint，再做高度/距离过滤；
            # 最后再转到 odom 坐标系用于拼接。
            T_odom_base, success1 = get_odom_to_base_transform()
            T_base_sensor, success2 = get_transform(sensor_frame, BASE_FRAME)
            
            if success1 and success2:
                pcd_base = transform_pointcloud(raw_pcd, T_base_sensor)
                pcd_base = preprocess_pointcloud(pcd_base)
                
                if pcd_base is None or len(pcd_base.points) < 30:
                    return
                
                pcd_odom = transform_pointcloud(pcd_base, T_odom_base)
                
                if pcd_odom is None or len(pcd_odom.points) < 30:
                    return
                
                store_frame = True
                scan_angle, yaw_ok = update_scan_progress()
                if yaw_ok:
                    store_frame = should_store_keyframe(scan_angle)
                
                if not store_frame:
                    return
                
                g.point_cloud_buffer.append(pcd_odom)
                
                if yaw_ok:
                    rospy.loginfo(f"已采集关键帧 {len(g.point_cloud_buffer)} 帧, 累计角度: {scan_angle:.1f}度")
                elif len(g.point_cloud_buffer) % 10 == 0:
                    rospy.loginfo(f"已采集 {len(g.point_cloud_buffer)} 帧")
            else:
                rospy.logwarn_throttle(2.0, f"点云拼接缺少TF: sensor_frame={sensor_frame}")
        else:
            # 非扫描模式，保存当前点云
            T_base_sensor, success = get_transform(sensor_frame, BASE_FRAME)
            if not success:
                rospy.logwarn_throttle(2.0, f"当前点云缺少TF: sensor_frame={sensor_frame}")
                return
            
            pcd_base = transform_pointcloud(raw_pcd, T_base_sensor)
            pcd_base = preprocess_pointcloud(pcd_base)
            
            if pcd_base is None or len(pcd_base.points) < 30:
                return
            
            with g.lock:
                g.current_pcd = pcd_base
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
        pcd = preprocess_map_pointcloud(pcd)
        
        with g.lock:
            g.map_pcd = pcd
            g.map_received = True
            rospy.loginfo(f"✅ 地图点云: {len(pcd.points)} 点")
    except Exception as e:
        rospy.logwarn(f"地图点云回调错误: {e}")

# ==============================================
# ICP匹配函数
# ==============================================
def icp_match_3d(source_pcd, target_pcd, initial_guess=np.eye(4),
                 max_iteration=MAX_ITERATION,
                 correspondence_distance=MAX_CORRESPONDENCE_DISTANCE):
    source_transformed = transform_pointcloud(source_pcd, initial_guess)
    
    if source_transformed is None or len(source_transformed.points) == 0:
        return np.eye(4), 0.0, 1.0
    
    criteria = o3d.pipelines.registration.ICPConvergenceCriteria()
    criteria.max_iteration = max_iteration
    
    reg = o3d.pipelines.registration.registration_icp(
        source_transformed, target_pcd, correspondence_distance, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        criteria
    )
    
    T_corrected = reg.transformation @ initial_guess
    
    return T_corrected, reg.fitness, reg.inlier_rmse

def build_xy_yaw_guess(x, y, yaw_rad):
    guess = np.eye(4)
    cos_yaw = np.cos(yaw_rad)
    sin_yaw = np.sin(yaw_rad)
    guess[0, 0] = cos_yaw
    guess[0, 1] = -sin_yaw
    guess[1, 0] = sin_yaw
    guess[1, 1] = cos_yaw
    guess[0, 3] = x
    guess[1, 3] = y
    return guess

def get_xy_yaw_from_transform(T):
    yaw = np.arctan2(T[1, 0], T[0, 0])
    return T[0, 3], T[1, 3], yaw

def make_result_entry(T, fitness, rmse):
    return {
        "T": T,
        "fitness": fitness,
        "rmse": rmse,
    }

def sort_result_entries(entries):
    return sorted(entries, key=lambda item: (-item["fitness"], item["rmse"]))

def deduplicate_guesses(guesses):
    unique = []
    seen = set()
    for guess in guesses:
        x, y, yaw = get_xy_yaw_from_transform(guess)
        key = (round(x, 2), round(y, 2), round(math.degrees(yaw), 1))
        if key in seen:
            continue
        seen.add(key)
        unique.append(guess)
    return unique

def generate_coarse_guesses(search_range):
    guesses = []
    yaw_list = [math.radians(yaw_deg) for yaw_deg in COARSE_YAW_GUESSES_DEG]
    for x in np.arange(-search_range, search_range + 0.1, COARSE_TRANSLATION_STEP):
        for y in np.arange(-search_range, search_range + 0.1, COARSE_TRANSLATION_STEP):
            for yaw in yaw_list:
                guesses.append(build_xy_yaw_guess(x, y, yaw))
    return guesses

def generate_fine_guesses(coarse_entries):
    guesses = []
    yaw_offsets = [math.radians(yaw_deg) for yaw_deg in FINE_YAW_OFFSETS_DEG]
    for entry in coarse_entries:
        center_x, center_y, center_yaw = get_xy_yaw_from_transform(entry["T"])
        for dx in FINE_TRANSLATION_OFFSETS:
            for dy in FINE_TRANSLATION_OFFSETS:
                for yaw_offset in yaw_offsets:
                    guesses.append(build_xy_yaw_guess(center_x + dx, center_y + dy, center_yaw + yaw_offset))
    return deduplicate_guesses(guesses)

def try_multiple_guesses_3d(merged_pcd, map_pcd):

    points = np.asarray(merged_pcd.points)
    center = points.mean(axis=0)[:2]
    extent = points[:, :2].max(axis=0) - points[:, :2].min(axis=0)
    
    rospy.loginfo(f"点云中心: ({center[0]:.2f}, {center[1]:.2f})")
    rospy.loginfo(f"点云范围: ({extent[0]:.2f}, {extent[1]:.2f})")
    
    search_range = max(12.0, extent[0] * 2, extent[1] * 2)
    search_range = min(search_range, 20.0)
    coarse_source = downsample_for_search(merged_pcd, COARSE_VOXEL_SIZE)
    coarse_target = downsample_for_search(map_pcd, COARSE_VOXEL_SIZE)
    coarse_guesses = generate_coarse_guesses(search_range)
    rospy.loginfo(f"粗搜索候选数: {len(coarse_guesses)}")
    
    coarse_results = []
    coarse_best = make_result_entry(None, 0.0, float("inf"))
    for i, guess in enumerate(coarse_guesses):
        if i % 40 == 0:
            rospy.loginfo(f"粗ICP进度: {i}/{len(coarse_guesses)}")
        
        T, fitness, rmse = icp_match_3d(
            coarse_source,
            coarse_target,
            guess,
            max_iteration=COARSE_MAX_ITERATION,
            correspondence_distance=COARSE_CORRESPONDENCE_DISTANCE,
        )
        entry = make_result_entry(T, fitness, rmse)
        coarse_results.append(entry)
        if fitness > coarse_best["fitness"] or (
            abs(fitness - coarse_best["fitness"]) < 1e-6 and rmse < coarse_best["rmse"]
        ):
            coarse_best = entry
            rospy.loginfo(f"粗搜索新最佳: Fitness={fitness:.3f}, RMSE={rmse:.3f}, 位置=({T[0,3]:.1f}, {T[1,3]:.1f})")
        
        if (
            i + 1 >= COARSE_EARLY_STOP_MIN_EVALS
            and coarse_best["fitness"] > COARSE_EARLY_STOP_FITNESS
            and coarse_best["rmse"] < COARSE_EARLY_STOP_RMSE
        ):
            rospy.loginfo("粗搜索已找到足够好的候选，提前结束粗搜索")
            break
    
    coarse_results = sort_result_entries(coarse_results)
    if not coarse_results:
        return None, 0.0, float("inf")
    
    top_candidates = coarse_results[:TOP_K_CANDIDATES]
    rospy.loginfo("粗搜索 TopK 候选:")
    for index, entry in enumerate(top_candidates, start=1):
        x, y, yaw = get_xy_yaw_from_transform(entry["T"])
        rospy.loginfo(
            f"  #{index}: Fitness={entry['fitness']:.3f}, RMSE={entry['rmse']:.3f}, "
            f"x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f}°"
        )
    
    fine_guesses = generate_fine_guesses(top_candidates)
    rospy.loginfo(f"精搜索候选数: {len(fine_guesses)}")
    
    best_entry = make_result_entry(None, 0.0, float("inf"))
    for i, guess in enumerate(fine_guesses):
        if i % 20 == 0:
            rospy.loginfo(f"精ICP进度: {i}/{len(fine_guesses)}")
        
        T, fitness, rmse = icp_match_3d(merged_pcd, map_pcd, guess)
        if fitness > best_entry["fitness"] or (
            abs(fitness - best_entry["fitness"]) < 1e-6 and rmse < best_entry["rmse"]
        ):
            best_entry = make_result_entry(T, fitness, rmse)
            rospy.loginfo(f"新最佳: Fitness={fitness:.3f}, RMSE={rmse:.3f}, 位置=({T[0,3]:.1f}, {T[1,3]:.1f})")
        
        if best_entry["fitness"] > 0.80 and best_entry["rmse"] < 0.08:
            rospy.loginfo("达到较优精ICP结果，提前结束精搜索")
            break
    
    return best_entry["T"], best_entry["fitness"], best_entry["rmse"]
 

 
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
        rospy.loginfo(f"✅ 点云帧到基座: x={T_camera_base[0,3]:.2f}, y={T_camera_base[1,3]:.2f}")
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
    expected_time = get_expected_scan_time()
    rospy.loginfo(f"等待旋转扫描完成 (预计 {expected_time:.1f} 秒)...")
    
    # 等待旋转完成或超时
    start_wait = time.time()
    last_frame_count = 0
    
    while not rospy.is_shutdown() and (time.time() - start_wait) < SCAN_TIMEOUT:
        if check_rotation_complete():
            scan_angle, _ = update_scan_progress()
            rospy.loginfo(f"✅ 扫描完成，累计角度 {scan_angle:.1f}度，采集 {len(g.point_cloud_buffer)} 帧")
            break
        
        # 显示进度
        current_count = len(g.point_cloud_buffer)
        if current_count != last_frame_count:
            scan_angle, yaw_ok = update_scan_progress()
            if yaw_ok:
                progress = min(100.0, scan_angle / TARGET_ANGLE * 100.0)
                rospy.loginfo(f"旋转进度: {progress:.0f}%, 累计角度: {scan_angle:.1f}度, 已采集关键帧: {current_count} 帧")
            else:
                elapsed = time.time() - start_wait
                progress = min(100.0, elapsed / expected_time * 100.0)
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
    T_map_odom, fitness, rmse = try_multiple_guesses_3d(merged_pcd, map_pcd)
    
    if T_map_odom is None:
        rospy.logerr("❌ 未找到有效的ICP匹配结果")
        sys.exit(1)
    
    # 发布调试点云
    publish_debug_pcd(merged_pcd, T_map_odom)
    
    rospy.loginfo(f"\n{'='*50}")
    rospy.loginfo(f"三维ICP匹配结果: Fitness={fitness:.3f}, RMSE={rmse:.3f}")
    
    if fitness > FITNESS_THRESHOLD and rmse < RMSE_THRESHOLD:
        rospy.loginfo("✅ 重定位成功！")
        
        # merged_pcd 已经在 odom 坐标系下，ICP 输出应解释为 map -> odom。
        # 最终发布的机器人位姿需要再乘上当前时刻的 odom -> base_footprint。
        T_odom_base, success = get_odom_to_base_transform()
        if not success:
            rospy.logwarn("⚠️ 无法获取 odom 到 base_footprint 的变换，使用单位矩阵替代，可能导致位姿偏差！")
            T_odom_base = np.eye(4)
        
        T_map_base = T_map_odom @ T_odom_base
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
        rospy.logerr(f"❌ 重定位失败 (Fitness={fitness:.3f}, RMSE={rmse:.3f})")
        sys.exit(1)
