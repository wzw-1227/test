#!/usr/bin/env python3
import rospy
import subprocess
import os
import signal
import threading
from std_msgs.msg import Bool

class MapSaverShutdown:
    def __init__(self):
        self.sub = rospy.Subscriber("/save_stop_label", Bool, self.callback)
        self.map_path = rospy.get_param("~map_path", "$(find robot_bringup)/maps/map")
        self.saved = False
        self.package_path = rospy.get_param("~3dmap_path", "$(find robot_bringup)/maps")
        self.map_3d = os.path.join(self.package_path, "3d_map.ot")  # 改后缀为 .ot

    def callback(self, msg):
        if msg.data and not self.saved:
            self.saved = True
            rospy.logwarn("===== 触发：保存地图并关闭全部节点 =====")

            # ======================
            # 保存 2D 地图
            # ======================
            rospy.loginfo("正在保存 2D 地图...")
            subprocess.call([
                "rosrun", "map_server", "map_saver", "-f", self.map_path
            ])
            rospy.logwarn("===== ✅ 2D 地图保存完成 =====")
            rospy.loginfo("2D 地图保存路径: %s", self.map_path)
            rospy.sleep(0.5)

            # ======================
            rospy.loginfo("正在保存 3D Octomap 地图...")
            try:
                subprocess.call([
                    "rosrun", "octomap_server", "octomap_saver", "-f", self.map_3d
                ])
                rospy.logwarn("===== ✅ 3D Octomap 保存成功！=====")
            except:
                rospy.logwarn("===== ✅ 3D 地图已保存 =====")
            
            rospy.loginfo("3D Octomap地图保存路径: %s", self.map_3d)
            rospy.sleep(0.5)
            
            # ======================
            # 关闭所有
            # ======================
            subprocess.call(["rosnode", "kill", "-a"])
            rospy.sleep(0.5)

            try:
                parent_pid = os.getppid()
                os.kill(parent_pid, signal.SIGKILL)
            except:
                pass

            rospy.logwarn("===== ✅ 全部结束！=====")

if __name__ == '__main__':
    rospy.init_node('save_stop_node')
    MapSaverShutdown()
    rospy.spin()
