"""Synthetic wrist RealSense RGB-D: markers and teeth share the same camera.

Publishes synthetic images, camera TF and an unloaded simulated wrench.
It never commands robot motion and is not used by the real workflow.
"""
from pathlib import Path
from array import array as byte_array
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped, WrenchStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, StaticTransformBroadcaster

def matrix(xyz, q):
    x, y, z, w = q
    m = np.eye(4)
    m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    m[:3, 3] = xyz
    return m


def matrix_rpy(xyz,rpy):
    r,p,y=np.asarray(rpy)/2
    return (matrix(xyz,[0,0,np.sin(y),np.cos(y)])@
            matrix([0,0,0],[0,np.sin(p),0,np.cos(p)])@
            matrix([0,0,0],[np.sin(r),0,0,np.cos(r)]))


def transform_message(parent, child, m, stamp):
    rv = cv2.Rodrigues(m[:3, :3])[0].reshape(3)
    angle = np.linalg.norm(rv)
    q = np.r_[rv*(np.sin(angle/2)/angle if angle > 1e-9 else .5), np.cos(angle/2)]
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = m[:3, 3].tolist()
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q.tolist()
    return t


def image_message(array, encoding, frame, stamp):
    m = Image()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = array.shape[:2]
    m.encoding, m.step = encoding, array.strides[0]
    m.data = byte_array('B',array.tobytes())
    return m



class SyntheticCameras(Node):
    def __init__(self, use_robot_tf=True, node_name="synthetic_dental_camera", jaw_localization="colour_edges"):
        super().__init__(node_name)
        # Bound rendering latency while MoveIt and TF processing share the CPU.
        cv2.setNumThreads(1)
        self.moveit = use_robot_tf
        self.jaw = matrix([.54, .01, 0], [0, 0, np.sin(.025), np.cos(.025)])
        self.optical = matrix([-.03113, -.09924, .02460], [-.002221, -.002155, -.003637, .999989])
        u, _, v = np.linalg.svd(self.optical[:3, :3])
        self.optical[:3, :3] = u@v
        description = Path(get_package_share_directory("dental_description"))
        workcell = self.declare_parameter("workcell_config", str(description/"config/workcell.sim.yaml")).value
        geometry_file = self.declare_parameter("tool_geometry_file", str(description/"config/tool_geometry.yaml")).value
        perception_file = self.declare_parameter("perception_config", str(Path(get_package_share_directory("dental_perception"))/"config/perception.yaml")).value
        scene = yaml.safe_load(Path(workcell).read_text())["dental_workcell"]["ros__parameters"]
        objects=scene["objects"]
        perception = yaml.safe_load(Path(perception_file).read_text())["perception"]["ros__parameters"]
        self.teeth = objects["jaw_model"]["frames"]
        table = objects["tabletop"]
        self.mat = objects.get("fixture_mat") if "fixture_mat" in scene["object_ids"] else None
        if self.mat and self.mat["enabled"]:
            self.jaw[2,3]=self.mat["position_m"][2]+self.mat["dimensions_m"][2]/2
        else:
            self.mat = None
            self.jaw[2,3]=table["position_m"][2]+table["dimensions_m"][2]/2
        self.jaw_method=self.declare_parameter("jaw_localization",jaw_localization).value
        self.table_z = table["position_m"][2]+table["dimensions_m"][2]/2
        self.table = matrix(table["position_m"], table["orientation_xyzw"])
        self.table_dimensions = table["dimensions_m"]
        self.markers = []
        if self.jaw_method=="aruco":
            yaw = perception["jaw_yaw_offset_rad"]
            jaw_from_layout = matrix([0, 0, 0], [0, 0, -np.sin(yaw/2), np.cos(yaw/2)])
            for i, pos, angle in zip(perception["marker_ids"], np.array(perception["marker_positions_m"]).reshape(4, 3), perception["marker_yaws_rad"]):
                self.markers.append((i, jaw_from_layout@matrix(pos, [0, 0, np.sin(angle/2), np.cos(angle/2)])))
            self.marker_size = perception["marker_size_m"]
            self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
            self.marker_images = {i: (cv2.aruco.generateImageMarker(self.dictionary, i, 200) if hasattr(cv2.aruco, "generateImageMarker")
                                     else cv2.aruco.drawMarker(self.dictionary, i, 200)) for i, _ in self.markers}
        self.tool = self.jaw@matrix([0, .005, .376], [1, 0, 0, 0])@np.linalg.inv(self.optical)
        self.near_visits = 0
        self.scenario = self.declare_parameter("scenario", "persistent").value
        if self.scenario not in ("persistent", "clean"):
            raise ValueError("scenario must be persistent or clean")
        self.send_depth, self.send_rgb, self.send_markers = True, True, True
        # Preserve the optical field of view with compact synthetic frames.
        # Live camera resolution/intrinsics always come from its CameraInfo.
        self.width, self.height, self.focal = 320, 240, 300.
        self.k = np.array([[self.focal, 0, self.width/2], [0, self.focal, self.height/2], [0, 0, 1.]])
        yy, xx = np.indices((self.height, self.width))
        self.rays = np.stack(((xx-self.width/2)/self.focal, (yy-self.height/2)/self.focal, np.ones_like(xx)), axis=2)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        # Reliable, short history prevents large synthetic RGB-D frames losing fragments.
        qos=QoSProfile(depth=1)
        self.rgb_pub = self.create_publisher(Image, "/camera/camera/color/image_raw", qos)
        self.depth_pub = self.create_publisher(Image, "/camera/camera/aligned_depth_to_color/image_raw", qos)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera/color/camera_info", qos)
        static = []
        geometry = yaml.safe_load(Path(geometry_file).read_text())
        self.tool_from_brush=(matrix_rpy(geometry['mount']['xyz_m'],geometry['mount']['rpy_rad'])@
                              matrix_rpy(geometry['brush']['tip_xyz_m'],geometry['brush']['tip_rpy_rad']))
        link = matrix(geometry["wrist_camera"]["xyz_m"], geometry["wrist_camera"]["quaternion_xyzw"])
        if not use_robot_tf:
            static.extend([transform_message("tool0", "camera_color_optical_frame", self.optical, self.get_clock().now().to_msg()),
                           transform_message("tool0", "camera_link", link, self.get_clock().now().to_msg()),
                           transform_message("tool0", "dental_brush_tip", self.tool_from_brush, self.get_clock().now().to_msg())])
        else:
            static.append(transform_message("camera_link", "camera_color_optical_frame", np.linalg.inv(link)@self.optical, self.get_clock().now().to_msg()))
        self.static.sendTransform(static)
        self.timer = self.create_timer(.2, self.publish)
        # Mock UR hardware leaves its F/T broadcaster inactive. Supply a neutral
        # sensor only in this synthetic-camera node so the normal simulation can
        # exercise the positive force guard without a physical sensor.
        self.unloaded_wrench_pub = self.create_publisher(
            WrenchStamped, "/force_torque_sensor_broadcaster/ft_data", 10)
        self.unloaded_wrench_timer = self.create_timer(.02, self.publish_unloaded_wrench)

    def publish_unloaded_wrench(self):
        message = WrenchStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "tool0_controller"
        self.unloaded_wrench_pub.publish(message)

    def info(self, stamp):
        message = CameraInfo()
        message.header.frame_id, message.header.stamp = "camera_color_optical_frame", stamp
        message.width, message.height = self.width, self.height
        message.k = self.k.ravel().tolist()
        message.d, message.distortion_model = [0.]*5, "plumb_bob"
        return message

    def polygon(self, pose, half):
        hx, hy = (half, half) if np.isscalar(half) else half
        points = np.array([[-hx, hy, 0], [hx, hy, 0], [hx, -hy, 0], [-hx, -hy, 0]])@pose[:3, :3].T+pose[:3, 3]
        if np.min(points[:, 2]) <= .01:
            return None
        pixels = cv2.projectPoints(points, np.zeros(3), np.zeros(3), self.k, np.zeros(5))[0].reshape(4, 2)
        if not np.isfinite(pixels).all() or np.max(np.abs(pixels)) > 10000:
            return None
        return pixels.astype(np.float32)

    def paint_depth(self, depth, polygon, pose):
        mask = np.zeros(depth.shape, np.uint8)
        cv2.fillConvexPoly(mask, np.round(polygon).astype(np.int32), 255)
        yy, xx = np.where(mask)
        normal = pose[:3, 2]
        # Avoid threaded BLAS dispatch for these small per-pixel dot products.
        denominator = np.sum(self.rays[yy, xx]*normal, axis=1)
        z = np.divide(normal@pose[:3, 3], denominator, out=np.zeros(len(xx)), where=np.abs(denominator)>1e-9)
        valid = (z > 0) & (~np.isfinite(depth[yy, xx]) | (z <= depth[yy, xx]+.0001))
        yy, xx = yy[valid], xx[valid]
        depth[yy, xx] = z[valid]
        return yy, xx

    def render(self, camera_from_base):
        image = np.full((self.height, self.width, 3), 180, np.uint8)
        depth = np.full((self.height, self.width), np.nan, np.float32)
        base_from_camera = np.linalg.inv(camera_from_base)
        directions = self.rays@base_from_camera[:3, :3].T
        denominator = directions[:, :, 2]
        z = np.divide(self.table_z-base_from_camera[2, 3], denominator,
                      out=np.zeros_like(denominator), where=np.abs(denominator)>1e-9)
        world = directions*z[:, :, None]+base_from_camera[:3, 3]
        table_points = (world-self.table[:3, 3])@self.table[:3, :3]
        valid = (z>0)&(np.abs(table_points[:, :, 0])<=self.table_dimensions[0]/2)&(np.abs(table_points[:, :, 1])<=self.table_dimensions[1]/2)
        depth[valid] = z[valid]
        if self.mat:
            mat_pose=camera_from_base@matrix(self.mat["position_m"],self.mat["orientation_xyzw"])
            dims=np.array(self.mat["dimensions_m"])
            mat_pose[:3,3]+=mat_pose[:3,2]*dims[2]/2
            polygon=self.polygon(mat_pose,dims[:2]/2)
            if polygon is not None:
                yy,xx=self.paint_depth(depth,polygon,mat_pose)
                image[yy,xx]=24
        if self.send_markers and self.jaw_method=="aruco":
            for i, jaw_from_marker in self.markers:
                pose = camera_from_base@self.jaw@jaw_from_marker
                backing = self.polygon(pose, .0415)
                encoded = self.polygon(pose, self.marker_size/2)
                if backing is None or encoded is None:
                    continue
                yy, xx = self.paint_depth(depth, backing, pose)
                image[yy, xx] = 245
                homography = cv2.getPerspectiveTransform(np.float32([[0, 0], [199, 0], [199, 199], [0, 199]]), encoded)
                warped = cv2.warpPerspective(self.marker_images[i], homography, (self.width, self.height),
                                             flags=cv2.INTER_NEAREST, borderValue=255)
                yy, xx = self.paint_depth(depth, encoded, pose)
                image[yy, xx] = warped[yy, xx, None]
        # v12's main plate is 188 x 53.7 mm with its flat top at CAD Z=5 mm.
        base_pose=camera_from_base@self.jaw@matrix([0,0,.005],[0,0,0,1])
        base_polygon=self.polygon(base_pose,(.094,.02685))
        if base_polygon is not None:
            yy,xx=self.paint_depth(depth,base_polygon,base_pose)
            image[yy,xx]=240
        if self.send_markers and self.jaw_method=="colour_edges":
            # Independent edge-aligned fixture: 5 mm orange perimeter and a
            # 15 mm green L at CAD front-left. Teeth are painted last.
            strips=[(-.094,-.089,-.02685,.02685),(-.094,-.006,-.02685,-.02185),
                    (.006,.094,-.02685,-.02185),
                    (.089,.094,-.02685,.02685),(-.094,-.022,.02185,.02685),
                    (.022,.094,.02185,.02685)]
            strips += [(-.094,-.079,.02185,.02685),(-.094,-.089,.01185,.02685)]
            for index,(x0,x1,y0,y1) in enumerate(strips):
                pose=camera_from_base@self.jaw@matrix([(x0+x1)/2,(y0+y1)/2,.005],[0,0,0,1])
                polygon=self.polygon(pose,((x1-x0)/2,(y1-y0)/2))
                if polygon is not None:
                    yy,xx=self.paint_depth(depth,polygon,pose)
                    image[yy,xx]=(0,180,0) if index>=6 else (0,110,255)
        for name, data in self.teeth.items():
            pose = camera_from_base@self.jaw@matrix(data["position_m"], data["orientation_xyzw"])
            polygon = self.polygon(pose, .003)
            if polygon is None:
                continue
            yy, xx = self.paint_depth(depth, polygon, pose)
            image[yy, xx] = 240
            blemish = name == "tooth_05" and (self.scenario == "persistent" or
                       (self.scenario == "clears" and self.near_visits == 0))
            if blemish:
                centre = np.round(polygon.mean(axis=0)).astype(int)
                cv2.circle(image, tuple(centre), 2, (8, 8, 8), -1)
        return image, depth

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        if not self.moveit:
            self.dynamic.sendTransform(transform_message("base_link", "tool0", self.tool, stamp))
            camera_from_base = np.linalg.inv(self.tool@self.optical)
        else:
            try:
                t = self.buffer.lookup_transform("camera_color_optical_frame", "base_link", Time())
                p, q = t.transform.translation, t.transform.rotation
                camera_from_base = matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
                stamp = t.header.stamp
            except Exception:
                return
        image, depth = self.render(camera_from_base)
        if self.send_rgb:
            self.rgb_pub.publish(image_message(image, "bgr8", "camera_color_optical_frame", stamp))
        if self.send_depth:
            millimetres = np.nan_to_num(depth*1000, nan=0).clip(0, 65535).astype(np.uint16)
            self.depth_pub.publish(image_message(millimetres, "16UC1", "camera_color_optical_frame", stamp))
        self.info_pub.publish(self.info(stamp))


def main():
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=6)
    try:
        node = SyntheticCameras()
        # TF ingestion must continue while a full-resolution image is rendered.
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown(timeout_sec=3)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
