#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np

# ---------------------------------------------------------------
# Camera Topics
# ---------------------------------------------------------------

IMAGE_TOPIC   = '/camera/image_raw'
CAMINFO_TOPIC = '/camera/camera_info'

# ---------------------------------------------------------------
# False-positive combat fnc
# ---------------------------------------------------------------

MIN_CONSECUTIVE_FRAMES = 3
MAX_PLAUSIBLE_DISTANCE = 100.0


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        # QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # ArUco setup
        self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create()

        self.aruco_params.errorCorrectionRate = 0.3
        self.aruco_params.minMarkerPerimeterRate = 0.05
        self.aruco_params.polygonalApproxAccuracyRate = 0.03
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        # Marker parameters
        self.marker_size = 0.5

        # CV Bridge
        self.bridge = CvBridge()

        # Camera intrinsics
        self.camera_matrix = None
        self.dist_coeffs = np.zeros(5)
        self.camera_info_received = False

        # --- Temporal consistency tracking ---
        self.detection_history = {}  # marker_id -> consecutive frame count

        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            IMAGE_TOPIC,
            self.image_callback,
            qos_profile
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            CAMINFO_TOPIC,
            self.camera_info_callback,
            qos_profile
        )

        # Publishers
        self.pose_pub = self.create_publisher(PoseStamped, '/aruco/pose', 10)
        self.debug_image_pub = self.create_publisher(Image, '/aruco/debug_image', 10)

        self.frame_count = 0

        self.get_logger().info('Robust ArUco Detector Started (with false-positive filtering)!')
        self.get_logger().info(f'Marker size: {self.marker_size}m')
        self.get_logger().info(f'Image topic:  {IMAGE_TOPIC}')
        self.get_logger().info(f'CamInfo topic: {CAMINFO_TOPIC}')
        self.get_logger().info(
            f'Filtering: min_consecutive={MIN_CONSECUTIVE_FRAMES}, '
            f'max_plausible_dist={MAX_PLAUSIBLE_DISTANCE}m'
        )

    def add_image_noise(self, image):
        # Gaussian noise (sensor thermal noise)
        gaussian = np.random.normal(0, 8.0, image.shape).astype(np.float32)
        noisy = np.clip(image.astype(np.float32) + gaussian, 0, 255).astype(np.uint8)

        #  Salt & pepper (dead pixels, bit errors)
        sp_mask = np.random.random(noisy.shape[:2])
        noisy[sp_mask < 0.002] = 0    # pepper
        noisy[sp_mask > 0.998] = 255  # salt

        #  Motion blur (drone vibration / rolling shutter)
        if np.random.random() < 0.3:   # 30% of frames
            kernel_size = np.random.choice([3, 5])
            angle = np.random.uniform(0, 180)
            kernel = self._motion_blur_kernel(kernel_size, angle)
            noisy = cv2.filter2D(noisy, -1, kernel)

        #  JPEG compression artifacts (lossy onboard encoding)
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), np.random.randint(70, 95)]
        _, enc = cv2.imencode('.jpg', noisy, encode_param)
        noisy = cv2.imdecode(enc, 1)

        return noisy

    def _motion_blur_kernel(self, size, angle):
        kernel = np.zeros((size, size))
        kernel[size // 2, :] = 1.0
        M = cv2.getRotationMatrix2D((size / 2, size / 2), angle, 1)
        kernel = cv2.warpAffine(kernel, M, (size, size))
        return kernel / kernel.sum()

    def camera_info_callback(self, msg):
        """Extract camera intrinsics"""
        if not self.camera_info_received:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            if len(msg.d) > 0:
                self.dist_coeffs = np.array(msg.d)
            self.camera_info_received = True
            self.get_logger().info('Camera intrinsics received!')

    def image_callback(self, msg):
        """Process images for ArUco detection"""
        self.frame_count += 1

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            if cv_image is None or cv_image.size == 0:
                return

            # This line will add noises to the image coming from the source
            # cv_image = self.add_image_noise(cv_image)

            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

            corners, ids, rejected = cv2.aruco.detectMarkers(
                gray,
                self.aruco_dict,
                parameters=self.aruco_params
            )

            debug_image = cv_image.copy()
            seen_ids = set()

            if ids is not None and len(ids) > 0:
                cv2.aruco.drawDetectedMarkers(debug_image, corners, ids)

                if self.camera_info_received and self.camera_matrix is not None:
                    for i in range(len(ids)):
                        marker_id = int(ids[i][0])
                        marker_corners = corners[i]

                        rvecs, tvecs, _objPoints = cv2.aruco.estimatePoseSingleMarkers(
                            marker_corners,
                            self.marker_size,
                            self.camera_matrix,
                            self.dist_coeffs
                        )

                        rvec = rvecs[0]
                        tvec = tvecs[0]
                        x, y, z = tvec[0]

                        # --- Reject physically implausible detections outright ---
                        if z <= 0 or z > MAX_PLAUSIBLE_DISTANCE:
                            self.get_logger().warn(
                                f'Rejected implausible detection: ID={marker_id}, Z={z:.2f}m'
                            )
                            continue

                        # This marker passed the distance sanity check, so count it
                        # towards its consecutive-frame streak.
                        seen_ids.add(marker_id)
                        self.detection_history[marker_id] = \
                            self.detection_history.get(marker_id, 0) + 1

                        if self.detection_history[marker_id] < MIN_CONSECUTIVE_FRAMES:
                            # Not confirmed yet - show as unconfirmed on debug image,
                            # but don't publish pose or log it as a real detection.
                            cv2.putText(
                                debug_image,
                                f"ID:{marker_id} unconfirmed",
                                (10, 30 + i * 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2
                            )
                            continue

                        # --- Confirmed detection: draw axes, text, publish pose ---
                        try:
                            cv2.aruco.drawAxis(
                                debug_image,
                                self.camera_matrix,
                                self.dist_coeffs,
                                rvec, tvec,
                                self.marker_size * 0.5
                            )
                        except Exception:
                            try:
                                cv2.drawFrameAxes(
                                    debug_image,
                                    self.camera_matrix,
                                    self.dist_coeffs,
                                    rvec, tvec,
                                    self.marker_size * 0.5
                                )
                            except Exception:
                                pass

                        text = f"ID:{marker_id} Dist:{z:.2f}m"
                        cv2.putText(debug_image, text, (10, 30 + i * 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

                        if self.frame_count % 30 == 0:
                            self.get_logger().info(
                                f'Marker {marker_id}: X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m'
                            )

                        self.publish_pose(marker_id, rvec, tvec, msg.header.stamp)
                else:
                    if self.frame_count % 60 == 0:
                        self.get_logger().warn('Markers detected but no camera calibration yet')
            else:
                if self.frame_count % 60 == 0:
                    self.get_logger().info('No ArUco markers detected')

            # --- Reset streak counters for markers not confirmed-seen this frame ---
            for mid in list(self.detection_history.keys()):
                if mid not in seen_ids:
                    self.detection_history[mid] = 0

            try:
                debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
                debug_msg.header = msg.header
                self.debug_image_pub.publish(debug_msg)
            except Exception as e:
                self.get_logger().error(f'Error publishing debug image: {e}')

        except Exception as e:
            self.get_logger().error(f'Error in image callback: {e}')

    def publish_pose(self, marker_id, rvec, tvec, timestamp):
        """Publish marker pose"""
        try:
            pose_msg = PoseStamped()
            pose_msg.header.stamp = timestamp
            pose_msg.header.frame_id = 'camera_link'

            tvec_flat = tvec.flatten()
            pose_msg.pose.position.x = float(tvec_flat[0])
            pose_msg.pose.position.y = float(tvec_flat[1])
            pose_msg.pose.position.z = float(tvec_flat[2])

            rvec_flat = rvec.flatten()
            rotation_matrix, _ = cv2.Rodrigues(rvec_flat)
            quat = self.rotation_matrix_to_quaternion(rotation_matrix)

            pose_msg.pose.orientation.x = float(quat[0])
            pose_msg.pose.orientation.y = float(quat[1])
            pose_msg.pose.orientation.z = float(quat[2])
            pose_msg.pose.orientation.w = float(quat[3])

            self.pose_pub.publish(pose_msg)
        except Exception as e:
            self.get_logger().error(f'Error publishing pose: {e}')

    def rotation_matrix_to_quaternion(self, R):
        """Convert rotation matrix to quaternion"""
        trace = np.trace(R)

        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s

        return np.array([x, y, z, w])


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()