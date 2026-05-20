import cv2
import cv_bridge
import message_filters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D

# Global lookup dictionary mapping YOLO class IDs to armor label names
CLASS_NAMES = {
    0: 'blue_armor',
    1: 'grey_armor',
    2: 'purple_armor',
    3: 'red_armor',
    4: 'robot',
}


class BboxWithDistance(Node):
    """
    Visual debugging node for the autonomous vision pipeline.

    Subscribes to synchronized streams of raw images, YOLO detections with depth,
    and the optimal target selected by the strategy node. Produces three distinct
    output image channels for modular inspection:

        /yolov8_processed/all        - All detections (green)
        /yolov8_processed/optimal    - Optimal target only (red)
        /yolov8_processed/ballistics - Optimal target + ballistic correction overlay

    Color scheme:
        Green  -> all detections channel
        Red    -> optimal target (bbox, dot, text)
        Yellow -> gimbal aim point with gravity compensation
    """

    QUEUE_SIZE = 10

    # RGB color definitions (image encoding is rgb8)
    COLOR_ALL     = (0, 255, 0)    # Green  - all detections
    COLOR_OPTIMAL = (255, 0, 0)    # Red    - optimal target
    COLOR_AIM     = (255, 0, 0)    # Red    - center of target bbox
    COLOR_GIMBAL  = (255, 255, 0)  # Yellow - corrected gimbal aim point
    BBOX_THICKNESS = 2

    def __init__(self):
        super().__init__('ballistic_viewer')
        self._bridge = cv_bridge.CvBridge()

        # =====================================================================
        # 1. ROS2 PARAMETER DECLARATION
        # =====================================================================
        # All physical and optical constants are exposed as ROS2 parameters
        # to allow runtime tuning without recompilation.

        self.declare_parameter('bullet_speed', 12.0)
        # Projectile muzzle velocity [m/s]

        self.declare_parameter('gravity', 9.81)
        # Gravitational acceleration [m/s^2]

        self.declare_parameter('pixel_scale_factor', 800.0)
        # Proxy for camera focal length fy [px].
        # TODO: replace with dynamic read from sensor_msgs/CameraInfo.

        self.declare_parameter('yolo_width', 640.0)
        self.declare_parameter('yolo_height', 480.0)
        # Nominal resolution of the YOLO inference model [px].
        # Used to remap detection coordinates to the actual frame size.

        self.declare_parameter('x_offset', 0.0)
        self.declare_parameter('y_offset', 0.0)
        # Mechanical offset between camera optical center and firing axis [px].
        # Set to 0.0 when replaying rosbags; tune on physical hardware.

        self.BULLET_SPEED        = self.get_parameter('bullet_speed').value
        self.GRAVITY             = self.get_parameter('gravity').value
        self.PIXEL_SCALE_FACTOR  = self.get_parameter('pixel_scale_factor').value
        self.YOLO_WIDTH          = self.get_parameter('yolo_width').value
        self.YOLO_HEIGHT         = self.get_parameter('yolo_height').value
        self.X_OFFSET            = self.get_parameter('x_offset').value
        self.Y_OFFSET            = self.get_parameter('y_offset').value

        # =====================================================================
        # 2. PUBLISHERS
        # =====================================================================
        # Three independent image streams for modular debugging.

        self._pub_all       = self.create_publisher(Image, '/yolov8_processed/all',        self.QUEUE_SIZE)
        self._pub_optimal   = self.create_publisher(Image, '/yolov8_processed/optimal',     self.QUEUE_SIZE)
        self._pub_ballistic = self.create_publisher(Image, '/yolov8_processed/ballistics',  self.QUEUE_SIZE)

        # =====================================================================
        # 3. SYNCHRONIZED SUBSCRIPTIONS
        # =====================================================================
        # ApproximateTimeSynchronizer tolerates small timestamp differences
        # introduced by processing latency in the filter node.

        self._sub_detections = message_filters.Subscriber(
            self, Detection2DArray, '/detections_output/with_pose')
        self._sub_image = message_filters.Subscriber(
            self, Image, '/image')
        self._sub_optimal = message_filters.Subscriber(
            self, Detection2D, '/detections_output/optimal_target')

        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._sub_detections, self._sub_image, self._sub_optimal],
            self.QUEUE_SIZE, slop=0.1)
        self._sync.registerCallback(self.detections_callback)

    # =========================================================================
    # BALLISTIC MODEL
    # =========================================================================

    def calculate_pixel_drop(self, distance_z: float) -> int:
        """
        Estimates the vertical pixel offset needed to compensate for gravity.

        Given the depth of the target, computes how many pixels above the
        target center the gimbal must aim so that the projectile lands on it.

        Physics:
            t          = distance_z / bullet_speed        (time of flight)
            drop_m     = 0.5 * g * t^2                   (metric drop)
            drop_px    = drop_m * fy / distance_z        (pinhole projection)

        Args:
            distance_z: Depth of the target from the camera [m].

        Returns:
            Vertical pixel offset (positive = upward correction).
        """
        if distance_z <= 0:
            return 0

        t         = distance_z / self.BULLET_SPEED
        drop_m    = 0.5 * self.GRAVITY * (t ** 2)
        drop_px   = (drop_m * self.PIXEL_SCALE_FACTOR) / distance_z

        return int(drop_px)

    # =========================================================================
    # MAIN CALLBACK
    # =========================================================================

    def detections_callback(self,
                            detections_msg: Detection2DArray,
                            img_msg: Image,
                            optimal_msg: Detection2D) -> None:
        """
        Processes one synchronized frame and publishes the three output channels.

        NOTE ON CAMERA ORIENTATION:
        The Intel RealSense was physically mounted upside-down on the gimbal.
        The rosbag was therefore recorded upside-down. Since this node is used
        to replay and visualize that data, the flip correction is intentionally
        disabled here (cv2_img_flip = cv2_img). On physical hardware with a
        correctly oriented camera, restore: cv2_img_flip = cv2.flip(cv2_img, -1)
        and re-enable X_OFFSET / Y_OFFSET calibration.
        """

        # Convert ROS Image to OpenCV numpy array
        cv2_img      = self._bridge.imgmsg_to_cv2(img_msg)
        cv2_img_flip = cv2_img   # No flip needed for rosbag replay

        img_h, img_w = cv2_img_flip.shape[:2]

        # Independent copies for each output channel
        img_all        = cv2_img_flip.copy()
        img_optimal    = cv2_img_flip.copy()
        img_ballistic  = cv2_img_flip.copy()

        # Optimal target reference coordinates (from strategy node)
        opt_x = optimal_msg.bbox.center.position.x
        opt_y = optimal_msg.bbox.center.position.y

        # Scale factors: map YOLO inference resolution -> actual frame resolution
        scale_x = img_w / self.YOLO_WIDTH
        scale_y = img_h / self.YOLO_HEIGHT

        for detection in detections_msg.detections:

            # --- Unpack and rescale detection ---
            cx     = detection.bbox.center.position.x * scale_x
            cy     = detection.bbox.center.position.y * scale_y
            width  = detection.bbox.size_x * scale_x
            height = detection.bbox.size_y * scale_y
            dist_z = detection.results[0].pose.pose.position.z

            # Bounding box corners
            min_pt = (round(cx - width  / 2.0), round(cy - height / 2.0))
            max_pt = (round(cx + width  / 2.0), round(cy + height / 2.0))

            # Label and confidence
            label_id  = int(detection.results[0].hypothesis.class_id)
            label     = CLASS_NAMES.get(label_id, str(label_id))
            score     = detection.results[0].hypothesis.score
            label_txt = f'{label} {score:.2f}'
            coord_txt = f'x:{cx:.0f} y:{cy:.0f} z:{dist_z:.2f}m'

            # ----------------------------------------------------------------
            # Channel 1 — /all  (green)
            # Shows every detection for baseline YOLO accuracy inspection.
            # ----------------------------------------------------------------
            cv2.rectangle(img_all, min_pt, max_pt, self.COLOR_ALL, self.BBOX_THICKNESS)
            cv2.putText(img_all, label_txt,  (min_pt[0], max_pt[1] + 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, self.COLOR_ALL, 1, cv2.LINE_AA)
            cv2.putText(img_all, coord_txt,  (min_pt[0], max_pt[1] + 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, self.COLOR_ALL, 1, cv2.LINE_AA)

            # ----------------------------------------------------------------
            # Check if this detection is the optimal target
            # ----------------------------------------------------------------
            is_optimal = abs(cx - opt_x) < 0.001 and abs(cy - opt_y) < 0.001

            if is_optimal:

                # ------------------------------------------------------------
                # Channel 2 — /optimal  (red)
                # Highlights the target selected by the strategy node.
                # ------------------------------------------------------------
                cv2.rectangle(img_optimal, min_pt, max_pt, self.COLOR_OPTIMAL, self.BBOX_THICKNESS)
                cv2.putText(img_optimal, f'TARGET {label_txt}', (min_pt[0], max_pt[1] + 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, self.COLOR_OPTIMAL, 1, cv2.LINE_AA)
                cv2.putText(img_optimal, coord_txt, (min_pt[0], max_pt[1] + 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, self.COLOR_OPTIMAL, 1, cv2.LINE_AA)

                # ------------------------------------------------------------
                # Channel 3 — /ballistics  (red + yellow)
                # Adds ballistic correction overlay on top of the optimal target.
                #
                #   Red dot    -> center of the target bbox (where we want to hit)
                #   Yellow dot -> corrected gimbal aim point (aim here to hit red)
                #
                # The gimbal must point ABOVE the target by `pixel_drop` pixels
                # to compensate for gravitational bullet drop.
                # ------------------------------------------------------------
                cv2.rectangle(img_ballistic, min_pt, max_pt, self.COLOR_OPTIMAL, self.BBOX_THICKNESS)

                # Target center (red)
                target_pt = (int(cx), int(cy))
                cv2.circle(img_ballistic, target_pt, 5, self.COLOR_AIM, -1)

                # Gimbal aim point: above target by pixel_drop (yellow)
                pixel_drop = self.calculate_pixel_drop(dist_z)
                aim_pt = (int(cx), int(cy) - pixel_drop)
                cv2.circle(img_ballistic, aim_pt, 5, self.COLOR_GIMBAL, -1)

                # Telemetry label (yellow, below bbox)
                drop_txt = f'DROP: {pixel_drop}px | Dist: {dist_z:.2f}m'
                cv2.putText(img_ballistic, drop_txt, (min_pt[0], max_pt[1] + 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, self.COLOR_GIMBAL, 1, cv2.LINE_AA)

        # Publish all three channels
        self._pub_all.publish(
            self._bridge.cv2_to_imgmsg(img_all, encoding=img_msg.encoding))
        self._pub_optimal.publish(
            self._bridge.cv2_to_imgmsg(img_optimal, encoding=img_msg.encoding))
        self._pub_ballistic.publish(
            self._bridge.cv2_to_imgmsg(img_ballistic, encoding=img_msg.encoding))


def main():
    rclpy.init()
    rclpy.spin(BboxWithDistance())
    rclpy.shutdown()


if __name__ == '__main__':
    main()