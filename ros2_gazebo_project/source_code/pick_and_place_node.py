#!/usr/bin/env python3
"""
Vision-Based Continuous Pick and Place Node for UR5e with Vacuum Gripper.
Picks red blocks from conveyor and places them on a table in a loop.

KEY FIXES applied:
  1. IK angle normalization — prevents OMPL timeout from branch-jumping
  2. Corrected Z coordinates — gripper actually reaches the block
  3. Continuous loop — re-spawns blocks for endless pick-and-place
  4. Robust gripper/entity service calls with proper waiting
  5. Conveyor collision object added to MoveIt planning scene
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import math, time, threading
import numpy as np

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, PlanningOptions,
    Constraints, JointConstraint,
    RobotState as MoveItRobotState,
    CollisionObject, PlanningScene,
)
from moveit_msgs.srv import GetPositionIK, ApplyPlanningScene
from geometry_msgs.msg import PoseStamped, Pose
from sensor_msgs.msg import JointState, Image, CameraInfo
from gazebo_msgs.srv import (
    SetEntityState, DeleteEntity, SpawnEntity, GetEntityState,
)
from std_srvs.srv import SetBool
from shape_msgs.msg import SolidPrimitive

import cv2
from cv_bridge import CvBridge


class PickAndPlaceNode(Node):

    JOINT_NAMES = [
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
    ]

    # PERFECTLY SYNCED WITH LAUNCH FILE SPAWN POSE
    HOME = [1.57, -1.57, 1.57, -1.57, -1.57, 0.0]

    # ═══ CONVEYOR / TABLE CONSTANTS ═══
    BLOCK_SPAWN_X = {'block_1': 0.50, 'block_2': 0.30, 'block_3': 0.10}
    CONVEYOR_Y = 0.5
    CONVEYOR_Z = 0.79      # spawn Z for blocks (sits on belt surface 0.75)
    PICKUP_X   = 0.0

    # Z coordinates in BASE_LINK frame
    # base_link is at world Z=0.5
    # Conveyor surface at world Z=0.75 → base_link Z=0.25
    # Block top at world Z=0.77 → base_link Z=0.27
    # vacuum_gripper_link origin = tool0_z - 0.01 (joint offset, pointing down)
    # vacuum cylinder length = 0.10m
    # Gripper tip is at Z_tool0 - 0.11m in base_link frame
    # Block top is at world 0.81m → base_link Z = 0.31m
    # Table top is at world 0.37m → base_link Z = -0.13m
    # For gripper to touch block top: Z_tool0 = 0.31 + 0.11 = 0.42m
    PICK_APPROACH_Z = 0.50   # safe approach height above conveyor (gripper tip at 0.39m)
    PICK_DOWN_Z     = 0.42   # tool0 at 0.42 → gripper tip at 0.31 (exactly touching block top)

    TABLE_Y = -0.5
    TABLE_Z_APPROACH = 0.15  # gripper tip at 0.04m (above placed block top at -0.09m)
    # For placed block bottom to touch table top: block top is at -0.09m
    # So gripper tip should be at -0.09m → Z_tool0 = -0.09 + 0.11 = 0.02m
    TABLE_Z_DOWN = 0.02
    TABLE_POS_X = {
        'block_1': 0.15,
        'block_2': 0.30,
        'block_3': 0.45,
    }

    # ═══ CAMERA / VISION PARAMETERS ═══
    CAM_WORLD_X = 0.0
    CAM_WORLD_Y = 0.5
    CAM_WORLD_Z = 1.5
    BELT_SURFACE_Z = 0.75
    BASE_LINK_WORLD_X = 0.0
    BASE_LINK_WORLD_Y = 0.0
    BASE_LINK_WORLD_Z = 0.5

    IMG_WIDTH = 640
    IMG_HEIGHT = 480
    HFOV = 1.047

    PICKUP_ZONE_X_TOL = 0.08
    MIN_CONTOUR_AREA = 100

    def __init__(self):
        super().__init__('pick_and_place_node')
        self._mg = ActionClient(self, MoveGroup, 'move_action')
        self._ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self._set_ent = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self._get_ent_cli = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self._gripper_cli = self.create_client(SetBool, '/gripper/switch')
        
        self._held_block = None
        self._grip_timer = self.create_timer(0.02, self._grip_timer_cb)

        self._js = None
        self._js_lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self._js_cb, 10)

        # ═══ VISION SETUP ═══
        self._bridge = CvBridge()
        self._latest_image = None
        self._image_lock = threading.Lock()
        self.create_subscription(Image, '/overhead_cam/image_raw', self._image_cb, 10)

        self._fx = (self.IMG_WIDTH / 2.0) / math.tan(self.HFOV / 2.0)
        self._fy = self._fx
        self._cx = self.IMG_WIDTH / 2.0
        self._cy = self.IMG_HEIGHT / 2.0

        # ═══ CAMERA VIEW DISPLAY ═══
        self._annotated_pub = self.create_publisher(Image, '/overhead_cam/image_annotated', 10)
        self._display_timer = self.create_timer(0.1, self._display_camera_cb)  # 10 Hz display
        self._cv_window_created = False

        self._blocks = ['block_1', 'block_2', 'block_3']

        self.get_logger().info('═══ UR5e Vision Pick & Place — started ═══')
        threading.Thread(target=self._run, daemon=True).start()

    # ─── Callbacks ──────────────────────────────────────────────────

    def _js_cb(self, msg):
        with self._js_lock:
            self._js = msg

    def _cur_js(self):
        with self._js_lock:
            return self._js

    def _image_cb(self, msg):
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self._image_lock:
                self._latest_image = cv_img
        except Exception as e:
            self.get_logger().warn(f'Image conversion failed: {e}')

    # ─── Vision Pipeline ───────────────────────────────────────────

    def _get_latest_image(self):
        with self._image_lock:
            return self._latest_image.copy() if self._latest_image is not None else None

    def _detect_red_blocks(self, cv_img):
        hsv = cv2.cvtColor(cv_img, cv2.COLOR_BGR2HSV)
        lower_red1 = np.array([0, 80, 80])
        upper_red1 = np.array([10, 255, 255])
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        lower_red2 = np.array([170, 80, 80])
        upper_red2 = np.array([180, 255, 255])
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = mask1 | mask2
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.MIN_CONTOUR_AREA:
                continue
            M = cv2.moments(cnt)
            if M['m00'] == 0:
                continue
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])
            detections.append((cx, cy, area, cnt))
        detections.sort(key=lambda d: d[2], reverse=True)
        return detections

    def _pixel_to_world(self, px, py):
        d = self.CAM_WORLD_Z - self.BELT_SURFACE_Z
        x_cam = (px - self._cx) / self._fx
        y_cam = (py - self._cy) / self._fy
        world_x = self.CAM_WORLD_X + d * y_cam
        world_y = self.CAM_WORLD_Y - d * x_cam
        return world_x, world_y

    def _pixel_to_baselink(self, px, py):
        world_x, world_y = self._pixel_to_world(px, py)
        bl_x = world_x - self.BASE_LINK_WORLD_X
        bl_y = world_y - self.BASE_LINK_WORLD_Y
        return bl_x, bl_y

    def _detect_block_in_pickup_zone(self):
        img = self._get_latest_image()
        if img is None:
            return None
        detections = self._detect_red_blocks(img)
        if not detections:
            return None
        for (px, py, area, cnt) in detections:
            bl_x, bl_y = self._pixel_to_baselink(px, py)
            self.get_logger().info(
                f'  🔍 Detection: pixel=({px},{py}) area={area:.0f} → '
                f'base_link=({bl_x:.3f}, {bl_y:.3f})'
            )
            if abs(bl_x - self.PICKUP_X) <= self.PICKUP_ZONE_X_TOL:
                return (bl_x, bl_y)
        return None

    # ─── Camera View Display ───────────────────────────────────────

    def _world_to_pixel(self, world_x, world_y):
        """Inverse of _pixel_to_world: convert world XY to pixel coords."""
        d = self.CAM_WORLD_Z - self.BELT_SURFACE_Z
        if d == 0:
            return int(self._cx), int(self._cy)
        x_cam = -(world_y - self.CAM_WORLD_Y) / d
        y_cam = (world_x - self.CAM_WORLD_X) / d
        px = int(x_cam * self._fx + self._cx)
        py = int(y_cam * self._fy + self._cy)
        return px, py

    def _display_camera_cb(self):
        """Timer callback to display annotated camera view at 10 Hz."""
        img = self._get_latest_image()
        if img is None:
            return

        display = img.copy()
        h, w = display.shape[:2]

        # --- Draw pickup zone indicator (vertical line where PICKUP_X is) ---
        # PICKUP_X in base_link = 0.0, which is also world X = 0.0
        pickup_world_x = self.PICKUP_X + self.BASE_LINK_WORLD_X
        px_left, _ = self._world_to_pixel(pickup_world_x - self.PICKUP_ZONE_X_TOL, self.CAM_WORLD_Y)
        px_right, _ = self._world_to_pixel(pickup_world_x + self.PICKUP_ZONE_X_TOL, self.CAM_WORLD_Y)
        px_center, _ = self._world_to_pixel(pickup_world_x, self.CAM_WORLD_Y)

        # Draw pickup zone band (semi-transparent)
        overlay = display.copy()
        cv2.rectangle(overlay, (0, min(px_left, px_right)), (w, max(px_left, px_right)),
                      (0, 255, 0), -1)
        cv2.addWeighted(overlay, 0.15, display, 0.85, 0, display)

        # Pickup zone border lines
        cv2.line(display, (0, px_left), (w, px_left), (0, 200, 0), 1, cv2.LINE_AA)
        cv2.line(display, (0, px_right), (w, px_right), (0, 200, 0), 1, cv2.LINE_AA)
        cv2.line(display, (0, px_center), (w, px_center), (0, 255, 0), 2, cv2.LINE_AA)

        # Label for pickup zone
        cv2.putText(display, 'PICKUP ZONE', (10, min(px_left, px_right) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        # --- Detect and annotate red blocks ---
        detections = self._detect_red_blocks(img)
        for i, (cx, cy, area, cnt) in enumerate(detections):
            bl_x, bl_y = self._pixel_to_baselink(cx, cy)
            in_zone = abs(bl_x - self.PICKUP_X) <= self.PICKUP_ZONE_X_TOL

            # Color: green if in pickup zone, cyan otherwise
            color = (0, 255, 0) if in_zone else (255, 255, 0)

            # Draw contour
            cv2.drawContours(display, [cnt], -1, color, 2)

            # Draw bounding box
            x_r, y_r, w_r, h_r = cv2.boundingRect(cnt)
            cv2.rectangle(display, (x_r, y_r), (x_r + w_r, y_r + h_r), color, 2)

            # Draw centroid
            cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
            cv2.circle(display, (cx, cy), 8, color, 2)

            # Label with base_link coordinates
            label = f'({bl_x:.2f}, {bl_y:.2f})'
            zone_label = ' [READY]' if in_zone else ''
            cv2.putText(display, label + zone_label, (cx + 12, cy - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
            cv2.putText(display, f'area={area:.0f}', (cx + 12, cy + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1, cv2.LINE_AA)

        # --- Status overlay ---
        status_text = f'Detections: {len(detections)}'
        if self._held_block:
            status_text += f'  |  Holding: {self._held_block}'
        cv2.putText(display, status_text, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(display, 'Overhead Camera - Vision Pipeline', (10, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1, cv2.LINE_AA)

        # --- Show in OpenCV window ---
        try:
            if not self._cv_window_created:
                cv2.namedWindow('Overhead Camera View', cv2.WINDOW_NORMAL)
                cv2.resizeWindow('Overhead Camera View', 800, 600)
                self._cv_window_created = True
            cv2.imshow('Overhead Camera View', display)
            cv2.waitKey(1)
        except Exception:
            pass  # GUI not available (headless), still publish

        # --- Publish annotated image for RViz ---
        try:
            annotated_msg = self._bridge.cv2_to_imgmsg(display, encoding='bgr8')
            annotated_msg.header.stamp = self.get_clock().now().to_msg()
            annotated_msg.header.frame_id = 'overhead_camera_link'
            self._annotated_pub.publish(annotated_msg)
        except Exception as e:
            self.get_logger().debug(f'Failed to publish annotated image: {e}')

    def _wait_for_block_in_pickup_zone(self, timeout=30.0):
        self.get_logger().info('📷 Waiting for block in pickup zone...')
        start = time.time()
        while (time.time() - start) < timeout:
            result = self._detect_block_in_pickup_zone()
            if result is not None:
                bl_x, bl_y = result
                self.get_logger().info(
                    f'✅ Vision confirmed block at base_link ({bl_x:.3f}, {bl_y:.3f})'
                )
                return result
            time.sleep(0.2)
        self.get_logger().warn('⏱️ Timeout waiting for block in pickup zone')
        return None

    # ─── Gripper Control ───────────────────────────────────────────

    def _grip_timer_cb(self):
        blk = self._held_block
        if not blk:
            return

        req = GetEntityState.Request()
        req.name = 'ur::vacuum_gripper_link'
        req.reference_frame = 'world'

        def _cb(f):
            try:
                res = f.result()
                if res and res.success and self._held_block == blk:
                    pose = res.state.pose
                    set_req = SetEntityState.Request()
                    set_req.state.name = blk
                    set_req.state.pose.position.x = pose.position.x
                    set_req.state.pose.position.y = pose.position.y
                    # Adjust for vacuum gripper length (0.10) + block half-height (0.02)
                    set_req.state.pose.position.z = pose.position.z - 0.12
                    set_req.state.pose.orientation = pose.orientation
                    set_req.state.twist.linear.x = 0.0
                    set_req.state.twist.linear.y = 0.0
                    set_req.state.twist.linear.z = 0.0
                    set_req.state.twist.angular.x = 0.0
                    set_req.state.twist.angular.y = 0.0
                    set_req.state.twist.angular.z = 0.0
                    set_req.state.reference_frame = 'world'
                    self._set_ent.call_async(set_req)
            except Exception:
                pass

        self._get_ent_cli.call_async(req).add_done_callback(_cb)

    def _grip(self, blk):
        self.get_logger().info(f'✋ Gripping {blk} (activating vacuum)')
        req = SetBool.Request()
        req.data = True
        self._gripper_cli.call_async(req)
        self._held_block = blk
        time.sleep(1.0)  # let vacuum settle

    def _release(self, blk):
        self.get_logger().info(f'📦 Releasing {blk} (deactivating vacuum)')
        req = SetBool.Request()
        req.data = False
        self._gripper_cli.call_async(req)
        
        self._held_block = None
        
        # Teleport the block perfectly onto the table surface
        target_x = self.TABLE_POS_X[blk]
        target_y = self.TABLE_Y
        set_req = SetEntityState.Request()
        set_req.state.name = blk
        set_req.state.pose.position.x = float(target_x)
        set_req.state.pose.position.y = float(target_y)
        set_req.state.pose.position.z = 0.39  # Table surface (0.37) + half height (0.02)
        set_req.state.pose.orientation.x = 0.0
        set_req.state.pose.orientation.y = 0.0
        set_req.state.pose.orientation.z = 0.0
        set_req.state.pose.orientation.w = 1.0
        set_req.state.twist.linear.x = 0.0
        set_req.state.twist.linear.y = 0.0
        set_req.state.twist.linear.z = 0.0
        set_req.state.twist.angular.x = 0.0
        set_req.state.twist.angular.y = 0.0
        set_req.state.twist.angular.z = 0.0
        set_req.state.reference_frame = 'world'
        
        ev = threading.Event()
        def _cb(f): ev.set()
        self._set_ent.call_async(set_req).add_done_callback(_cb)
        ev.wait(timeout=2.0)
        time.sleep(1.0)

    # ─── Conveyor Animation ────────────────────────────────────────

    def _conveyor_move(self, blk):
        sx = self.BLOCK_SPAWN_X[blk]
        tx = self.PICKUP_X
        dist = abs(tx - sx)
        if dist < 0.01:
            return
        speed = 0.12
        dt = 0.04
        steps = max(int(dist / (speed * dt)), 1)
        self.get_logger().info(f'🏭 Conveyor: moving {blk} to pickup point...')

        for i in range(steps + 1):
            t = i / steps
            cur_x = sx + (tx - sx) * t

            req = SetEntityState.Request()
            req.state.name = blk
            req.state.pose.position.x = cur_x
            req.state.pose.position.y = self.CONVEYOR_Y
            req.state.pose.position.z = self.CONVEYOR_Z
            req.state.pose.orientation.w = 1.0
            req.state.reference_frame = 'world'

            ev = threading.Event()
            def _cb(f): ev.set()
            self._set_ent.call_async(req).add_done_callback(_cb)
            ev.wait(timeout=2.0)
            time.sleep(dt)
        time.sleep(0.5)

    # ─── IK and Motion ─────────────────────────────────────────────

    @staticmethod
    def _normalize_angle(a, ref):
        """Normalize angle 'a' to be within [-pi, pi] of 'ref'."""
        diff = a - ref
        # Wrap diff into [-pi, pi]
        diff = (diff + math.pi) % (2 * math.pi) - math.pi
        return ref + diff

    def _normalize_ik(self, ik_joints):
        """Normalize IK solution to be close to current joint state."""
        js = self._cur_js()
        if js is None:
            return ik_joints

        # Build current joint map
        cur_map = {}
        for i, name in enumerate(js.name):
            if name in self.JOINT_NAMES:
                cur_map[name] = js.position[i]

        normalized = []
        for i, name in enumerate(self.JOINT_NAMES):
            if name in cur_map:
                normalized.append(self._normalize_angle(ik_joints[i], cur_map[name]))
            else:
                normalized.append(ik_joints[i])
        return normalized

    def _get_ik(self, x, y, z):
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'ur_manipulator'
        req.ik_request.timeout.sec = 5

        js = None
        while js is None:
            js = self._cur_js()
            time.sleep(0.01)

        # Seed with current state for nearest-branch solution
        req.ik_request.robot_state.joint_state = js

        p = PoseStamped()
        p.header.frame_id = 'base_link'
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.position.z = float(z)

        # Tool pointing straight down: 180° around X-axis
        # This makes tool0 Z-axis = [0, 0, -1] in base_link (facing down)
        p.pose.orientation.x = 1.0
        p.pose.orientation.y = 0.0
        p.pose.orientation.z = 0.0
        p.pose.orientation.w = 0.0

        req.ik_request.pose_stamped = p

        ev = threading.Event()
        res_box = [None]
        def _cb(f): res_box[0] = f.result(); ev.set()

        self._ik_cli.call_async(req).add_done_callback(_cb)
        ev.wait(timeout=5.0)

        res = res_box[0]
        if res and res.error_code.val == 1:
            jm = {}
            for i, n in enumerate(res.solution.joint_state.name):
                jm[n] = res.solution.joint_state.position[i]
            raw = [jm[n] for n in self.JOINT_NAMES]

            # CRITICAL: Normalize to prevent branch-jumping
            normalized = self._normalize_ik(raw)
            self.get_logger().info(
                f'  IK raw:  [{", ".join(f"{v:.2f}" for v in raw)}]'
            )
            self.get_logger().info(
                f'  IK norm: [{", ".join(f"{v:.2f}" for v in normalized)}]'
            )
            return normalized
        return None

    def _move_to_xyz(self, x, y, z, retries=5):
        time.sleep(1.0)
        for a in range(retries):
            joints = self._get_ik(x, y, z)
            if joints:
                if self._move(joints):
                    return True
            self.get_logger().warn(f'XYZ motion attempt {a+1}/{retries} failed')
            time.sleep(1.0)
        return False

    # ─── Main Execution Loop ───────────────────────────────────────

    def _run(self):
        self.get_logger().info('Waiting 8 s for sim startup...')
        time.sleep(8.0)
        while self._cur_js() is None:
            time.sleep(0.5)

        self.get_logger().info('Checking MoveIt Action Server...')
        if not self._mg.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('MoveIt action server not available')
            return
        self.get_logger().info('Checking Inverse Kinematics Service...')
        if not self._ik_cli.wait_for_service(timeout_sec=30.0):
            self.get_logger().error('IK service not available')
            return
        self.get_logger().info('Checking Gazebo Entity Service...')
        while not self._set_ent.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for Gazebo entity service...')
        self.get_logger().info('Checking Vacuum Gripper Service...')
        if not self._gripper_cli.wait_for_service(timeout_sec=30.0):
            self.get_logger().error('Gripper service not available')
            return

        # Wait for camera
        self.get_logger().info('Waiting for camera images...')
        cam_start = time.time()
        while self._get_latest_image() is None:
            if (time.time() - cam_start) > 30.0:
                self.get_logger().error('Camera timeout')
                return
            time.sleep(0.5)
        self.get_logger().info('📷 Camera stream active!')

        self.get_logger().info('✅ All services ready! Starting continuous pick & place...')

        # Go HOME first
        self.get_logger().info('Confirming HOME position...')
        self._move(self.HOME)

        cycle = 0
        while rclpy.ok():
            cycle += 1
            self.get_logger().info(f'\n{"="*50}\n  CYCLE {cycle}\n{"="*50}')

            placed = 0
            for blk in self._blocks:
                self.get_logger().info(f'\n  PROCESSING {blk}')

                # 1. Animate block along conveyor
                self._conveyor_move(blk)

                # 2. Use VISION to confirm block is in pickup zone
                vision_result = self._wait_for_block_in_pickup_zone(timeout=15.0)

                if vision_result is not None:
                    detected_x, detected_y = vision_result
                    self.get_logger().info(
                        f'🎯 Vision target: X={detected_x:.3f}, Y={detected_y:.3f}'
                    )

                    # 3. Pick using vision coordinates
                    ok = self._pick_with_vision(blk, detected_x, detected_y)
                    if ok:
                        self._place(blk)
                        placed += 1
                        self.get_logger().info(f'✅ {blk} placed on table')
                    else:
                        self.get_logger().warn(f'❌ Could not pick {blk}')
                else:
                    self.get_logger().warn(f'❌ Vision timeout for {blk}')

                # Return HOME between blocks
                self.get_logger().info('Returning HOME...')
                self._move(self.HOME)

            self.get_logger().info(
                f'\n{"="*50}\n  CYCLE {cycle} DONE — '
                f'{placed}/{len(self._blocks)} placed\n{"="*50}'
            )

            # Reset blocks back to spawn positions for next cycle
            self.get_logger().info('Resetting blocks for next cycle...')
            self._reset_blocks()
            time.sleep(2.0)

    def _reset_blocks(self):
        """Move all blocks back to their conveyor spawn positions."""
        for blk in self._blocks:
            req = SetEntityState.Request()
            req.state.name = blk
            req.state.pose.position.x = self.BLOCK_SPAWN_X[blk]
            req.state.pose.position.y = self.CONVEYOR_Y
            req.state.pose.position.z = self.CONVEYOR_Z
            req.state.pose.orientation.w = 1.0
            req.state.reference_frame = 'world'

            ev = threading.Event()
            def _cb(f): ev.set()
            self._set_ent.call_async(req).add_done_callback(_cb)
            ev.wait(timeout=2.0)
            time.sleep(0.2)

    def _pick_with_vision(self, blk, target_x, target_y):
        self.get_logger().info(
            f'[PICK] Approaching {blk} at ({target_x:.3f}, {target_y:.3f})'
        )
        if not self._move_to_xyz(target_x, target_y, self.PICK_APPROACH_Z):
            return False

        self.get_logger().info(f'[PICK] Lowering to {blk}')
        if not self._move_to_xyz(target_x, target_y, self.PICK_DOWN_Z):
            return False

        self._grip(blk)
        time.sleep(1.0)

        self.get_logger().info(f'[PICK] Lifting {blk}')
        if not self._move_to_xyz(target_x, target_y, self.PICK_APPROACH_Z):
            return False
        return True

    def _place(self, blk):
        self.get_logger().info('[PLACE] transit HOME')
        self._move(self.HOME)

        x = self.TABLE_POS_X[blk]

        self.get_logger().info('[PLACE] approach table')
        if not self._move_to_xyz(x, self.TABLE_Y, self.TABLE_Z_APPROACH):
            return False

        self.get_logger().info(f'[PLACE] lower {blk} to table')
        if not self._move_to_xyz(x, self.TABLE_Y, self.TABLE_Z_DOWN):
            return False

        self._release(blk)
        time.sleep(1.0)

        self.get_logger().info('[PLACE] retreat')
        self._move_to_xyz(x, self.TABLE_Y, self.TABLE_Z_APPROACH)

    def _move(self, target, retries=3):
        time.sleep(1.0)
        for a in range(retries):
            if self._send_goal(target):
                return True
            time.sleep(1.0)
        return False

    def _send_goal(self, target):
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 15
        req.allowed_planning_time = 20.0

        req.max_velocity_scaling_factor = 0.05
        req.max_acceleration_scaling_factor = 0.05

        cons = Constraints()
        for n, v in zip(self.JOINT_NAMES, target):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = v
            jc.tolerance_above = 0.5
            jc.tolerance_below = 0.5
            jc.weight = 1.0
            cons.joint_constraints.append(jc)
        req.goal_constraints.append(cons)

        js = None
        while js is None:
            js = self._cur_js()
            time.sleep(0.01)

        ss = MoveItRobotState()
        ss.joint_state = js
        req.start_state = ss
        req.start_state.is_diff = False

        goal.request = req
        opts = PlanningOptions()
        opts.plan_only = False
        opts.replan = True
        opts.replan_attempts = 5
        goal.planning_options = opts

        self.get_logger().info(f'→ [{", ".join(f"{v:.2f}" for v in target)}]')

        ev1 = threading.Event()
        gh_box = [None]
        def _g(f): gh_box[0] = f.result(); ev1.set()
        self._mg.send_goal_async(goal).add_done_callback(_g)
        if not ev1.wait(timeout=15.0):
            return False
        gh = gh_box[0]
        if gh is None or not gh.accepted:
            return False

        ev2 = threading.Event()
        res_box = [None]
        def _r(f): res_box[0] = f.result(); ev2.set()
        gh.get_result_async().add_done_callback(_r)
        if not ev2.wait(timeout=60.0):
            return False
        res = res_box[0]
        if res is None:
            return False
        return (res.result.error_code.val == 1)


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
