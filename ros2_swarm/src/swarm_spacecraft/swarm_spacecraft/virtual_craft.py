"""Virtual free-floating spacecraft: wrench-source hold and sum, arm/reset, freeze on stale localization,
exact integration, published as the reference odometry the tracker renders. Plain class driven by the
control node (formerly the virtual_spacecraft node)."""

import math

from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from .dynamics import PlanarState
from .dynamics import chw_force
from .dynamics import hold_planar_state
from .dynamics import integrate_constant_wrench
from .dynamics import limit_planar_velocity
from .dynamics import mean_motion
from .dynamics import rotate_body_to_inertial
from .dynamics import rotate_inertial_to_body

def yaw_from_quaternion(quaternion) -> float:
    """Extract planar yaw from a geometry_msgs quaternion."""
    sin_yaw = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cos_yaw = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(sin_yaw, cos_yaw)


def quaternion_from_yaw(yaw: float):
    """Return the z and w components of a planar quaternion."""
    return math.sin(0.5 * yaw), math.cos(0.5 * yaw)


def qos_profile_from_parameters(node) -> QoSProfile:
    """Build the repository-standard configurable QoS profile."""
    qos_depth = int(node.get_parameter("qos_depth").value)
    qos_reliability = str(node.get_parameter("qos_reliability").value)
    qos_history = str(node.get_parameter("qos_history").value)
    if qos_depth <= 0:
        raise ValueError("qos_depth must be positive")
    if qos_reliability not in ("RELIABLE", "BEST_EFFORT"):
        raise ValueError(f"Invalid qos_reliability: {qos_reliability}")
    if qos_history not in ("KEEP_LAST", "KEEP_ALL"):
        raise ValueError(f"Invalid qos_history: {qos_history}")
    return QoSProfile(
        depth=qos_depth,
        reliability=(
            ReliabilityPolicy.RELIABLE
            if qos_reliability == "RELIABLE"
            else ReliabilityPolicy.BEST_EFFORT
        ),
        history=(
            HistoryPolicy.KEEP_LAST
            if qos_history == "KEEP_LAST"
            else HistoryPolicy.KEEP_ALL
        ),
    )


def namespaced_virtual_frame(namespace: str) -> str:
    """Return a virtual-spacecraft frame unique to the robot namespace."""
    robot_namespace = namespace.strip("/")
    if robot_namespace:
        return f"{robot_namespace}/virtual_spacecraft"
    return "virtual_spacecraft"


def timestamp_is_fresh(
    now_nanoseconds: int,
    update_nanoseconds,
    timeout: float,
) -> bool:
    """Return whether a timestamp exists and is within its timeout."""
    if update_nanoseconds is None:
        return False
    age = (now_nanoseconds - update_nanoseconds) * 1.0e-9
    return 0.0 <= age <= timeout


BODY_FRAME = "body"
INERTIAL_FRAME = "inertial"
WRENCH_FRAMES = (BODY_FRAME, INERTIAL_FRAME)


class VirtualCraft:
    """Integrate and publish the state of an ideal planar spacecraft."""

    def __init__(self, node, p, reference_publisher, applied_wrench_publisher):
        """p(name, default) reads this class's parameters (virtual_spacecraft.* and the shared /** scales)."""
        self.get_clock, self.get_logger, self.get_namespace = node.get_clock, node.get_logger, node.get_namespace
        self.mass = float(p("mass", 5.0))
        self.inertia = float(p("yaw_inertia", 0.25))
        timer_frequency = self.timer_frequency = float(p("timer_frequency", 0.01))
        self.maximum_force = float(p("maximum_force", 2.0))
        self.maximum_torque = float(p("maximum_torque", 0.5))
        # Keep these strictly below the tracking controller's own limits
        # (nav2_pidff.maximum_speed / maximum_yaw_rate). The reference must
        # stay catchable: whatever margin is left here is the entire
        # authority the physical robot has to close a tracking error.
        self.maximum_speed = float(p("maximum_speed", 0.25))
        self.maximum_yaw_rate = float(p("maximum_yaw_rate", 0.5))
        # Slow the virtual reference without changing what guidance decides:
        # each scale (0, 1] multiplies its axis' integrated wrench *and* cruise
        # cap, so 1.0 is today's behavior and smaller is a heavier, slower craft.
        self.translation_response_scale = float(p("translation_response_scale", 1.0))
        self.rotation_response_scale = float(p("rotation_response_scale", 1.0))
        self.odometry_timeout = float(p("odometry_timeout", 0.25))
        self.wrench_timeout = float(p("wrench_timeout", 0.25))
        self.maximum_time_step = float(p("maximum_time_step", 0.05))
        positive_values = (
            self.mass,
            self.inertia,
            timer_frequency,
            self.maximum_force,
            self.maximum_torque,
            self.maximum_speed,
            self.maximum_yaw_rate,
            self.odometry_timeout,
            self.wrench_timeout,
            self.maximum_time_step,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
            raise ValueError(
                "physical, rate, timeout, and limit parameters must be positive"
            )
        response_scales = (
            self.translation_response_scale,
            self.rotation_response_scale,
        )
        if not all(math.isfinite(s) and 0.0 < s <= 1.0 for s in response_scales):
            raise ValueError(
                "translation_response_scale and rotation_response_scale must be "
                "in (0, 1]; use the arm/reset services to stop the craft"
            )
        # Fold the cruise caps down with their axis' scale so limit_planar_velocity
        # needs no change -- a slower craft also has a lower top speed.
        self.maximum_speed *= self.translation_response_scale
        self.maximum_yaw_rate *= self.rotation_response_scale
        self.enable_chw = bool(p("enable_chw", False))
        self.orbit_altitude = float(p("orbit_altitude", 400000.0))
        self.gravity = float(p("gravity", 9.80665))
        self.earth_radius = float(p("earth_radius", 6371000.0))
        self.mean_motion = mean_motion(
            self.orbit_altitude, self.gravity, self.earth_radius
        )
        if self.enable_chw:
            self.get_logger().info(
                "Clohessy-Wiltshire enabled at "
                f"{self.orbit_altitude:.0f} m, mean motion "
                f"{self.mean_motion:.6e} rad/s"
            )

        self.reference = PlanarState()
        self.measured = PlanarState()
        self.measured_frame_id = ""
        self.reference_frame_id = ""
        self.virtual_frame_id = namespaced_virtual_frame(self.get_namespace())
        self.initialized = False
        self.armed = False
        self.frozen = False
        self.docked = False   # DOCK mode: the craft rides on the robot (see update)
        self.last_odometry_time = None
        self.last_update_time = self.get_clock().now()
        self.reference_publisher = reference_publisher
        # Summed, clamped, inertial-frame wrench actually integrated this step.
        self.applied_wrench_publisher = applied_wrench_publisher
        self.configure_wrench_sources(list(p("wrench_sources", ["bounding_box"])), p)

    def odometry_callback(self, message: Odometry) -> None:
        """Store the latest physical chassis state."""
        self.measured = PlanarState(
            x=message.pose.pose.position.x,
            y=message.pose.pose.position.y,
            yaw=yaw_from_quaternion(message.pose.pose.orientation),
        )
        self.measured_frame_id = message.header.frame_id.lstrip("/")
        self.last_odometry_time = self.get_clock().now().nanoseconds
        if not self.armed and self.measured_frame_id:
            self.reset_reference()

    def configure_wrench_sources(self, source_names, p) -> None:
        """Read every configured wrench contributor; the node subscribes self.wrench_topics.

        Each source declares its own frame because contributors disagree:
        box guidance commands thrust in the body frame, while neighbour
        avoidance is computed from map coordinates.
        """
        if not source_names:
            raise ValueError("wrench_sources must name at least one contributor")
        if len(set(source_names)) != len(source_names):
            raise ValueError("wrench_sources names must be unique")

        self.wrench_frames = {}
        self.wrench_topics = {}
        self.wrench_values = {}
        self.wrench_update_times = {}
        for name in source_names:
            topic = str(p(f"wrench_sources.{name}.topic", "")).strip()
            frame = str(p(f"wrench_sources.{name}.frame", BODY_FRAME))
            if not topic:
                raise ValueError(f"wrench source '{name}' requires a topic")
            if frame not in WRENCH_FRAMES:
                raise ValueError(
                    f"wrench source '{name}' frame must be one of {WRENCH_FRAMES}"
                )
            self.wrench_frames[name] = frame
            self.wrench_topics[name] = topic
            self.wrench_values[name] = (0.0, 0.0, 0.0)
            self.wrench_update_times[name] = None
            self.get_logger().info(
                f"Wrench source '{name}' on '{topic}' in the {frame} frame"
            )

    def wrench_callback(self, name: str, message: Wrench) -> None:
        """Store one contributor's latest wrench, unclamped."""
        force_x = message.force.x
        force_y = message.force.y
        torque = message.torque.z
        if not all(math.isfinite(value) for value in (force_x, force_y, torque)):
            self.get_logger().error(
                f"Ignoring non-finite wrench from source '{name}'"
            )
            return
        self.wrench_values[name] = (force_x, force_y, torque)
        self.wrench_update_times[name] = self.get_clock().now().nanoseconds

    def total_wrench(self, now_nanoseconds: int):
        """Sum fresh contributors in the inertial frame, then clamp once."""
        force_x = 0.0
        force_y = 0.0
        torque = 0.0
        for name, frame in self.wrench_frames.items():
            if not timestamp_is_fresh(
                now_nanoseconds,
                self.wrench_update_times[name],
                self.wrench_timeout,
            ):
                continue
            source_x, source_y, source_torque = self.wrench_values[name]
            if frame == BODY_FRAME:
                source_x, source_y = rotate_body_to_inertial(
                    source_x, source_y, self.reference.yaw
                )
            force_x += source_x
            force_y += source_y
            torque += source_torque

        magnitude = math.hypot(force_x, force_y)
        if magnitude > self.maximum_force:
            scale = self.maximum_force / magnitude
            force_x *= scale
            force_y *= scale
        torque = max(-self.maximum_torque, min(self.maximum_torque, torque))
        return force_x, force_y, torque

    def reset_callback(self, request, response):
        """Reset the virtual state to the latest physical pose at rest."""
        del request
        if not self.localization_is_fresh():
            response.success = False
            response.message = "No fresh localization odometry received"
            return response
        if not self.measured_frame_id:
            response.success = False
            response.message = "Localization odometry frame_id is empty"
            return response
        self.reset_reference()
        response.success = True
        response.message = "Virtual state reset to physical pose"
        return response

    def arm_callback(self, request, response):
        """Freeze a final resync to the physical pose, then start integrating."""
        del request
        if not self.localization_is_fresh():
            response.success = False
            response.message = "No fresh localization odometry received"
            return response
        if not self.measured_frame_id:
            response.success = False
            response.message = "Localization odometry frame_id is empty"
            return response
        self.reset_reference()
        self.armed = True
        response.success = True
        response.message = "Virtual spacecraft armed"
        return response

    def mode_callback(self, message) -> None:
        docked = message.data.strip().lower() == "dock"
        if docked != self.docked:
            self.get_logger().info("DOCK: virtual spacecraft held on the robot pose" if docked else "Leaving DOCK")
        self.docked = docked

    def reset_reference(self) -> None:
        """Place a stationary virtual spacecraft at the measured pose."""
        self.reference = PlanarState(
            x=self.measured.x,
            y=self.measured.y,
            yaw=self.measured.yaw,
        )
        self.reference_frame_id = self.measured_frame_id
        self.initialized = True
        self.last_update_time = self.get_clock().now()

    def localization_is_fresh(self) -> bool:
        """Return whether physical localization is recent enough to reset."""
        if self.last_odometry_time is None:
            return False
        return timestamp_is_fresh(
            self.get_clock().now().nanoseconds,
            self.last_odometry_time,
            self.odometry_timeout,
        )

    def update(self) -> None:
        """Advance the virtual dynamics and publish the reference state."""
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1.0e-9
        self.last_update_time = now
        if not self.initialized or not self.armed:
            return
        # Docked = attached to the target: snap onto the robot at zero velocity every tick. Coasting on instead
        # (no wrench is left in DOCK) drove the reference 5 m into the target, tracker at 1 m/s (2026-11-30 bag).
        if self.docked:
            self.reset_reference()
            self.publish_reference(now)
            return

        # Freeze instead of integrating when the physical pose has gone stale.
        # nav2_pidff stops the chassis on exactly this condition, so a
        # reference that kept integrating would walk away from a robot that is
        # no longer being commanded, and nothing would ever pull it back.
        # Measured 2026-10-07: RM6 lost localization for 14.2 s and the
        # resulting runaway drove the peak tracking error to 3.95 m, against
        # the 0.072 m median the velocity cap holds while the pose stream is
        # healthy. The cap bounds how fast the reference runs away; only this
        # stops it running away at all.
        #
        # odometry_timeout must stay <= nav2_pidff.odometry_timeout, so the
        # reference freezes no later than the tracker stops. Raising this one
        # alone reopens the gap.
        if not self.localization_is_fresh():
            if not self.frozen:
                self.frozen = True
                self.get_logger().warn(
                    "Localization stale; freezing the virtual reference"
                )
            # Keep publishing so a freeze is observable as a stationary
            # reference rather than as a dead topic, which is what a silent
            # simulator and a crashed one have always looked like here.
            self.publish_reference(now, moving=False)
            return
        if self.frozen:
            self.frozen = False
            self.get_logger().info(
                "Localization recovered; resuming virtual integration"
            )

        dt = max(0.0, min(dt, self.maximum_time_step))
        force_x, force_y, torque = self.total_wrench(now.nanoseconds)
        # Scale the actuation wrench before CHW so the environmental field (a
        # mass-independent acceleration) stays unscaled, and before the
        # applied_wrench publish so that topic still reports what moved the craft.
        force_x *= self.translation_response_scale
        force_y *= self.translation_response_scale
        torque *= self.rotation_response_scale
        if self.enable_chw:
            # Environmental, so it is added after the actuation clamp.
            chw_x, chw_y = chw_force(self.reference, self.mean_motion, self.mass)
            force_x += chw_x
            force_y += chw_y
        applied = Wrench()
        applied.force.x = force_x
        applied.force.y = force_y
        applied.torque.z = torque
        self.applied_wrench_publisher.publish(applied)
        self.reference = integrate_constant_wrench(
            self.reference,
            force_x,
            force_y,
            torque,
            self.mass,
            self.inertia,
            dt,
        )
        # Applied *after* integration, so applied_wrench still reports the
        # wrench the guidance law actually asked for. Clamping the force
        # instead would misreport the law and would not bound the velocity
        # anyway -- a bounded force integrated forever is still unbounded.
        self.reference = limit_planar_velocity(
            self.reference,
            self.maximum_speed,
            self.maximum_yaw_rate,
        )
        self.publish_reference(now)

    def publish_reference(self, stamp, moving: bool = True) -> None:
        """Publish the observable virtual reference as odometry.

        Pass moving=False while the reference is frozen, so the twist reports
        the stationary trajectory rather than the momentum the simulator is
        holding on to for when integration resumes.
        """
        state = self.reference if moving else hold_planar_state(self.reference)
        message = Odometry()
        message.header.stamp = stamp.to_msg()
        message.header.frame_id = self.reference_frame_id
        message.child_frame_id = self.virtual_frame_id
        message.pose.pose.position.x = state.x
        message.pose.pose.position.y = state.y
        z, w = quaternion_from_yaw(state.yaw)
        message.pose.pose.orientation.z = z
        message.pose.pose.orientation.w = w
        body_vx, body_vy = rotate_inertial_to_body(
            state.vx, state.vy, state.yaw
        )
        message.twist.twist.linear.x = body_vx
        message.twist.twist.linear.y = body_vy
        message.twist.twist.angular.z = state.yaw_rate
        self.reference_publisher.publish(message)
