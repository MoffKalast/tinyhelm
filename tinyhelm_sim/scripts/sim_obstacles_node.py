#!/usr/bin/env python3
# Simulates a 2D lidar against user defined obstacle polygons, feeding the real
# scan_to_cloud -> obstacle_planner pipeline. Polygons come from a ~polygons param
# (list of [[x,y],...] rings in the fixed frame) and/or live PolygonStamped messages,
# so obstacles can be drawn from rviz or scripts during a run. A ghost_rate parameter
# injects spurious returns to emulate sun glint for geofence/budget regression tests.
import math
import rospy
import numpy as np
import tf2_ros
import copy

from std_msgs.msg import Empty, ColorRGBA
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PolygonStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from tf.transformations import euler_from_quaternion

class SimBoat:

	TURN_RATE = math.radians(15.0)

	def __init__(self, box, now):
		self.box = box
		self.x = np.random.uniform(box[0], box[2])
		self.y = np.random.uniform(box[1], box[3])
		self.heading = np.random.uniform(-math.pi, math.pi)
		self.target = self.heading
		self.speed = np.random.uniform(0.1, 3.0)
		self.length = np.random.uniform(2.0, 8.0)
		self.width = 0.35 * self.length
		self.next_turn = now + np.random.uniform(5.0, 20.0)

	def inside(self):
		return self.box[0] <= self.x <= self.box[2] and self.box[1] <= self.y <= self.box[3]

	def update(self, dt, now):
		if not self.inside():
			self.target = math.atan2(0.5 * (self.box[1] + self.box[3]) - self.y, 0.5 * (self.box[0] + self.box[2]) - self.x)
		elif now >= self.next_turn:
			self.target = self.heading + np.random.uniform(-0.5 * math.pi, 0.5 * math.pi)
			self.next_turn = now + np.random.uniform(5.0, 20.0)

		error = math.atan2(math.sin(self.target - self.heading), math.cos(self.target - self.heading))
		self.heading += max(-self.TURN_RATE * dt, min(self.TURN_RATE * dt, error))
		self.x += self.speed * math.cos(self.heading) * dt
		self.y += self.speed * math.sin(self.heading) * dt

	def ring(self):
		c, s = math.cos(self.heading), math.sin(self.heading)
		corners = np.array([[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5]]) * [self.length, self.width]
		return np.column_stack([self.x + c * corners[:, 0] - s * corners[:, 1], self.y + s * corners[:, 0] + c * corners[:, 1]])

class SimObstacles:

	def __init__(self):
		rospy.init_node("sim_obstacles")

		self.FIXED_FRAME = rospy.get_param("~fixed_frame", "local")
		self.LASER_FRAME = rospy.get_param("~laser_frame", "laser")
		self.ROBOT_FRAME = rospy.get_param("~robot_frame", "base_link")
		self.FOV_CENTER = rospy.get_param("~fov_center", 0.0)
		self.FOV_WIDTH = rospy.get_param("~fov_width", math.radians(100.0))

		self.N_BEAMS = rospy.get_param("~num_beams", 360)
		self.MAX_RANGE = rospy.get_param("~max_range", 50.0)
		self.MIN_RANGE = rospy.get_param("~min_range", 0.5)
		self.RATE = rospy.get_param("~rate", 10.0)

		self.NOISE_SIGMA = rospy.get_param("~noise_sigma", 0.05)
		self.DROPOUT = rospy.get_param("~dropout_probability", 0.02)
		self.SPECKLE_RATE = rospy.get_param("~speckle_rate", 1.0)
		self.FLICKER = rospy.get_param("~flicker_probability", 0.2)
		self.REALTIME_FACTOR = rospy.get_param("~realtime_factor", 1.0)

		self.boats = []
		self.last_update = None

		self.segments = np.zeros((0, 4))
		self.rings = []
		for ring in rospy.get_param("~polygons", []):
			self.add_ring(np.array(ring, dtype=float))

		self.tf2_buffer = tf2_ros.Buffer()
		self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer)

		self.add_sub = rospy.Subscriber("/sim/add_obstacle_polygon", PolygonStamped, self.add_polygon)
		self.clear_sub = rospy.Subscriber("/sim/clear_obstacle_polygons", Empty, self.clear_polygons)
		self.boat_sub = rospy.Subscriber("/sim/add_dynamic_obstacle", PolygonStamped, self.add_boat)

		self.scan_unreliable_pub = rospy.Publisher("/scan_filtered", LaserScan, queue_size=1)
		self.scan_static_pub = rospy.Publisher("/panoptic/scan_static", LaserScan, queue_size=1)
		self.scan_dynamic_pub = rospy.Publisher("/panoptic/scan_dynamic", LaserScan, queue_size=1)
		self.marker_pub = rospy.Publisher("/sim/obstacle_markers", MarkerArray, queue_size=1, latch=True)
		self.boat_marker_pub = rospy.Publisher("/sim/dynamic_obstacle_markers", MarkerArray, queue_size=1)

		self.publish_markers()
		rospy.loginfo(f"sim_obstacles: {len(self.segments)} segments loaded, {self.N_BEAMS} beams @ {self.RATE}Hz")

	def add_ring(self, ring):
		if len(ring) < 3:
			return
		closed = np.vstack([ring, ring[0]])
		segs = np.hstack([closed[:-1], closed[1:]])
		self.segments = np.vstack([self.segments, segs])
		self.rings.append(ring)

	def publish_markers(self):
		arr = MarkerArray()
		wipe = Marker()
		wipe.header.frame_id = self.FIXED_FRAME
		wipe.action = Marker.DELETEALL
		arr.markers.append(wipe)

		for i, ring in enumerate(self.rings):
			m = Marker()
			m.header.frame_id = self.FIXED_FRAME
			m.header.stamp = rospy.Time.now()
			m.ns = "sim_obstacles"
			m.id = i
			m.type = Marker.LINE_STRIP
			m.action = Marker.ADD
			m.scale.x = 0.3
			m.color = ColorRGBA(0.9, 0.3, 0.1, 1.0)
			m.pose.orientation.w = 1.0
			for p in list(ring) + [ring[0]]:
				m.points.append(Point(p[0], p[1], 0.0))
			arr.markers.append(m)
		self.marker_pub.publish(arr)

	def add_polygon(self, msg):
		if msg.header.frame_id != self.FIXED_FRAME:
			rospy.logwarn(f"Ignoring polygon in frame '{msg.header.frame_id}', expected '{self.FIXED_FRAME}'")
			return
		self.add_ring(np.array([[p.x, p.y] for p in msg.polygon.points]))
		self.publish_markers()
		rospy.loginfo(f"sim_obstacles: polygon added, {len(self.segments)} segments total")

	def clear_polygons(self, msg):
		self.segments = np.zeros((0, 4))
		self.rings = []
		self.boats = []
		self.publish_markers()
		self.publish_boat_markers()
		rospy.loginfo("sim_obstacles: polygons and dynamic obstacles cleared")

	def add_boat(self, msg):
		if msg.header.frame_id != self.FIXED_FRAME:
			rospy.logwarn(f"Ignoring dynamic obstacle area in frame '{msg.header.frame_id}', expected '{self.FIXED_FRAME}'")
			return

		xs = [p.x for p in msg.polygon.points]
		ys = [p.y for p in msg.polygon.points]
		if len(xs) < 2:
			return

		boat = SimBoat((min(xs), min(ys), max(xs), max(ys)), rospy.Time.now().to_sec())
		self.boats.append(boat)
		rospy.loginfo(f"sim_obstacles: dynamic obstacle {boat.length:.1f}x{boat.width:.1f} m at {boat.speed:.1f} m/s, {len(self.boats)} total")

	def update_boats(self):
		now = rospy.Time.now().to_sec()
		dt = 0.0 if self.last_update is None else self.REALTIME_FACTOR * (now - self.last_update)
		self.last_update = now

		for boat in self.boats:
			boat.update(dt, now)

	def boat_segments(self):
		segments = [np.hstack([ring, np.roll(ring, -1, axis=0)]) for ring in (boat.ring() for boat in self.boats)]
		owners = [np.full(4, i + 1) for i in range(len(self.boats))]
		if not segments:
			return np.zeros((0, 4)), np.zeros(0, dtype=int)
		return np.vstack(segments), np.concatenate(owners)

	def publish_boat_markers(self):
		arr = MarkerArray()
		wipe = Marker()
		wipe.header.frame_id = self.FIXED_FRAME
		wipe.action = Marker.DELETEALL
		arr.markers.append(wipe)

		for i, boat in enumerate(self.boats):
			m = Marker()
			m.header.frame_id = self.FIXED_FRAME
			m.header.stamp = rospy.Time.now()
			m.ns = "sim_dynamic_obstacles"
			m.id = i
			m.type = Marker.LINE_STRIP
			m.action = Marker.ADD
			m.scale.x = 0.3
			m.color = ColorRGBA(0.7, 0.1, 0.9, 1.0)
			m.pose.orientation.w = 1.0
			ring = boat.ring()
			for p in list(ring) + [ring[0]]:
				m.points.append(Point(p[0], p[1], 0.0))
			arr.markers.append(m)
		self.boat_marker_pub.publish(arr)

	def get_sensor_pose(self):
		tf = self.tf2_buffer.lookup_transform(self.FIXED_FRAME, self.LASER_FRAME, rospy.Time(0), rospy.Duration(0.1))
		q = tf.transform.rotation
		_, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

		robot = self.tf2_buffer.lookup_transform(self.FIXED_FRAME, self.ROBOT_FRAME, rospy.Time(0), rospy.Duration(0.1))
		q = robot.transform.rotation
		_, _, robot_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

		return tf.transform.translation.x, tf.transform.translation.y, yaw, yaw - robot_yaw

	# Vectorized ray/segment intersection: for each beam direction the smallest positive hit
	# distance across all segments, inf where nothing is hit within max range.
	def raycast(self, ox, oy, angles, segments):
		ranges = np.full(len(angles), np.inf)
		hit = np.full(len(angles), -1)
		if len(segments) == 0:
			return ranges, hit

		dx = np.cos(angles)[:, None]
		dy = np.sin(angles)[:, None]
		x1 = segments[None, :, 0] - ox
		y1 = segments[None, :, 1] - oy
		x2 = segments[None, :, 2] - ox
		y2 = segments[None, :, 3] - oy
		ex = x2 - x1
		ey = y2 - y1

		denom = dx * ey - dy * ex
		with np.errstate(divide='ignore', invalid='ignore'):
			t = (x1 * ey - y1 * ex) / denom
			u = (x1 * dy - y1 * dx) / denom

		valid = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
		t = np.where(valid, t, np.inf)
		hit = np.argmin(t, axis=1)
		ranges = t[np.arange(len(angles)), hit]
		return ranges, np.where(np.isfinite(ranges), hit, -1)

	def make_scan(self):
		try:
			ox, oy, yaw, mount_yaw = self.get_sensor_pose()
			have_pose = True
		except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
			rospy.logwarn_throttle(5.0, "sim_obstacles: no TF " + self.FIXED_FRAME + " -> " + self.LASER_FRAME + " or " + self.ROBOT_FRAME + ", publishing speckle only")
			ox = oy = yaw = mount_yaw = 0.0
			have_pose = False

		scan = LaserScan()
		scan.header.stamp = rospy.Time.now()
		scan.header.frame_id = self.LASER_FRAME
		scan.angle_min = -math.pi
		scan.angle_max = math.pi
		scan.angle_increment = 2.0 * math.pi / self.N_BEAMS
		scan.range_min = self.MIN_RANGE
		scan.range_max = self.MAX_RANGE

		beam_angles = scan.angle_min + np.arange(self.N_BEAMS) * scan.angle_increment

		boat_segments, boat_owners = self.boat_segments()
		segments = np.vstack([self.segments, boat_segments])
		owners = np.concatenate([np.zeros(len(self.segments), dtype=int), boat_owners])

		if have_pose:
			true_ranges, hit = self.raycast(ox, oy, beam_angles + yaw, segments)
		else:
			true_ranges, hit = np.full(self.N_BEAMS, np.inf), np.full(self.N_BEAMS, -1)

		owner = np.where(hit >= 0, owners[np.maximum(hit, 0)], 0)
		flickered = np.concatenate([[True], np.random.random(len(self.boats)) < self.FLICKER])
		dynamic = (owner > 0) & ~flickered[owner]

		# ------------------------------------------------------------------
		# Unreliable scan (noise + dropout + speckle)
		# ------------------------------------------------------------------
		noisy_ranges = true_ranges.copy()

		if have_pose:
			noisy_ranges += np.random.normal(0.0, self.NOISE_SIGMA, self.N_BEAMS)
			noisy_ranges[np.random.random(self.N_BEAMS) < self.DROPOUT] = np.inf

		n_speckle = np.random.poisson(self.SPECKLE_RATE)
		if n_speckle > 0:
			idx = np.random.randint(0, self.N_BEAMS, n_speckle)
			noisy_ranges[idx] = np.random.uniform(self.MIN_RANGE * 2, self.MAX_RANGE * 0.8, n_speckle)

		noisy_ranges[(noisy_ranges < self.MIN_RANGE) | (noisy_ranges > self.MAX_RANGE)] = np.inf

		noisy_scan = copy.deepcopy(scan)
		noisy_scan.ranges = noisy_ranges.tolist()

		# ------------------------------------------------------------------
		# Verified scan (clean, camera field of view only)
		# ------------------------------------------------------------------
		verified_ranges = true_ranges.copy()

		off_centre = beam_angles + mount_yaw - self.FOV_CENTER
		off_centre = np.arctan2(np.sin(off_centre), np.cos(off_centre))
		verified_ranges[np.abs(off_centre) > 0.5 * self.FOV_WIDTH] = np.inf

		verified_ranges[(verified_ranges < self.MIN_RANGE) | (verified_ranges > self.MAX_RANGE)] = np.inf

		static_scan = copy.deepcopy(scan)
		static_scan.ranges = np.where(dynamic, np.inf, verified_ranges).tolist()

		dynamic_scan = copy.deepcopy(scan)
		dynamic_scan.ranges = np.where(dynamic, verified_ranges, np.inf).tolist()

		return noisy_scan, static_scan, dynamic_scan

	def run(self):
		rate = rospy.Rate(self.RATE)
		while not rospy.is_shutdown():
			self.update_boats()
			noisy_scan, static_scan, dynamic_scan = self.make_scan()
			self.scan_unreliable_pub.publish(noisy_scan)
			self.scan_static_pub.publish(static_scan)
			self.scan_dynamic_pub.publish(dynamic_scan)
			self.publish_boat_markers()
			rate.sleep()

if __name__ == "__main__":
	try:
		SimObstacles().run()
	except rospy.ROSInterruptException:
		pass
