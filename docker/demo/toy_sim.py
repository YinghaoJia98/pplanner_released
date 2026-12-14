#!/usr/bin/env python3
"""Headless stand-in for the Gazebo + elevation_mapping_cupy stack used by pplanner.

A synthetic 2-D world (flat ground with walls and box obstacles) is sampled
into a robot-centred grid_map (elevation, traversability, step and variance
layers, frame "world") and published on /elevation_mapping/elevation_map_raw,
like elevation_mapping_cupy does. The robot is a unicycle driven by the
planner's cmd_vel; its pose is broadcast as the world->base_link TF.

The node records the trajectory, the area ever covered by the local map and
collisions, and writes a summary (key=value lines) when it shuts down.
"""

import math
import os

import numpy as np
import rospy
import tf
from geometry_msgs.msg import Twist
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

RES = 0.08            # local map resolution [m] (pplanner_settings_simulator.yaml)
LOCAL_CELLS = 75      # 75 * 0.08 = 6.0 m (tra_map_sizex / tra_map_sizey)
WORLD_HALF = 12.0     # world is [-12, 12] x [-12, 12] m
ROBOT_RADIUS = 0.25   # collision radius [m]
COVER_RES = 0.5       # bookkeeping grid for the explored area [m]


def build_world():
    """Return a boolean obstacle grid over the world (True = obstacle)."""
    n = int(round(2 * WORLD_HALF / RES))
    occ = np.zeros((n, n), dtype=bool)

    def box(x0, x1, y0, y1):
        i0 = int((x0 + WORLD_HALF) / RES)
        i1 = int((x1 + WORLD_HALF) / RES)
        j0 = int((y0 + WORLD_HALF) / RES)
        j1 = int((y1 + WORLD_HALF) / RES)
        occ[max(i0, 0):min(i1, n), max(j0, 0):min(j1, n)] = True

    t = 0.3
    # outer walls
    box(-WORLD_HALF, -WORLD_HALF + t, -WORLD_HALF, WORLD_HALF)
    box(WORLD_HALF - t, WORLD_HALF, -WORLD_HALF, WORLD_HALF)
    box(-WORLD_HALF, WORLD_HALF, -WORLD_HALF, -WORLD_HALF + t)
    box(-WORLD_HALF, WORLD_HALF, WORLD_HALF - t, WORLD_HALF)
    # inner walls with doorways and a few boxes
    box(4.0, 4.0 + t, -12.0, -1.5)
    box(4.0, 4.0 + t, 1.5, 12.0)
    box(-6.0, -6.0 + t, -12.0, 3.0)
    box(-6.0, 4.0, 6.0, 6.0 + t)
    box(7.0, 9.0, -6.0, -4.5)
    box(7.5, 8.5, 4.0, 6.0)
    box(-1.0, 0.5, -5.0, -3.5)
    box(-10.0, -8.5, 7.5, 9.0)
    return occ


class ToySim:
    def __init__(self):
        self.occ = build_world()
        self.n = self.occ.shape[0]
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.v, self.w = 0.0, 0.0
        self.last_cmd = rospy.Time(0)
        self.collisions = 0
        self.distance = 0.0
        self.max_dist_from_start = 0.0
        self.cmd_count = 0
        self.map_count = 0
        self.covered = set()
        self.traj = []
        self.out_dir = rospy.get_param("~output_dir")
        cmd_topic = rospy.get_param("/pplanner_tracker_settings/cmd_topic_", "/cmd_vel")
        map_topic = rospy.get_param("/pplanner_settings/grid_map_topic",
                                    "/elevation_mapping/elevation_map_raw")
        self.map_pub = rospy.Publisher(map_topic, GridMap, queue_size=1)
        rospy.Subscriber(cmd_topic, Twist, self.cmd_cb, queue_size=10)
        self.br = tf.TransformBroadcaster()
        self.dt = 0.02
        rospy.Timer(rospy.Duration(self.dt), self.step)
        rospy.Timer(rospy.Duration(0.2), self.publish_map)
        rospy.Timer(rospy.Duration(5.0), self.report)
        rospy.on_shutdown(self.write_summary)
        rospy.loginfo("[toy_sim] cmd topic %s, map topic %s", cmd_topic, map_topic)

    def cmd_cb(self, msg):
        self.v = max(-1.0, min(1.0, msg.linear.x))
        self.w = max(-1.5, min(1.5, msg.angular.z))
        self.last_cmd = rospy.Time.now()
        self.cmd_count += 1

    def occupied(self, x, y, radius=0.0):
        r = int(math.ceil(radius / RES))
        i = int((x + WORLD_HALF) / RES)
        j = int((y + WORLD_HALF) / RES)
        i0, i1 = i - r, i + r + 1
        j0, j1 = j - r, j + r + 1
        if i0 < 0 or j0 < 0 or i1 > self.n or j1 > self.n:
            return True
        return bool(self.occ[i0:i1, j0:j1].any())

    def step(self, _event):
        if (rospy.Time.now() - self.last_cmd).to_sec() > 0.5:
            self.v, self.w = 0.0, 0.0
        yaw = self.yaw + self.w * self.dt
        nx = self.x + self.v * math.cos(yaw) * self.dt
        ny = self.y + self.v * math.sin(yaw) * self.dt
        self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        if self.v != 0.0:
            if self.occupied(nx, ny, ROBOT_RADIUS):
                self.collisions += 1
            else:
                self.distance += math.hypot(nx - self.x, ny - self.y)
                self.x, self.y = nx, ny
                self.max_dist_from_start = max(self.max_dist_from_start,
                                               math.hypot(self.x, self.y))
        self.br.sendTransform((self.x, self.y, 0.0),
                              tf.transformations.quaternion_from_euler(0.0, 0.0, self.yaw),
                              rospy.Time.now(), "base_link", "world")

    def publish_map(self, _event):
        cx = round(self.x / RES) * RES
        cy = round(self.y / RES) * RES
        half = LOCAL_CELLS * RES / 2.0
        # grid_map index (r, c): r grows along -x, c grows along -y
        xs = cx + half - (np.arange(LOCAL_CELLS) + 0.5) * RES
        ys = cy + half - (np.arange(LOCAL_CELLS) + 0.5) * RES
        ii = np.floor((xs + WORLD_HALF) / RES).astype(int)
        jj = np.floor((ys + WORLD_HALF) / RES).astype(int)
        inside_i = (ii >= 0) & (ii < self.n)
        inside_j = (jj >= 0) & (jj < self.n)
        obst = np.ones((LOCAL_CELLS, LOCAL_CELLS), dtype=bool)
        sub = self.occ[np.clip(ii, 0, self.n - 1)][:, np.clip(jj, 0, self.n - 1)]
        mask = inside_i[:, None] & inside_j[None, :]
        obst[mask] = sub[mask]

        elevation = np.where(obst, 1.0, 0.0).astype(np.float32)
        trav = np.where(obst, 0.0, 1.0).astype(np.float32)
        variance = np.full_like(elevation, 0.01)

        msg = GridMap()
        msg.info.header.stamp = rospy.Time.now()
        msg.info.header.frame_id = "world"
        msg.info.resolution = RES
        msg.info.length_x = LOCAL_CELLS * RES
        msg.info.length_y = LOCAL_CELLS * RES
        msg.info.pose.position.x = cx
        msg.info.pose.position.y = cy
        msg.info.pose.orientation.w = 1.0
        layers = [("elevation", elevation), ("traversability", trav),
                  ("step", trav), ("variance", variance)]
        msg.layers = [name for name, _ in layers]
        msg.basic_layers = ["elevation"]
        for _, arr in layers:
            ma = Float32MultiArray()
            ma.layout.dim = [
                MultiArrayDimension(label="column_index", size=LOCAL_CELLS,
                                    stride=LOCAL_CELLS * LOCAL_CELLS),
                MultiArrayDimension(label="row_index", size=LOCAL_CELLS,
                                    stride=LOCAL_CELLS),
            ]
            ma.data = arr.flatten(order="F").tolist()
            msg.data.append(ma)
        self.map_pub.publish(msg)
        self.map_count += 1

        # explored-area bookkeeping on a coarse grid
        for gx in np.arange(cx - half, cx + half, COVER_RES):
            for gy in np.arange(cy - half, cy + half, COVER_RES):
                if abs(gx) < WORLD_HALF and abs(gy) < WORLD_HALF:
                    self.covered.add((int(math.floor(gx / COVER_RES)),
                                      int(math.floor(gy / COVER_RES))))
        self.traj.append((rospy.Time.now().to_sec(), self.x, self.y, self.yaw))

    def explored_area(self):
        return len(self.covered) * COVER_RES * COVER_RES

    def report(self, _event):
        rospy.loginfo("[toy_sim] pose=(%.2f, %.2f, %.2f) dist=%.2f m explored=%.1f m^2 "
                      "cmds=%d collisions=%d", self.x, self.y, self.yaw, self.distance,
                      self.explored_area(), self.cmd_count, self.collisions)

    def write_summary(self):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, "trajectory.csv"), "w", encoding="utf-8") as f:
            f.write("t,x,y,yaw\n")
            for row in self.traj:
                f.write("%.3f,%.3f,%.3f,%.3f\n" % row)
        with open(os.path.join(self.out_dir, "summary.txt"), "w", encoding="utf-8") as f:
            f.write("distance=%.3f\n" % self.distance)
            f.write("explored_area=%.2f\n" % self.explored_area())
            f.write("max_dist_from_start=%.3f\n" % self.max_dist_from_start)
            f.write("collisions=%d\n" % self.collisions)
            f.write("cmd_count=%d\n" % self.cmd_count)
            f.write("map_count=%d\n" % self.map_count)
            f.write("final_pose=%.3f,%.3f,%.3f\n" % (self.x, self.y, self.yaw))


def main():
    rospy.init_node("toy_sim")
    ToySim()
    rospy.spin()


if __name__ == "__main__":
    main()
