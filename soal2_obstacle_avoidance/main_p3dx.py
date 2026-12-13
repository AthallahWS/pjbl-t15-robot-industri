import csv
import os
import time
import numpy as np
from datetime import datetime
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


class PioneerP3DXRobot:
    """Satu-satunya kelas yang memanggil simulator CoppeliaSim (arsitektur teach pendant)."""

    def __init__(self, host="localhost", port=23000):
        self.client = RemoteAPIClient(host, port)
        self.sim = self.client.require("sim")

        # Handle robot, motor, dan 16 sensor ultrasonik
        self.base_handle = self.sim.getObject("/PioneerP3DX")
        self.left_motor = self.sim.getObject("/PioneerP3DX/leftMotor")
        self.right_motor = self.sim.getObject("/PioneerP3DX/rightMotor")
        self.left_wheel = self.sim.getObject("/PioneerP3DX/leftWheel")
        self.right_wheel = self.sim.getObject("/PioneerP3DX/rightWheel")

        self.sonar_handles = [
            self.sim.getObject(f"/PioneerP3DX/ultrasonicSensor[{i}]") for i in range(16)
        ]

        # Baca dimensi robot & pose sonar langsung dari scene (bukan diketik manual)
        self.wheel_radius, self.wheel_base = self._measure_dimensions()
        self.sonar_poses = self._measure_sonar_poses()

    def _measure_dimensions(self):
        # Jarak antar-roda diukur dari posisi relatif leftWheel dan rightWheel terhadap base
        pos_l = np.array(self.sim.getObjectPosition(self.left_wheel, self.base_handle))
        pos_r = np.array(self.sim.getObjectPosition(self.right_wheel, self.base_handle))
        wheel_base = float(np.linalg.norm(pos_l[:2] - pos_r[:2]))

        # Jari-jari roda diukur dari tinggi pusat roda di atas lantai (z)
        pos_l_world = self.sim.getObjectPosition(self.left_wheel, -1)
        wheel_radius = float(pos_l_world[2])
        return wheel_radius, wheel_base

    def _measure_sonar_poses(self):
        poses = []
        for h in self.sonar_handles:
            pos = self.sim.getObjectPosition(h, self.base_handle)
            ori = self.sim.getObjectOrientation(h, self.base_handle)  # [alpha, beta, gamma]
            # Sumbu Z sensor ultrasonik CoppeliaSim mengarah ke luar (arah pancaran)
            m = self.sim.getObjectMatrix(h, self.base_handle)
            # Kolom ke-3 dari matriks transformasi 3x4 adalah vektor arah sumbu Z sensor di frame robot
            dir_x, dir_y = m[2], m[6]
            angle = float(np.arctan2(dir_y, dir_x))
            poses.append((float(pos[0]), float(pos[1]), angle))
        return poses

    def start_simulation(self):
        self.sim.startSimulation()
        time.sleep(0.2)

    def stop_simulation(self):
        self.set_wheel_velocities(0.0, 0.0)
        self.sim.stopSimulation()

    def get_pose(self):
        pos = self.sim.getObjectPosition(self.base_handle, -1)
        ori = self.sim.getObjectOrientation(self.base_handle, -1)
        return float(pos[0]), float(pos[1]), float(ori[2])  # x, y, yaw

    def get_target_positions(self, target_names):
        targets = []
        for name in target_names:
            h = self.sim.getObject(name)
            pos = self.sim.getObjectPosition(h, -1)
            targets.append((float(pos[0]), float(pos[1])))
        return targets

    def read_sonars(self, max_range=1.5):
        """Mengembalikan jarak tiap sonar (meter) dan titik rintangan di frame lokal robot."""
        distances = np.full(16, max_range, dtype=float)
        obstacle_points_local = []

        for i, h in enumerate(self.sonar_handles):
            res = self.sim.readProximitySensor(h)
            state = res[0]
            dist = res[1]
            if state > 0 and dist < max_range:
                distances[i] = dist
                sx, sy, sang = self.sonar_poses[i]
                ox = sx + dist * np.cos(sang)
                oy = sy + dist * np.sin(sang)
                obstacle_points_local.append((ox, oy, dist, sang))

        return distances, obstacle_points_local

    def set_wheel_velocities(self, w_left, w_right):
        self.sim.setJointTargetVelocity(self.left_motor, float(w_left))
        self.sim.setJointTargetVelocity(self.right_motor, float(w_right))

class ObstacleAvoidanceController:
    """Kinematika diferensial + APF + Wall-Following (Bug2 anti-osilasi)."""

    def __init__(self, wheel_radius, wheel_base, mode="APF_BUG2", param_set="SET_A"):
        self.r = wheel_radius
        self.L = wheel_base
        self.mode = mode
        self.param_set = param_set

        self.v_max = 0.35
        self.w_max = 1.8
        self.k_att = 1.4

        if param_set == "SET_A":
            self.k_rep = 0.20
            self.d0 = 0.70
            self.k_w = 2.0
        else:
            self.k_rep = 0.08
            self.d0 = 0.45
            self.k_w = 1.5

        self.wall_following = False
        self.wf_start_dist = 0.0

    @staticmethod
    def wrap_angle(angle):
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def compute_velocities(self, pose, goal, obstacle_points):
        x, y, yaw = pose
        gx, gy = goal

        dx_world = gx - x
        dy_world = gy - y
        dist_goal = float(np.hypot(dx_world, dy_world))

        if dist_goal < 0.25:
            return 0.0, 0.0, True

        angle_to_goal_world = np.arctan2(dy_world, dx_world)
        alpha = self.wrap_angle(angle_to_goal_world - yaw)
        f_att = self.k_att * np.array([np.cos(alpha), np.sin(alpha)])

        f_rep = np.zeros(2)
        min_front_dist = 999.0
        min_right_dist = 999.0

        for ox, oy, d, sang in obstacle_points:
            if -np.pi / 2 <= sang <= np.pi / 2:
                min_front_dist = min(min_front_dist, d)
            if -np.pi / 2 <= sang <= 0:
                min_right_dist = min(min_right_dist, d)

            if d < self.d0 and d > 0.01:
                mag = self.k_rep * (1.0 / d - 1.0 / self.d0) / (d ** 2)
                vec = -np.array([ox, oy]) / d
                f_rep += mag * vec

        # REM DARURAT ANTI-OSILASI: putar di tempat ke kiri (tanpa mundur) & kunci wall-following
        if min_front_dist < 0.36:
            if self.mode == "APF_BUG2" and not self.wall_following:
                self.wall_following = True
                self.wf_start_dist = dist_goal
            v = 0.0
            w = 1.5
        else:
            f_total = f_att + f_rep
            if self.mode == "APF_BUG2":
                if not self.wall_following:
                    if min_front_dist < 0.50 and np.linalg.norm(f_total) < 0.85:
                        self.wall_following = True
                        self.wf_start_dist = dist_goal
                else:
                    if dist_goal < self.wf_start_dist - 0.20 and min_front_dist > 0.65:
                        self.wall_following = False

            if self.wall_following:
                if min_front_dist < 0.45:
                    v = 0.0
                    w = 1.4
                elif min_right_dist > 0.60:
                    v = 0.22
                    w = -0.75
                elif min_right_dist < 0.38:
                    v = 0.16
                    w = 0.85
                else:
                    v = 0.26
                    w = 0.0
            else:
                desired_heading = float(np.arctan2(f_total[1], f_total[0]))
                if abs(desired_heading) > np.pi / 3:
                    v = 0.0
                else:
                    v = self.v_max * np.cos(desired_heading)
                    if dist_goal < 0.60:
                        v = min(v, max(0.10, 0.5 * dist_goal))
                    if min_front_dist < 0.50:
                        v *= 0.45
                w = self.k_w * desired_heading

        v = float(np.clip(v, -self.v_max, self.v_max))
        w = float(np.clip(w, -self.w_max, self.w_max))

        w_left = (v - (w * self.L / 2.0)) / self.r
        w_right = (v + (w * self.L / 2.0)) / self.r
        return w_left, w_right, False

def run_experiment(scenario_id=1, mode="APF_BUG2", param_set="SET_B", max_time=90.0):
    os.makedirs("soal2_obstacle_avoidance/logs", exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = f"soal2_obstacle_avoidance/logs/run_s{scenario_id}_{mode}_{param_set}_{timestamp}.csv"

    robot = PioneerP3DXRobot()
    print(f"Dimensi terbaca -> Jari-jari roda: {robot.wheel_radius:.4f} m | Jarak roda: {robot.wheel_base:.4f} m")

    targets = robot.get_target_positions(["/target1", "/target2", "/target3"])
    controller = ObstacleAvoidanceController(robot.wheel_radius, robot.wheel_base, mode=mode, param_set=param_set)

    robot.start_simulation()
    t0 = time.time()
    prev_x, prev_y, _ = robot.get_pose()
    path_length = 0.0
    min_obstacle_dist = 999.0
    collisions = 0
    current_idx = 0
    status = "TIMEOUT"

    with open(log_path, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "x", "y", "yaw", "target_idx", "min_sonar_dist", "w_left", "w_right", "status"])

        try:
            while (time.time() - t0) < max_time:
                t_now = time.time() - t0
                x, y, yaw = robot.get_pose()
                path_length += float(np.hypot(x - prev_x, y - prev_y))
                prev_x, prev_y = x, y

                distances, obs_points = robot.read_sonars(max_range=1.5)
                min_d = float(np.min(distances))
                min_obstacle_dist = min(min_obstacle_dist, min_d)

                # Deteksi tabrakan fisik (< 0.14 m dari tepi sensor)
                if min_d < 0.14:
                    collisions += 1
                    status = "COLLISION"
                    writer.writerow([f"{t_now:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, f"{min_d:.4f}", 0, 0, status])
                    break

                goal = targets[current_idx]
                w_l, w_r, reached = controller.compute_velocities((x, y, yaw), goal, obs_points)

                if reached:
                    print(f"[{t_now:.2f}s] Target {current_idx + 1} ({goal}) tercapai!")
                    current_idx += 1
                    controller.wall_following = False
                    if current_idx >= len(targets):
                        status = "SUCCESS"
                        writer.writerow([f"{t_now:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, f"{min_d:.4f}", 0, 0, status])
                        break
                    continue

                robot.set_wheel_velocities(w_l, w_r)
                writer.writerow([f"{t_now:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, f"{min_d:.4f}", f"{w_l:.3f}", f"{w_r:.3f}", "RUNNING"])
                time.sleep(0.05)
        finally:
            robot.stop_simulation()

    total_time = time.time() - t0
    print(f"\n=== HASIL SKENARIO {scenario_id} ({mode} | {param_set}) ===")
    print(f"Status          : {status}")
    print(f"Waktu tempuh    : {total_time:.2f} detik")
    print(f"Panjang lintasan: {path_length:.2f} meter")
    print(f"Jarak aman min  : {min_obstacle_dist:.3f} meter")
    print(f"Jumlah tabrakan : {collisions}")
    print(f"Log tersimpan   : {log_path}")


if __name__ == "__main__":
    run_experiment(scenario_id=1, mode="APF_BUG2", param_set="SET_A")
    run_experiment(scenario_id=1, mode="APF_BUG2", param_set="SET_B")