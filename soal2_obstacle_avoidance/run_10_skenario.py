import csv
import os
import time
import numpy as np
from datetime import datetime
from main_p3dx import PioneerP3DXRobot, ObstacleAvoidanceController


# 10 Skenario: (start_xy_yaw, plant0_xy, plant1_xy, [target1, target2, target3], pakai_U_trap)
SCENARIOS = [
    # S1: Baseline (sama seperti scene awal)
    ((0.0, 0.0, 0.0), (-1.05, -0.70), (-1.125, 0.475), [(1.5, 1.0), (-1.5, 1.5), (1.5, -1.5)], False),
    # S2: Rintangan di tengah jalur diagonal
    ((-1.6, -1.6, 0.78), (-0.3, -0.3), (0.5, 0.5), [(0.0, 1.5), (1.5, 1.5), (1.5, -1.5)], False),
    # S3: Celah lebar di tengah
    ((-1.6, 0.0, 0.0), (0.0, 0.85), (0.0, -0.85), [(1.6, 0.0), (1.4, 1.4), (-1.4, 1.4)], False),
    # S4: Rute zig-zag
    ((1.6, 1.6, -2.35), (0.4, 0.6), (-0.5, -0.4), [(-1.5, 1.2), (1.2, -0.2), (-1.5, -1.5)], False),
    # S5: Mulai dari kanan bawah ke kiri atas
    ((1.5, -1.5, 2.35), (0.2, -0.5), (-0.6, 0.6), [(-1.5, -1.2), (-1.5, 1.5), (1.2, 1.5)], False),
    # S6: Dua tanaman sejajar horizontal
    ((0.0, -1.6, 1.57), (-0.75, 0.0), (0.75, 0.0), [(0.0, 1.6), (-1.5, 1.2), (1.5, -1.2)], False),
    # S7: Dua tanaman sejajar vertikal
    ((-1.6, 0.2, 0.0), (0.0, 0.7), (0.0, -0.7), [(1.5, 1.3), (1.5, -1.3), (-1.4, -1.4)], False),
    # S8: Rute memutar penuh 4 kuadran
    ((-1.5, 1.5, -0.78), (-0.4, 0.2), (0.5, -0.5), [(1.5, 1.5), (1.5, -1.5), (-1.5, -1.5)], False),
    # S9: Jebakan huruf U (target di balik dinding U)
    ((-1.5, 0.0, 0.0), (-1.5, 1.6), (1.6, -1.6), [(1.5, 0.0), (1.4, 1.4), (-1.4, -1.4)], True),
    # S10: Jebakan huruf U + rute diagonal
    ((-1.5, -0.2, 0.0), (1.6, 1.6), (-1.6, -1.6), [(1.5, 0.3), (0.0, 1.6), (-1.5, 1.4)], True),
]


def wait_until_stopped(sim):
    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.1)


def create_u_trap(sim):
    """Membuat 3 dinding berbentuk huruf U menghadap kiri (mulut U di x=-0.35, dasar U di x=0.35)."""
    walls = []
    specs = [
        ([0.10, 1.20, 0.40], [0.35, 0.00, 0.20]),   # dinding belakang U
        ([0.70, 0.10, 0.40], [0.00, 0.55, 0.20]),   # dinding atas U
        ([0.70, 0.10, 0.40], [0.00, -0.55, 0.20]),  # dinding bawah U
    ]
    prop = (
        sim.objectspecialproperty_collidable
        | sim.objectspecialproperty_measurable
        | sim.objectspecialproperty_detectable
    )
    for size, pos in specs:
        h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size, 0)
        sim.setObjectSpecialProperty(h, prop)
        sim.setObjectPosition(h, -1, pos)
        walls.append(h)
    return walls


def run_all_scenarios():
    os.makedirs("soal2_obstacle_avoidance/logs", exist_ok=True)
    robot = PioneerP3DXRobot()
    sim = robot.sim

    plant0 = sim.getObject("/indoorPlant[0]")
    plant1 = sim.getObject("/indoorPlant[1]")
    target_handles = [sim.getObject(f"/target{i}") for i in (1, 2, 3)]

    summary_rows = []
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    for idx, (start_pose, p0, p1, targets, use_u) in enumerate(SCENARIOS, start=1):
        wait_until_stopped(sim)

        # Atur posisi awal robot, tanaman, dan target
        sim.setObjectPosition(robot.base_handle, -1, [start_pose[0], start_pose[1], 0.1388])
        sim.setObjectOrientation(robot.base_handle, -1, [0.0, 0.0, start_pose[2]])
        sim.setObjectPosition(plant0, -1, [p0[0], p0[1], 0.165])
        sim.setObjectPosition(plant1, -1, [p1[0], p1[1], 0.165])
        for th, (tx, ty) in zip(target_handles, targets):
            sim.setObjectPosition(th, -1, [tx, ty, 0.05])

        u_walls = create_u_trap(sim) if use_u else []
        time.sleep(0.2)

        controller = ObstacleAvoidanceController(
            robot.wheel_radius, robot.wheel_base, mode="APF_BUG2", param_set="SET_A"
        )
        log_path = f"soal2_obstacle_avoidance/logs/skenario_{idx:02d}_SET_A_{timestamp}.csv"

        robot.start_simulation()
        t0 = time.time()
        prev_x, prev_y, _ = robot.get_pose()
        path_length = 0.0
        min_obs_dist = 999.0
        collisions = 0
        current_idx = 0
        status = "TIMEOUT"

        with open(log_path, mode="w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["t", "x", "y", "yaw", "target_idx", "min_sonar_dist", "w_left", "w_right", "status"])

            try:
                while (time.time() - t0) < 90.0:
                    t_now = time.time() - t0
                    x, y, yaw = robot.get_pose()
                    path_length += float(np.hypot(x - prev_x, y - prev_y))
                    prev_x, prev_y = x, y

                    distances, obs_points = robot.read_sonars(max_range=1.5)
                    min_d = float(np.min(distances))
                    min_obs_dist = min(min_obs_dist, min_d)

                    if min_d < 0.14:
                        collisions += 1
                        status = "COLLISION"
                        writer.writerow([f"{t_now:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, f"{min_d:.4f}", 0, 0, status])
                        break

                    w_l, w_r, reached = controller.compute_velocities((x, y, yaw), targets[current_idx], obs_points)
                    if reached:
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
                wait_until_stopped(sim)
                if u_walls:
                    sim.removeObjects(u_walls)

        total_time = time.time() - t0
        jenis = "U-Trap" if use_u else "Normal"
        print(f"Skenario {idx:02d} ({jenis:6s}) | {status:9s} | Waktu: {total_time:5.2f}s | Lintasan: {path_length:5.2f}m | Jarak Min: {min_obs_dist:.3f}m | Tabrakan: {collisions}")
        summary_rows.append([idx, jenis, status, f"{total_time:.2f}", f"{path_length:.2f}", f"{min_obs_dist:.3f}", collisions, log_path])

    rekap_path = f"soal2_obstacle_avoidance/logs/rekap_10_skenario_{timestamp}.csv"
    with open(rekap_path, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Skenario", "Jenis", "Status", "Waktu_s", "Lintasan_m", "Jarak_Aman_Min_m", "Tabrakan", "File_Log"])
        writer.writerows(summary_rows)

    sukses = sum(1 for r in summary_rows if r[2] == "SUCCESS")
    print(f"\n=== SELESAI: {sukses}/10 SKENARIO SUKSES ===")
    print(f"Rekap tabel tersimpan di: {rekap_path}")


if __name__ == "__main__":
    run_all_scenarios()