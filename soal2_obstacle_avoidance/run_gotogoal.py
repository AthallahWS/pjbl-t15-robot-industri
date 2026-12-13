import csv
import os
import time
import numpy as np
from main_p3dx import PioneerP3DXRobot, ObstacleAvoidanceController


def run_gotogoal_baseline():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    log_dir = os.path.join(base_dir, "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, "gotogoal_coppeliasim.csv")

    robot = PioneerP3DXRobot()
    sim = robot.sim

    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.1)

    # Pindahkan kedua tanaman keluar arena agar jalur 100% bebas rintangan
    plant0 = sim.getObject("/indoorPlant[0]")
    plant1 = sim.getObject("/indoorPlant[1]")
    sim.setObjectPosition(plant0, -1, [8.0, 8.0, 0.165])
    sim.setObjectPosition(plant1, -1, [8.0, -8.0, 0.165])

    # Set posisi awal (0, 0, 0) dan 3 target berurutan (sama dengan Simulink)
    targets = [(1.5, 1.0), (-1.5, 1.5), (1.5, -1.5)]
    sim.setObjectPosition(robot.base_handle, -1, [0.0, 0.0, 0.1388])
    sim.setObjectOrientation(robot.base_handle, -1, [0.0, 0.0, 0.0])
    for i, (tx, ty) in enumerate(targets, start=1):
        th = sim.getObject(f"/target{i}")
        sim.setObjectPosition(th, -1, [tx, ty, 0.05])
    time.sleep(0.2)

    controller = ObstacleAvoidanceController(
        robot.wheel_radius, robot.wheel_base, mode="APF_BUG2", param_set="SET_A"
    )

    robot.start_simulation()
    prev_x, prev_y, _ = robot.get_pose()
    path_length = 0.0
    current_idx = 0
    status = "TIMEOUT"

    with open(log_path, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_sim", "x", "y", "yaw", "target_idx", "w_left", "w_right"])

        try:
            while True:
                t_sim = float(sim.getSimulationTime())
                if t_sim >= 60.0:
                    break

                x, y, yaw = robot.get_pose()
                path_length += float(np.hypot(x - prev_x, y - prev_y))
                prev_x, prev_y = x, y

                # obs_points kosong [] -> murni mode Go-to-Goal
                w_l, w_r, reached = controller.compute_velocities(
                    (x, y, yaw), targets[current_idx], []
                )
                if reached:
                    print(f"[t_sim={t_sim:5.2f}s] Target {current_idx + 1} {targets[current_idx]} tercapai!")
                    current_idx += 1
                    if current_idx >= len(targets):
                        status = "SUCCESS"
                        robot.set_wheel_velocities(0.0, 0.0)
                        writer.writerow([f"{t_sim:.4f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, "0.000", "0.000"])
                        break
                    continue

                robot.set_wheel_velocities(w_l, w_r)
                writer.writerow([f"{t_sim:.4f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", current_idx, f"{w_l:.3f}", f"{w_r:.3f}"])
                time.sleep(0.02)
        finally:
            robot.stop_simulation()

    print(f"\n=== GO-TO-GOAL TANPA RINTANGAN: {status} ===")
    print(f"Waktu simulasi  : {t_sim:.2f} detik")
    print(f"Panjang lintasan: {path_length:.2f} meter")
    print(f"Log tersimpan   : {log_path}")


if __name__ == "__main__":
    run_gotogoal_baseline()