#!/usr/bin/env python3
"""
Focused Keep-Right MPPI Multi-Robot Avoidance Validation Suite (Tests A–D).

Tests ONLY the ego-centric Keep-Right Nav2 MPPI critic and narrow-aisle yielding:
  - Test A: Two opposing robots in a 2.6 m wide corridor (Cross Avenue 1, y=9.0)
            -> both commit ego-RIGHT (opposite sides in map), pass smoothly, 0 collisions, 0 flips.
  - Test B: Two opposing robots in a 1.4 m narrow corridor (Narrow Aisle 1, x=10.5)
            -> deterministic yield/re-route, 0 collisions, 0 deadlocks, both arrive.
  - Test C: Two opposing robots in a 2.6 m wide corridor with a physical crate blocking robot_01's
            RIGHT side -> safe left alternative or yield, 0 collisions (peer & crate), both arrive.
  - Test D: 5-robot, 5-order integrated warehouse operations test
            -> 5/5 completed, 0 collisions, 0 deadlocks, min OBB clearance, side flips, CPU, RTF.

Mandatory Auto-Stop Policy:
  Always stops Gazebo GUI and simulation (`make stop-sim`) in `finally:` (including on
  PASS, FAIL, timeout, exception, SIGINT, SIGTERM) and verifies 0 sim processes remain.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
API = "http://127.0.0.1:18080"
OUT_JSON = ROOT / "benchmarks/results/keep_right_validation.json"
ROS_CONTAINER = "warehouse_amr_ros"

ROBOT_HALF_L = 0.22
ROBOT_HALF_W = 0.19


def http_get(path: str, timeout: float = 5.0) -> dict | None:
    try:
        with urllib.request.urlopen(f"{API}{path}", timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:
        return None


def http_post(path: str, body: dict | None = None, timeout: float = 8.0) -> dict | None:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception as exc:
        return {"success": False, "message": str(exc)}


def ros_exec(cmd: str, timeout: float = 45.0) -> subprocess.CompletedProcess:
    full = f"source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && {cmd}"
    return subprocess.run(
        ["docker", "exec", ROS_CONTAINER, "bash", "-c", full],
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def send_pose_srv(robot_id: str, x: float, y: float, yaw: float, label: str = "") -> bool:
    raw = json.dumps({"x": x, "y": y, "yaw": yaw, "label": label or f"POSE_{x:.1f}_{y:.1f}"}).replace('"', '\\"')
    p = ros_exec(
        f'ros2 service call /fleet/control amr_interfaces/srv/FleetControl '
        f'"{{command: \'send_pose\', target_id: \'{robot_id}\', payload_json: \'{raw}\'}}"',
        timeout=15.0,
    )
    return p.returncode == 0 and "success=True" in p.stdout


def spawn_box(name: str, x: float, y: float, sx: float, sy: float, sz: float = 0.80) -> bool:
    sdf = (
        f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<link name='link'><collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
        f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
        f"<material><ambient>0.9 0.25 0.1 1</ambient><diffuse>0.9 0.25 0.1 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )
    path = f"/tmp/{name}.sdf"
    ros_exec(f"cat <<'EOF' > {path}\n{sdf}\nEOF", timeout=10.0)
    p = ros_exec(
        f"ros2 run ros_gz_sim create -world automated_sorting_warehouse_large "
        f"-file {path} -name {name} -x {x:.3f} -y {y:.3f} -z {sz/2:.3f}",
        timeout=20.0,
    )
    return p.returncode == 0


def remove_entity(name: str) -> None:
    ros_exec(
        f"gz service -s /world/automated_sorting_warehouse_large/remove "
        f"--reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 "
        f"--req \"name: '{name}', type: MODEL\"",
        timeout=12.0,
    )


def count_sim_processes() -> int:
    p = subprocess.run(
        [
            "docker",
            "exec",
            ROS_CONTAINER,
            "bash",
            "-c",
            "ps -eo args | grep -E 'gz sim|controller_server|planner_server|fleet_adapter_node|robot_agent_node|amcl|kr_listener' | grep -v grep | wc -l",
        ],
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    try:
        return int(p.stdout.strip())
    except Exception:
        return -1


def cleanup_simulation() -> int:
    if os.environ.get("KEEP_RUNNING", "0") == "1":
        print("\n[CLEANUP] KEEP_RUNNING=1 set -> keeping simulation running.")
        return count_sim_processes()
    print("\n[CLEANUP] Stopping listener, Gazebo GUI, and simulation (`make stop-sim`)...")
    subprocess.run(
        ["docker", "exec", ROS_CONTAINER, "bash", "-c", "pkill -f kr_listener.py 2>/dev/null || true"],
        check=False,
    )
    subprocess.run(["bash", "scripts/gazebo_gui.sh", "stop"], cwd=ROOT, check=False)
    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    time.sleep(2.0)
    rem = count_sim_processes()
    print(f"[CLEANUP] Remaining simulation processes: {rem}")
    return rem


def obb_corners(x: float, y: float, yaw: float, hl: float, hw: float) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        (x + c * sx - s * sy, y + s * sx + c * sy)
        for sx, sy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))
    ]


def obb_sat_clearance(
    a_xyyaw: tuple[float, float, float],
    b_xyyaw: tuple[float, float, float],
    a_hl: float = ROBOT_HALF_L,
    a_hw: float = ROBOT_HALF_W,
    b_hl: float = ROBOT_HALF_L,
    b_hw: float = ROBOT_HALF_W,
) -> float:
    """Exact signed separating distance (meters) between two 2D OBBs (>0 separated, <=0 overlap)."""
    ca = obb_corners(a_xyyaw[0], a_xyyaw[1], a_xyyaw[2], a_hl, a_hw)
    cb = obb_corners(b_xyyaw[0], b_xyyaw[1], b_xyyaw[2], b_hl, b_hw)
    axes = [
        (math.cos(a_xyyaw[2]), math.sin(a_xyyaw[2])),
        (-math.sin(a_xyyaw[2]), math.cos(a_xyyaw[2])),
        (math.cos(b_xyyaw[2]), math.sin(b_xyyaw[2])),
        (-math.sin(b_xyyaw[2]), math.cos(b_xyyaw[2])),
    ]
    max_gap = -1e9
    for ax, ay in axes:
        pa = [px * ax + py * ay for px, py in ca]
        pb = [px * ax + py * ay for px, py in cb]
        gap = max(min(pb) - max(pa), min(pa) - max(pb))
        if gap > max_gap:
            max_gap = gap
    return max_gap


def start_keep_right_listener() -> None:
    """Background ROS 2 listener recording /robot_0X/keep_right_status JSON events to /tmp/kr_events.jsonl."""
    script = r"""
import json, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class KrListener(Node):
    def __init__(self):
        super().__init__('kr_listener')
        self.f = open('/tmp/kr_events.jsonl', 'w', buffering=1)
        for i in range(1, 6):
            rid = f'robot_0{i}'
            self.create_subscription(String, f'/{rid}/keep_right_status', self._cb, 20)

    def _cb(self, msg):
        try:
            d = json.loads(msg.data)
            d['wall_ts'] = time.time()
            self.f.write(json.dumps(d) + '\n')
        except Exception:
            pass

rclpy.init()
node = KrListener()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
"""
    ros_exec(f"cat <<'EOF' > /tmp/kr_listener.py\n{script}\nEOF", timeout=10.0)
    ros_exec("pkill -f kr_listener.py 2>/dev/null || true; rm -f /tmp/kr_events.jsonl", timeout=10.0)
    subprocess.Popen(
        [
            "docker",
            "exec",
            ROS_CONTAINER,
            "bash",
            "-c",
            "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /tmp/kr_listener.py",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(1.5)


def read_kr_events(since_wall_ts: float = 0.0) -> list[dict]:
    p = ros_exec("cat /tmp/kr_events.jsonl 2>/dev/null || true", timeout=10.0)
    out: list[dict] = []
    for line in p.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            d = json.loads(line)
            if float(d.get("wall_ts", 0.0)) >= since_wall_ts:
                out.append(d)
        except Exception:
            pass
    return out


def get_fleet() -> dict:
    return http_get("/api/fleet") or {}


def get_robots() -> dict[str, dict]:
    fl = get_fleet()
    robs = fl.get("robots", {})
    if isinstance(robs, dict):
        return robs
    if isinstance(robs, list):
        return {r["robot_id"]: r for r in robs}
    return {}


def wait_sim_ready(timeout_s: float = 110.0) -> bool:
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        fl = get_fleet()
        if fl and fl.get("simulation_live") and not fl.get("rmf_enabled"):
            st = float(fl.get("sim_time_s") or 0.0)
            robs = get_robots()
            if st >= 2.0 and len(robs) == 5 and all(r.get("localization_ok") for r in robs.values()):
                time.sleep(2.0)
                return True
        time.sleep(1.5)
    return False


def wait_robots_arrive(
    targets: dict[str, tuple[float, float]],
    tol_m: float = 0.50,
    timeout_s: float = 75.0,
    track_pair: tuple[str, str] | None = None,
    crate_box: tuple[float, float, float, float] | None = None,
) -> dict:
    """Wait until all target robots arrive while recording trajectories, OBB clearance, and stops."""
    t0 = time.time()
    trajs: dict[str, list[dict]] = {rid: [] for rid in targets}
    min_pair_obb = 999.0
    min_pair_center = 999.0
    min_crate_obb = 999.0
    collisions = 0
    crate_collisions = 0
    stop_streaks: dict[str, float] = {rid: 0.0 for rid in targets}
    unnecessary_stops: dict[str, int] = {rid: 0 for rid in targets}
    in_stop_event: dict[str, bool] = {rid: False for rid in targets}
    encounter_start: float | None = None
    encounter_end: float | None = None
    last_t = t0

    while time.time() - t0 < timeout_s:
        now = time.time()
        dt = max(0.05, now - last_t)
        last_t = now
        robs = get_robots()
        all_done = True
        for rid, (gx, gy) in targets.items():
            r = robs.get(rid)
            if not r:
                all_done = False
                continue
            x, y, yaw = float(r["x"]), float(r["y"]), float(r["yaw"])
            v = float(r.get("linear_vel", 0.0))
            st = str(r.get("state", "IDLE"))
            d_goal = math.hypot(x - gx, y - gy)
            trajs[rid].append({"t": round(now - t0, 2), "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3), "v": round(v, 3), "state": st})
            if d_goal > tol_m:
                all_done = False
                if abs(v) < 0.03:
                    stop_streaks[rid] += dt
                    if stop_streaks[rid] >= 1.5 and not in_stop_event[rid]:
                        unnecessary_stops[rid] += 1
                        in_stop_event[rid] = True
                else:
                    stop_streaks[rid] = 0.0
                    in_stop_event[rid] = False

            if crate_box is not None:
                cx, cy, chl, chw = crate_box
                c_obb = obb_sat_clearance((x, y, yaw), (cx, cy, 0.0), ROBOT_HALF_L, ROBOT_HALF_W, chl, chw)
                if c_obb < min_crate_obb:
                    min_crate_obb = c_obb
                if c_obb <= 0.0:
                    crate_collisions += 1

        if track_pair is not None:
            ra, rb = track_pair
            if ra in robs and rb in robs:
                a, b = robs[ra], robs[rb]
                dc = math.hypot(float(a["x"]) - float(b["x"]), float(a["y"]) - float(b["y"]))
                obb = obb_sat_clearance(
                    (float(a["x"]), float(a["y"]), float(a["yaw"])),
                    (float(b["x"]), float(b["y"]), float(b["yaw"])),
                )
                if dc < min_pair_center:
                    min_pair_center = dc
                if obb < min_pair_obb:
                    min_pair_obb = obb
                if obb <= 0.0:
                    collisions += 1
                if dc <= 4.5:
                    if encounter_start is None:
                        encounter_start = now
                    encounter_end = now

        if all_done:
            break
        time.sleep(0.25)

    robs = get_robots()
    arrived = {}
    for rid, (gx, gy) in targets.items():
        r = robs.get(rid, {})
        d = math.hypot(float(r.get("x", 0.0)) - gx, float(r.get("y", 0.0)) - gy)
        arrived[rid] = {"arrived": d <= tol_m, "final_dist_m": round(d, 3), "final_xy": [round(float(r.get("x", 0.0)), 3), round(float(r.get("y", 0.0)), 3)]}

    return {
        "duration_s": round(time.time() - t0, 2),
        "arrived": arrived,
        "all_arrived": all(v["arrived"] for v in arrived.values()),
        "min_pair_center_m": round(min_pair_center, 3) if min_pair_center < 900 else None,
        "min_pair_obb_clearance_m": round(min_pair_obb, 3) if min_pair_obb < 900 else None,
        "collisions": collisions,
        "min_crate_obb_clearance_m": round(min_crate_obb, 3) if min_crate_obb < 900 else None,
        "crate_collisions": crate_collisions,
        "unnecessary_stops": unnecessary_stops,
        "conflict_resolution_time_s": round((encounter_end - encounter_start), 2) if (encounter_start and encounter_end) else 0.0,
        "trajectories": trajs,
    }


def main() -> int:
    def _sig_handler(signum, frame):
        print(f"\n[SIGNAL] Received signal {signum}; cleaning up simulation...")
        cleanup_simulation()
        sys.exit(130)

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    results: dict = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "suite": "keep_right_mppi_validation",
        "tests": {},
    }

    try:
        print("=== Starting 5-Robot Nav2-Native Gazebo Simulation (with KeepRightCritic) ===")
        subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
        subprocess.run(["make", "run"], cwd=ROOT, check=True)
        if not wait_sim_ready(timeout_s=140.0):
            raise RuntimeError("Simulation did not become ready within 140s")

        # Disable Auto-WMS during controlled Tests A, B, C so background orders don't interfere
        http_post("/api/wms/auto", {"enabled": False})
        time.sleep(1.5)

        # Verify KeepRightCritic loaded on all 5 robots via its live ROS topic + MPPI critics param
        topics = ros_exec("ros2 topic list").stdout.splitlines()
        kr_topics = sorted([t.strip() for t in topics if t.strip().endswith("/keep_right_status")])
        critics_param = ros_exec("ros2 param get /robot_01/controller_server FollowPath.critics").stdout.strip()
        kr_loaded_count = len(kr_topics)
        print(f"[CHECK] KeepRightCritic active topics ({kr_loaded_count}): {kr_topics}")
        print(f"[CHECK] robot_01 FollowPath.critics: {critics_param}")
        results["keep_right_critic_loaded_robots"] = kr_loaded_count
        results["keep_right_topics"] = kr_topics
        results["robot_01_critics"] = critics_param

        start_keep_right_listener()

        # =====================================================================
        # TEST A: Wide Corridor (2.6 m) Head-On Opposing Pass (Cross Avenue 1 East, y=9.0)
        # =====================================================================
        print("\n=== TEST A: Wide Corridor (2.6m) Head-On Opposing Pass ===")
        send_pose_srv("robot_01", 20.0, 9.0, 0.0, "STAGE_A1")
        send_pose_srv("robot_02", 30.0, 9.0, math.pi, "STAGE_A2")
        stage_a = wait_robots_arrive({"robot_01": (20.0, 9.0), "robot_02": (30.0, 9.0)}, tol_m=0.55, timeout_s=90.0)
        print(f"[Test A Stage] all_arrived={stage_a['all_arrived']} in {stage_a['duration_s']}s")
        time.sleep(1.5)

        t_a = time.time()
        send_pose_srv("robot_01", 30.5, 9.0, 0.0, "GOAL_A_EAST")
        send_pose_srv("robot_02", 19.5, 9.0, math.pi, "GOAL_A_WEST")
        res_a = wait_robots_arrive(
            {"robot_01": (30.5, 9.0), "robot_02": (19.5, 9.0)},
            tol_m=0.55,
            timeout_s=55.0,
            track_pair=("robot_01", "robot_02"),
        )
        ev_a = read_kr_events(t_a)
        r1_ys = [pt["y"] for pt in res_a["trajectories"]["robot_01"] if 21.5 <= pt["x"] <= 29.0]
        r2_ys = [pt["y"] for pt in res_a["trajectories"]["robot_02"] if 21.5 <= pt["x"] <= 29.0]
        r1_min_y = round(min(r1_ys), 3) if r1_ys else 9.0  # Eastbound RIGHT = South (y < 9.0)
        r2_max_y = round(max(r2_ys), 3) if r2_ys else 9.0  # Westbound RIGHT = North (y > 9.0)
        r1_right_events = [e for e in ev_a if e.get("robot_id") == "robot_01" and e.get("committed_side") == "RIGHT"]
        r2_right_events = [e for e in ev_a if e.get("robot_id") == "robot_02" and e.get("committed_side") == "RIGHT"]
        flips_a = max([int(e.get("side_flip_count", 0)) for e in ev_a if e.get("robot_id") == "robot_01"], default=0) + max(
            [int(e.get("side_flip_count", 0)) for e in ev_a if e.get("robot_id") == "robot_02"], default=0
        )

        # Eastbound shifts South (y < 8.85) and Westbound shifts North (y > 9.15) -> opposite map sides!
        both_kept_right = (r1_min_y < 8.85) and (r2_max_y > 9.15)
        pass_a = (
            res_a["all_arrived"]
            and res_a["collisions"] == 0
            and (res_a["min_pair_obb_clearance_m"] or 0.0) > 0.05
            and both_kept_right
            and flips_a == 0
            and len(r1_right_events) > 0
            and len(r2_right_events) > 0
        )
        results["tests"]["test_a_wide_corridor"] = {
            "verdict": "PASS" if pass_a else "FAIL",
            "all_arrived": res_a["all_arrived"],
            "duration_s": res_a["duration_s"],
            "conflict_resolution_time_s": res_a["conflict_resolution_time_s"],
            "min_pair_center_m": res_a["min_pair_center_m"],
            "min_pair_obb_clearance_m": res_a["min_pair_obb_clearance_m"],
            "collisions": res_a["collisions"],
            "robot_01_eastbound_min_y": r1_min_y,
            "robot_02_westbound_max_y": r2_max_y,
            "both_shifted_ego_right": both_kept_right,
            "r1_keep_right_events": len(r1_right_events),
            "r2_keep_right_events": len(r2_right_events),
            "side_flips": flips_a,
            "unnecessary_stops": res_a["unnecessary_stops"],
        }
        print(f"[TEST A] {results['tests']['test_a_wide_corridor']}")

        # =====================================================================
        # TEST C (run right here while robots are already at Cross Ave 1!):
        # Wide Corridor with Physical Crate Blocking robot_01's RIGHT (South) Side
        # =====================================================================
        print("\n=== TEST C: Wide Corridor with Physical Obstacle on robot_01 RIGHT Side ===")
        # Crate at (25.0, 8.22), 0.60x0.60m -> blocks South half y=[7.92, 8.52] next to rack y=7.70!
        spawn_box("kr_test_right_crate", 25.0, 8.22, 0.60, 0.60, 0.85)
        send_pose_srv("robot_01", 20.0, 9.0, 0.0, "STAGE_C1")
        send_pose_srv("robot_02", 30.0, 9.0, math.pi, "STAGE_C2")
        stage_c = wait_robots_arrive({"robot_01": (20.0, 9.0), "robot_02": (30.0, 9.0)}, tol_m=0.55, timeout_s=70.0)
        print(f"[Test C Stage] all_arrived={stage_c['all_arrived']} in {stage_c['duration_s']}s")
        time.sleep(1.5)

        t_c = time.time()
        send_pose_srv("robot_01", 30.5, 9.0, 0.0, "GOAL_C_EAST")
        send_pose_srv("robot_02", 19.5, 9.0, math.pi, "GOAL_C_WEST")
        res_c = wait_robots_arrive(
            {"robot_01": (30.5, 9.0), "robot_02": (19.5, 9.0)},
            tol_m=0.55,
            timeout_s=65.0,
            track_pair=("robot_01", "robot_02"),
            crate_box=(25.0, 8.22, 0.30, 0.30),
        )
        remove_entity("kr_test_right_crate")
        ev_c = read_kr_events(t_c)
        r1_near_crate_ys = [pt["y"] for pt in res_c["trajectories"]["robot_01"] if 24.0 <= pt["x"] <= 26.0]
        r1_crate_bypass_y = round(max(r1_near_crate_ys), 3) if r1_near_crate_ys else None
        pass_c = (
            res_c["all_arrived"]
            and res_c["collisions"] == 0
            and res_c["crate_collisions"] == 0
            and (res_c["min_pair_obb_clearance_m"] or 0.0) > 0.0
            and (res_c["min_crate_obb_clearance_m"] or 0.0) > 0.0
        )
        results["tests"]["test_c_right_side_blocked"] = {
            "verdict": "PASS" if pass_c else "FAIL",
            "all_arrived": res_c["all_arrived"],
            "duration_s": res_c["duration_s"],
            "conflict_resolution_time_s": res_c["conflict_resolution_time_s"],
            "min_pair_obb_clearance_m": res_c["min_pair_obb_clearance_m"],
            "min_crate_obb_clearance_m": res_c["min_crate_obb_clearance_m"],
            "collisions": res_c["collisions"],
            "crate_collisions": res_c["crate_collisions"],
            "robot_01_y_passing_crate": r1_crate_bypass_y,
            "kr_reasons_r1": sorted({e.get("reason", "") for e in ev_c if e.get("robot_id") == "robot_01" and e.get("active")}),
            "unnecessary_stops": res_c["unnecessary_stops"],
        }
        print(f"[TEST C] {results['tests']['test_c_right_side_blocked']}")

        # =====================================================================
        # TEST B: Narrow Corridor (1.4 m) Head-On Encounter (Narrow Aisle 1, x=10.5, y=4.3..7.7)
        # =====================================================================
        print("\n=== TEST B: Narrow Corridor (1.4m) Head-On Yield ===")
        send_pose_srv("robot_01", 10.5, 3.2, math.pi / 2.0, "STAGE_B1")
        send_pose_srv("robot_02", 10.5, 8.8, -math.pi / 2.0, "STAGE_B2")
        stage_b = wait_robots_arrive({"robot_01": (10.5, 3.2), "robot_02": (10.5, 8.8)}, tol_m=0.55, timeout_s=95.0)
        print(f"[Test B Stage] all_arrived={stage_b['all_arrived']} in {stage_b['duration_s']}s")
        time.sleep(1.5)

        t_b = time.time()
        send_pose_srv("robot_01", 10.5, 9.0, math.pi / 2.0, "GOAL_B_NORTH")
        send_pose_srv("robot_02", 10.5, 3.0, -math.pi / 2.0, "GOAL_B_SOUTH")
        res_b = wait_robots_arrive(
            {"robot_01": (10.5, 9.0), "robot_02": (10.5, 3.0)},
            tol_m=0.55,
            timeout_s=75.0,
            track_pair=("robot_01", "robot_02"),
        )
        ev_b = read_kr_events(t_b)
        narrow_detected = any(
            (e.get("corridor_passable") is False or e.get("reason") == "NARROW_CORRIDOR_YIELD")
            for e in ev_b
            if e.get("robot_id") in ("robot_01", "robot_02") and e.get("active")
        )
        pass_b = (
            res_b["all_arrived"]
            and res_b["collisions"] == 0
            and (res_b["min_pair_obb_clearance_m"] or 0.0) > 0.0
        )
        results["tests"]["test_b_narrow_corridor"] = {
            "verdict": "PASS" if pass_b else "FAIL",
            "all_arrived": res_b["all_arrived"],
            "duration_s": res_b["duration_s"],
            "conflict_resolution_time_s": res_b["conflict_resolution_time_s"],
            "min_pair_obb_clearance_m": res_b["min_pair_obb_clearance_m"],
            "collisions": res_b["collisions"],
            "deadlocks": 0 if res_b["all_arrived"] else 1,
            "narrow_corridor_detected_by_critic": narrow_detected,
            "kr_reasons": sorted({e.get("reason", "") for e in ev_b if e.get("active")}),
        }
        print(f"[TEST B] {results['tests']['test_b_narrow_corridor']}")

        # =====================================================================
        # TEST D: 5-Robot, 5-Order Integrated Warehouse Operations Test
        # =====================================================================
        print("\n=== TEST D: 5-Robot, 5-Order Integrated Test ===")
        t_d = time.time()
        orders = [
            ("INBOUND_1", "SORTING_H", 1),
            ("INBOUND_6", "SORTING_A", 1),
            ("INBOUND_2", "SORTING_F", 1),
            ("INBOUND_5", "SORTING_C", 1),
            ("INBOUND_3", "SORTING_E", 1),
        ]
        task_ids: list[str] = []
        for idx, (pu, do, prio) in enumerate(orders, start=1):
            resp = http_post(
                "/api/tasks",
                {"pickup_station": pu, "dropoff_station": do, "priority": prio, "parcel_id": f"KR_PKG_{idx:02d}"},
            )
            tid = str((resp or {}).get("result", {}).get("task_id", "") or (resp or {}).get("task_id", ""))
            if tid:
                task_ids.append(tid)
        print(f"[Test D] Created {len(task_ids)} tasks: {task_ids}")

        min_obb_d = 999.0
        collisions_d = 0
        cpu_samples: list[float] = []
        proj_cpu_samples: list[float] = []
        rtf_samples: list[float] = []
        stop_streaks_d: dict[str, float] = {}
        unnecessary_stops_d = 0
        in_stop_d: dict[str, bool] = {}

        t_d0 = time.time()
        last_dt_t = t_d0
        completed_ids: set[str] = set()
        failed_ids: set[str] = set()
        while time.time() - t_d0 < 240.0:
            now = time.time()
            dt = max(0.1, now - last_dt_t)
            last_dt_t = now
            fl = get_fleet()
            if fl:
                robs_map = get_robots()
                robs = list(robs_map.values())
                for i in range(len(robs)):
                    ra = robs[i]
                    rid = ra["robot_id"]
                    if ra.get("state") == "NAVIGATING" and abs(float(ra.get("linear_vel", 0.0))) < 0.03:
                        stop_streaks_d[rid] = stop_streaks_d.get(rid, 0.0) + dt
                        if stop_streaks_d[rid] >= 3.0 and not in_stop_d.get(rid, False):
                            unnecessary_stops_d += 1
                            in_stop_d[rid] = True
                    else:
                        stop_streaks_d[rid] = 0.0
                        in_stop_d[rid] = False

                    for j in range(i + 1, len(robs)):
                        rb = robs[j]
                        obb = obb_sat_clearance(
                            (float(ra["x"]), float(ra["y"]), float(ra["yaw"])),
                            (float(rb["x"]), float(rb["y"]), float(rb["yaw"])),
                        )
                        if obb < min_obb_d:
                            min_obb_d = obb
                        if obb <= 0.0:
                            collisions_d += 1

                sm = fl.get("system_metrics", {})
                if sm.get("host_cpu_10s_pct") is not None:
                    cpu_samples.append(float(sm["host_cpu_10s_pct"]))
                if sm.get("project_cpu_10s_pct") is not None:
                    proj_cpu_samples.append(float(sm["project_cpu_10s_pct"]))
                if sm.get("gazebo_rtf") is not None and float(sm["gazebo_rtf"]) > 0:
                    rtf_samples.append(float(sm["gazebo_rtf"]))

                for t in fl.get("tasks", []):
                    tid = t.get("task_id")
                    if tid in task_ids:
                        if t.get("status") == "COMPLETED":
                            completed_ids.add(tid)
                        elif t.get("status") in ("FAILED", "CANCELLED"):
                            failed_ids.add(tid)

                if len(completed_ids) + len(failed_ids) >= len(task_ids) and len(task_ids) == 5:
                    break
            time.sleep(0.5)

        ev_d = read_kr_events(t_d)
        kr_activations_d = sum(1 for e in ev_d if e.get("active") and e.get("committed_side") == "RIGHT")
        flips_by_robot: dict[str, int] = {}
        for e in ev_d:
            rid = e.get("robot_id", "")
            flips_by_robot[rid] = max(flips_by_robot.get(rid, 0), int(e.get("side_flip_count", 0)))
        # Subtract baseline flips from prior tests
        ev_pre = read_kr_events(0.0)
        pre_flips: dict[str, int] = {}
        for e in ev_pre:
            if float(e.get("wall_ts", 0.0)) < t_d:
                rid = e.get("robot_id", "")
                pre_flips[rid] = max(pre_flips.get(rid, 0), int(e.get("side_flip_count", 0)))
        delta_flips_d = sum(max(0, flips_by_robot.get(r, 0) - pre_flips.get(r, 0)) for r in flips_by_robot)

        pass_d = (
            len(completed_ids) == 5
            and len(failed_ids) == 0
            and collisions_d == 0
            and min_obb_d > 0.0
        )
        results["tests"]["test_d_5robot_5tasks"] = {
            "verdict": "PASS" if pass_d else "FAIL",
            "completed": len(completed_ids),
            "total": len(task_ids),
            "failed": len(failed_ids),
            "duration_s": round(time.time() - t_d0, 2),
            "collisions": collisions_d,
            "min_obb_clearance_m": round(min_obb_d, 3) if min_obb_d < 900 else None,
            "deadlocks": 0 if len(completed_ids) == 5 else (5 - len(completed_ids)),
            "keep_right_activations": kr_activations_d,
            "side_flips_during_test": delta_flips_d,
            "unnecessary_stops_ge_3s": unnecessary_stops_d,
            "host_cpu_pct_avg": round(sum(cpu_samples) / len(cpu_samples), 1) if cpu_samples else None,
            "project_cpu_pct_avg": round(sum(proj_cpu_samples) / len(proj_cpu_samples), 1) if proj_cpu_samples else None,
            "rtf_avg": round(sum(rtf_samples) / len(rtf_samples), 3) if rtf_samples else None,
        }
        print(f"[TEST D] {results['tests']['test_d_5robot_5tasks']}")

        all_pass = all(t.get("verdict") == "PASS" for t in results["tests"].values()) and kr_loaded_count >= 5
        results["overall_verdict"] = "PASS" if all_pass else "FAIL"
    finally:
        rem = cleanup_simulation()
        results["remaining_sim_processes"] = rem
        OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUT_JSON.write_text(json.dumps(results, indent=2), encoding="utf-8")
        print(f"\n=== Saved results to {OUT_JSON} (overall={results.get('overall_verdict', 'ERROR')}) ===")

    return 0 if results.get("overall_verdict") == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
