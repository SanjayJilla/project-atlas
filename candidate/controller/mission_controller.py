"""
PROJECT ATLAS — Python Candidate Mission Controller (INCOMPLETE STARTER)

Prefer Python over JavaScript?
1. Open `candidate/atlas.config.json` and set:
     "mode": "command",
     "command": "python candidate/controller/mission_controller.py"
2. Implement `run_mission(client)` below using the documented low-level tools.
3. Run `npm run sim -- --scenario baseline --seed 42`, `npm run dev` (3D dashboard!),
   `npm run benchmark`, and `npm run validate -- --level 1` — everything works identically!
"""

import math
import sys
import traceback
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402

HOVER = 0.08
HOVERS = [0.08,0.05]
RELEASE_CLEARANCE = 0.010
SPEED = 0.8
CRUISE_HEIGHTS = [0.25, 0.30, 0.35, 0.45, 0.55, 0.65, 0.75]
VIA_X = [0.30, 0.45, 0.60]
VIA_Y = [0.0, 0.15, -0.15, 0.30, -0.30, 0.45, -0.45, 0.60, -0.60]
STEP = 0.05
MARGIN = 0.012
N_SAMPLES = 5
MAX_ROUNDS = 4
_dbg = {"n": 0}


def log(*a):
    print("[ctrl]", *a, flush=True)


def dbg(*a):
    if _dbg["n"] < 15:
        _dbg["n"] += 1
        log("DEBUG", *a)


# ---------- sensing ----------
def read_object(client, obj_id):
    ps, yaws, last = [], [], None
    for _ in range(N_SAMPLES):
        last = client.get_object_pose(obj_id)["data"]
        ps.append(last["position"])
        yaws.append(last.get("yaw", 0.0))
    pos = [sum(p[i] for p in ps) / len(ps) for i in range(3)]
    yaw = math.atan2(sum(math.sin(y) for y in yaws), sum(math.cos(y) for y in yaws))
    return pos, yaw, last


def joints_now(client):
    j = client.get_robot_state()["data"]["joints"]
    return j["positions"] if isinstance(j, dict) and "positions" in j else list(j)


def tip_now(client):
    return list(client.get_end_effector_pose()["data"]["position"])


# ---------- planning ----------
def ik(client, pos, yaw, seed):
    r = client.solve_ik({"position": list(pos), "yaw": yaw}, {"seedJoints": seed})
    if r.get("ok") and r.get("data", {}).get("joints"):
        return r["data"]["joints"]
    return None


def leg_free(client, p0, p1, yaw, q_seed):
    d = math.dist(p0, p1)
    n = max(1, int(math.ceil(d / STEP)))
    q_prev = q_seed
    for i in range(1, n + 1):
        t = i / n
        p = [p0[k] + (p1[k] - p0[k]) * t for k in range(3)]
        q = ik(client, p, yaw, q_prev)
        if q is None:
            dbg("IK failed at", [round(v, 3) for v in p], "yaw", round(yaw, 2))
            return None
        r = client.check_collision({"fromJoints": q_prev, "toJoints": q}, {"safetyMargin": MARGIN})
        if not r.get("ok") or r["data"].get("colliding"):
            dbg("collision at", [round(v, 3) for v in p], "margin", MARGIN,
                r.get("code"), str(r.get("data", {}).get("contacts"))[:200])
            return None
        q_prev = q
    return q_prev

def candidate_routes(p_from, p_to):
    fx, fy, fz = p_from
    tx, ty, tz = p_to
    yield [[tx, ty, tz]]
    for H in CRUISE_HEIGHTS:
        H = max(H, fz, tz)
        yield [[fx, fy, H], [tx, ty, H], [tx, ty, tz]]
    for H in CRUISE_HEIGHTS:
        H = max(H, fz, tz)
        for vx in VIA_X:
            for vy in VIA_Y:
                yield [[fx, fy, H], [vx, vy, H], [tx, ty, H], [tx, ty, tz]]

                
def plan_route(client, p_from, p_to, yaw):
    global MARGIN
    q0 = joints_now(client)
    for margin in (0.012, 0.006, 0.002, 0.0):
        MARGIN = margin
        for wps in candidate_routes(p_from, p_to):
            q, prev, ok = q0, p_from, True
            for wp in wps:
                q = leg_free(client, prev, wp, yaw, q)
                if q is None:
                    ok = False
                    break
                prev = wp
            if ok:
                log(f"route found with margin {margin * 1000:.0f} mm")
                return wps
    return None


def move(client, pos, yaw, mode="linear", speed=SPEED):
    pose = {"position": [float(v) for v in pos], "yaw": float(yaw)}
    for m in ((mode, "joint") if mode != "joint" else ("joint",)):
        r = client.move_to_pose(pose, {"speedScale": speed, "mode": m})
        if r.get("ok"):
            return True
        log(f"move {m} -> {[round(v, 3) for v in pos]} failed:", r.get("code"), r.get("message"))
    return False


def travel(client, p_to, yaw):
    p_from = tip_now(client)
    wps = plan_route(client, p_from, p_to, yaw)
    if wps is None:
        log("NO COLLISION-FREE ROUTE found to", [round(v, 3) for v in p_to])
        return False
    log("route:", [[round(v, 2) for v in w] for w in wps])
    for wp in wps:
        if not move(client, wp, yaw, "linear"):
            return False
    return True


# ---------- pick & place ----------
def pick(client, obj_id):
    for attempt in range(1, MAX_ROUNDS + 1):
        pos, yaw, raw = read_object(client, obj_id)
        if raw.get("held"):
            g = client.inspect_gripper()["data"]
            if g.get("holdingObjectId") == obj_id:
                return True
        x, y, z = pos
        log(f"pick attempt {attempt}: obj {[round(v, 4) for v in pos]} yaw={yaw:.3f}")
        if client.inspect_gripper()["data"].get("state") != "open":
            client.open_gripper()

        hover = None
        for h in HOVERS:
            if travel(client, [x, y, z + h], yaw) and \
               leg_free(client, [x, y, z + h], [x, y, z], yaw, joints_now(client)) is not None:
                hover = h
                break
        if hover is None:
            continue
        if not move(client, [x, y, z], yaw, "linear", 0.3):
            continue

        r = client.close_gripper()
        log("closeGripper:", r.get("code"), r.get("message"))
        g = client.inspect_gripper()["data"]
        if r.get("ok") and g.get("holdingObjectId") == obj_id:
            move(client, [x, y, z + hover], yaw, "linear", 0.4)
            g = client.inspect_gripper()["data"]
            if g.get("holdingObjectId") == obj_id:
                return True
            log("lost object during lift")
        log("grasp failed/slipped -> reopen and retry")
        client.open_gripper()
        move(client, [x, y, z + hover], yaw, "linear")
    return False


def dest_yaw_of(dest, fallback):
    for k in ("yaw", "targetYaw", "orientation"):
        if isinstance(dest.get(k), (int, float)):
            return float(dest[k])
    return fallback


def place(client, dest, obj_yaw):
    x, y, rest_z = dest["position"]
    surface = dest.get("surfaceZ", rest_z - 0.04)
    half_h = rest_z - surface
    place_z = surface + half_h + RELEASE_CLEARANCE
    yaw = dest_yaw_of(dest, obj_yaw)
    log(f"placing at {[round(x, 3), round(y, 3), round(place_z, 3)]} yaw={yaw:.3f}")

    if not travel(client, [x, y, place_z + HOVER], yaw):
        return False
    if not move(client, [x, y, place_z], yaw, "linear", 0.3):
        return False
    r = client.open_gripper()
    log("openGripper:", r.get("code"), r.get("message"))
    
    return r.get("ok", False)


def run_mission(client: AtlasClient) -> None:
    env = client.scan_environment()["data"]
    log("scenario:", env["scenarioId"])
    log("objects:", env["objects"])
    log("destination:", env["destination"])
    log("obstacles:", env["obstacles"])

    dest = env["destination"]
    obj_id = dest.get("targetObjectId") or env["objects"][0]["id"]

    for rnd in range(1, MAX_ROUNDS + 1):
        if not pick(client, obj_id):
            log("PICK FAILED")
            break
        _, obj_yaw, _ = read_object(client, obj_id)
        if not place(client, dest, obj_yaw):
            log("PLACE FAILED (will re-evaluate)")
        status = client.get_mission_status()["data"]
        log(f"round {rnd} status:", status["success"], status["criteria"])
        if status["success"]:
            return
        dest = client.scan_environment()["data"]["destination"]


if __name__ == "__main__":
    with AtlasClient() as atlas:
        try:
            run_mission(atlas)
        except Exception as e:
            print("[ctrl] CRASH:", repr(e), flush=True)
            print("[ctrl] TRACE:", " | ".join(traceback.format_exc().splitlines()[-6:]), flush=True)
            raise
