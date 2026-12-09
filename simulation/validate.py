"""Repeat the public test-drive routines using the free-base R4 simulation."""
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from drive import Robot
from routines import EDGE, GOING, LEGS, RISE, SOLE, STAND, StairTransfer, local_feet


def rounded(value):
    return np.round(value, 4).tolist()


def top_contacts(robot):
    """Only count contacts under a paw, on the horizontal face of the tread."""
    pairs = set(robot.contacts())
    soles = robot.d.site_xpos[robot.feet]
    result = {}
    for i, leg in enumerate(LEGS):
        x, y, z = soles[i]
        for level in range(4):
            terrain = "floor" if level == 0 else f"tread{level}"
            lo = EDGE + (level - 1)*GOING
            hi = EDGE + level*GOING if level < 3 else EDGE+2*GOING+1.25
            in_bounds = x < EDGE if level == 0 else lo <= x <= hi and abs(y) < .6
            if (in_bounds and (terrain, leg+"_foot") in pairs
                    and abs(z - SOLE - level*RISE) < .007):
                result[leg] = level
    return result


def stable(robot):
    return (robot.tilt < 8 and np.linalg.norm(robot.d.qvel[3:6]) < .6
            and len(top_contacts(robot)) == 4)


def joint_check(robot):
    data = mujoco.MjData(robot.m)
    pose = np.deg2rad([[25,-38,53],[-32,50,-41],[16,-22,17],[-20,-39,-40]])
    data.qpos[robot.q] = pose.ravel()
    mujoco.mj_forward(robot.m, data)
    predicted = local_feet(pose) + data.qpos[:3]
    error = np.max(np.linalg.norm(data.site_xpos[robot.feet]-predicted, axis=1))
    return {"passed": bool(error < 1e-6), "largest_FK_error_mm": round(1000*error,6)}


def trial(robot, name, fixture, action, seconds, corner=0, sign=-1):
    robot.reset(fixture, corner, sign)
    start = robot.d.qpos[:3].copy()
    tilt0 = robot.tilt
    knee_angle = float(np.rad2deg(robot.angles[corner,2]))
    entered = set(robot.contacts())
    motors_at_start = robot.powered
    if action in ("crawl","trot"):
        robot.gait = action
        robot.request[0] = 1
    else:
        robot.start(action)
    dwell = max_tilt = max_lift = max_speed = 0.
    max_torque = 0.
    deepest_tread_contact = 0.
    if action == "ascent":
        is_tread = np.array([robot.m.geom(i).name in ("tread1","tread2","tread3")
                             for i in range(robot.m.ngeom)])
    elevated_yaws = []
    support = {leg: [] for leg in LEGS}
    last_level = {leg: None for leg in LEGS}
    highest = start[2]
    max_offset = 0.
    final_drive = None
    for tick in range(round(seconds/.02)):
        if action in ("crawl","trot") and tick == 400:
            final_drive = robot.d.qpos[:3].copy()
            robot.request[:] = 0.
        if action == "ascent":
            for _ in range(round(.02/robot.dt)):
                robot.tick()
                contacts = robot.d.contact
                on_stairs = is_tread[contacts.geom].any(axis=1)
                deepest_tread_contact = max(deepest_tread_contact,
                                            -contacts.dist[on_stairs].min(initial=0.))
        else:
            robot.advance(.02)
        tops = top_contacts(robot)
        max_tilt = max(max_tilt, robot.tilt)
        highest = max(highest, robot.d.qpos[2])
        max_offset = max(max_offset,abs(robot.d.qpos[1]))
        max_speed = max(max_speed, np.linalg.norm(robot.d.qvel[:3]))
        max_torque = max(max_torque,np.max(np.abs(robot.d.ctrl[robot.act])))
        for leg, level in tops.items():
            if level != last_level[leg]:
                support[leg].append(level)
                last_level[leg] = level
        dwell = dwell + .02 if stable(robot) else 0.
        if action == "hello" and all(leg in tops for leg in LEGS[1:]):
            lift = robot.d.site_xpos[robot.feet[0],2] - SOLE
            max_lift = max(max_lift,lift)
            if lift>.018:
                elevated_yaws.append(np.rad2deg(robot.angles[0,0]))
    end = robot.d.qpos[:3].copy()
    standing = dwell >= .49 and abs(end[2] - .299 - RISE*min(top_contacts(robot).values(),default=0)) < .030
    passed = standing
    extra = {}
    if action == "on":
        passed = standing and not motors_at_start and robot.powered and start[2] < .11
    if action == "off":
        passed = not robot.powered and np.all(robot.d.ctrl[robot.act]==0) and end[2] < .11
    if action == "hello":
        sweep = np.ptp(elevated_yaws) if elevated_yaws else 0.
        extra = {"three_support_wave_clearance_mm":round(1000*max_lift,1),"lifted_yaw_sweep_deg":round(sweep,1)}
        passed = standing and max_lift>.025 and sweep>30
    if action in ("crawl","trot"):
        delta = final_drive-start
        extra = {"eight_second_displacement_m":rounded(delta)}
        passed = standing and delta[0]>.18 and abs(delta[1])<.18 and max_tilt<23
    if action == "knee":
        contact = ("floor",LEGS[corner]+"_knee_housing") in entered
        passed = standing and contact and knee_angle*sign>50 and tilt0>16
        extra = {"initial_knee_deg":round(knee_angle,1),"selected_knee_bearing_weight":contact}
    if action == "roll":
        passed = standing and tilt0>175 and start[2]<.065
    if action in ("ascent","descent"):
        expected = [0,1,2,3] if action=="ascent" else [3,2,1,0]
        def visits_in_order(path):
            remaining = iter(path)
            return all(level in remaining for level in expected)
        coverage = all(visits_in_order(path) for path in support.values())
        terminal = all(top_contacts(robot).get(leg) == expected[-1] for leg in LEGS)
        passed = standing and terminal and coverage and max_offset < .5
        extra = {"horizontal_treads_contacted":support,"final_landing":terminal,
                 "all_four_feet_visited_every_level":coverage,
                 "max_abs_chassis_y_m": round(max_offset,3)}
        if action == "ascent":
            passed = passed and deepest_tread_contact <= .0025 and robot.mode == "stand"
            extra["max_tread_penetration_mm"] = round(1000*deepest_tread_contact,3)
    return {"name":name,"passed":bool(passed),"start_m":rounded(start),"end_m":rounded(end),
            "initial_tilt_deg":round(tilt0,2),"end_tilt_deg":round(robot.tilt,2),
            "peak_tilt_deg":round(max_tilt,2),"final_stable_four_foot_seconds":round(dwell,2),
            "peak_motor_torque_Nm":round(max_torque,4),"motor_outputs_enabled_at_end":robot.powered,
            "status":robot.result or robot.mode,**extra}


def main():
    robot=Robot()
    trials=[("Power on","park","on",6),("Power off","stand","off",5),
            ("Hello","stand","hello",6),("Crawl","stand","crawl",10),("Trot","stand","trot",10)]
    results=[trial(robot,*item) for item in trials]
    for i,leg in enumerate(LEGS):
        for sign,description in [(-1,"outward"),(1,"inward")]:
            results.append(trial(robot,leg+" knee "+description,"knee","knee",5,i,sign))
    for item in [("Roll upright","inverted","roll",6),("Climb three steps","ascent","ascent",StairTransfer().duration+8),
                 ("Descend three steps","descent","descent",50)]:
        results.append(trial(robot,*item))
    report={"step_rise_mm":round(1000*RISE),"step_going_mm":round(1000*GOING),
            "model_mass_kg":round(robot.m.body_mass.sum(),5),"mujoco_version":mujoco.__version__,
            "sample_period_s":.02,"joint_frames":joint_check(robot),"trials":results}
    Path(__file__).with_name("results.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    print("Joint frames:",report["joint_frames"])
    for row in results:
        print("PASS" if row["passed"] else "INCOMPLETE",row["name"],row["status"])
    return 0 if report["joint_frames"]["passed"] and all(r["passed"] for r in results) else 1


if __name__=="__main__":
    raise SystemExit(main())
