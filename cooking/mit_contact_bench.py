"""Fixed-wrist Hand 2.2 MIT_V2-law bench, calibration, and portable log replay.

Only MuJoCo runs here; no SDK imports or device discovery. Object force is a
reference channel. The position-error detector and probe never receive it.
"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .cutting.setup750 import GLOVE
from .mit_contact import Calibration, Detector, FINGER_INDICES, Probe, Profile, Sample, vec
from .scene import _source

STEP = .005
NAMES = {"index": "index_finger", "middle": "middle_finger", "ring": "ring_finger"}


def write(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


class Bench:
    def __init__(self, profile, contact_fraction=.7):
        self.profile = p = profile
        root = _source(GLOVE / "mjcf/left_with_glove.xml")
        root.find("option").set("timestep", ".001")
        for actuator in root.find("actuator"):
            actuator.set("kp", ".5")
            actuator.set("kv", ".02")
            actuator.set("forcerange", "-.08 .08")
            actuator.set("ctrlrange", "-100 100")
        platform = ET.SubElement(root.find("worldbody"), "body", name="test_platform", mocap="true", pos="0 0 -10")
        ET.SubElement(platform, "geom", name="reference_surface", type="sphere", size=".004",
                      contype="8", conaffinity="6", friction=".5 .005 .0001", solref=".01 1")
        self.m = m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.d = d = mj.MjData(m)
        self.u = np.array(FINGER_INDICES[p.finger])
        self.joints = m.actuator_trnid[self.u, 0]
        self.qi, self.vi = m.jnt_qposadr[self.joints], m.jnt_dofadr[self.joints]
        self.origin = np.array([.2, 0., .4, .2])
        d.qpos[self.qi] = self.origin
        self.targets = d.qpos[m.jnt_qposadr[m.actuator_trnid[:, 0]]].copy()
        m.actuator_gainprm[self.u, 0] = p.kp
        m.actuator_biasprm[self.u, 1] = -np.asarray(p.kp)
        m.actuator_biasprm[self.u, 2] = -np.asarray(p.kd)
        m.actuator_forcerange[self.u] = np.column_stack((-np.asarray(p.effort_limit), p.effort_limit))
        # Position a small fixture on the planned fingertip path. This geometry
        # is used only to construct the test, never by the controller.
        d.qpos[self.qi] = self.origin + p.unit * p.travel_rad * contact_fraction
        mj.mj_forward(m, d)
        self.position = d.site(f"l_{NAMES[p.finger]}_tip").xpos.copy()
        d.qpos[self.qi] = self.origin
        self.platform = m.geom("reference_surface").id
        self.surface(False)
        mj.mj_forward(m, d)

    def surface(self, present):
        self.d.mocap_pos[0] = self.position if present else np.array([0., 0., -10.])

    def tick(self, target, velocity, feedforward=None):
        p, m, d = self.profile, self.m, self.d
        self.targets[self.u] = target
        # Integrated PD actuator exactly implements MIT_V2's velocity term via
        # equivalent target offset. No bias-force compensation is added.
        d.ctrl[:] = self.targets
        ff = np.zeros(4) if feedforward is None else vec(feedforward)
        d.ctrl[self.u] += (np.asarray(p.kd) * velocity + ff) / p.kp
        for _ in range(5):
            mj.mj_step(m, d)
        mj.mj_forward(m, d)
        wrench, force = np.empty(6), 0.
        for i, c in enumerate(d.contact):
            if self.platform in c.geom:
                mj.mj_contactForce(m, d, i, wrench)
                force += max(0., wrench[0])
        torque = d.qfrc_actuator[self.vi].copy()
        limited = bool(np.any(np.abs(torque) >= np.asarray(p.effort_limit) * .999))
        sample = Sample(float(d.time), d.qpos[self.qi].copy(), d.qvel[self.vi].copy(),
                        np.asarray(target).copy(), np.asarray(velocity).copy(),
                        valid=not d.warning.number.any(), limited=limited)
        return sample, torque, float(force)


def log_row(sample, torque, force, observation, stage):
    return {"time_s": sample.time_s, "q": sample.q.tolist(), "velocity": sample.velocity.tolist(),
            "target": sample.target.tolist(), "target_velocity": sample.target_velocity.tolist(),
            "valid": bool(sample.valid), "limited": bool(sample.limited),
            "torque_nm": torque.tolist(), "reference_force_n": force,
            "state": observation["state"], "residual_rad": observation["residual_rad"],
            "reason": observation["reason"], "stage": stage}


def from_row(row):
    return Sample(row["time_s"], np.array(row["q"]), np.array(row["velocity"]),
                  np.array(row["target"]), np.array(row["target_velocity"]),
                  row.get("valid", True), row.get("limited", False))


def free_samples(profile):
    bench = Bench(profile)
    samples = []
    for speed_scale in (.7, 1.):
        speed = profile.speed_rad_s * speed_scale
        travel_s = profile.travel_rad / speed
        total = 2 * profile.settle_s + 2 * travel_s + profile.hold_s
        for i in range(int(np.ceil(total / STEP))):
            t = i * STEP - profile.settle_s
            distance = np.clip(t * speed, 0, profile.travel_rad)
            vel = speed if 0 <= t < travel_s else 0.
            if t >= travel_s + profile.hold_s:
                distance = max(0., profile.travel_rad - (t - travel_s - profile.hold_s) * speed)
                vel = -speed if distance > 0 else 0.
            sample, _, _ = bench.tick(bench.origin + distance * profile.unit, vel * profile.unit)
            if i * STEP >= profile.settle_s:
                samples.append(sample)
    return bench.origin, samples


def trial(profile, calibration, fraction, mode):
    bench = Bench(profile, fraction)
    detector, probe = Detector(profile, calibration), Probe(profile, bench.origin)
    target, velocity = bench.origin.copy(), np.zeros(4)
    rows, removed_at = [], None
    bench.surface(mode != "free")
    for _ in range(4000):
        sample, torque, force = bench.tick(target, velocity)
        obs = detector.update(sample)
        target, velocity = probe.step(sample.time_s, obs)
        rows.append(log_row(sample, torque, force, obs, probe.stage))
        # Exogenous loss of support: command remains frozen during HOLD.
        if mode == "release" and probe.first_contact is not None and removed_at is None:
            if sample.time_s - probe.first_contact >= .4:
                bench.surface(False)
                removed_at = sample.time_s
        if probe.stage in ("DONE", "FAULT"):
            break
    return rows, {"mode": mode, "fraction": fraction, "end_stage": probe.stage,
                  "reason": probe.reason, "removed_at_s": removed_at,
                  "first_detected_contact_s": probe.first_contact}


def evaluate(rows):
    ref = np.array([r["reference_force_n"] >= .05 for r in rows])
    pred = np.array([r["state"] == "CONTACT" for r in rows])
    unknown = np.array([r["state"] == "UNKNOWN" for r in rows])
    fp, fn = int(np.sum(pred & ~ref)), int(np.sum(~pred & ref))
    from .contact_probe import event_metrics
    # Shared evaluator expects 2ms; rescale its reported times to this 5ms log.
    events = event_metrics(ref, pred, minimum=4)
    for key in ("onset", "release"):
        events[key]["delays_ms"] = [v * STEP / .002 for v in events[key]["delays_ms"]]
    events["max_false_positive_bout_ms"] *= STEP / .002
    return {"samples": len(rows), "fp": fp, "fn": fn,
            "noncontact_samples": int(np.sum(~ref)), "contact_samples": int(np.sum(ref)),
            "unknown_samples": int(unknown.sum()),
            "false_positive_rate": fp / int(np.sum(~ref)) if np.any(~ref) else None,
            "false_negative_rate": fn / int(np.sum(ref)) if np.any(ref) else None, **events}


def simulate(folder):
    folder.mkdir(parents=True, exist_ok=False)
    summaries = []
    for finger in FINGER_INDICES:
        p = Profile(finger=finger)
        origin, samples = free_samples(p)
        c = Calibration.fit(p, origin, samples)
        write(folder / f"{finger}-profile.json", asdict(p))
        write(folder / f"{finger}-calibration.json", asdict(c))
        write(folder / f"{finger}-free-calibration.json", [
            {"time_s": s.time_s, "q": s.q.tolist(), "velocity": s.velocity.tolist(),
             "target": s.target.tolist(), "target_velocity": s.target_velocity.tolist(),
             "valid": s.valid, "limited": s.limited} for s in samples])
        for fraction in (.6, .8):
            for mode in ("contact", "release", "free"):
                rows, summary = trial(p, c, fraction, mode)
                name = f"{finger}-{fraction:.1f}-{mode}"
                write(folder / f"{name}.json", rows)
                summary.update(finger=finger, log=name + ".json", **evaluate(rows))
                summaries.append(summary)
                print(summary, flush=True)
    write(folder / "report.json", summaries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("simulate", "calibrate", "replay"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--log", type=Path)
    args = parser.parse_args()
    if args.action == "simulate":
        simulate(args.output)
        return
    if not args.profile or not args.log:
        parser.error("--profile and --log are required")
    p = Profile(**json.loads(args.profile.read_text()))
    rows = json.loads(args.log.read_text())
    if args.output.exists():
        parser.error("Output must be a new file")
    if args.action == "calibrate":
        # The caller supplies a known-free log; reference force isn't consulted.
        c = Calibration.fit(p, rows[0]["target"], [from_row(r) for r in rows])
        write(args.output, asdict(c))
    else:
        if not args.calibration:
            parser.error("--calibration is required")
        detector = Detector(p, Calibration(**json.loads(args.calibration.read_text())))
        for row in rows:
            row.update(detector.update(from_row(row)))
        write(args.output, rows)


if __name__ == "__main__":
    main()
