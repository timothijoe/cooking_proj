"""Experimental MuJoCo-only feed. The left hand locates each cut via its guard."""

import mujoco as mj
import numpy as np

from ..regrasp import smooth
from ..scene import compile_scene
from .dual import HIGH
from .setup750 import Slicer750, axes, quat, scene750

HOVER = 0.288
PARK = 0.010


def vertices(m, geom):
    mesh = m.geom_dataid[geom]
    if mesh < 0:
        raise ValueError("Expected mesh collision geometry")
    start = m.mesh_vertadr[mesh]
    return m.mesh_vert[start : start + m.mesh_vertnum[mesh]].astype(float)


class Guided750(Slicer750):
    preload = 0.00014  # Soft contact displacement in the simulator, metres.
    tilt = 6.0
    stroke_high = HOVER
    feed_floor = HOVER - 0.001
    period_steps = None
    clearance_steps = 25
    transfer_steps = 50
    loaded_retreat_steps = None
    follow_limit_mm_s = 10.0
    second_segment_extra = 0.05

    def __init__(self, stride_mm=12.75, *, continuous=False):
        if not 12 <= stride_mm <= 15:
            raise ValueError("Use 12–15 mm stride in this experiment")
        self.continuous = continuous
        self.feed_moves = []
        self.feed_path = []
        self.pitch = stride_mm / 3000
        self.aligned = False
        self.tracking = False
        self.contact_force = 0.0
        self.peak_contact = 0.0
        self.contact_height = np.inf
        self.samples = []
        super().__init__()
        self.shield = self.m.geom("shield").id
        self.hand_geoms.remove(self.shield)
        self.guard_points = vertices(self.m, self.shield)
        self.blade_points = vertices(self.m, self.blade)
        self.finger_points = {g: vertices(self.m, g) for g in self.hand_geoms}
        # Same tool and joints as the default task. Start above the leading end of the stock.
        self.task.stride = stride_mm * 0.001
        self.groups = []
        self.task.pos[1] -= 0.028
        self.task.tips[:, 1] -= 0.028
        arm, hand = self.task.plan()
        self.d.qpos[self.left.q] = arm
        self.d.qpos[self.hand.q] = hand
        self.y = -0.072
        self.q = self.solve(self.y, HIGH, self.q)
        self.d.qpos[self.right.q] = self.q
        self.command(left=arm, hand=hand, right=self.q)
        mj.mj_forward(self.m, self.d)

    def build(self, models, *, height, dual):
        self.root = scene750(height)
        # Tilt the lower lip toward the blade; the upper part of the plate stays behind it.
        guard = self.root.find(".//body[@name='l_finger_guard']")
        guard.set("quat", quat(axes([90 + self.tilt, 0, 0])))
        # A smooth shield face for sliding; keep native collision detection.
        self.root.find(".//geom[@name='shield']").attrib.update(
            priority="1", friction=".08 .0001 .00001", solref=".012 1", solimp=".4 .8 .0005"
        )
        return compile_scene(self.root)

    def guide_y(self):
        d = self.d
        return d.geom_xpos[self.shield, 1] + np.min(self.guard_points @ d.geom_xmat[self.shield, 3:6])

    def blade_y(self):
        d = self.d
        return d.geom_xpos[self.blade, 1] + np.max(self.blade_points @ d.geom_xmat[self.blade, 3:6])

    def clearance(self):
        # Tight Y interval from collision mesh vertices. Keep the original hand threshold.
        d = self.d
        return (
            min(
                d.geom_xpos[g, 1] + np.min(v @ d.geom_xmat[g, 3:6])
                for g, v in self.finger_points.items()
            )
            - self.blade_y()
        )

    def forces(self):
        loads = super().forces()
        self.contact_force = 0.0
        for i, c in enumerate(self.d.contact):
            if self.blade in c.geom and self.shield in c.geom:
                wrench = np.empty(6)
                mj.mj_contactForce(self.m, self.d, i, wrench)
                above = c.pos[2] - self.d.site("edge").xpos[2]
                self.contact_height = min(self.contact_height, above)
                if not self.aligned or above < 0.008 or abs(c.frame[1]) < 0.85:
                    raise RuntimeError(f"Invalid shield contact at {above * 1e3:.2f} mm")
                self.contact_force += max(0.0, wrench[0])
        self.peak_contact = max(self.peak_contact, self.contact_force)
        if self.contact_force > 3:
            raise RuntimeError(f"Guard load {self.contact_force:.2f} N")
        if self.section is not None:
            edge = self.d.site("edge").xpos
            gap = self.guide_y() - self.blade_y()
            if abs(gap) > 0.00035:
                raise RuntimeError("Blade left the guard tracking tolerance")
            self.samples.append((self.contact_force, gap, edge[1], edge[2] < self.section.upper))
        return loads

    def target(self):
        return self.guide_y() - (self.blade_y() - self.d.site("edge").xpos[1]) + self.preload

    def advance(self, y, z):
        # Keep the same three pad anchors even when the retreat is paused for a stroke.
        self.task.hold_xy(self.pad_anchor[:, :2], gain=0.35)
        if self.tracking:
            self.y += np.clip(self.target() - self.y, -0.00005, 0.00005)
            y = self.y
        super().advance(y, z)

    def transit(self, y, z, steps, stage):
        y0, z0 = self.y, self.d.site("edge").xpos[2]
        for i in range(1, steps + 1):
            u = smooth(i / steps)
            self.y = y0 + (y - y0) * u
            self.advance(self.y, z0 + (z - z0) * u)
            yield stage

    def separate(self):
        # Material coordinate where the actual world-Y split intersects the stock's local Y axis.
        b = self.d.body("potato")
        section_y = (self.d.site("edge").xpos[1] - b.xpos[1]) / b.xmat[4]
        force, gap, y, inside = np.array(self.samples).T
        contact = self.descent_contacts()
        cutting = contact[inside.astype(bool)]
        if not len(cutting) or np.mean(cutting) < 0.5:
            raise RuntimeError("Insufficient guide contact during descent through stock")
        super().separate()
        self.events[-1].update(
            guard_before_mm=self.anchor * 1000,
            wrist_retreat_mm=(self.d.body("l_wrist").xpos[1] - self.wrist_origin) * 1000,
            pad_y_mm=(self.d.site_xpos[self.tips, 1] * 1000).tolist(),
            material_y_mm=section_y * 1000,
            contact_fraction=float(np.mean(cutting)),
            contact_samples=int(np.count_nonzero(cutting)),
            in_stock_samples=len(cutting),
            peak_descent_force_n=force.max(),
            guard_gap_range_mm=[gap.min() * 1000, gap.max() * 1000],
            descent_y_range_mm=np.ptp(y) * 1000,
        )

    def guard_detected(self):
        return self.contact_force > 0

    def descent_contacts(self):
        return np.array(self.samples)[:, 0] > 0

    def begin_contact_recording(self):
        self.samples.clear()

    def sample_feed(self):
        edge = self.d.site("edge").xpos
        gap = self.guide_y() - self.blade_y()
        if edge[2] < self.feed_floor or gap > 0.001:
            raise RuntimeError("Blade left the feed path above the stock")
        self.feed_path.append((self.d.time, edge[1], gap))

    def finish_feed(self):
        # Peak-to-trough reversal from the raised blade until the next descent.
        time, y, gap = np.array(self.feed_path).T
        self.feed_moves.append(
            {
                "after_cut": len(self.events),
                "reverse_mm": np.max(np.maximum.accumulate(y) - y) * 1000,
                "max_gap_mm": max(0.0, gap.max()) * 1000,
                "advance_mm": (y[-1] - y[0]) * 1000,
                "duration_s": round(time[-1] - time[0], 3),
            }
        )
        self.feed_path.clear()

    def feed_delta(self):
        goal = self.target() - self.preload + 0.00004
        return goal - self.y

    def feed_height(self):
        return self.stroke_high

    def follow_retreat(self):
        # The left-hand generator advances both arms. Queue the next right target
        # without advancing physics twice. Only follow forward during wrist retreat.
        # Lateral only. At the 10 ms command rate, 10 mm/s gives 0.1 mm/step.
        max_step = self.follow_limit_mm_s / 100_000
        self.y += np.clip(self.feed_delta(), 0.0, max_step)
        self.q = self.solve(self.y, self.feed_height(), self.q)
        self.command(right=self.q)

    def clear_for_reseat(self):
        # Unload the side first, then blend the remaining travel into the lift.
        distance = 0.0075
        park_y = self.y - distance
        steps, side, delay = (
            (self.clearance_steps, self.clearance_steps * 0.73, 3) if self.period_steps else (45, 35, 6)
        )
        for i in range(1, steps + 1):
            self.y = park_y + distance * (1 - smooth(min(1, i / side)))
            z = self.stroke_high + (HIGH - self.stroke_high) * smooth(
                max(0, (i - delay) / (steps - delay))
            )
            self.advance(self.y, z)
            yield "LIFT_CLEAR"

    def parked(self):
        return self.guide_y() - self.blade_y() >= 0.006 and self.d.site("edge").xpos[2] >= HIGH - 0.001

    def guided_stroke(self):
        self.anchor = self.guide_y()
        if not self.aligned:
            approach_y = self.target() - PARK
            if self.continuous:
                approach_y = max(self.y, approach_y)
            yield from self.transit(approach_y, self.stroke_high, 45, "APPROACH_GUIDE")
            self.aligned = True
            yield from self.transit(self.target(), self.stroke_high, 48, "FOLLOW_GUARD")
            self.tracking = True
        touched = 0
        for _ in range(15):
            self.advance(self.y, self.stroke_high)
            if self.feed_path:
                self.sample_feed()
            touched += int(self.guard_detected())
            yield "ALIGN"
        if touched < 5 or self.guide_y() - self.blade_y() > 0.0001:
            raise RuntimeError("No stable guard contact before descent")
        if self.feed_path:
            self.finish_feed()
        if self.task.reseat_policy is not None and self.task.reseat_policy.pending:
            raise RuntimeError("Cannot start descent before support confirmation")
        self.begin_contact_recording()
        yield from self.stroke()
        if self.continuous and len(self.events) % 3:
            self.sample_feed()
            return
        self.tracking = False
        if self.continuous:
            yield from self.clear_for_reseat()
            self.aligned = False
            # A faster lift can finish its command before the physical arm settles.
            # Keep all fingers loaded until the measured clearance passes.
            if self.clearance_steps < 25:
                for _ in range(6):
                    if self.parked():
                        break
                    self.advance(self.y, HIGH)
                    yield "LIFT_CLEAR"
        else:
            yield from self.transit(self.y - PARK, self.stroke_high, 35, "BACK_OFF")
            self.aligned = False
            yield from self.transit(self.y, HIGH, 28, "LIFT_CLEAR")

        if not self.parked():
            raise RuntimeError("Blade not parked before the left hand moves")

    def check_anchor(self):
        delta = self.d.site_xpos[self.tips] - self.pad_anchor
        drift = np.linalg.norm(delta, axis=1).max()
        self.peak_drift = max(self.peak_drift, drift)
        if drift >= 0.001:
            raise RuntimeError(f"Pad anchor drifted {drift * 1000:.3f} mm")

    def approach_while_supported(self, start_y, u):
        # Only called after the three pads have settled. Descend to hover
        # before closing the last part of the lateral distance.
        self.y = start_y + (self.target() - start_y) * smooth(u)
        z = HIGH + (self.stroke_high - HIGH) * smooth(min(1, u * 1.35))
        if u > 0.75:
            self.aligned = True
        self.q = self.solve(self.y, z, self.q)
        self.command(right=self.q)
        if u == 1:
            self.tracking = True

    def segment_steps(self):
        return (80, 80, 80)

    def motion(self, cycles):
        yield from self.task.approach()
        for _ in range(cycles):
            # Regrasp.move keeps one anchor for all three segments. Only after the
            # last stroke can the generator proceed to RELEASE_MOVE and RESEAT.
            self.pad_anchor = self.d.site_xpos[self.tips].copy()
            self.wrist_origin = self.d.body("l_wrist").xpos[1]
            self.peak_drift = 0.0
            step = 0
            # A slightly longer middle segment offsets the shorter second slice
            # measured with continuous following and this guard mount.
            lengths = self.segment_steps()
            end_steps = np.cumsum(lengths)
            start_y = self.y
            parallel = self.period_steps and bool(self.events)
            for phase in self.task.move(
                second_segment_extra=self.second_segment_extra if self.continuous else 0.0,
                segment_steps=lengths,
                loaded_retreat_steps=self.loaded_retreat_steps,
                transfer_steps=self.transfer_steps if self.period_steps else 150,
                hold_steps=5 if self.period_steps else 100,
            ):
                if phase == "SUPPORT_RETREAT":
                    self.check_anchor()
                    step += 1
                    if parallel and step <= lengths[0]:
                        self.approach_while_supported(start_y, step / lengths[0])
                    elif self.aligned:
                        self.sample_feed()
                        self.follow_retreat()
                        phase = "FEED_GUARD"
                        active = self.loaded_retreat_steps
                        if active is not None:
                            start = end_steps[0] if step <= end_steps[1] else end_steps[1]
                            if step - start > active:
                                phase = "HOLD_GUARD"
                yield phase
                if phase in ("SUPPORT_RETREAT", "FEED_GUARD", "HOLD_GUARD") and step in end_steps:
                    for stage in self.guided_stroke():
                        self.check_anchor()
                        yield stage
                    # A feedback policy can revise the remaining segment lengths at a split.
                    end_steps = np.cumsum(lengths)
            self.groups.append(
                {
                    "peak_tip_drift_mm": self.peak_drift * 1000,
                    "reseat_y_mm": (
                        (self.d.site_xpos[self.tips, 1] - self.pad_anchor[:, 1]) * 1000
                    ).tolist(),
                }
            )

    def guide_report(self):
        material = np.diff([e["material_y_mm"] for e in self.events])
        return {
            **({"feed_moves": self.feed_moves} if self.continuous else {}),
            "pitch_mm": self.pitch * 1000,
            "regrasps": len(self.groups),
            "groups": self.groups,
            "peak_tip_drift_mm": max(g["peak_tip_drift_mm"] for g in self.groups),
            "guard_tilt_adjustment_deg": self.tilt,
            "peak_normal_force_n": self.peak_contact,
            "min_contact_above_edge_mm": self.contact_height * 1000,
            "guard_steps_mm": np.diff([e["guard_before_mm"] for e in self.events]).tolist(),
            "edge_steps_mm": (1000 * np.diff([e["edge"][1] for e in self.events])).tolist(),
            "material_steps_mm": material.tolist(),
            "max_material_error_mm": np.max(np.abs(material - self.pitch * 1000)),
            "contact_fraction": sum(e["contact_samples"] for e in self.events)
            / sum(e["in_stock_samples"] for e in self.events),
        }
