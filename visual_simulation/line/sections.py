"""Per-leg evidence for recorded inspection passes, independent of geometric coverage."""

from collections import Counter, defaultdict
from dataclasses import dataclass, field
from itertools import pairwise

# The controller's line task counter is independent of the ROS command ticket.
IDENTITY = ("task", "segment", "session", "revision")


@dataclass
class LineEvidence:
    """Discard JPEG diagnostics, keeping one small tuple per processed frame or controller decision."""

    images: list = field(default_factory=list)
    decisions: list = field(default_factory=list)
    edges: list = field(default_factory=list)

    def add(self, row):
        t = row["t"]
        if row["stream"] == "line_image" and row.get("stamp_ns") is not None:
            reply, metrics = row.get("reply") or {}, row.get("metrics") or {}
            geometry = reply.get("geometry")
            key = tuple(reply.get(k) for k in IDENTITY)
            self.images.append(
                (
                    t,
                    row["stamp_ns"],
                    key,
                    bool(metrics.get("segments")),
                    row.get("sent"),
                    geometry is not None,
                    (geometry or {}).get("point"),
                    row.get("ready_ns"),
                    reply.get("stamp_ns"),
                )
            )
        elif row["stream"] == "line" and row["event"] in ("observed", "extension", "returning", "straight"):
            key = tuple(row.get(k) for k in IDENTITY)
            self.decisions.append(
                (
                    t,
                    key,
                    row["event"],
                    row.get("time_ns"),
                    row.get("frame_ns"),
                    row.get("raw_point"),
                    row.get("log_dropped", 0),
                )
            )
        elif row.get("command") == "waypoints" and (row.get("stage") == "leg" or row.get("final")):
            if not row.get("final") and not isinstance(row.get("waypoint"), int):
                return
            segment = None if row.get("final") else row["waypoint"] + 1
            self.edges.append((t, segment, row.get("sequence")))

    def during(self, start, end, ticket):
        """Keep separate tickets, even if all waypoints and the Odin session are identical."""
        return LineEvidence(
            [r for r in self.images if start <= r[0] <= end],
            [r for r in self.decisions if start <= r[0] <= end],
            sorted(
                (r for r in self.edges if ticket and r[2] == ticket and start <= r[0] <= end),
                key=lambda r: r[0],
            ),
        )

    def score(self, plan, lanes, stamps, adopted, revisions):
        """Only checkpoint-to-checkpoint travel is decisive. Entry/exit tails are reported separately."""
        points = {p["index"]: p for p in plan["waypoints"]}
        passes = {lane["aisle_id"]: lane["passes"] for lane in lanes}
        windows = defaultdict(list)
        for (start, segment, _), (end, following, _) in pairwise(self.edges):
            # Missing command edges cannot silently extend an earlier segment.
            if segment and (following == segment + 1 or (following is None and segment == len(points))):
                windows[segment].append((start, end))
        verified = {r["frame_ns"]: r for r in adopted}
        repeats = Counter(r[1] for r in self.images)
        segments, groups = [], []
        for leg in plan.get("legs", []):
            if not leg.get("line_ids") or leg["kind"] not in ("checkpoint", "exit", "return_pass"):
                continue
            a, b = points[leg["start"]], points[leg["end"]]
            lane, level = b["aisle_id"], b.get("level")
            direction = 1 if b["x"] > a["x"] else -1
            limits = [
                (max(lo, visit["start_t"]), min(hi, visit["end_t"]))
                for lo, hi in windows[b["index"]]
                for visit in passes[lane]
                if visit["direction"] == direction and lo < visit["end_t"] and hi > visit["start_t"]
            ]
            core = (
                a["kind"] == b["kind"] == "checkpoint"
                and a["x"] != b["x"]
                and a.get("aisle_id") == lane
                and a.get("level") == level
            )
            item = {
                "segment": b["index"],
                "aisle_id": lane,
                "level": level,
                "direction": direction,
                "kind": b["kind"],
                "line_ids": leg["line_ids"],
                "length_m": leg["length_m"],
                "core": core,
                "status": "unknown",
            }
            segments.append(item)
            if len(limits) == 1 and len(windows[b["index"]]) == 1:
                self._count(item, *limits[0], stamps, verified, repeats, revisions.get(lane))
            if core:
                prior = groups[-1][-1] if groups else None
                if not prior or prior["segment"] != a["index"] or prior["direction"] != direction:
                    groups.append([])
                groups[-1].append(item)

        # A single checkpoint or a short end approach does not create a new acceptance gate.
        sections = []
        for group in groups:
            status = "unknown"
            if any(s["status"] == "adopted" for s in group):
                status = "adopted"
            # A command window alone cannot rule out adoption in a missing image or decision log.
            elif all(s["status"] == "zero_adoption" for s in group):
                status = "zero_adoption"
            sections.append(
                {
                    "aisle_id": group[0]["aisle_id"],
                    "level": group[0]["level"],
                    "segments": [s["segment"] for s in group],
                    "status": status,
                }
            )
        zero = [s for s in sections if s["status"] == "zero_adoption"]
        known = sections and all(s["status"] == "adopted" for s in sections)
        return {
            "segments": segments,
            "sections": sections,
            "zero_adoption": zero,
            "each_section_has_adoption": False if zero else (True if known else None),
        }

    def _count(self, item, lo, hi, stamps, verified, repeats, correction):
        """An opportunity requires a sent result followed by an actual same-context decision."""
        last, observed = {}, {}
        dropped = False
        for t, key, event, ns, stamp, point, loss in self.decisions:
            if not lo <= t < hi or None in key or key[1] != item["segment"] or key[2:] != correction:
                continue
            dropped |= bool(loss)
            if ns is not None:
                last[key] = max(ns, last.get(key, 0))
            if event == "observed":
                observed[stamp] = (key, point, t, ns)
        item.update(
            start_t=lo,
            end_t=hi,
            inputs=0,
            detections=0,
            valid=0,
            matched_valid=0,
            opportunities=0,
            observed=len(observed),
            adopted=0,
            unmatched=0,
            cross_segment=0,
        )
        for t, stamp, key, detected, sent, geometry, point, ready, reply_stamp in self.images:
            if not lo <= t < hi:
                continue
            item["inputs"] += 1
            item["detections"] += int(detected)
            item["valid"] += int(bool(sent and geometry))  # Same definition as line.jsonl.
            if key[1] is not None and key[1] != item["segment"]:
                item["cross_segment"] += 1
            source = stamps.get(stamp)
            if (
                not source
                or source["source_t"] != t
                or repeats[stamp] != 1
                or reply_stamp != stamp
                or key not in last
            ):
                item["unmatched"] += 1
                continue
            if not sent or ready is None or not stamp <= ready <= last[key]:
                continue
            item["opportunities"] += 1
            item["matched_valid"] += int(geometry)
            row = verified.get(stamp)
            decision = observed.get(stamp)
            if (
                row
                and point is not None
                and decision
                and decision[:3] == (key, point, row["t"])
                and decision[3] is not None
                and ready <= decision[3]
                and key == tuple(row[k] for k in IDENTITY)
                and t <= row["t"] < hi
            ):
                item["adopted"] += 1
        item["unverified_decisions"] = item["observed"] - item["adopted"]
        if item["adopted"]:
            item["status"] = "adopted"
        elif item["opportunities"] and not observed and not dropped:
            item["status"] = "zero_adoption"
