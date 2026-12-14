"""Score Unity trial traces and optional timestamped ROS perception results."""
import argparse
from bisect import bisect_left
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean


def frames(path):
    groups = defaultdict(list)
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            items = groups[int(row["sec"]), int(row["nsec"])]
            if row["label"] != "frame":
                items.append(row)
    return groups


def perception(truth, detections):
    missing_frames = misses = matches = extras = 0
    bearings, depths, ranges = [], [], []
    for stamp, expected in truth.items():
        if stamp not in detections:
            missing_frames += 1
            continue
        remaining = list(detections[stamp])
        for item in expected:
            angle = float(item["bearing_rad"])
            candidates = [d for d in remaining if d["label"] == item["label"]]
            if not candidates:
                misses += 1
                continue
            best = min(candidates, key=lambda d: abs(float(d["bearing_rad"]) - angle))
            remaining.remove(best)
            matches += 1
            bearings.append(math.degrees(float(best["bearing_rad"]) - angle))
            delta = float(best["depth_m"]) - float(item["depth_m"])
            if math.isfinite(delta):
                depths.append(delta)
                ranges.append(float(best["depth_m"]) / math.cos(float(best["bearing_rad"])) -
                              float(item["depth_m"]) / math.cos(angle))
        extras += len(remaining)
    return dict(captured_frames=len(truth), unprocessed_frames=missing_frames,
                missed_targets_in_processed_frames=misses, matches=matches,
                extra_detections=extras, valid_depth_matches=len(depths),
                mean_signed_bearing_error_deg=mean(bearings) if bearings else None,
                mean_signed_axial_depth_error_m=mean(depths) if depths else None,
                mean_signed_horizontal_range_error_m=mean(ranges) if ranges else None)


def distance(a, b):
    return math.hypot(float(a["x"]) - float(b["x"]), float(a["z"]) - float(b["z"]))


def score(rows, settings):
    if not rows:
        raise ValueError("Empty trajectory")
    speed = lambda r: math.hypot(float(r["vx"]), float(r["vz"]))
    result = dict(trial=settings["trial"], duration_s=float(rows[-1]["t"]),
                  peak_speed_mps=max(map(speed, rows)))
    if settings["trial"] == "CameraCheck":
        result["lighting"] = settings["lighting"]
    if settings["trial"] != "GateSeries":
        if settings["trial"] == "Motion":
            coast = [r for r in rows if 10 <= float(r["t"]) <= 16]
            result["coast_distance_m"] = sum(distance(a, b) for a, b in zip(coast, coast[1:]))
            # Late-turn estimate from measured speed and angular velocity.
            turn = [r for r in rows if 22 <= float(r["t"]) < 24 and abs(float(r["wy"])) > 0.01]
            result["estimated_turn_diameter_m"] = (mean(2 * speed(r) / abs(float(r["wy"])) for r in turn)
                                                   if turn else None)
        if settings["trial"] == "Flotation":
            air = [r for r in rows if 0.04 <= float(r["t"]) <= 0.2]
            settled = [r for r in rows if 8 <= float(r["t"]) < 10]
            if len(air) >= 2:
                result["initial_vertical_acceleration_mps2"] = (
                    (float(air[-1]["vy"]) - float(air[0]["vy"])) /
                    (float(air[-1]["t"]) - float(air[0]["t"])))
            if settled:
                for probe in ("bow_depth", "stern_depth"):
                    result[probe + "_m"] = mean(float(r[probe]) for r in settled)
        return result

    opening = float(settings["gateHalfWidth"])
    line = float(settings["gateX"])
    idle = [r for r in rows if float(r["t"]) <= 3.9]
    if len(idle) >= 2:
        result["initial_unpowered_lateral_drift_m"] = float(idle[-1]["z"]) - float(idle[0]["z"])
    contacts = [r for r in rows if float(r["min_x"]) <= line <= float(r["max_x"])]
    clearance = min(float(r["clearance"]) for r in rows)
    # Require the entire hull to clear the line in the outward direction.
    crossed = (float(rows[0]["max_x"]) < line and bool(contacts) and
               any(float(r["min_x"]) > line for r in rows) and
               all(float(r["left_edge"]) > float(r.get("opening_min_z", -opening)) and
                   float(r["right_edge"]) < float(r.get("opening_max_z", opening))
                   and float(r["clearance"]) > 0 for r in contacts))
    result.update(cross_current_mps=float(settings["currentZ"]), crossed_gate=crossed,
                  minimum_estimated_clearance_m=clearance, mission_complete=False,
                  stopping_distance_m=None)
    stop = next((i for i,r in enumerate(rows) if r["status"] == "mission_complete"
                 and float(r["port"]) == float(r["starboard"]) == 0), None)
    if stop is not None:
        result["mission_complete"] = True
        rest_start = None
        for i in range(stop, len(rows)):
            if speed(rows[i]) >= 0.05:
                rest_start = None
            elif rest_start is None:
                rest_start = i
            elif float(rows[i]["t"]) - float(rows[rest_start]["t"]) >= 0.95:
                result["stopping_distance_m"] = sum(distance(a,b) for a,b in
                                                     zip(rows[stop:rest_start], rows[stop+1:rest_start+1]))
                break
    return result


def speed_comparison(reference, observed):
    """Compare horizontal speeds on their common time interval."""
    samples = [(float(r["t"]), math.hypot(float(r["vx"]), float(r["vz"]))) for r in reference]
    if len(samples) < 2 or any(a[0] >= b[0] for a, b in zip(samples, samples[1:])):
        raise ValueError("Reference needs at least two samples with increasing time")
    times = [t for t, _ in samples]
    squared = []
    for row in observed:
        t = float(row["t"])
        if t < times[0] or t > times[-1]:
            continue
        i = max(1, bisect_left(times, t))
        t0, v0 = samples[i-1]
        t1, v1 = samples[i]
        expected = v0 + (v1-v0) * (t-t0) / (t1-t0)
        squared.append((math.hypot(float(row["vx"]), float(row["vz"])) - expected) ** 2)
    return dict(compared_samples=len(squared), speed_rmse_mps=math.sqrt(mean(squared)) if squared else None)


def read_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--detections", type=Path)
    parser.add_argument("--baseline", type=Path, help="directory with the original motion traces")
    parser.add_argument("--measured", type=Path, help="aligned physical replay CSV with t,vx,vz in SI units")
    args = parser.parse_args()
    detected = frames(args.detections) if args.detections else None
    results = {}
    references = {}
    for path in sorted(args.folder.glob("run-*.csv")):
        run = path.stem.split("-")[1]
        settings = dict(line.split("=", 1) for line in
                        (args.folder / f"settings-{run}.txt").read_text().splitlines())
        rows = read_rows(path)
        result = results[run] = score(rows, settings)
        condition = (settings["trial"], settings["currentZ"], settings.get("lighting"))
        if settings["trial"] in ("Motion", "GateSeries"):
            if condition in references:
                result["versus_first_run"] = speed_comparison(references[condition], rows)
            else:
                references[condition] = rows
        if args.baseline and settings["trial"] == "Motion":
            result["versus_original"] = speed_comparison(read_rows(args.baseline / path.name), rows)
        if args.measured and settings["trial"] == "Replay":
            result["versus_vessel"] = speed_comparison(read_rows(args.measured), rows)
        if detected is not None:
            results[run]["camera"] = perception(frames(args.folder / f"truth-{run}.csv"), detected)
    if not results:
        parser.error("No run-*.csv traces found")
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
