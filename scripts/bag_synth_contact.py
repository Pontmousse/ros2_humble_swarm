#!/usr/bin/env python3
"""Derive a bag with a synthesized limit-switch contact for one robot whose switch was disconnected.

The contact time is SIL's rule: swarm_controller.geometric_contact.GeometricContact with the SIL parameters of
launch_centralized_swarm.py, replayed at its 50 Hz tick on the robot's recorded `targets` after it entered CAPTURE.
In the copy, that robot's recorded contact_detected messages read True for PULSE_S from that time, and one
current_mode "dock" is added DOCK_LATENCY_S later (both medians of the 10 real presses in the 2026-12-15/16 3-agent
HIL bags). Everything else is copied unchanged. The robot's own behaviour after that time is still CAPTURE (no
DOCK, it kept pushing), so its docked-phase data is not a dock.

The copy is marked as derived: folder <base>_<robot>-synthcontact, a /derived_bag_note topic (std_msgs/String, JSON)
and README_DERIVED.txt; campaign_extract.py sets qc = DERIVED for it. The source bag is only read.

    source ros2_swarm/install/setup.bash
    python3 scripts/bag_synth_contact.py "<bag>" --robot RM6 [--remark "..."]
"""
import argparse, hashlib, json, re, sqlite3
from pathlib import Path
from types import SimpleNamespace

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Bool, String
from swarm_controller.geometric_contact import GeometricContact
from swarm_interfaces.msg import Markers

SIL = {"contact_distance": 0.25, "contact_heading_tolerance": 0.26, "contact_debounce_frames": 3, "timer_frequency": 0.02}
PULSE_S, DOCK_LATENCY_S = 0.45, 0.128
NOTE_QOS = ("- history: 3\n  depth: 0\n  reliability: 1\n  durability: 1\n  deadline:\n    sec: 9223372036\n    nsec: 854775807\n"
            "  lifespan:\n    sec: 9223372036\n    nsec: 854775807\n  liveliness: 1\n  liveliness_lease_duration:\n"
            "    sec: 9223372036\n    nsec: 854775807\n  avoid_ros_namespace_conventions: false")


def rows(db, name, T):
    return [(ts, deserialize_message(b, T)) for ts, b in db.execute(
        "SELECT timestamp, data FROM messages m JOIN topics t ON m.topic_id = t.id WHERE t.name = ? ORDER BY timestamp", (name,))]


def contact_time(db, robot):
    """First 50 Hz tick after CAPTURE at which the debounced geometric gate passes, or None."""
    t_cap = next((ts for ts, m in rows(db, f"/{robot}/current_mode", String) if m.data == "capture"), None)
    if t_cap is None: raise SystemExit(f"{robot} never entered capture")
    if any(m.data for ts, m in rows(db, f"/{robot}/contact_detected", Bool) if ts >= t_cap): raise SystemExit(f"{robot} has a real contact")
    targets, out = rows(db, f"/{robot}/targets", Markers), []
    g, k = GeometricContact(lambda n, d: SIL.get(n, d), SimpleNamespace(publish=lambda m: out.append(m.data))), 0
    t_end = db.execute("SELECT max(timestamp) FROM messages").fetchone()[0]
    for tick in range(t_cap, t_end, int(g.period * 1e9)):
        while k < len(targets) and targets[k][0] <= tick: g._on_targets(targets[k][1]); k += 1
        g.tick()
        if out[-1]: return t_cap, tick
    return t_cap, None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag"); ap.add_argument("--robot", required=True); ap.add_argument("--remark", default="")
    a = ap.parse_args()
    src, r = Path(a.bag).expanduser().resolve(), a.robot
    (db_path,) = src.glob("*.db3")
    base = re.match(r"swarm_test_campaign_\w+?_\d{8}_\d{6}", src.name)
    dst = src.parent / f"{base.group(0) if base else src.name.replace(' ', '_')}_{r}-synthcontact"
    if dst.exists(): raise SystemExit(f"{dst} exists")
    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    t0 = db.execute("SELECT min(timestamp) FROM messages").fetchone()[0]
    t_cap, t_c = contact_time(db, r)
    if t_c is None: raise SystemExit(f"{r}: geometric gate never passed after capture; nothing to synthesize")
    t_off, t_dock = t_c + int(PULSE_S * 1e9), t_c + int(DOCK_LATENCY_S * 1e9)
    to_flip = [ts for ts, _ in rows(db, f"/{r}/contact_detected", Bool) if t_c <= ts <= t_off]
    db.close()
    h = hashlib.sha256()
    with open(db_path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 24), b""): h.update(chunk)

    reader, writer = rosbag2_py.SequentialReader(), rosbag2_py.SequentialWriter()
    conv = rosbag2_py.ConverterOptions("cdr", "cdr")
    reader.open(rosbag2_py.StorageOptions(uri=str(src), storage_id="sqlite3"), conv)
    writer.open(rosbag2_py.StorageOptions(uri=str(dst), storage_id="sqlite3"), conv)
    for t in reader.get_all_topics_and_types(): writer.create_topic(t)
    writer.create_topic(rosbag2_py.TopicMetadata("/derived_bag_note", "std_msgs/msg/String", "cdr", NOTE_QOS))
    flipped, dock_written, true_b = [], False, serialize_message(Bool(data=True))
    note = dict(derived=True, derived_from=src.name, source_db_sha256=h.hexdigest(), robot=r,
                reason=f"{r} limit switch disconnected during the run: contact_detected never went True",
                method="GeometricContact (swarm_controller.geometric_contact) replayed offline with SIL parameters on "
                       f"/{r}/targets after CAPTURE", sil_params=SIL,
                t_capture_s=(t_cap - t0) / 1e9, t_contact_s=(t_c - t0) / 1e9, t_contact_ns=t_c,
                changed=f"/{r}/contact_detected data False -> True for the {len(to_flip)} recorded messages in "
                        f"[t_contact, t_contact + {PULSE_S} s]", flipped_ns=to_flip,
                added=[f"/{r}/current_mode 'dock' at t_contact + {DOCK_LATENCY_S} s ({(t_dock - t0) / 1e9:.3f} s)",
                       "/derived_bag_note (this message)"],
                caveat=f"After t_contact {r} really stayed in CAPTURE (no DOCK, kept approaching/pushing); its docked-phase "
                       "data is not a dock. Pulse width and dock latency are medians of real presses.",
                remark=a.remark)
    writer.write("/derived_bag_note", serialize_message(String(data=json.dumps(note, indent=1))), t0)
    while reader.has_next():
        topic, data, ts = reader.read_next()
        if not dock_written and ts >= t_dock:
            writer.write(f"/{r}/current_mode", serialize_message(String(data="dock")), t_dock); dock_written = True
        if topic == f"/{r}/contact_detected" and t_c <= ts <= t_off: data = true_b; flipped.append(ts)
        writer.write(topic, data, ts)
    if not dock_written: writer.write(f"/{r}/current_mode", serialize_message(String(data="dock")), t_dock)
    del writer, reader
    assert flipped == to_flip, "flipped messages differ from the ones announced in the note"
    (dst / "README_DERIVED.txt").write_text("DERIVED BAG - not a raw recording.\n\n" + json.dumps(note, indent=1) + "\n")
    print(f"{dst.name}: {r} capture {(t_cap - t0) / 1e9:.2f} s, synthesized contact {(t_c - t0) / 1e9:.2f} s, "
          f"{len(flipped)} contact msgs flipped, dock at {(t_dock - t0) / 1e9:.2f} s")


if __name__ == "__main__":
    main()
