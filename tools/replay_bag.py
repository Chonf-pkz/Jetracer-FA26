#!/usr/bin/env python3
"""Replay a ROS 1 bag on a laptop as one self-contained HTML page.

Reads the bag with the pure-Python `rosbags` package (no ROS needed), picks
the camera, LiDAR, /cmd_vel and /odom topics by message type, and writes a page
with a time slider: camera frame, top-down LiDAR scan, drive command, odometry
and a per-topic message timeline.

Times are the bag's receive times, not header stamps. The page shows how old
each camera frame and scan is at the chosen moment, so a sync problem is
visible instead of hidden. The tool only reads the bag and never writes next to
it; the output directory must be new or empty. It does not tell you whether the
car moved: it shows only what was recorded.
"""
import argparse
import base64
import io
import json
import math
import os
import sys

TYPES = {
    "image": "sensor_msgs/Image",
    "scan": "sensor_msgs/LaserScan",
    "cmd": "geometry_msgs/Twist",
    "odom": "nav_msgs/Odometry",
}
DECISION_TOPIC = "/smartcity/decision"  # std_msgs/String, one decision-log record per message
DEFAULT_MAX_FRAMES = 1200
JPEG_QUALITY = 80


class ReplayError(Exception):
    pass


def _short_type(msgtype):
    return msgtype.replace("/msg/", "/")


def pick_topics(connections, chosen):
    """Choose one topic per role by message type; never guess between several."""
    by_type = {}
    for connection in connections:
        by_type.setdefault(_short_type(connection.msgtype), set()).add(connection.topic)
    picked = {}
    for role, msgtype in TYPES.items():
        candidates = sorted(by_type.get(msgtype, ()))
        wanted = chosen.get(role)
        if wanted:
            if wanted not in candidates:
                raise ReplayError("--{}-topic {} is not a {} topic in this bag (found: {})".format(
                    role, wanted, msgtype, ", ".join(candidates) or "none"))
            picked[role] = wanted
        elif len(candidates) == 1:
            picked[role] = candidates[0]
        elif len(candidates) > 1:
            raise ReplayError("Several {} topics in the bag ({}); choose with --{}-topic".format(
                msgtype, ", ".join(candidates), role))
        else:
            picked[role] = None
    if not picked["image"] and not picked["scan"]:
        raise ReplayError("The bag has neither an Image nor a LaserScan topic; nothing to replay")
    return picked


def image_to_jpeg(message):
    """Encode an Image message as JPEG. Only encodings that are certain are accepted."""
    import numpy
    from PIL import Image
    width, height, step = int(message.width), int(message.height), int(message.step)
    channels = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(message.encoding)
    if channels is None:
        raise ReplayError("Unsupported image encoding {!r} (supported: rgb8, bgr8, mono8)".format(
            message.encoding))
    data = numpy.asarray(message.data, dtype=numpy.uint8)
    if width <= 0 or height <= 0 or step < width * channels or data.size != height * step:
        raise ReplayError("Inconsistent image: {}x{} step {} with {} bytes".format(
            width, height, step, data.size))
    pixels = data.reshape(height, step)[:, :width * channels]
    pixels = pixels.reshape(height, width, channels) if channels == 3 else pixels.reshape(height, width)
    if message.encoding == "bgr8":
        pixels = pixels[:, :, ::-1]
    buffer = io.BytesIO()
    Image.fromarray(numpy.ascontiguousarray(pixels)).save(buffer, "JPEG", quality=JPEG_QUALITY)
    return base64.b64encode(buffer.getvalue()).decode("ascii")


def scan_to_record(message):
    """Ranges in millimetres, -1 where the reading is invalid or outside the sensor limits."""
    low, high = float(message.range_min), float(message.range_max)
    ranges = []
    for value in message.ranges:
        value = float(value)
        ok = math.isfinite(value) and low <= value <= high
        ranges.append(int(round(value * 1000)) if ok else -1)
    return {"a0": round(float(message.angle_min), 5), "da": round(float(message.angle_increment), 6),
            "r": ranges}


def yaw_degrees(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny, cosy))


def build_replay(bag_path, rate_hz, max_frames, chosen_topics):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    if not rate_hz > 0 or not math.isfinite(rate_hz):
        raise ReplayError("--rate must be a positive number")
    with AnyReader([Path(bag_path)]) as reader:
        if reader.message_count == 0:
            raise ReplayError("The bag has no messages")
        # A topic has one connection per publisher (each `rostopic pub` adds one); keep them all.
        by_topic = {}
        for connection in reader.connections:
            by_topic.setdefault(connection.topic, []).append(connection)
        picked = pick_topics(reader.connections, chosen_topics)
        wanted_decision = chosen_topics.get("decision")
        decision_topic = wanted_decision or DECISION_TOPIC
        has_decisions = any(_short_type(c.msgtype) == "std_msgs/String" for c in by_topic.get(decision_topic, ()))
        if wanted_decision and not has_decisions:
            raise ReplayError("--decision-topic {} is not a std_msgs/String topic in this bag".format(wanted_decision))
        if has_decisions:
            picked["decision"] = decision_topic
        roles = {topic: role for role, topic in picked.items() if topic}
        start_ns, end_ns = reader.start_time, reader.end_time
        duration = (end_ns - start_ns) / 1e9
        step_ns = int(round(1e9 / rate_hz))
        sample_count = int((end_ns - start_ns) // step_ns) + 1
        if sample_count > max_frames:
            raise ReplayError("{} samples at {} Hz exceed --max-frames {}; lower --rate".format(
                sample_count, rate_hz, max_frames))

        latest = {"image": None, "scan": None}
        frames, scans = [], []
        encoded = {"image": {}, "scan": {}}
        times, image_idx, image_age, scan_idx, scan_age = [], [], [], [], []
        cmds, odoms, decisions = [], [], []
        timeline = {topic: [] for topic in roles}
        next_sample = 0

        def emit_samples(up_to_ns):
            nonlocal next_sample
            while next_sample < sample_count and start_ns + next_sample * step_ns <= up_to_ns:
                moment = start_ns + next_sample * step_ns
                times.append(round((moment - start_ns) / 1e9, 4))
                for role, store, items, index, age in (
                        ("image", frames, frames, image_idx, image_age),
                        ("scan", scans, scans, scan_idx, scan_age)):
                    held = latest[role]
                    if held is None:
                        index.append(-1)
                        age.append(None)
                        continue
                    stamp, raw, connection = held
                    if stamp not in encoded[role]:
                        message = reader.deserialize(raw, connection.msgtype)
                        items.append(image_to_jpeg(message) if role == "image" else scan_to_record(message))
                        encoded[role][stamp] = len(items) - 1
                    index.append(encoded[role][stamp])
                    age.append(int(round((moment - stamp) / 1e6)))
                next_sample += 1

        wanted = [c for topic in roles for c in by_topic[topic]]
        for connection, stamp, raw in reader.messages(connections=wanted):
            emit_samples(stamp - 1)
            role = roles[connection.topic]
            rel = round((stamp - start_ns) / 1e9, 4)
            timeline[connection.topic].append(rel)
            if role in ("image", "scan"):
                latest[role] = (stamp, raw, connection)
            elif role == "cmd":
                message = reader.deserialize(raw, connection.msgtype)
                cmds.append([rel, round(float(message.linear.x), 4), round(float(message.angular.z), 4)])
            elif role == "decision":
                try:
                    record = json.loads(reader.deserialize(raw, connection.msgtype).data)
                    made = record["decision"]
                    free = made.get("free_m") or {}
                    decisions.append([rel, str(made["state"]), str(made["reason"]),
                                      free.get("left"), free.get("center"), free.get("right")])
                except (ValueError, KeyError, TypeError, AttributeError):
                    raise ReplayError("{} has a message that is not a decision record".format(connection.topic))
            elif role == "odom":
                message = reader.deserialize(raw, connection.msgtype)
                pose = message.pose.pose
                odoms.append([rel, round(float(pose.position.x), 4), round(float(pose.position.y), 4),
                              round(yaw_degrees(pose.orientation), 3)])
        emit_samples(end_ns)

        stats = {}
        for topic, stamps in timeline.items():
            gaps = [b - a for a, b in zip(stamps, stamps[1:])]
            stats[topic] = {
                "role": roles[topic], "type": _short_type(by_topic[topic][0].msgtype), "count": len(stamps),
                "rate_hz": round((len(stamps) - 1) / (stamps[-1] - stamps[0]), 2)
                if len(stamps) > 1 and stamps[-1] > stamps[0] else None,
                "max_gap_s": round(max(gaps), 3) if gaps else None}
        scan_meta = None
        if picked["scan"] and scans:
            message = next(reader.deserialize(raw, c.msgtype)
                           for c, _, raw in reader.messages(connections=by_topic[picked["scan"]]))
            scan_meta = {"frame_id": message.header.frame_id, "range_max_m": round(float(message.range_max), 2)}
        return {
            "meta": {
                "bag": os.path.basename(str(bag_path)), "duration_s": round(duration, 3),
                "rate_hz": rate_hz, "samples": len(times), "topics": picked, "stats": stats,
                "scan": scan_meta, "unique_frames": len(frames), "unique_scans": len(scans),
                "time_basis": "bag receive time, not header stamp",
                "note": "Shows only what was recorded. It does not show whether the car moved.",
            },
            "times": times, "image_idx": image_idx, "image_age_ms": image_age,
            "scan_idx": scan_idx, "scan_age_ms": scan_age,
            "frames": frames, "scans": scans, "cmd": cmds, "odom": odoms,
            "decision": decisions, "timeline": timeline,
        }


PAGE = """<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><title>Phát lại bag</title>
<style>
body{font:14px system-ui,sans-serif;margin:12px;background:#f6f6f4;color:#222}
h1{font-size:16px;margin:0 0 6px} .warn{background:#fde8e8;border:1px solid #d33;padding:6px 8px;margin:6px 0}
.row{display:flex;gap:12px;flex-wrap:wrap;align-items:flex-start} .box{background:#fff;border:1px solid #ccc;padding:6px}
img,canvas{display:block;background:#222} table{border-collapse:collapse} td,th{border:1px solid #ccc;padding:2px 6px;text-align:left}
#slider{width:100%;max-width:900px} .mono{font-family:ui-monospace,Consolas,monospace} .small{color:#555;font-size:12px}
</style></head><body>
<h1 id="title"></h1><div class="small" id="basis"></div><div id="warnings"></div>
<div class="row" style="margin:8px 0">
 <button id="play">Phát</button><input id="slider" type="range" min="0" value="0"><span id="clock" class="mono"></span>
</div>
<div class="row">
 <div class="box"><div class="small" id="imgcap"></div><img id="cam" width="480" alt="camera"></div>
 <div class="box"><div class="small">LiDAR nhìn từ trên xuống (x của khung LiDAR hướng lên) &mdash; bán kính
  <select id="radius"><option>2</option><option selected>4</option><option>8</option><option>12</option></select> m</div>
  <canvas id="lidar" width="420" height="420"></canvas>
  <div class="small">Hướng gắn LiDAR so với thân xe chưa được xác minh.</div></div>
 <div class="box"><table id="readout"></table><div class="small" id="stats"></div></div>
</div>
<div class="box" style="margin-top:8px"><div class="small">Thời điểm nhận từng topic (vạch đỏ là vị trí đang xem)</div>
<canvas id="timeline" width="900" height="120"></canvas></div>
<script id="data" type="application/json">__DATA__</script>
<script>
const D=JSON.parse(document.getElementById('data').textContent),M=D.meta;
const $=id=>document.getElementById(id);
$('title').textContent='Bag: '+M.bag+' ('+M.duration_s+' s, '+M.samples+' mẫu ở '+M.rate_hz+' Hz)';
$('basis').textContent='Mốc thời gian: '+M.time_basis+'. '+M.note;
function warn(t){const d=document.createElement('div');d.className='warn';d.textContent=t;$('warnings').appendChild(d);}
if(!M.topics.cmd)warn('Bag không có topic lệnh lái (Twist): không thể đối chiếu lệnh với hành vi xe (mục 8.6e iii).');
else if(!D.cmd.length)warn('Topic '+M.topics.cmd+' có trong bag nhưng 0 message: chưa có lệnh lái nào được ghi.');
if(!M.topics.odom)warn('Bag không có topic Odometry.');
if(!M.topics.image)warn('Bag không có topic camera.');if(!M.topics.scan)warn('Bag không có topic LiDAR.');
const st=$('stats');st.textContent=Object.keys(M.stats).map(t=>{const s=M.stats[t];
 return t+': '+s.count+' msg, '+(s.rate_hz===null?'?':s.rate_hz)+' Hz, khoảng trống lớn nhất '+(s.max_gap_s===null?'?':s.max_gap_s)+' s';}).join(' | ');
const slider=$('slider');slider.max=Math.max(0,D.times.length-1);
function latest(list,t){let lo=0,hi=list.length-1,r=-1;while(lo<=hi){const m=(lo+hi)>>1;if(list[m][0]<=t){r=m;lo=m+1}else hi=m-1}return r;}
function esc(v){return String(v).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');}
function row(k,v){return '<tr><th>'+k+'</th><td class="mono">'+v+'</td></tr>';}
function draw(i){
 const t=D.times[i];$('clock').textContent=t.toFixed(2)+' s';
 const fi=D.image_idx[i];if(fi>=0)$('cam').src='data:image/jpeg;base64,'+D.frames[fi];else $('cam').removeAttribute('src');
 $('imgcap').textContent=fi>=0?'Camera: khung cũ '+D.image_age_ms[i]+' ms':'Camera: chưa có khung nào tại thời điểm này';
 const c=$('lidar'),g=c.getContext('2d'),R=parseFloat($('radius').value),W=c.width,cx=W/2,s=(W/2-8)/R;
 g.fillStyle='#111';g.fillRect(0,0,W,W);g.strokeStyle='#444';g.fillStyle='#777';
 for(let r=1;r<=R;r++){g.beginPath();g.arc(cx,cx,r*s,0,6.2832);g.stroke();g.fillText(r+' m',cx+3,cx-r*s-2);}
 g.fillStyle='#4f4';g.fillRect(cx-3,cx-3,6,6);
 const si=D.scan_idx[i];let valid=0;
 if(si>=0){const sc=D.scans[si];g.fillStyle='#fd3';
  for(let k=0;k<sc.r.length;k++){if(sc.r[k]<0)continue;const d=sc.r[k]/1000;if(d>R)continue;valid++;
   const a=sc.a0+k*sc.da;g.fillRect(cx-d*Math.sin(a)*s-1,cx-d*Math.cos(a)*s-1,2,2);}}
 let h=row('Thời gian',t.toFixed(3)+' s');
 h+=row('Tuổi khung camera',D.image_age_ms[i]===null?'-':D.image_age_ms[i]+' ms');
 h+=row('Tuổi quét LiDAR',D.scan_age_ms[i]===null?'-':D.scan_age_ms[i]+' ms');
 h+=row('Điểm LiDAR hợp lệ',si>=0?valid+' (trong bán kính đang vẽ)':'-');
 const ci=latest(D.cmd,t);
 h+=row('Lệnh lái',ci<0?'chưa có':'v='+D.cmd[ci][1]+' m/s, w='+D.cmd[ci][2]+' rad/s, cũ '+Math.round((t-D.cmd[ci][0])*1000)+' ms');
 const oi=latest(D.odom,t);
 h+=row('Odom',oi<0?'chưa có':'x='+D.odom[oi][1]+' y='+D.odom[oi][2]+' yaw='+D.odom[oi][3]+'&deg;');
 const di=latest(D.decision,t);
 if(M.topics.decision){const d=di<0?null:D.decision[di];
  h+=row('Quyết định',d?esc(d[1]+' ('+d[2]+'), cũ '+Math.round((t-d[0])*1000)+' ms'):'chưa có');
  h+=row('Trống T/G/P',d&&d[4]!==null?esc(d[3]+' / '+d[4]+' / '+d[5]+' m'):'-');}
 $('readout').innerHTML=h;
 const tl=$('timeline'),q=tl.getContext('2d'),topics=Object.keys(D.timeline),T=M.duration_s||1,L=10,Wd=tl.width-2*L;
 q.fillStyle='#fff';q.fillRect(0,0,tl.width,tl.height);q.font='11px sans-serif';
 topics.forEach((name,n)=>{const y=14+n*22;q.fillStyle='#333';q.fillText(name,L,y-3);q.fillStyle='#27a';
  D.timeline[name].forEach(x=>q.fillRect(L+x/T*Wd,y,1,10));});
 q.fillStyle='#d22';q.fillRect(L+t/T*Wd,0,2,tl.height);
}
slider.oninput=()=>draw(+slider.value);$('radius').onchange=()=>draw(+slider.value);
let timer=null;$('play').onclick=()=>{if(timer){clearInterval(timer);timer=null;$('play').textContent='Phát';return;}
 $('play').textContent='Dừng';timer=setInterval(()=>{if(+slider.value>=+slider.max){$('play').click();return;}
 slider.value=+slider.value+1;draw(+slider.value);},1000/M.rate_hz);};
document.onkeydown=e=>{if(e.key==='ArrowRight'){slider.value=Math.min(+slider.max,+slider.value+1);draw(+slider.value);}
 if(e.key==='ArrowLeft'){slider.value=Math.max(0,+slider.value-1);draw(+slider.value);}};
if(D.times.length)draw(0);
</script></body></html>
"""


def write_outputs(out_dir, replay):
    if os.path.exists(out_dir) and (not os.path.isdir(out_dir) or os.listdir(out_dir)):
        raise ReplayError("Output directory {} exists and is not empty; choose a new one".format(out_dir))
    os.makedirs(out_dir, exist_ok=True)
    payload = json.dumps(replay, separators=(",", ":")).replace("</", "<\\/")
    html_path = os.path.join(out_dir, "replay.html")
    with open(html_path, "x", encoding="utf-8") as stream:
        stream.write(PAGE.replace("__DATA__", payload))
    with open(os.path.join(out_dir, "replay_meta.json"), "x", encoding="utf-8") as stream:
        json.dump(replay["meta"], stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
    return html_path


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="path to a ROS 1 .bag file (read only)")
    parser.add_argument("--out-dir", required=True, help="new or empty directory for replay.html")
    parser.add_argument("--rate", type=float, default=2.0, help="samples per second of bag time (default 2)")
    parser.add_argument("--max-frames", type=int, default=DEFAULT_MAX_FRAMES)
    for role, msgtype in TYPES.items():
        parser.add_argument("--{}-topic".format(role), help="topic of type {} (auto when unique)".format(msgtype))
    parser.add_argument("--decision-topic", help="std_msgs/String decision records (default {})".format(DECISION_TOPIC))
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    try:
        try:
            import numpy  # noqa: F401
            import PIL  # noqa: F401
            import rosbags  # noqa: F401
        except ImportError as exc:
            raise ReplayError("Missing package ({}). Run: pip install -r requirements-smartcity-laptop.txt".format(exc))
        if not os.path.isfile(args.bag):
            raise ReplayError("Bag not found: {}".format(args.bag))
        if args.max_frames <= 0:
            raise ReplayError("--max-frames must be positive")
        chosen = {role: getattr(args, role + "_topic") for role in list(TYPES) + ["decision"]}
        replay = build_replay(args.bag, args.rate, args.max_frames, chosen)
        html_path = write_outputs(args.out_dir, replay)
    except (ReplayError, OSError) as exc:
        print("Replay refused: {}".format(exc), file=sys.stderr)
        return 1
    meta = replay["meta"]
    print("Wrote {} ({} samples, {} camera frames, {} scans)".format(
        html_path, meta["samples"], meta["unique_frames"], meta["unique_scans"]))
    for topic, stats in sorted(meta["stats"].items()):
        print("  {}: {} messages".format(topic, stats["count"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
