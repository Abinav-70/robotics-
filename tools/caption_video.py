"""Add a caption bar to a recorded Webots video (needs ffmpeg with drawtext and the Inter font).

    python tools/caption_video.py <in.mp4> <out.mp4> <driver log> <record_from> <movie_speed> <colour> <title> <subtitle>
The changing line under the title comes from the driver's state changes in the log.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

src, out, log, rec_from, speed, colour, title, subtitle = sys.argv[1:9]
rec_from, speed = float(rec_from), float(speed)
work = tempfile.mkdtemp(prefix="caption_")          # caption text files for ffmpeg

events = []          # (sim time, text)
for line in open(log, encoding="utf-8", errors="replace"):
    m = re.match(r"\[\s*([\d.]+)s\] (.*)", line)
    if not m:
        continue
    t, msg = float(m.group(1)), m.group(2)
    if msg.startswith("route ("):
        km = re.search(r"\((\d+) m\)", msg)
        events.append((t, f"Plans its route: {km.group(1)} m" if km else "Plans its route"))
    elif "-> RED_LIGHT" in msg:
        events.append((t, "Red light: stops at the line"))
    elif "RED_LIGHT -> FOLLOW" in msg:
        events.append((t, "Green: drives on"))
    elif "-> AVOID" in msg:
        off = re.search(r"offset ([+-][\d.]+) m", msg)
        events.append((t, f"Obstacle in its lane: moves {abs(float(off.group(1))):.1f} m sideways to pass"
                       if off else "Obstacle in its lane: moves sideways to pass"))
    elif "AVOID -> FOLLOW" in msg:
        events.append((t, "Passed it: back in its lane"))
    elif "-> BLOCKED" in msg:
        events.append((t, "Road closed by cones: no gap, stops and waits"))
    elif msg.startswith("detour ("):
        d = re.search(r"(\d+) m", msg)
        events.append((t, f"Still blocked: plans a {d.group(1)} m detour and turns around"))
    elif "-> UTURN" in msg and not (events and events[-1][0] == t):
        events.append((t, "Three-point turn"))
    elif "UTURN -> FOLLOW" in msg:
        events.append((t, "Turned around: follows the new route"))
    elif "BLOCKED -> FOLLOW" in msg:
        events.append((t, "Road ahead is free again: drives on"))
    elif "-> ARRIVED" in msg:
        events.append((t, "Arrived at the goal"))

dur = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration",
                                     "-of", "csv=p=0", src]).decode())
FONTS = os.environ.get("FONT_DIR", "/usr/share/fonts/opentype/inter")
font_b = os.path.join(FONTS, "Inter-Bold.otf")
font_r = os.path.join(FONTS, "Inter-Medium.otf")


def tf(name, s):
    p = os.path.join(work, name)
    open(p, "w", encoding="utf-8").write(s)
    return p.replace(":", r"\:")


filters = ["drawbox=x=0:y=ih-84:w=iw:h=84:color=black@0.62:t=fill",
           f"drawtext=fontfile={font_b}:textfile={tf('title.txt', title)}:x=24:y=h-74:fontsize=24:fontcolor={colour}",
           f"drawtext=fontfile={font_r}:textfile={tf('sub.txt', subtitle)}:x=w-tw-24:y=h-70:fontsize=16:fontcolor=white@0.75"]
for i, (t, msg) in enumerate(events):
    a = max(0.0, (t - rec_from) / speed)
    b = (events[i + 1][0] - rec_from) / speed if i + 1 < len(events) else dur + 1
    stamp = f"{t:.1f} s   {msg}"
    filters.append(f"drawtext=fontfile={font_b}:textfile={tf(f'e{i}.txt', stamp)}:x=24:y=h-36:fontsize=20:"
                   f"fontcolor=white:enable='between(t,{a:.2f},{b:.2f})'")
    print(f"{a:6.2f}-{b:6.2f}  {stamp}")

subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", src, "-vf", ",".join(filters), "-c:v", "libx264",
                "-crf", "26", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an", out],
               check=True)
shutil.rmtree(work, ignore_errors=True)
print("wrote", out, os.path.getsize(out) // 1024, "KB")
