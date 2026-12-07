"""Add a caption bar to a recorded Webots video (needs ffmpeg with drawtext, Inter and DejaVu fonts).

    python tools/caption_video.py <in.mp4> <out.mp4> <driver log> <record_from> <movie_speed> <colour> <title> <subtitle>
The changing line under the title comes from the driver's state changes in the log.
In keyboard mode every key press also pops up as a key symbol (← → ↑ ↓ SPACE) at the top,
and a "NEXT TURN" arrow in the top-right corner shows the turn chosen for the next intersection.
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

ARROW = {"LEFT": "←", "RIGHT": "→", "STRAIGHT": "↑"}


def place(name):
    """'road intersection(1)' -> 'intersection 1', 'road intersection' -> 'the crossroads'."""
    m = re.match(r"road intersection\((\d+)\)", name)
    return f"intersection {m.group(1)}" if m else "the crossroads" if name == "road intersection" else name


events = []          # (sim time, text)
keys = []            # (sim time, key symbol, label): key presses, keyboard mode only
next_turn = []       # (sim time, LEFT/RIGHT/STRAIGHT): turn chosen for the next intersection
for line in open(log, encoding="utf-8", errors="replace"):
    m = re.match(r"\[\s*([\d.]+)s\] (.*)", line)
    if not m:
        continue
    t, msg = float(m.group(1)), m.group(2)
    key = re.match(r"next turn: (LEFT|RIGHT|STRAIGHT) at (.+?)(?:, (\d+) m ahead)?$", msg)
    turning = re.match(r"turning (\w+) at (.+?); next turn: (\w+)", msg)
    if key:
        k, where, dist = key.groups()
        keys.append((t, ARROW[k], k))
        next_turn.append((t, k))
        verb = "go STRAIGHT" if k == "STRAIGHT" else f"turn {k}"
        events.append((t, f"{ARROW[k]} pressed: {verb} at {place(where)}" + (f", {dist} m ahead" if dist else "")))
    elif turning:
        turn, where, nxt = turning.groups()
        events.append((t, f"{'Goes straight' if turn == 'straight' else 'Turns ' + turn} at {place(where)}"))
        next_turn.append((t, nxt))
    elif msg == "stopped (space)":
        keys.append((t, "SPACE", "STOP"))
        events.append((t, "SPACE pressed: the car stops"))
    elif msg == "driving on (space)":
        keys.append((t, "SPACE", "GO"))
        events.append((t, "SPACE pressed again: the car drives on"))
    elif "-> UTURN" in msg and "you asked" in msg:
        keys.append((t, "↓", "TURN AROUND"))
        events.append((t, "↓ pressed: three-point turn, right here"))
    elif msg.startswith(("too close", "cannot turn")):
        events.append((t, msg[0].upper() + msg[1:]))
    elif msg.startswith("route ("):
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
font_sym = os.environ.get("SYMBOL_FONT", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")   # has the arrows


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


def vt(t):
    """Simulated time -> video time."""
    return max(0.0, (t - rec_from) / speed)


# key pressed: a key cap at the top centre for 1.6 s of video
for i, (t, sym, label) in enumerate(keys):
    a, b = vt(t), vt(t) + 1.6
    w = 190 if sym == "SPACE" else 150 if len(label) > 8 else 118     # room for "TURN AROUND"
    on = f"enable='between(t,{a:.2f},{b:.2f})'"
    filters += [f"drawbox=x=(iw-{w})/2:y=18:w={w}:h=118:color=white@0.93:t=fill:{on}",
                f"drawbox=x=(iw-{w})/2:y=18:w={w}:h=118:color=0xF0A36B:t=4:{on}",
                f"drawtext=fontfile={font_sym}:textfile={tf(f'k{i}.txt', sym)}:x=(w-tw)/2:y=34:"
                f"fontsize={40 if sym == 'SPACE' else 62}:fontcolor=0x13203A:{on}",
                f"drawtext=fontfile={font_b}:textfile={tf(f'kl{i}.txt', label)}:x=(w-tw)/2:y=106:"
                f"fontsize=15:fontcolor=0xB84E16:{on}"]
    print(f"{a:6.2f}-{b:6.2f}  key {sym} {label}")

# turn chosen for the next intersection, top-right corner (keyboard mode only)
if keys:
    timeline = [(rec_from, "STRAIGHT")] + next_turn
    filters += ["drawbox=x=iw-196:y=16:w=180:h=56:color=black@0.62:t=fill",
                f"drawtext=fontfile={font_b}:textfile={tf('nt.txt', 'NEXT TURN')}:x=w-184:y=28:fontsize=14:"
                f"fontcolor=white@0.8"]
    for i, (t, k) in enumerate(timeline):
        a = vt(t)
        b = vt(timeline[i + 1][0]) if i + 1 < len(timeline) else dur + 1
        on = f"enable='between(t,{a:.2f},{b:.2f})'"
        filters += [f"drawtext=fontfile={font_sym}:textfile={tf(f'na{i}.txt', ARROW[k])}:x=w-62:y=20:fontsize=36:"
                    f"fontcolor=0xF0A36B:{on}",
                    f"drawtext=fontfile={font_b}:textfile={tf(f'nl{i}.txt', k)}:x=w-184:y=48:fontsize=13:"
                    f"fontcolor=0xF0A36B:{on}"]

subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", src, "-vf", ",".join(filters), "-c:v", "libx264",
                "-crf", "26", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an", out],
               check=True)
shutil.rmtree(work, ignore_errors=True)
print("wrote", out, os.path.getsize(out) // 1024, "KB")
