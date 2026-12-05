import os
import re
import shutil
import subprocess
import sys

sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.stderr.reconfigure(encoding="utf-8", errors="replace")

HOME = os.path.expanduser("~")
WS = os.path.join(HOME, "catkin_ws")
SRC = os.path.join(WS, "src", "clover")
SIM_CUSTOM = os.path.dirname(os.path.abspath(__file__))

MAP_NAME = "lep_map.txt"
MAP_LOCAL = os.path.join(SIM_CUSTOM, MAP_NAME)
MAP_DST = os.path.join(SRC, "aruco_pose", "map", MAP_NAME)
MODEL_NAME = "aruco_lep_map.txt"
MODELS_DIR = os.path.join(HOME, ".gazebo", "models")
WORLD_SRC = os.path.join(SRC, "clover_simulation", "resources", "worlds", "clover.world")
WORLD_DST = os.path.join(SRC, "clover_simulation", "resources", "worlds", "lep_aruco.world")
ARUCO_LAUNCH = os.path.join(SRC, "clover", "launch", "aruco.launch")
SIM_LAUNCH = os.path.join(SRC, "clover_simulation", "launch", "simulator.launch")
XACRO = os.path.join(SRC, "clover_description", "urdf", "clover", "clover4.xacro")

MAP_SIZE = 10.0
MARKER_SIZE = 0.33
TAKEOFF = (0.0, 0.0)
STEP = 2.0

CAMERA_LINE = ('<xacro:rpi_cam name="forward_camera" parent="base_link" '
               'x="0.12" y="0.0" z="0.03" roll="0" pitch="0" yaw="0" '
               'width="320" height="240" rate="30"/>')



def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def write(path, text):
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def step(msg):
    print("\n=== " + msg + " ===")


def dedupe_models(path):
    import xml.etree.ElementTree as ET
    tree = ET.parse(path)
    counter = {}
    renamed = 0
    for model in tree.getroot().iter("model"):
        name = model.get("name")
        if name is None:
            continue
        if name in counter:
            counter[name] += 1
            model.set("name", name + "_%02d" % counter[name])
            renamed += 1
        else:
            counter[name] = 0
    if renamed:
        tree.write(path, encoding="unicode")
    return renamed


def gen_map():
    step("1. Generate ArUco map")
    lines = []
    nid = 0
    n = int(MAP_SIZE / STEP) + 1
    for i in range(n):
        for j in range(n):
            x = -MAP_SIZE / 2 + i * STEP
            y = -MAP_SIZE / 2 + j * STEP
            lines.append("%d %.2f %.2f %.2f 0 0 0 0" % (nid, MARKER_SIZE, x, y))
            nid += 1
    for dx, dy in [(-1, -1), (1, -1), (-1, 1), (1, 1)]:
        lines.append("%d %.2f %.2f %.2f 0 0 0 0" % (nid, MARKER_SIZE, TAKEOFF[0] + dx, TAKEOFF[1] + dy))
        nid += 1
    for x, y, yaw in [
        (-MAP_SIZE / 2 - 0.5, 0.0, "1.5708"),
        (MAP_SIZE / 2 + 0.5, 0.0, "-1.5708"),
        (0.0, -MAP_SIZE / 2 - 0.5, "0"),
        (0.0, MAP_SIZE / 2 + 0.5, "3.1416"),
    ]:
        lines.append("%d %.2f %.2f %.2f 1.00 %s 0 0" % (nid, MARKER_SIZE, x, y, yaw))
        nid += 1
    write(MAP_LOCAL, "\n".join(lines) + "\n")
    os.makedirs(os.path.dirname(MAP_DST), exist_ok=True)
    shutil.copy(MAP_LOCAL, MAP_DST)
    print("OK: %d markers -> %s and %s" % (nid, MAP_LOCAL, MAP_DST))


def patch_aruco_launch():
    step("2. Patch aruco.launch")
    text = read(ARUCO_LAUNCH)
    t = re.sub(r'(name="map" default=")[^"]*(")', r"\g<1>" + MAP_NAME + r"\g<2>", text)
    t = re.sub(r'(name="aruco_map" default=")[^"]*(")', r"\g<1>true\g<2>", t)
    if t != text:
        if not os.path.exists(ARUCO_LAUNCH + ".bak"):
            shutil.copy(ARUCO_LAUNCH, ARUCO_LAUNCH + ".bak")
        write(ARUCO_LAUNCH, t)
        print("OK: map -> " + MAP_NAME + ", aruco_map -> true")
    else:
        print("OK: already configured")


def gen_world():
    import xml.etree.ElementTree as ET

    step("3. Generate world (aruco_gen --single-model)")
    shutil.rmtree(os.path.join(MODELS_DIR, MODEL_NAME), ignore_errors=True)
    cmd = ["rosrun", "clover_simulation", "aruco_gen", "--single-model",
           "--source-world", WORLD_SRC, MAP_DST]
    print("$", " ".join(cmd))
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit("aruco_gen failed:\n" + res.stdout + "\n" + res.stderr)
    try:
        ET.fromstring(res.stdout)
    except ET.ParseError as e:
        sys.exit("aruco_gen returned invalid XML:\n" + repr(res.stdout) + "\n" + str(e))
    write(WORLD_DST, res.stdout)
    print("OK: world written:", WORLD_DST, "(" + str(len(res.stdout.encode("utf-8"))) + " bytes)")

    step("4. Marker model: rename dir and fix names")
    if os.path.isdir(MODELS_DIR):
        for name in sorted(os.listdir(MODELS_DIR)):
            src_path = os.path.join(MODELS_DIR, name)
            if os.path.isdir(src_path) and "lep_map" in name and name != MODEL_NAME:
                shutil.rmtree(os.path.join(MODELS_DIR, MODEL_NAME), ignore_errors=True)
                os.rename(src_path, os.path.join(MODELS_DIR, MODEL_NAME))
                print("OK: model dir renamed:", repr(name), "->", MODEL_NAME)
    sdf = os.path.join(MODELS_DIR, MODEL_NAME, "model.sdf")
    if not os.path.exists(sdf):
        sys.exit("model.sdf not found. List of model dirs:\n" + "\n".join(os.listdir(MODELS_DIR)))
    renamed = dedupe_models(sdf)
    print("OK: model.sdf size:", os.path.getsize(sdf), "bytes | duplicates renamed:", renamed)

    text = read(WORLD_DST)
    fixed = re.sub(r"model://[^<]*lep_map[^<]*", "model://" + MODEL_NAME, text)
    if fixed != text:
        write(WORLD_DST, fixed)
        print("OK: URI fixed to model://" + MODEL_NAME)
    else:
        print("OK: URI already correct")

    step("5. World check")
    renamed = dedupe_models(WORLD_DST)
    print("OK: world duplicates renamed:", renamed)


def patch_sim_launch():
    step("6. Connect world in simulator.launch")
    text = read(SIM_LAUNCH)
    new = re.sub(r"worlds/clover\.world", "worlds/lep_aruco.world", text)
    if new != text:
        if not os.path.exists(SIM_LAUNCH + ".bak"):
            shutil.copy(SIM_LAUNCH, SIM_LAUNCH + ".bak")
        write(SIM_LAUNCH, new)
        print("OK: world replaced")
    else:
        print("OK: world already connected")
    for line in new.splitlines():
        if "lep_aruco.world" in line:
            print("   ", line.strip())



def patch_camera():
    step("7. Add forward_camera to clover4.xacro")
    text = read(XACRO)
    if "forward_camera" in text:
        print("OK: camera already added")
        return
    m = re.search(r'(<xacro:rpi_cam\b[^>]*main_camera[^>]*/>)', text, re.S)
    if not m:
        print("WARN: main_camera rpi_cam not found, insert manually after it:")
        print("    " + CAMERA_LINE)
        print('Check with: grep -n "rpi_cam" ' + XACRO)
        return
    text = text[:m.end()] + "\n    " + CAMERA_LINE + text[m.end():]
    if not os.path.exists(XACRO + ".bak"):
        shutil.copy(XACRO, XACRO + ".bak")
    write(XACRO, text)
    print("OK: forward_camera added after main_camera line")


if __name__ == "__main__":
    for p in (ARUCO_LAUNCH, SIM_LAUNCH, XACRO, WORLD_SRC):
        if not os.path.exists(p):
            sys.exit("File not found: " + p)
    gen_map()
    patch_aruco_launch()
    gen_world()
    patch_sim_launch()
    patch_camera()
    step("Done")
    print("\n".join([
        "Run and check:",
        "    roslaunch clover_simulation simulator.launch 2>&1 | tee /tmp/sim.log",
        "    grep -cE \"Non-unique name\" /tmp/sim.log",
        "    grep -E \"SDF is not valid\" /tmp/sim.log",
        "    rostopic list | grep -E \"image_raw|camera_info\"",
        "    rostopic hz /forward_camera/image_raw",
    ]))
