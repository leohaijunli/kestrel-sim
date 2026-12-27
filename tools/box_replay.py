"""Render config/box60.json telemetry offline. Requires moderngl, Pillow, numpy,
EGL, DejaVu fonts and ffmpeg. Run from the project root after kestrel_headless.
"""

import csv, io, json, math, struct, subprocess, sys
from pathlib import Path
from math import cos, sin, pi
import moderngl as gl
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, FPS, SPEED = 1280, 720, 24, 4
ctx = gl.create_standalone_context(backend="egl")
target = ctx.simple_framebuffer((W, H))
target.use()
ctx.enable(gl.DEPTH_TEST)
rows = list(csv.DictReader(open("logs/box60.csv")))
keys = "time_s pos_e_m pos_n_m alt_rel_m roll_deg pitch_deg yaw_deg ve_mps vn_mps vd_mps armed throttle".split()
data = np.array([[float(r[k]) for k in keys] for r in rows])
land = next(
    float(r["time_s"])
    for r in rows
    if r["armed"] == "0" and r["on_ground"] == "1" and float(r["time_s"]) > 150
)
duration = math.ceil(land) + 4
assert data[-1, 0] >= duration
terrain = Path("assets/terrain")


def texture(img):
    t = ctx.texture(img.size, 4, img.convert("RGBA").tobytes())
    t.build_mipmaps()
    t.filter = (gl.LINEAR_MIPMAP_LINEAR, gl.LINEAR)
    return t


def shader(body):
    return ctx.program(
        vertex_shader="""#version 330
    uniform mat4 vp,model;
    in vec3 v,n;
    in vec2 uv;
    out vec3 pos,normal;
    out vec2 st;
    void main(){
        vec4 p=model*vec4(v,1);
        gl_Position=vp*p;pos=p.xyz;normal=mat3(model)*n;st=uv;
    }""",
        fragment_shader="""#version 330
    uniform sampler2D image,detail;
    uniform vec3 eye,craft;
    in vec3 pos,normal;in vec2 st;out vec4 pixel;
    void main(){
        vec3 N=normalize(normal),L=normalize(vec3(-0.45,-0.57,0.75));
        float lit=max(dot(N,L),0.);
    """ + body + "}",
    )


field = shader("""
    vec3 a=texture(image,st).rgb;
    vec2 q=pos.xy;
    float grain=texture(detail,q/5.).g-0.377;
    float macro=texture(detail,q/19.).g-0.377;
    a*=vec3(.91,1.,.84)*(1.+1.8*grain+1.45*macro+.034*sin(q.x*2.65));
    float shade=length(q-craft.xy+L.xy*craft.z);
    a*=1.-0.44*(1.-smoothstep(.1,.52+craft.z*.03,shade))*exp(-craft.z*.17);
    pixel=vec4(mix(a*(.74+.34*lit),vec3(.71,.79,.86),smoothstep(120.,780.,distance(eye,pos))),1);
""")
body = shader("""
    vec3 base=mix(vec3(.16,.185,.225),vec3(.70,.75,.77),st.x);
    if(st.y>0.)base=vec3(.98,.34,.055);
    vec3 view=normalize(eye-pos);
    float rim=pow(1.-abs(dot(N,view)),3.);
    pixel=vec4(base*(.57+lit*.82)+.22*rim+.35*pow(max(dot(N,normalize(view+L)),0.),30.),1);
""")
tree = shader("""
    vec4 c=texture(image,st);if(c.a<.38) discard;
    pixel=vec4(mix(c.rgb*(.69+.64*lit),vec3(.71,.79,.86),smoothstep(80.,700.,distance(eye,pos))),1);
""")
rotor = shader("""
    float r=length(st);
    if(r>1.)discard;
    float streak=pow(abs(cos(atan(st.y,st.x)+craft.x)),16.);
    pixel=vec4(.065,.09,.12,(.13+.12*streak+.14*smoothstep(.89,1.,r))*abs(N.z));
""")


def mesh(prog, v, n, uv, idx=None):
    buf = ctx.buffer(np.column_stack([v, n, uv]).astype("f4").tobytes())
    return ctx.vertex_array(
        prog,
        [(buf, "3f 3f 2f", "v", "n", "uv")],
        None if idx is None else ctx.buffer(np.asarray(idx, "u4").tobytes()),
    )


ortho = texture(
    Image.open(terrain / "terrain_albedo.png").crop((2271, 2271, 5299, 5299))
)
grass = texture(Image.open("assets/field/grass.jpg"))
field["detail"] = 1
height = (
    np.array(Image.open(terrain / "terrain_surface.png"), float)[900:2101:5, 900:2101:5]
    / 65.535
    - 519.11
)
y, x = np.mgrid[600:-601:-5, -600:601:5]
height *= np.clip((np.hypot(y, x) - 36) / 54, 0, 1)
v = np.stack([x, y, height], -1).reshape(-1, 3)
i = np.arange(x.size).reshape(x.shape)[:-1, :-1].ravel()[:, None]
ground = mesh(
    field,
    v,
    np.tile([0, 0, 1], (len(v), 1)),
    v[:, :2] * [1 / 1200, -1 / 1200] + 0.5,
    i + [0, 241, 1, 1, 241, 242],
)
stl = np.fromfile("assets/aircraft/tarot650.stl", dtype="3f4,(3,3)f4,u2", offset=84)
parts = [stl["f1"].reshape(-1, 3)]
colors = [np.zeros((len(parts[0]), 2))]
discs = []


def cylinder(x, y, z, r, h, colour):
    for k in range(24):
        a = k * pi / 12
        b = a + pi / 12
        p = np.array([x + r * cos(a), y + r * sin(a), z])
        q = np.array([x + r * cos(b), y + r * sin(b), z])
        d = np.array([0, 0, h])
        parts.append(
            np.array([p, q, q + d, p, q + d, p + d, p + d, q + d, [x, y, z + h]])
        )
        colors.append(np.tile(colour, (9, 1)))


for x in [-0.22564, 0.22564]:
    for y in [-0.23391, 0.23391]:
        cylinder(x, y, 0.096, 0.028, 0.025, (0.12, int(x < 0)))
        cylinder(x, y, 0.121, 0.016, 0.023, (0.8, 0))
        discs.extend(
            [
                [x + a * 0.165, y + b * 0.165, 0.142, a, b]
                for a, b in [(-1, -1), (1, -1), (1, 1), (-1, -1), (1, 1), (-1, 1)]
            ]
        )
cylinder(0, 0, 0.136, 0.004, 0.106, (0.7, 0))
cylinder(0, 0, 0.24, 0.028, 0.012, (0.85, 0))
v = np.vstack(parts)
n = np.cross(v[1::3] - v[::3], v[2::3] - v[::3])
n /= np.maximum(1e-12, np.linalg.norm(n, axis=1, keepdims=True))
drone = mesh(body, v, n.repeat(3, 0), np.vstack(colors))
disk = mesh(
    rotor, np.array(discs)[:, :3], np.tile([0, 0, 1], (24, 1)), np.array(discs)[:, 3:]
)

# Extract the same local GLB canopy meshes and transforms used in the simulator.
tiles = Path("assets/tiles")
plants = json.loads((tiles / "tileset.json").read_text())["root"]["children"]
grove = []
for file in sorted(tiles.glob("tree*.glb")):
    b = file.read_bytes()
    end = 20 + struct.unpack_from("<I", b, 12)[0]
    g = json.loads(b[20:end])

    def view(i):
        v = g["bufferViews"][i]
        start = end + 8 + v.get("byteOffset", 0)
        return b[start : start + v["byteLength"]]

    leaf = texture(Image.open(io.BytesIO(view(g["images"][0]["bufferView"]))))
    for j, prim in enumerate(g["meshes"][0]["primitives"]):

        def attr(k, d=3):
            a = g["accessors"][prim["attributes"][k]]
            return np.frombuffer(view(a["bufferView"]), "<f4").reshape(-1, d)

        verts = attr("POSITION")
        normals = attr("NORMAL")
        items = []
        for tile in plants:
            m = np.array(tile["transform"]).reshape(4, 4).T
            X, Y, Z = m[:3, 3]
            if tile["content"]["uri"] != file.name or abs(X) > 235 or abs(Y) > 310:
                continue
            rot = m[:3, :3] @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
            items.append(
                np.column_stack(
                    [
                        verts @ rot.T + m[:3, 3],
                        normals @ rot.T,
                        attr("TEXCOORD_0", 2) if j else np.zeros((len(verts), 2)),
                    ]
                )
            )
        if items:
            p = np.vstack(items)
            grove.append(
                (
                    leaf if j else texture(Image.new("RGB", (2, 2), (78, 61, 45))),
                    mesh(tree, p[:, :3], p[:, 3:6], p[:, 6:]),
                )
            )


def rotation(axis, a):
    s, c = sin(a), cos(a)
    m = np.eye(3)
    i = (axis + 1) % 3
    j = (axis + 2) % 3
    m[i, i] = m[j, j] = c
    m[i, j] = -s
    m[j, i] = s
    return m


def unit(a):
    return a / np.linalg.norm(a)


def render(t):
    row = [np.interp(t, data[:, 0], a) for a in data.T]
    _, x, y, z, roll, pitch, yaw, ve, vn, vd, armed, throttle = row
    drone_pos = np.array([x, y, z])
    R, P, A = np.radians([roll, pitch, yaw])
    model = np.eye(4)
    model[:3, :3] = rotation(2, pi / 2 - A) @ rotation(1, -P) @ rotation(0, R)
    model[:3, 3] = drone_pos
    az = 0.36 * cos(t * 0.047)
    tilt = 0.47 + 0.45 * cos((t - 43) * 0.030) ** 2
    dist = 1.75 + 0.52 * sin(t * 0.033) ** 2
    eye = drone_pos + dist * np.array(
        [sin(az) * cos(tilt), -cos(az) * cos(tilt), sin(tilt)]
    )
    f = unit(drone_pos - eye)
    right = unit(np.cross(f, [0, 0, 1]))
    up = np.cross(right, f)
    view = np.eye(4)
    view[:3, :3] = [right, up, -f]
    view[:3, 3] = -view[:3, :3] @ eye
    perspective = np.array(
        [
            [3.12 * H / W, 0, 0, 0],
            [0, 3.12, 0, 0],
            [0, 0, -1.0002, -0.20],
            [0, 0, -1, 0],
        ]
    )
    target.clear(0.7, 0.78, 0.84)
    for program in [field, tree, body, rotor]:
        program["vp"].write((perspective @ view).T.astype("f4").tobytes())
        program["model"].write(
            (model.T if program in [body, rotor] else np.eye(4)).astype("f4").tobytes()
        )
        if "eye" in program:
            program["eye"].value = tuple(eye)
        if "craft" in program:
            program["craft"].value = (
                tuple(drone_pos) if program != rotor else (t * 13, 0.0, 0.0)
            )
    ortho.use(0)
    grass.use(1)
    ground.render()
    if z > 22 and y + z / math.tan(tilt - 0.32) > 162:
        for tex, vao in grove:
            tex.use(0)
            vao.render()
    drone.render()
    if armed:
        ctx.enable(gl.BLEND)
        disk.render()
        ctx.disable(gl.BLEND)
    img = Image.frombytes(
        "RGB", (W, H), target.read(components=3, alignment=1)
    ).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    annotate(img, t, x, y, z, ve, vn, vd, armed)
    return img


def font(size, face="Sans"):
    return ImageFont.truetype(
        "/usr/share/fonts/truetype/dejavu/DejaVu" + face + ".ttf", size
    )


bold = font(21, "Sans-Bold")
small = font(13, "Sans-Bold")
numbers = font(24, "SansMono")
tiny = font(11)


def annotate(img, t, x, y, z, ve, vn, vd, armed):
    d = ImageDraw.Draw(img, "RGBA")
    panel = (9, 21, 32, 215)
    white = "#f4f8fc"
    muted = "#a9c4d8"
    blue = "#6ad7ff"
    gold = "#ffbd57"
    phase = (
        "01   TAKEOFF"
        if t < 27
        else (
            "02   ORBIT"
            if t < 66
            else (
                "03   BOX CIRCUIT"
                if t < 152
                else "04   LANDING" if armed else "05   LANDED"
            )
        )
    )
    d.rectangle((0, 0, W, 62), fill=panel)
    d.text((27, 17), "KestrelSim", font=bold, fill=white)
    d.text((190, 23), "FLIGHT  /  060     •     TAROT 650", font=small, fill=muted)
    d.text((640, 30), phase, anchor="mm", fill=gold, font=bold)
    d.text(
        (1250, 30),
        f"4×    T + {int(t)//60:02}:{int(t)%60:02}.{int(t*10)%10}",
        font=numbers,
        fill=white,
        anchor="rm",
    )
    d.rectangle((0, 60, int(t / duration * W), 62), fill=gold)
    d.rounded_rectangle((24, 585, 468, 675), 12, fill=panel)
    for i, (label, value) in enumerate(
        [
            ("ALT   /   m", f"{z:04.1f}"),
            ("GS   /   m/s", f"{math.hypot(ve,vn):.1f}"),
            ("V/S   /   m/s", f"{-vd:+.1f}"),
        ]
    ):
        a = 46 + 145 * i
        d.text((a, 600), label, fill=muted, font=small)
        d.text((a, 625), value, font=numbers, fill=white)
    d.rounded_rectangle((1032, 436, 1255, 675), 12, fill=panel)
    d.text((1050, 450), "GROUND TRACK", font=small, fill=muted)
    d.text((1214, 450), "N ↑", font=small, fill=white)

    def xy(e, n):
        return (1155 + e * 1.13, 620 - n * 1.13)

    for i in range(-80, 81, 40):
        d.line([xy(i, -40), xy(i, 120)], fill="#293c4c")
    for i in range(-40, 121, 40):
        d.line([xy(-80, i), xy(80, i)], fill="#293c4c")
    d.line(
        [xy(0, 0), xy(0, 120), xy(-80, 120), xy(-80, 0), xy(0, 0)],
        fill="#758393",
        width=1,
    )
    d.ellipse([xy(0, 30), xy(60, -30)], outline="#758393")
    points = [xy(e, n) for e, n in data[data[:, 0] <= t, 1:3:1][::5]] + [xy(x, y)]
    if len(points) > 1:
        d.line(points, fill=blue, width=3)
    a, b = xy(x, y)
    d.ellipse((a - 5, b - 5, a + 5, b + 5), fill=gold, outline=white)
    d.rectangle((0, 692, W, H), fill=(7, 18, 28, 216))
    d.text(
        (25, 700),
        "JSBSim    /    Telemetry replay      •      Imagery © Esri and its licensors    /    NRCan HRDEM    /    Copernicus GLO-30    /    Poly Haven",
        font=tiny,
        fill=muted,
    )


if __name__ == "__main__":
    if "--preview" in sys.argv:
        for t in [3, 40, 90, 105, 195]:
            render(t).save("/tmp/frame%d.jpg" % t, quality=92)
    else:
        out = sys.argv[1] if len(sys.argv) > 1 else "Box60.mp4"
        cmd = [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{W}x{H}",
            "-r",
            str(FPS),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-threads",
            "3",
            "-crf",
            "17",
            "-preset",
            "veryfast",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            out,
        ]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        for i in range(round(duration * FPS / SPEED)):
            proc.stdin.write(render(i * SPEED / FPS).tobytes())
            if i % 120 == 0:
                print(i, flush=True)
        proc.stdin.close()
        sys.exit(proc.wait())
