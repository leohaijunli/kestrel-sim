"""Render a full Saanich flight from the archived CSV with English captions.

Run with a native Bevy build, Pillow, FFmpeg and ffprobe. The output directory
also receives the capture log and frame checksums. No PX4 or network required.
"""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time

from PIL import Image, ImageDraw, ImageFont

REPORT = Path(__file__).resolve().parent
ROOT = REPORT.parents[1]
FPS = 25
SIZE = (1280, 720)
STEP = 10  # 250 Hz simulation ticks per picture
ATTRIBUTION = ('Powered by Esri - World Imagery (Sources: Esri, Maxar, '
               'Earthstar Geographics, and the GIS User Community)')


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def x500_cameras():
    # Use a world-relative boom across rapid heading changes in the box.
    cameras = [dict(mode=mode, azimuth_deg=a, elevation_deg=e, distance_m=d,
                    fov_deg=f, orbit_period_s=48) for mode, a, e, d, f in [
        ('follow', 34, 16, 1.65, 31), ('crane', 4, 12, 1.53, 32),
        ('follow', 142, 15, 1.72, 32), ('follow', -52, 11, 1.78, 33)]]
    cuts = [(0, 0), (193, 2), (206.924, 0), (221.8, 3), (235, 2), (247, 1),
            (259.24, 0), (276.2, 1), (290, 3), (297.3, 1), (308.5, 2),
            (321.2, 1), (334.3, 0), (342, 1), (354, 2), (368, 0), (378.5, 1), (387, 3)]
    return dict(enabled=True, cameras=cameras, cuts=[dict(time_s=t, slot=i) for t, i in cuts])


def events(x500, flight, rows):
    def first(test):
        return next(float(r['time_s']) for r in rows if test(r))

    if x500:
        _, circle, box, rtl, _ = flight['phase_us']
        a = flight['landing']
        return [(178.420, 'Before arming'), (first(lambda r: r['armed'] == '1'), 'Motors armed'),
                (first(lambda r: r['armed'] == '1' and r['on_ground'] == '0'), 'Vertical takeoff'),
                (circle / 1e6, 'Orbit entry'), (flight['orbit_measurement_ms'][0] / 1000, 'Continuous orbit'),
                (box / 1e6, 'Box pattern'), (rtl / 1e6, 'Return to launch'),
                (first(lambda r: float(r['time_s']) > rtl / 1e6 and float(r['vd_mps']) > .5), 'Final descent'),
                (a['first_logged_contact_s'], 'First contact · bounces'),
                (a['sustained_contact_s'], 'Sustained contact'),
                (a['px4_landed_us'] / 1e6, 'PX4 confirms landing'), (a['first_disarmed_csv_s'], 'Auto-disarm')]
    a = flight['metrics']['landing']
    release = flight['release']
    return [(0, 'On the rail'), (first(lambda r: r['mode'] == 'RAIL'), 'Rail launch'),
            (release['exit_s'], 'Climb'), (release['cruise_s'], 'Level cruise'),
            (release['orbit_s'], 'Right-hand orbit'), (a['orbit_exit_s'], 'Outbound leg'),
            (a['approach_s'], 'Westbound approach'), (a['flare_s'], 'Flare'),
            (a['touchdown_s'], 'Belly touchdown · slide'), (a['stopped_s'], 'Full stop'),
            (a['px4_landed_s'], 'PX4 confirms landing'), (a['disarm_s'], 'Auto-disarm')]


def stamps(name, titles, regular, bold):
    subtitle = 'Saanich, BC   /   QGC · PX4 SITL   /   1×'
    body = ImageFont.truetype(regular, 14)
    small = ImageFont.truetype(regular, 11)
    for title in titles:
        heading = ImageFont.truetype(bold, 20)
        layer = Image.new('RGBA', SIZE)
        d = ImageDraw.Draw(layer)
        color = '#80edd9' if name == 'X500' else '#ffb177'
        while heading.getlength(name) + heading.getlength(title) > 330 and heading.size > 16:
            heading = heading.font_variant(size=heading.size - 1)
        width = math.ceil(max(heading.getlength(name) + heading.getlength(title) + 76,
                              body.getlength(subtitle) + 46))
        if width > 406:
            raise ValueError(f'Caption overlaps the heading tape: {title}')
        d.rounded_rectangle((17, 51, 17 + width, 119), radius=7, fill=(12, 27, 41, 208))
        d.rounded_rectangle((31, 65, 35, 104), radius=2, fill=color)
        d.text((47, 60), name, font=heading, fill=color)
        d.text((61 + heading.getlength(name), 60), title, font=heading, fill='white')
        d.text((47, 91), subtitle, font=body, fill='#d3e3ea')
        d.text((1269, 696), 'Powered by Esri - World Imagery (Sources: Esri, Maxar,',
               font=small, fill='white', anchor='rt')
        d.text((1269, 708), 'Earthstar Geographics, and the GIS User Community)',
               font=small, fill='white', anchor='rt')
        yield title, [((x, y), layer.crop((x, y, right, bottom)))
                      for x, y, right, bottom in [(16, 50, 19 + width, 121), (897, 693, 1280, 720)]]


def render(args):
    x500 = args.model == 'x500'
    name = 'X500' if x500 else 'Kestrel-E'
    r = json.loads((REPORT / 'results.json').read_text(encoding='utf8'))['x500' if x500 else 'kestrel_e_landing']
    traces = REPORT / 'traces' / r['run']
    source = traces / ('x500_gps.csv' if x500 else 'flight.csv')
    config = traces / ('x500.json' if x500 else 'powered.json')
    if digest(source) != r['trajectory_sha256'] or digest(config) != r['config_sha256']:
        raise ValueError('Trajectory or configuration differs from the accepted run')
    with source.open(newline='') as file:
        rows = list(csv.DictReader(file))
    phases = events(x500, r['flight'], rows)
    first = round(phases[0][0] * 250)
    count = (round(float(rows[-1]['time_s']) * 250) - first) // STEP + 1
    markers = []
    for t, label in phases:
        i = math.ceil((t * 250 - first) / STEP - 1e-8)
        markers.append(dict(label=label, event_log_s=t, frame=i, video_s=i / FPS,
                            frame_log_s=(first + i * STEP) / 250))
    settings = dict(KESTREL_ALBEDO=args.albedo, KESTREL_START_SEC=str(first / 250),
                    KESTREL_FRAME_COUNT=str(count), KESTREL_FRAME_STEP=str(1 / FPS),
                    KESTREL_CAPTURE_WARMUP='12', KESTREL_RESOLUTION='1280x720',
                    KESTREL_FRAMES='-', KESTREL_CLEAN='0')
    if x500:
        settings['KESTREL_DIRECTOR_JSON'] = json.dumps(x500_cameras())
    else:
        settings['KESTREL_RAIL'] = '1'
    viewer = args.binary.resolve(strict=True)
    inputs = {p.name: digest(p) for p in [viewer, config, source, ROOT / 'assets/terrain' / args.albedo,
                                        ROOT / 'assets/terrain/terrain_meta.json', ROOT / 'assets/tiles/tileset.json']}
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    final = out / f'{args.model}-full.mp4'
    if final.exists():
        raise FileExistsError(final)
    overlays = dict(stamps(name, (p[1] for p in phases), args.regular, args.bold))
    chapters = out / 'chapters.txt'
    with chapters.open('w', encoding='utf8', newline='\n') as file:
        file.write(';FFMETADATA1\n')
        for start, end in zip(markers, markers[1:] + [{'frame': count}]):
            file.write(f"[CHAPTER]\nTIMEBASE=1/{FPS}\nSTART={start['frame']}\nEND={end['frame']}\ntitle={start['label']}\n")
    env = {k: v for k, v in os.environ.items() if not k.startswith('KESTREL_')}
    env.update(settings, KESTREL_REPLAY_CSV=str(source), KESTREL_SIM_CONFIG=str(config))
    # Limit peak bitrate for a portable MP4 on a small volume. No audio or retiming.
    rate = 3270 if x500 else 3970
    temp = out / 'partial.mp4'
    cmd = ['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo', '-pixel_format', 'rgb24',
           '-video_size', '1280x720', '-framerate', str(FPS), '-i', 'pipe:0', '-f', 'ffmetadata', '-i', chapters,
           '-map', '0:v:0', '-map_chapters', '1', '-an', '-c:v', 'libx264', '-threads', '3', '-crf', '19',
           '-maxrate', f'{rate}k', '-bufsize', f'{rate * 2}k', '-pix_fmt', 'yuv420p', '-g', '50',
           '-force_key_frames', 'chapters', '-movflags', '+faststart',
           '-metadata', f'title={name} · Full flight · Saanich, BC · PX4 SITL',
           '-metadata', f'comment=Native KestrelSim replay | {r["run"]} | {ATTRIBUTION} | NRCan HRDEM | Copernicus GLO-30 | Poly Haven', temp]
    check = hashlib.sha256()
    begin = time.monotonic()
    resumes = []
    i = 0
    log = out / 'bevy.log'
    size = SIZE[0] * SIZE[1] * 4
    print(name, r['run'], count, 'frames', markers, flush=True)
    with log.open('xb') as diag, (out / 'frames.sha256').open('x', encoding='ascii') as hashes, \
            subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        try:
            while i < count:
                env['KESTREL_FIRST_FRAME'] = str(i)
                with subprocess.Popen([viewer], cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=diag) as player:
                    try:
                        while i < count:
                            buf = player.stdout.read(size)
                            if len(buf) != size:
                                break
                            hashed = hashlib.sha256(buf).digest()
                            check.update(hashed)
                            hashes.write(f'{i} {first + i * STEP} {hashed.hex()}\n')
                            rgb = Image.frombytes('RGB', SIZE, buf, 'raw', 'BGRX')
                            stage = next(m for m in reversed(markers) if m['frame'] <= i)
                            for offset, patch in overlays[stage['label']]:
                                rgb.paste(patch, offset, patch)
                            encoder.stdin.write(rgb.tobytes())
                            i += 1
                        if player.stdout.read(1):
                            raise RuntimeError('Unexpected extra frame data')
                    except BaseException:
                        player.kill()
                        raise
                if i == count and player.returncode == 0:
                    break
                if i == 0 or i == count or player.returncode == 0 or len(resumes) >= 2:
                    raise RuntimeError(f'Bevy stopped at frame {i}, status {player.returncode}. See {log}')
                resumes.append(i)
        finally:
            encoder.stdin.close()
    if encoder.returncode:
        raise RuntimeError('FFmpeg failed')
    records = re.findall(r'native frame (\d+)/(\d+) at tick (\d+)', log.read_text(errors='replace'))
    if records != [(str(i + 1), str(count), str(first + i * STEP)) for i in range(count)]:
        raise RuntimeError('Bevy capture log has missing or out-of-order ticks')
    probe = json.loads(subprocess.check_output([
        'ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0', '-show_chapters', '-show_entries',
        'stream=width,height,codec_name,pix_fmt,avg_frame_rate,nb_read_frames,duration', '-of', 'json', temp]))
    stream, = probe['streams']
    decoded = [(c['tags']['title'], float(c['start_time'])) for c in probe['chapters']]
    if (int(stream['nb_read_frames']) != count or stream['avg_frame_rate'] != '25/1' or
            float(stream['duration']) != count / FPS or decoded != [(m['label'], m['video_s']) for m in markers]):
        raise RuntimeError(f'Frame count or chapter mismatch: {probe}')
    temp.rename(final)
    data = dict(file=final.name, run=r['run'], sha256=digest(final), bytes=final.stat().st_size,
                inputs=inputs, environment=settings, resumed_at_indices=resumes, **stream,
                first_tick=first, last_tick=first + (count - 1) * STEP, step_ticks=STEP,
                first_log_s=first / 250, last_log_s=(first + (count - 1) * STEP) / 250,
                markers=markers, input_bgra_digests_sha256=check.hexdigest())
    (out / 'capture.json').write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding='utf8')
    print(final, stream, data['sha256'], data['bytes'], round(time.monotonic() - begin, 1), 'seconds')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', choices=['kestrel-e', 'x500'])
    parser.add_argument('out', type=Path, help='New output directory for this replay')
    parser.add_argument('--binary', type=Path, default=Path('target/debug/kestrel-sim.exe' if os.name == 'nt' else 'target/debug/kestrel-sim'))
    parser.add_argument('--albedo', default='terrain_albedo_accept17.png')
    parser.add_argument('--regular', default='segoeui.ttf' if os.name == 'nt' else 'DejaVuSans.ttf')
    parser.add_argument('--bold', default='segoeuib.ttf' if os.name == 'nt' else 'DejaVuSans-Bold.ttf')
    render(parser.parse_args())
