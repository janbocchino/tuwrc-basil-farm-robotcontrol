#!/usr/bin/env python3
"""Render a mock-only joint-state recording with the repository's URDF meshes.

No ROS connection, robot commands, camera or cutter is used by this renderer.
The severing effect is a labelled illustration, not a simulated cutter/contact
physics test. Requires numpy, scipy, matplotlib and ffmpeg on PATH.
"""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from scipy.spatial.transform import Rotation

REPO = Path(__file__).resolve().parents[1]
BG, TEXT, MUTED = '#101b26', '#eff5fa', '#a8bbca'
GREEN, YELLOW, RED, BLUE = '#74d991', '#ffd46d', '#ff827a', '#79c5f8'


def origin(element):
    matrix = np.eye(4)
    if element is not None:
        matrix[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
        matrix[:3, :3] = Rotation.from_euler('xyz', np.fromstring(element.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return matrix


def apply(vertices, matrix):
    return vertices @ matrix[:3, :3].T + matrix[:3, 3]


def stl(path, scale):
    """Read binary STL and cluster vertices for a lightweight visual replay."""
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], 'little')
    if len(raw) != 84 + 50 * count:
        raise ValueError(f'Expected a binary STL: {path}')
    dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    faces = np.frombuffer(raw, dtype=dtype, count=count, offset=84)['vertices'].astype(float) * scale
    # Keep the actual surface, with coarser triangles for offline video export.
    step = .0018 if 'rail' not in str(path) else .003
    points = faces.reshape(-1, 3)
    _, inverse = np.unique(np.rint(points / step).astype(int), axis=0, return_inverse=True)
    sums = np.zeros((inverse.max()+1, 3))
    np.add.at(sums, inverse, points)
    centers = sums / np.bincount(inverse)[:, None]
    indices = inverse.reshape(-1, 3)
    indices = indices[(indices[:, 0] != indices[:, 1]) & (indices[:, 1] != indices[:, 2]) & (indices[:, 0] != indices[:, 2])]
    _, keep = np.unique(np.sort(indices, axis=1), axis=0, return_index=True)
    return centers[indices[keep]]


def box(size):
    vertices = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * np.array(size)/2
    quads = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
    return np.array([vertices[[q[0], q[1], q[2]]] for q in quads] + [vertices[[q[0], q[2], q[3]]] for q in quads])


def cylinder(radius, length, n=24):
    angles = np.arange(n+1)*2*np.pi/n
    a = np.column_stack((radius*np.cos(angles), radius*np.sin(angles), np.full(n+1, -length/2)))
    b = a.copy(); b[:, 2] += length
    return np.array([face for i in range(n) for face in
        [np.array([a[i], a[i+1], b[i+1]]), np.array([a[i], b[i+1], b[i]]),
         np.array([[0, 0, -length/2], a[i+1], a[i]]), np.array([[0, 0, length/2], b[i], b[i+1]])]])


class Model:
    def __init__(self, urdf):
        self.root = ET.fromstring(urdf)
        self.joints = []
        for joint in self.root.findall('joint'):
            self.joints.append((joint, origin(joint.find('origin'))))
        materials = {m.get('name'): tuple(float(v) for v in m.find('color').get('rgba').split())
                      for m in self.root.findall('material') if m.find('color') is not None}
        self.visuals = []
        cache = {}
        for link in self.root.findall('link'):
            for visual in link.findall('visual'):
                g = visual.find('geometry'); mesh = g.find('mesh')
                if mesh is not None:
                    uri = mesh.get('filename')
                    prefix = 'package://lerobot_description/'
                    if not uri.startswith(prefix):
                        raise ValueError(f'Unknown mesh package: {uri}')
                    scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                    key = (uri, tuple(scale))
                    if key not in cache:
                        cache[key] = stl(REPO / 'src/shared/lerobot_description' / uri[len(prefix):], scale)
                    faces = cache[key]
                elif g.find('box') is not None:
                    faces = box(np.fromstring(g.find('box').get('size'), sep=' '))
                elif g.find('cylinder') is not None:
                    shape = g.find('cylinder'); faces = cylinder(float(shape.get('radius')), float(shape.get('length')))
                else:
                    continue
                material = visual.find('material'); color = (.64, .69, .73, 1.)
                if material is not None:
                    if material.find('color') is not None:
                        color = tuple(float(v) for v in material.find('color').get('rgba').split())
                    else:
                        color = materials.get(material.get('name'), color)
                self.visuals.append((link.get('name'), apply(faces, origin(visual.find('origin'))), color))

    def fk(self, positions):
        transforms = {'world': np.eye(4)}
        remaining = list(self.joints)
        while remaining:
            later = []
            for joint, matrix in remaining:
                parent = joint.find('parent').get('link'); child = joint.find('child').get('link')
                if parent not in transforms:
                    later.append((joint, matrix)); continue
                motion = np.eye(4); value = positions.get(joint.get('name'), 0.)
                mimic = joint.find('mimic')
                if mimic is not None:
                    value = positions.get(mimic.get('joint'), 0.)*float(mimic.get('multiplier', 1))+float(mimic.get('offset', 0))
                if joint.get('type') in ('revolute', 'continuous', 'prismatic'):
                    axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                    if joint.get('type') == 'prismatic': motion[:3, 3] = axis*value
                    else: motion[:3, :3] = Rotation.from_rotvec(axis*value).as_matrix()
                transforms[child] = transforms[parent] @ matrix @ motion
            if len(later) == len(remaining): raise ValueError('Disconnected URDF')
            remaining = later
        return transforms


def position(pose):
    return np.array([pose['position'][axis] for axis in 'xyz'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, default=REPO/'artifacts/live_harvest/demo/robot-demo.mp4')
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--preview', action='store_true', help='Export contact still only')
    args = parser.parse_args()
    data = json.loads(args.trace.read_text())
    if data.get('simulated') is not True or not data.get('success'):
        raise ValueError('Only a successful explicitly simulated recording is accepted')
    model = Model(data['urdf']); target = data['target']; contact = position(target['cut_pose'])
    rotation = np.array(data['rotation']); truth = np.array(data['contact'])
    frames = data['frames']; times = np.array([f['t'] for f in frames]); names = sorted(frames[0]['joints'])
    values = np.array([[f['joints'].get(n, 0.) for n in names] for f in frames])
    events = data['events']
    def when(stage):
        matches = [e['t'] for e in events if e['stage'] == stage]
        if not matches: raise ValueError(f'Missing recorded stage: {stage}')
        return matches[0]
    approach, close, verify, retreat = map(when, ['grasp/approach', 'grasp/close', 'grasp/verify', 'grasp/retreat'])
    verified_tcp = model.fk({n: np.interp(verify, times, values[:, i]) for i, n in enumerate(names)})['tcp'][:3, 3]
    boundaries = [0, when('settle'), when('analyse'), approach, close, retreat, times[-1]]
    # Compress stationary planning time, preserving chronological recorded motion.
    durations = [5., 4., 3., 5., 3., 4.]
    schedule = np.cumsum([0]+durations)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
    wide = fig.add_axes([.00, .23, .61, .61], projection='3d', facecolor=BG)
    detail = fig.add_axes([.62, .32, .36, .44], projection='3d', facecolor=BG)
    for ax in (wide, detail):
        ax.set_axis_off(); ax.set_proj_type('ortho'); ax.view_init(elev=22, azim=-62)
    wide.set(xlim=(-.58, .66), ylim=(-.70, .12), zlim=(-.06, .60))
    # From the arm (+Y) facing the pipe (-Y): world -X appears RIGHT.
    # Looking squarely across X removes perspective-induced apparent slope.
    wide.set_box_aspect((1.24, .82, .66)); wide.view_init(elev=10, azim=90)
    detail.set(xlim=(contact[0]-.065, contact[0]+.065), ylim=(contact[1]-.065, contact[1]+.065), zlim=(contact[2]-.060, contact[2]+.090))
    detail.set_box_aspect((.13, .13, .15)); detail.view_init(elev=24, azim=48)
    groups = []
    for ax in (wide, detail):
        current = []
        for link, faces, color in model.visuals:
            # The close-up focuses on the fingers; hide far frame members.
            if ax == detail and link in ('farm', 'rail_link', 'carriage_link', 'base', 'shoulder'):
                continue
            collection = Poly3DCollection([], facecolors=[color], linewidths=0, shade=False, zsort='average')
            ax.add_collection3d(collection); current.append((link, faces, collection, np.array(color)))
        groups.append(current)
    # Analytic thin-leaf fixture, exactly as used for synthetic RGB-D generation.
    plant_artists = []
    for ax in (wide, detail):
        line, = ax.plot([], [], [], color=GREEN, linewidth=3)
        leaves = Poly3DCollection([], facecolors=GREEN, alpha=.9, linewidths=0)
        ax.add_collection3d(leaves)
        # Keep normal 3-D depth sorting. Disabling it made arm parts appear
        # in front of the pipe even when their recorded pose was behind it.
        ax.scatter(*contact, s=60 if ax == detail else 35, c=RED, marker='x', depthshade=False, zorder=20)
        plant_artists.append((line, leaves))
    for key, label in [('first_node_pose', 'N1'), ('node_pose', 'N2')]:
        point = position(target[key])
        detail.scatter(*point, s=24, c=GREEN, depthshade=False, zorder=20)
        detail.text(*(point + [-.015, 0, 0]), label, color=TEXT, fontsize=11, zorder=21)
    cut_line = np.array([contact-rotation[:, 0]*.010, contact+rotation[:, 0]*.010])
    detail.plot(*cut_line.T, color=RED, linewidth=2, zorder=20)
    fig.text(.045, .93, 'From plant station to cutting point', color=TEXT, fontsize=24, weight='bold')
    fig.text(.045, .885, 'RECORDED MOCK MOTION  /  current robot geometry  /  synthetic plant', color=BLUE, fontsize=11)
    fig.text(.045, .825, 'ARM-SIDE VIEW   |   left overhang 150 mm   |   right overhang ~49 mm', color=MUTED, fontsize=10)
    farm_transform = model.fk({})['farm']
    for name, label in [('black_cap', 'LEFT / low'), ('white_cap', 'RIGHT / high')]:
        visual = model.root.find(f"link[@name='farm']/visual[@name='{name}']")
        if visual is not None:
            center = (farm_transform @ origin(visual.find('origin')))[:3, 3]
            wide.text(*(center+[0, 0, .090]), label, color=TEXT, fontsize=9, ha='center')
    fig.text(.65, .80, 'Contact view', color=TEXT, fontsize=16)
    fig.text(.65, .765, '5 mm above N2  |  15 mm behind tips', color=MUTED, fontsize=11)
    stage_label = fig.text(.045, .17, '', color=TEXT, fontsize=18, weight='bold')
    note = fig.text(.045, .12, '', color=MUTED, fontsize=12)
    fig.text(.65, .27, 'N1: first node from the top\nN2: second node from the top', color=MUTED, fontsize=11, linespacing=1.6)
    fig.text(.045, .038, 'SIMULATION ONLY. Severing is illustrated; physical cutting and real-plant performance are unvalidated.', color=YELLOW, fontsize=11)
    progress = Rectangle((.045, .077), .91, .007, transform=fig.transFigure, color='#2b4051', linewidth=0)
    fill = Rectangle((.045, .077), 0, .007, transform=fig.transFigure, color=BLUE, linewidth=0)
    fig.add_artist(progress); fig.add_artist(fill)
    labels = ['1  Move to observation', '2  Capture fresh RGB-D', '3  Select N2 + 5 mm',
              '4  Approach with open jaws', '5  Close jaws / illustrative cut', '6  Verify and retreat']
    notes = ['Station pose in world coordinates', 'Timestamped depth + colour, then point-cloud reconstruction',
             'Observed stem support and two ordered nodes required', 'Contact zone stays 15 mm behind the finger tips',
             'Jaw closure is recorded; plant severing is a visual effect', 'Independent analytic mock verification passed']
    def draw(playback):
        step = min(np.searchsorted(schedule[1:], playback, side='right'), 5)
        fraction = min(max((playback-schedule[step])/durations[step], 0), 1)
        t = boundaries[step]+fraction*(boundaries[step+1]-boundaries[step])
        joints = {n: np.interp(t, times, values[:, i]) for i, n in enumerate(names)}
        transforms = model.fk(joints)
        for group in groups:
            for link, faces, artist, color in group:
                world_faces = apply(faces, transforms[link])
                normals = np.cross(world_faces[:, 1]-world_faces[:, 0], world_faces[:, 2]-world_faces[:, 0])
                normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
                light = .40 + .60*np.abs(normals @ np.array([.35, -.45, .8216]))
                shaded = np.tile(color, (len(faces), 1)); shaded[:, :3] *= np.clip(light[:, None], 0, 1)
                artist.set_verts(world_faces); artist.set_facecolors(shaded)
        # A labelled desired severing effect follows closure, then the upper
        # piece follows the recorded gripper translation during retreat.
        severed = t >= verify
        offset = np.zeros(3)
        if severed and t >= retreat:
            offset = transforms['tcp'][:3, 3] - verified_tcp
        levels = np.linspace(-.070, .095, 140)
        stem = np.column_stack((np.zeros(len(levels)), levels, np.zeros(len(levels)))) @ rotation.T + truth
        stem[levels > 0] += offset
        if severed:
            stem[np.argmin(abs(levels))] = np.nan
        leaf_faces = []
        for level in (-.005, .055):
            for sign in (-1, 1):
                # Actual fixture has narrow strips, not broad measured leaves.
                local = np.array([[-.0003, level, sign*.002], [.0003, level, sign*.002],
                                  [.0003, level, sign*.045], [-.0003, level, sign*.045]])
                leaf_faces.append(local @ rotation.T + truth + (offset if level > 0 else 0))
        for line, leaves in plant_artists:
            line.set_data_3d(stem.T); leaves.set_verts(leaf_faces)
        stage_label.set_text(labels[step]); note.set_text(notes[step]); fill.set_width(.91*playback/schedule[-1])
        fig.canvas.draw()
        return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    # Save a representative actual approach/contact frame for quick inspection.
    draw(schedule[4]+durations[4]*.65)
    fig.savefig(args.output.with_suffix('.png'), facecolor=BG, dpi=100)
    if args.preview:
        plt.close(fig); return
    command = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-vcodec', 'rawvideo',
               '-pix_fmt', 'rgb24', '-s', '1280x720', '-r', str(args.fps), '-i', '-', '-an',
               '-c:v', 'libx264', '-preset', 'fast', '-crf', '22', '-pix_fmt', 'yuv420p',
               '-movflags', '+faststart', str(args.output)]
    encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
    try:
        for i in range(int(schedule[-1]*args.fps)):
            encoder.stdin.write(draw(i/args.fps).tobytes())
            if i % args.fps == 0: print(f'Rendering {i//args.fps}/{int(schedule[-1])} s', flush=True)
        encoder.stdin.close()
        if encoder.wait() != 0: raise RuntimeError('ffmpeg failed')
    finally:
        if encoder.poll() is None:
            encoder.terminate(); encoder.wait()
        plt.close(fig)
    print(args.output)


if __name__ == '__main__':
    main()
