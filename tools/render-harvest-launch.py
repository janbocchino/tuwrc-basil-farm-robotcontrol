#!/usr/bin/env python3
"""Cinematic 3-D presentation of the checked mock trajectory.

The fuller basil plant, scan effect and severing are presentation geometry,
not perception input or proof of leaf/cutter collision clearance. Robot joint
states and the pipe remain those in the recording. No ROS/hardware connection.
Requires requirements-demo.txt and ffmpeg. Uses offscreen VTK rendering.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter
from scipy.spatial import cKDTree
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

SPEC = importlib.util.spec_from_file_location('harvest_replay', Path(__file__).with_name('render-harvest-demo.py'))
replay = importlib.util.module_from_spec(SPEC); SPEC.loader.exec_module(replay)
REPO = Path(__file__).resolve().parents[1]
BG = (8, 15, 17)
INK = (235, 244, 241)
MINT = (126, 238, 193)
MUTED = (119, 144, 139)
DURATIONS = np.array([8., 4., 4., 7., 4., 5.])
SCHEDULE = np.r_[0., np.cumsum(DURATIONS)]
STEPS = ['MOVE', 'SCAN', 'SELECT', 'APPROACH', 'GRIP', 'RETREAT']
TITLES = ['Meet the plant.', 'See it in 3D.', 'Find the cutting point.',
          'Move with precision.', 'Grip the stem.', 'From plant to point.']


def smooth(value):
    value = np.clip(value, 0., 1.)
    return value*value*(3-2*value)


def mix(a, b, value):
    return np.asarray(a)*(1-value)+np.asarray(b)*value


def linear_color(srgb):
    value = np.asarray(srgb, dtype=float)
    return tuple(np.where(value <= .04045, value/12.92, ((value+.055)/1.055)**2.4))


def polydata(faces):
    faces = np.asarray(faces, dtype=np.float64)
    points = vtk.vtkPoints(); points.SetData(numpy_to_vtk(faces.reshape(-1, 3), deep=True))
    cells = vtk.vtkCellArray()
    offsets = np.arange(0, len(faces)*3+1, 3, dtype=np.int64)
    indices = np.arange(len(faces)*3, dtype=np.int64)
    cells.SetData(numpy_to_vtkIdTypeArray(offsets, deep=True), numpy_to_vtkIdTypeArray(indices, deep=True))
    data = vtk.vtkPolyData(); data.SetPoints(points); data.SetPolys(cells)
    clean = vtk.vtkCleanPolyData(); clean.SetInputData(data); clean.Update()
    normals = vtk.vtkPolyDataNormals(); normals.SetInputConnection(clean.GetOutputPort())
    normals.SetFeatureAngle(45); normals.ConsistencyOn(); normals.AutoOrientNormalsOn(); normals.Update()
    output = vtk.vtkPolyData(); output.DeepCopy(normals.GetOutput())
    return output


def actor_for(data, color, metallic=0., roughness=.5, opacity=1.):
    mapper = vtk.vtkPolyDataMapper(); mapper.SetInputData(data)
    actor = vtk.vtkActor(); actor.SetMapper(mapper)
    prop = actor.GetProperty(); prop.SetColor(*color)
    prop.SetInterpolationToPBR(); prop.SetMetallic(metallic); prop.SetRoughness(roughness)
    prop.SetOpacity(opacity); prop.SetCoatStrength(.12)
    return actor


def transform_actor(actor, matrix):
    value = vtk.vtkMatrix4x4()
    for i in range(4):
        for j in range(4): value.SetElement(i, j, float(matrix[i, j]))
    actor.SetUserMatrix(value)


def tube(points, radius, color, sides=10):
    positions = vtk.vtkPoints(); positions.SetData(numpy_to_vtk(np.asarray(points), deep=True))
    line = vtk.vtkPolyLine(); line.GetPointIds().SetNumberOfIds(len(points))
    for i in range(len(points)): line.GetPointIds().SetId(i, i)
    lines = vtk.vtkCellArray(); lines.InsertNextCell(line)
    data = vtk.vtkPolyData(); data.SetPoints(positions); data.SetLines(lines)
    source = vtk.vtkTubeFilter(); source.SetInputData(data); source.SetRadius(radius)
    source.SetNumberOfSides(sides); source.CappingOn(); source.Update()
    output = vtk.vtkPolyData(); output.DeepCopy(source.GetOutput())
    return actor_for(output, color, roughness=.68)


def leaf_surface(base, direction, length, width, tilt):
    direction = np.array(direction, dtype=float); direction /= np.linalg.norm(direction)
    side = np.cross(direction, [0, 0, 1.]); side /= np.linalg.norm(side)
    normal = np.cross(side, direction)
    u, v = np.meshgrid(np.linspace(0, 1, 25), np.linspace(-1, 1, 11), indexing='ij')
    edge = width*np.sin(np.pi*u)**.85*(1+.035*np.sin(13*np.pi*u))
    arch = tilt*np.sin(np.pi*u)-.015*u*u-.004*v*v*np.sin(np.pi*u)
    points = base+u[..., None]*length*direction+v[..., None]*edge[..., None]*side+arch[..., None]*normal
    faces = []
    for i in range(len(points)-1):
        for j in range(points.shape[1]-1):
            a, b, c, d = points[i, j], points[i+1, j], points[i+1, j+1], points[i, j+1]
            faces.extend([[a, b, c], [a, c, d]])
    midrib = base+np.linspace(0, 1, 24)[:, None]*length*direction
    x = np.linspace(0, 1, 24); midrib += (tilt*np.sin(np.pi*x)-.015*x*x)[:, None]*normal
    midrib += normal*.00035
    return np.asarray(faces), midrib


class Scene:
    def __init__(self, model, data, size, detail=False):
        self.detail = detail; self.size = size
        self.renderer = vtk.vtkRenderer()
        self.renderer.SetBackground(*(np.array(BG)/255))
        self.renderer.SetBackground2(.035, .075, .068); self.renderer.GradientBackgroundOn()
        self.renderer.UseFXAAOn(); self.renderer.SetUseSSAO(True)
        self.renderer.SetSSAORadius(.045); self.renderer.SetSSAOBias(.001); self.renderer.SetSSAOKernelSize(64)
        self.renderer.AutomaticLightCreationOff()
        self.window = vtk.vtkRenderWindow(); self.window.SetOffScreenRendering(1)
        self.window.SetMultiSamples(0); self.window.SetSize(*size); self.window.AddRenderer(self.renderer)
        self.image = vtk.vtkWindowToImageFilter(); self.image.SetInput(self.window)
        self.image.SetInputBufferTypeToRGB(); self.image.ReadFrontBufferOff()
        self.image.ShouldRerenderOff()
        self.depth = vtk.vtkWindowToImageFilter(); self.depth.SetInput(self.window)
        self.depth.SetInputBufferTypeToZBuffer(); self.depth.ReadFrontBufferOff(); self.depth.ShouldRerenderOff()
        self.robot = []; self.upper = []; self.fixed = []; self.scan = None
        for link, faces, rgba in model.visuals:
            if detail and link in ('farm', 'rail_link', 'carriage_link', 'base', 'shoulder'):
                continue
            color = np.array(rgba[:3]); metal, rough, alpha = .25, .48, 1.
            if color[0] > .9 and color[1] > .7 and color[2] < .3:
                color, metal, rough = (.90, .64, .18), .48, .34
            elif max(color) < .16:
                color, metal, rough = (.055, .075, .085), .28, .4
            if link == 'farm' and .6 < min(color) and max(color) < .85:
                # De-emphasise the tall rear structure while keeping its pose.
                color, metal, rough = (.045, .065, .07), .28, .76
            actor = actor_for(polydata(faces), color, metal, rough, alpha)
            self.renderer.AddActor(actor); self.robot.append((link, actor))
        self.data = data; self.truth = np.array(data['contact']); self.rotation = np.array(data['rotation'])
        self.make_plant(model)
        if not detail:
            floor = replay.box([12., 12., .012]); floor[..., 2] -= .093
            actor = actor_for(polydata(floor), linear_color(np.array(BG)/255), 0., 1.)
            actor.GetProperty().LightingOff()
            self.renderer.AddActor(actor)
            for value in np.arange(-1.2, 1.21, .1):
                for points in [[[-1.2, value, -.085], [1.2, value, -.085]],
                               [[value, -1.2, -.085], [value, 1.2, -.085]]]:
                    line = tube(np.asarray(points), .00025, linear_color((.055, .085, .083)), 4)
                    line.GetProperty().LightingOff()
                    self.renderer.AddActor(line)
        for position, focal, color, intensity in [
                ((-.7, .4, 1.3), self.truth, (1., .94, .80), 2.8),
                ((.8, .2, .8), self.truth, (.65, .82, 1.), 1.8),
                ((-.2, -.7, .85), self.truth, (.44, 1., .75), 2.5),
                ((0., .9, .4), self.truth, (.8, .92, 1.), .6)]:
            light = vtk.vtkLight(); light.SetLightTypeToSceneLight()
            light.SetPosition(*position); light.SetFocalPoint(*focal); light.SetColor(*color)
            light.SetIntensity(intensity); self.renderer.AddLight(light)
        self.camera = self.renderer.GetActiveCamera(); self.camera.SetViewUp(0, 0, 1)
        self.camera.SetViewAngle(34 if detail else 36)
        self.renderer.SetUseDepthPeeling(True); self.renderer.SetMaximumNumberOfPeels(30)

    def add_plant(self, actor, upper=False):
        self.renderer.AddActor(actor)
        (self.upper if upper else self.fixed).append(actor)

    def make_plant(self, model):
        truth, tangent = self.truth, self.rotation[:, 1]
        farm_matrix = model.fk({})['farm']
        holes = [replay.apply(np.zeros((1, 3)), farm_matrix@replay.origin(v.find('origin')))[0]
                 for v in model.root.findall("link[@name='farm']/visual")
                 if v.get('name', '').startswith('plant_hole_')]
        root = min(holes, key=lambda p: np.linalg.norm(p-truth)).copy(); root[2] += .005
        end = truth-tangent*.055
        # A curved lower stem seats the presentation plant in its real hole;
        # the final stem segment and cutting point match the recording exactly.
        u = np.linspace(0, 1, 50)[:, None]
        control1 = root+[0, 0, .045]; control2 = end-tangent*.035
        lower = (1-u)**3*root+3*(1-u)**2*u*control1+3*(1-u)*u*u*control2+u**3*end
        lower = np.vstack((lower, end+np.linspace(0, .055, 25)[:, None]*tangent))
        self.add_plant(tube(lower, .00165, (.22, .43, .14)))
        upper = truth+np.linspace(.00015, .095, 45)[:, None]*tangent
        self.add_plant(tube(upper, .00145, (.29, .57, .17)), True)
        cup = replay.cylinder(.027, .028, 48); cup[..., 2] += root[2]-.012
        cup[..., 0] += root[0]; cup[..., 1] += root[1]
        self.add_plant(actor_for(polydata(cup), (.12, .17, .15), .1, .85))
        lip = vtk.vtkParametricTorus(); lip.SetRingRadius(.027); lip.SetCrossSectionRadius(.002)
        source = vtk.vtkParametricFunctionSource(); source.SetParametricFunction(lip); source.Update()
        actor = actor_for(source.GetOutput(), (.15, .22, .19), .1, .5)
        matrix = np.eye(4); matrix[:3, 3] = root; transform_actor(actor, matrix); self.add_plant(actor)
        # Keep broad decorative leaf surfaces away from the approach's sampled
        # gripper surfaces. This visual screen is not a physics validation.
        vertices = []
        for frame in self.data['frames'][::40]:
            transforms = model.fk(frame['joints'])
            for link, faces, _ in model.visuals:
                if link in ('gripper', 'jaw', 'jaw_opposite', 'wrist'):
                    vertices.append(replay.apply(faces.reshape(-1, 3)[::9], transforms[link]))
        keepout = cKDTree(np.vstack(vertices))
        rng = np.random.default_rng(42); leaf_points = []
        nodes = [(lower[int(len(lower)*f)], False, scale, angle) for f, scale, angle in
                 [(.18, .8, 10), (.43, 1., 70), (.64, 1.1, 5), (.77, .9, 100)]]
        nodes += [(truth-tangent*.005, False, .76, 15),
                  (truth+tangent*.055, True, 1., 5), (truth+tangent*.085, True, .42, 75)]
        self.leaf_count = 0
        for node, upper_piece, scale, angle in nodes:
            for sign in (-1, 1):
                chosen = None
                for turn in (0, 25, -25, 55, -55, 85):
                    azimuth = np.deg2rad(angle+turn+(180 if sign < 0 else 0))
                    direction = np.array([np.cos(azimuth), np.sin(azimuth), -.12])
                    direction /= np.linalg.norm(direction)
                    petiole_length = .019 if not upper_piece else .012
                    base = node+direction*petiole_length
                    faces, midrib = leaf_surface(base, direction, .083*scale, .027*scale, .016*scale)
                    distances = keepout.query(faces.reshape(-1, 3)[::6])[0]
                    if np.min(distances) > .008:
                        chosen = (direction, base, faces, midrib); break
                if chosen is None:
                    continue
                direction, base, faces, midrib = chosen
                color = np.array([.12, .39, .09]) * rng.uniform(.86, 1.18)
                self.add_plant(actor_for(polydata(faces), color, roughness=.56), upper_piece)
                self.add_plant(tube(np.array([node, (node+base)/2+[0, 0, .002], base]),
                                    .0007, (.28, .48, .13)), upper_piece)
                self.add_plant(tube(midrib, .00028, (.32, .56, .19), 6), upper_piece)
                self.leaf_count += 1; leaf_points.append(faces.reshape(-1, 3)[::8])
        # Actual 3-D points on the presentation leaves create a brief scan sweep.
        scan_points = np.vstack(leaf_points)
        points = vtk.vtkPoints(); points.SetData(numpy_to_vtk(scan_points, deep=True))
        cloud = vtk.vtkPolyData(); cloud.SetPoints(points)
        glyph = vtk.vtkVertexGlyphFilter(); glyph.SetInputData(cloud); glyph.Update()
        self.scan = actor_for(glyph.GetOutput(), (.40, .97, .77), roughness=1.)
        self.scan.GetProperty().SetPointSize(2); self.scan.GetProperty().LightingOff()
        self.renderer.AddActor(self.scan); self.scan.SetVisibility(False)
        self.marker = vtk.vtkSphereSource(); self.marker.SetRadius(.0023); self.marker.SetCenter(*truth)
        self.marker.SetThetaResolution(24); self.marker.SetPhiResolution(16); self.marker.Update()
        self.dot = actor_for(self.marker.GetOutput(), (1., .54, .23), roughness=.3)
        self.dot.GetProperty().LightingOff(); self.renderer.AddActor(self.dot)
        self.dot.SetVisibility(False)

    def frame(self, transforms, upper_transform, playback, focal, eye):
        for link, actor in self.robot: transform_actor(actor, transforms[link])
        for actor in self.upper: transform_actor(actor, upper_transform)
        self.dot.SetVisibility(playback >= 12)
        transform_actor(self.dot, upper_transform if playback >= 27 else np.eye(4))
        self.scan.SetVisibility(8. < playback < 12.5)
        if self.scan.GetVisibility():
            self.scan.GetProperty().SetOpacity(float(.12+.12*np.sin(playback*4)**2))
        self.camera.SetPosition(*eye); self.camera.SetFocalPoint(*focal)
        self.camera.SetClippingRange(.005, 8.)
        self.window.Render(); self.image.Modified(); self.image.Update()
        rgb = vtk_to_numpy(self.image.GetOutput().GetPointData().GetScalars())
        image = Image.fromarray(np.flipud(rgb.reshape(self.size[1], self.size[0], 3)).copy())
        if not self.detail:
            # Gentle depth-of-field draws attention to the plant during the
            # push-in, without altering geometry or the robot trajectory.
            self.depth.Modified(); self.depth.Update()
            z = vtk_to_numpy(self.depth.GetOutput().GetPointData().GetScalars())
            z = np.flipud(z.reshape(self.size[1], self.size[0]))
            near, far = self.camera.GetClippingRange()
            eye_depth = near*far/np.maximum(far-z*(far-near), 1e-8)
            focus_distance = np.linalg.norm(np.asarray(eye)-focal)
            amount = np.clip((abs(eye_depth-focus_distance)-focus_distance*.09)/(focus_distance*.50), 0, 1)
            mask = Image.fromarray(np.uint8(amount*255))
            radius = float(1.+3.*smooth((playback-11)/9))
            image = Image.composite(image.filter(ImageFilter.GaussianBlur(radius)), image, mask)
        return image

    def project(self, point):
        self.renderer.SetWorldPoint(*point, 1.); self.renderer.WorldToDisplay()
        x, y, _ = self.renderer.GetDisplayPoint()
        return x, self.size[1]-y

    def close(self):
        self.window.Finalize()


def font(size, bold=False):
    mac = Path('/System/Library/Fonts/Avenir Next.ttc')
    if mac.exists(): return ImageFont.truetype(str(mac), size, index=0 if bold else 7)
    for path in ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
                 '/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf']:
        if Path(path).exists(): return ImageFont.truetype(path, size)
    return ImageFont.load_default(size=size)


class Presentation:
    def __init__(self, data):
        self.data = data; self.model = replay.Model(data['urdf']); self.truth = np.array(data['contact'])
        self.frames = data['frames']; self.times = np.array([f['t'] for f in self.frames])
        self.names = sorted(self.frames[0]['joints'])
        self.values = np.array([[f['joints'][name] for name in self.names] for f in self.frames])
        def when(stage): return next(e['t'] for e in data['events'] if e['stage'] == stage)
        self.boundaries = [0., when('settle'), when('analyse'), when('grasp/approach'),
                           when('grasp/close'), when('grasp/retreat'), self.times[-1]]
        self.verified_at = when('grasp/verify')
        self.verified_matrix = self.model.fk(self.joints(self.verified_at))['tcp']
        self.main = Scene(self.model, data, (1290, 710))
        self.detail = Scene(self.model, data, (520, 610), detail=True)
        self.f_title = font(64, True); self.f_brand = font(24, True)
        self.f_step = font(26, True); self.f_small = font(19)
        self.panel_mask = Image.new('L', (520, 610)); ImageDraw.Draw(self.panel_mask).rounded_rectangle((0, 0, 519, 609), 24, fill=255)
        print(f'Presentation plant: {self.main.leaf_count} broad leaves', flush=True)

    def joints(self, stamp):
        return {name: float(np.interp(stamp, self.times, self.values[:, i])) for i, name in enumerate(self.names)}

    def frame(self, playback):
        step = min(int(np.searchsorted(SCHEDULE[1:], playback, side='right')), 5)
        phase = np.clip((playback-SCHEDULE[step])/DURATIONS[step], 0, 1)
        # Intro breathing room, followed by chronological recorded motion.
        fraction = smooth(max(0., (phase-.2)/.8)) if step == 0 else float(phase)
        stamp = self.boundaries[step]+fraction*(self.boundaries[step+1]-self.boundaries[step])
        transforms = self.model.fk(self.joints(stamp))
        upper_transform = np.eye(4)
        if stamp >= self.verified_at:
            upper_transform = transforms['tcp'] @ np.linalg.inv(self.verified_matrix)
        contact = replay.apply(self.truth[None], upper_transform)[0]
        zoom = smooth((playback-11)/9)
        pullback = smooth((playback-28)/4)
        focal = mix([-.08, -.22, .27], self.truth+[0, 0, -.005], zoom)
        focal = mix(focal, self.truth+[0, 0, -.035], pullback)
        distance = .98*(1-zoom)+.37*zoom+.26*pullback
        angle = np.deg2rad(30+38*smooth(playback/13)-16*smooth((playback-18)/14))
        elevation = np.deg2rad(22+10*zoom)
        eye = focal+distance*np.array([np.cos(angle)*np.cos(elevation),
                                      np.sin(angle)*np.cos(elevation), np.sin(elevation)])
        main = self.main.frame(transforms, upper_transform, playback, focal, eye)
        focus_detail = mix(self.truth, contact, smooth((playback-27)/2))
        eye_detail = focus_detail+np.array([.095, .125, .065])
        detail = self.detail.frame(transforms, upper_transform, playback, focus_detail, eye_detail)
        image = Image.new('RGB', (1920, 1080), BG)
        image.paste(main, (18, 185)); image.paste(detail, (1340, 250), self.panel_mask)
        draw = ImageDraw.Draw(image)
        # Brand and phase title are the only header copy.
        draw.ellipse((64, 53, 74, 63), fill=MINT)
        draw.text((90, 43), 'TUWRC  /  BASIL', font=self.f_brand, fill=MINT)
        entrance = smooth(min(phase*7, 1))
        draw.text((62, 92+int((1-entrance)*8)), TITLES[step], font=self.f_title,
                  fill=tuple(int(a*entrance+b*(1-entrance)) for a, b in zip(INK, BG)))
        draw.text((1344, 203), 'CONTACT', font=self.f_brand, fill=INK)
        draw.rounded_rectangle((1339, 249, 1860, 860), radius=24, outline=(40, 65, 60), width=1)
        # Small camera brackets and a pulsing target keep the detail view live.
        for x, y, sx, sy in [(1361, 271, 1, 1), (1838, 271, -1, 1),
                             (1361, 838, 1, -1), (1838, 838, -1, -1)]:
            draw.line([(x, y+sy*18), (x, y), (x+sx*18, y)], fill=MINT, width=2)
        if playback >= 12:
            target = contact if playback >= 27 else self.truth
            x, y = self.detail.project(target); x += 1340; y += 250
            if 1360 < x < 1840 and 270 < y < 840:
                radius = 15+int(3*np.sin(playback*4))
                draw.ellipse((x-radius, y-radius, x+radius, y+radius), outline=(255, 170, 95), width=2)
                draw.line((x-5, y, x+5, y), fill=INK, width=1)
                draw.line((x, y-5, x, y+5), fill=INK, width=1)
        # Six restrained chapter tabs, with continuous progress inside the active one.
        for i, label in enumerate(STEPS):
            x = 64+i*298
            draw.text((x, 947), f'{i+1:02d}', font=self.f_small, fill=MINT if i == step else MUTED)
            draw.text((x+38, 942), label, font=self.f_step, fill=INK if i == step else MUTED)
            draw.rounded_rectangle((x, 991, x+265, 994), radius=1, fill=(31, 49, 45))
            amount = 1. if i < step else float(phase) if i == step else 0.
            if amount > 0:
                draw.rounded_rectangle((x, 991, x+265*amount, 994), radius=1, fill=MINT)
        # Short fades make a shareable finished clip rather than an abrupt capture.
        fade = min(smooth(playback/.8), smooth((32-playback)/.65))
        if fade < 1:
            image = Image.blend(Image.new('RGB', image.size, BG), image, float(fade))
        return image

    def close(self):
        self.main.close(); self.detail.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, default=REPO/'artifacts/live_harvest/launch_demo/basil-launch.mp4')
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--preview', action='store_true', help='Export key frames and a contact sheet only')
    args = parser.parse_args()
    data = json.loads(args.trace.read_text())
    if data.get('simulated') is not True or not data.get('success'):
        raise ValueError('A successful mock recording is required')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    show = Presentation(data); encoder = None
    try:
        samples = []
        for stamp in [3., 9.5, 14., 20., 25., 30.]:
            frame = show.frame(stamp)
            frame.save(args.output.parent/f'frame-{stamp:04.1f}.png')
            samples.append(frame.resize((640, 360), Image.Resampling.LANCZOS))
        sheet = Image.new('RGB', (1920, 720), BG)
        for i, sample in enumerate(samples): sheet.paste(sample, ((i%3)*640, (i//3)*360))
        sheet.save(args.output.with_suffix('.png'))
        if args.preview: return
        command = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                   '-s', '1920x1080', '-r', str(args.fps), '-i', '-', '-an', '-c:v', 'libx264',
                   '-preset', 'fast', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(args.output)]
        encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
        start = time.monotonic()
        for index in range(int(32*args.fps)):
            encoder.stdin.write(np.asarray(show.frame(index/args.fps)).tobytes())
            if index % args.fps == 0:
                print(f'Rendering {index//args.fps}/32 s ({time.monotonic()-start:.1f}s elapsed)', flush=True)
        encoder.stdin.close()
        if encoder.wait() != 0: raise RuntimeError('ffmpeg export failed')
        print(args.output, flush=True)
    finally:
        if encoder is not None and encoder.poll() is None:
            encoder.terminate(); encoder.wait()
        show.close()


if __name__ == '__main__':
    main()
