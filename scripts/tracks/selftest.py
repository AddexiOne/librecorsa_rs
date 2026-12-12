"""
Checks of the converters' helpers on small made-up inputs, so they run without any mod source or model:

    python -P scripts/tracks/selftest.py
"""
import contextlib
import io
import json
import os
import struct
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import build_track as bt  # noqa: E402
import centreline as cl  # noqa: E402
import glbio  # noqa: E402
import glbwrite  # noqa: E402
from surface import Raster  # noqa: E402


class Glb:
    """A GLB put together by hand: arrays go into one buffer, each with its own view"""

    def __init__(self):
        self.j = {'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': []}], 'nodes': [], 'meshes': [],
                  'accessors': [], 'bufferViews': [], 'materials': []}
        self.bin = bytearray()

    def view(self, arr, target=None):
        while len(self.bin) % 4:
            self.bin += b'\0'
        v = {'buffer': 0, 'byteOffset': len(self.bin), 'byteLength': arr.nbytes}
        if target:
            v['target'] = target
        self.j['bufferViews'].append(v)
        self.bin += arr.tobytes()
        return len(self.j['bufferViews']) - 1

    def accessor(self, arr, typ, target=None):
        comp = {np.dtype(np.float32): 5126, np.dtype(np.uint32): 5125, np.dtype(np.uint16): 5123}[arr.dtype]
        a = {'bufferView': self.view(arr, target), 'componentType': comp, 'count': len(arr), 'type': typ}
        if typ == 'VEC3':
            a['min'] = arr.min(0).tolist()
            a['max'] = arr.max(0).tolist()
        self.j['accessors'].append(a)
        return len(self.j['accessors']) - 1

    def mesh(self, name, V, F, material):
        prim = {'attributes': {'POSITION': self.accessor(np.asarray(V, np.float32), 'VEC3', 34962)},
                'indices': self.accessor(np.asarray(F, np.uint32).reshape(-1), 'SCALAR', 34963), 'material': material}
        self.j['meshes'].append({'name': name, 'primitives': [prim]})
        self.j['nodes'].append({'name': name, 'mesh': len(self.j['meshes']) - 1})
        self.j['scenes'][0]['nodes'].append(len(self.j['nodes']) - 1)
        return prim

    def save(self, path):
        self.j['buffers'] = [{'byteLength': len(self.bin)}]
        js = json.dumps(self.j).encode()
        js += b' ' * ((4 - len(js) % 4) % 4)
        bn = bytes(self.bin) + b'\0' * ((4 - len(self.bin) % 4) % 4)
        with open(path, 'wb') as f:
            f.write(struct.pack('<III', 0x46546C67, 2, 28 + len(js) + len(bn)))
            f.write(struct.pack('<II', len(js), 0x4E4F534A) + js)
            f.write(struct.pack('<II', len(bn), 0x004E4942) + bn)


def oval_masks(apart):
    """A narrow oval's masks: straights `apart` m apart (the start one on z = 0), 12 m wide, and a road-only apron
    beside the start"""
    R = Raster(np.array([-200.0, -200.0]), np.array([200.0, 200.0]), 0.5)
    trace = R.zeros()
    rad = apart / 2
    pts = [[x, 0.0] for x in np.linspace(-100, 100, 201)]
    pts += [[100 + rad * np.sin(a), rad - rad * np.cos(a)] for a in np.linspace(0, np.pi, 60)[1:]]
    pts += [[x, apart] for x in np.linspace(100, -100, 201)[1:]]
    pts += [[-100 - rad * np.sin(a), rad + rad * np.cos(a)] for a in np.linspace(0, np.pi, 60)[1:-1]]
    cv2.polylines(trace, [np.round(R.to_px(np.array(pts))).astype(np.int32)], True, 255, 24)
    road = trace.copy()
    apron = np.round(R.to_px(np.array([[-30, -6], [30, -6], [30, -11], [-30, -11]]))).astype(np.int32)
    cv2.fillConvexPoly(road, apron, 255)
    return R, trace, road


def test_route_start_cut():
    """With no waypoints the road is cut across the start. The cut ends 3 m past the paving, also with `bridgeCost`
    (every cell finite), so the back straight 40 m away stays open and the lap is routed on the road"""
    for apart in (40.0, 120.0):
        R, trace, road = oval_masks(apart)
        for bridge in (None, 400):
            path = cl.route(R, trace, road, [0.0, 0.0], [10.0, 0.0], [], bridge_cost=bridge)
            on_road = (R.sample(road, path) > 0).mean()
            assert on_road > 0.99, f'straights {apart} m apart, bridgeCost {bridge}: {on_road:.0%} of the route on the road'


def stadium(r0, half, n=2000):
    """A stadium's centre line driven anticlockwise seen from above (left turns, the outside on the right): straights
    on z = -r0 and z = r0 from x = -half to half. Returns its points, their right vectors and the distance along it"""
    L1, La = 2 * half, np.pi * r0
    s = np.linspace(0, 2 * L1 + 2 * La, n, endpoint=False)
    P, T = np.empty((n, 2)), np.empty((n, 2))
    for i, v in enumerate(s):
        if v < L1:
            P[i], T[i] = (half - v, -r0), (-1, 0)
        elif v < L1 + La:
            a = (v - L1) / r0
            P[i], T[i] = (-half - r0 * np.sin(a), -r0 * np.cos(a)), (-np.cos(a), np.sin(a))
        elif v < 2 * L1 + La:
            P[i], T[i] = (-half + v - L1 - La, r0), (1, 0)
        else:
            a = (v - 2 * L1 - La) / r0
            P[i], T[i] = (half + r0 * np.sin(a), r0 * np.cos(a)), (np.cos(a), -np.sin(a))
    return P, np.stack([-T[:, 1], T[:, 0]], 1), s


def band(P, Rt, a, b, keep=None):
    """Quads round the loop P between two lines, each (offset to the right, height); `keep` the quads to make"""
    n = len(P)
    V = np.empty((2 * n, 3))
    for k, (o, y) in enumerate((a, b)):
        V[k::2] = np.column_stack([P[:, 0] + Rt[:, 0] * o, np.full(n, y), P[:, 1] + Rt[:, 1] * o])
    i = np.nonzero(np.ones(n, bool) if keep is None else keep)[0]
    j = (i + 1) % n
    return V, np.stack([2 * i, 2 * j, 2 * i + 1, 2 * i + 1, 2 * j, 2 * j + 1], 1)


def test_wall_lane_oval():
    """build_track.py on an oval with `wallLaneWidthM`: 24 m paving, the outside wall flush with its edge and a 30 m
    hole in that wall. The lane is laid off the wall all round (across the hole too), and the model is scaled so the
    lane, the lap the circuit gets, matches `realLengthM`"""
    r0, half, real = 120.0, 200.0, 1680.0
    P, Rt, s = stadium(r0, half)
    hole = (s > 2 * half + np.pi * r0 + 150) & (s < 2 * half + np.pi * r0 + 180)
    g = Glb()
    g.j['materials'] = [{'name': name, 'pbrMetallicRoughness': {'baseColorFactor': rgb + [1.0]}}
                        for name, rgb in (('asphalt', [0.25] * 3), ('wall', [0.6] * 3), ('grass', [0.2, 0.5, 0.15]))]
    g.mesh('Road', *band(P, Rt, (-12.0, 0.0), (12.0, 0.0)), 0)
    g.mesh('Wall', *band(P, Rt, (12.0, 0.0), (12.0, 1.2), keep=~hole), 1)
    g.mesh('GrassIn', *band(P, Rt, (-40.0, -0.02), (-12.0, -0.02)), 2)
    g.mesh('GrassOut', *band(P, Rt, (12.0, -0.02), (40.0, -0.02)), 2)
    with tempfile.TemporaryDirectory() as tmp:
        g.save(os.path.join(tmp, 'oval.glb'))
        cfg = {'src': os.path.join(tmp, 'oval.glb'), 'trace': [0], 'start': [0.0, -r0], 'ahead': [-10.0, -r0],
               'realLengthM': real, 'wallLaneWidthM': 10.0, 'kerb': [], 'cornerKerbs': False, 'name': 'Oval',
               'layout': 'Oval', 'country': '', 'city': '',
               'credit': {'title': '', 'author': '', 'url': '', 'short': None, 'license': '', 'licenseUrl': ''}}
        with open(os.path.join(tmp, 'tracks.json'), 'w', encoding='utf-8') as f:
            json.dump({'oval': cfg}, f)
        # the build reads its settings next to itself and writes under the repository: both in the temporary folder
        saved = bt.HERE, bt.ROOT, sys.argv
        bt.HERE, bt.ROOT, sys.argv = tmp, tmp, ['build_track.py', 'oval', '--no-glb', '--no-line-opt']
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                bt.main()
        finally:
            bt.HERE, bt.ROOT, sys.argv = saved
        with open(os.path.join(tmp, 'public', 'tracks', 'oval', 'track_data.json'), encoding='utf-8') as f:
            d = json.load(f)
    m = d['metadata']
    assert abs(m['lengthMeters'] / real - 1) < 0.012, f"lap {m['lengthMeters']} m, official {real} m"
    # in the model's own units, the lane's distance from the stadium's spine stays within the wall raster's steps all
    # round the lap (a wall distance of 0 m across the hole put the lane over 4 m left there)
    xz = (np.array([q['p'] for q in d['samples']]) - np.array(m['modelOffset']))[:, [0, 2]] / m['modelScale']
    dist = np.hypot(np.maximum(np.abs(xz[:, 0]) - half, 0.0), xz[:, 1])
    assert dist.max() - dist.min() < 2.5, f'lane {dist.min() - r0:.1f}..{dist.max() - r0:.1f} m right of the centre line'


def read_accessor(j, b, ai):
    """An accessor's values, sparse ones applied"""
    a = j['accessors'][ai]
    n = glbio.NC[a['type']]
    out = glbio.acc(j, b, ai).copy() if 'bufferView' in a else np.zeros((a['count'], n), glbio.CT[a['componentType']])
    sp = a.get('sparse')
    if sp:
        def part(p, dt, k):
            bv = j['bufferViews'][p['bufferView']]
            o = bv.get('byteOffset', 0) + p.get('byteOffset', 0)
            return np.frombuffer(b, dt, sp['count'] * k, o).reshape(sp['count'], k)
        idx = part(sp['indices'], glbio.CT[sp['indices']['componentType']], 1)[:, 0]
        out[idx] = part(sp['values'], glbio.CT[a['componentType']], n)
    return out


def test_glb_sparse_accessors():
    """glbwrite.write_track_glb keeps a sparse accessor's indices and values with it (a morph target's, with and
    without a base view)"""
    g = Glb()
    V = np.array([[0, 0, 0], [10, 0, 0], [0, 0, 10], [10, 0, 10]], np.float32)
    prim = g.mesh('Ramp', V, [0, 1, 2, 2, 1, 3], 0)
    g.j['materials'] = [{'name': 'grey'}]
    targets = []
    for base in (None, np.full((4, 3), 0.25, np.float32)):
        ai = g.accessor(base, 'VEC3') if base is not None else None
        a = g.j['accessors'][ai] if ai is not None else {'componentType': 5126, 'count': 4, 'type': 'VEC3'}
        a['sparse'] = {'count': 2,
                       'indices': {'bufferView': g.view(np.array([1, 3], np.uint16)), 'componentType': 5123},
                       'values': {'bufferView': g.view(np.array([[0, 1, 0], [0, 2, 0]], np.float32))}}
        if ai is None:
            g.j['accessors'].append(a)
            ai = len(g.j['accessors']) - 1
        targets.append({'POSITION': ai})
    prim['targets'] = targets
    want = [[[0, 0, 0], [0, 1, 0], [0, 0, 0], [0, 2, 0]], [[.25] * 3, [0, 1, 0], [.25] * 3, [0, 2, 0]]]
    with tempfile.TemporaryDirectory() as tmp:
        g.save(os.path.join(tmp, 'in.glb'))
        j, b = glbio.load(os.path.join(tmp, 'in.glb'))
        glbwrite.write_track_glb(j, b, 1.0, np.zeros(3), [], os.path.join(tmp, 'out.glb'), log=lambda *a: None)
        j2, b2 = glbio.load(os.path.join(tmp, 'out.glb'))
    pr = next(m for m in j2['meshes'] if m.get('name') == 'Ramp')['primitives'][0]
    for k, tg in enumerate(pr['targets']):
        sp = j2['accessors'][tg['POSITION']]['sparse']
        for part in ('indices', 'values'):
            assert sp[part]['bufferView'] < len(j2['bufferViews']), f'target {k}: sparse {part} view out of range'
        got = read_accessor(j2, b2, tg['POSITION'])
        assert np.allclose(got, want[k]), f'target {k}: {got.tolist()}'


def test_turn_names_over_the_start_line():
    """apply_turn_names with a sections.ini section that runs over the start line (IN 0.95, OUT 0.06 of a 4 km lap):
    the corner 30 m past the line, in the middle of it, takes its name, and a corner half a lap away does not"""
    import port_ac_track as pat
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, 'sections.ini'), 'w', encoding='utf-8') as f:
            f.write('[SECTION_0]\nIN=0.95\nOUT=0.06\nTEXT=Start Curve\n\n[SECTION_1]\nIN=0.20\nOUT=0.25\nTEXT=Hairpin\n')
        turns = [{'number': k + 1, 'sApprox': sa, 'name': f'Turn {k + 1}', 'complexName': f'Turn {k + 1}'}
                 for k, sa in enumerate((30, 900, 2010, 3900))]
        got = [t['name'] for t in pat.apply_turn_names(turns, tmp, 4000.0, {})]
    assert got == ['Start Curve', 'Hairpin', 'Turn 3', 'Start Curve'], got


def test_carry_previous_lines():
    """A build without the optimiser keeps the previous build's lines when the centreline has as many samples, and
    says it did, so they don't get the street hairpin margin again; otherwise it leaves the new data as it is"""
    import port_ac_track as pat

    def build(n, ro):
        return {'metadata': {}, 'samples': [{'ro': ro, 'v': 100.0} for _ in range(n)]}
    prev = build(4, 1.5)
    prev['metadata']['lapTime'] = 61.2
    for s in prev['samples']:
        s['roGt3'] = 0.5
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'track_data.json')
        with contextlib.redirect_stdout(io.StringIO()):
            missing = pat.carry_previous_lines(path, build(4, 0.0))
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(prev, f)
            other = build(5, 0.0)
            moved = pat.carry_previous_lines(path, other)
            same = build(4, 0.0)
            kept = pat.carry_previous_lines(path, same)
    assert not missing and not moved and kept, (missing, moved, kept)
    assert all(s['ro'] == 0.0 and 'roGt3' not in s for s in other['samples']) and 'lapTime' not in other['metadata']
    assert all(s['ro'] == 1.5 and s['roGt3'] == 0.5 for s in same['samples']) and same['metadata']['lapTime'] == 61.2


def test_road_profile_height():
    """The road keeps its crossfall out to its edge however low the ground beside it lies; past the edge it eases down
    to that ground; a column comes in smoothly as the road widens past it; inside the road the profile is plain
    interpolation between its columns"""
    import build_track as bt
    lat = np.array(bt.LAT)
    plane = list(-0.02 * lat)
    ditch = plane[:]
    ditch[7] = plane[7] - 1.0  # 8 m right: a ditch
    # inside the road's outermost column, plain interpolation
    for x in (-4.0, -1.0, 0.0, 2.0, 4.9):
        assert abs(bt.road_profile_height(ditch, 6.5, x) - float(np.interp(x, lat, ditch))) < 1e-12, x
    # the edge and the metres before it stay on the road's plane
    for x in (5.5, 6.0, 6.5):
        assert abs(bt.road_profile_height(ditch, 6.5, x) - (-0.02 * x)) < 1e-9, x
    # past the edge, down to the ditch at its column
    past = [bt.road_profile_height(ditch, 6.5, x) for x in (6.5, 7.0, 7.5, 8.0)]
    assert all(b < a for a, b in zip(past, past[1:])) and abs(past[-1] - ditch[7]) < 1e-9, past
    # widening past the ditch's column: no step at the edge, and once the column is 0.5 m inside it is road
    hws = np.arange(7.0, 9.0, 0.001)
    edge = np.array([bt.road_profile_height(ditch, h, h) for h in hws])
    assert np.abs(np.diff(edge)).max() < 0.005, np.abs(np.diff(edge)).max()
    h = 8.6
    assert abs(bt.road_profile_height(ditch, h, h) - (ditch[7] + (ditch[7] - ditch[6]) / 3.0 * (h - 8.0))) < 1e-9
    # a narrow road (a 4 m country lane) leans on its centre and 2.5 m columns only
    assert abs(bt.road_profile_height(ditch, 2.0, 2.0) - float(np.interp(2.0, lat, ditch))) < 1e-12


def test_subdivide_twisted_road():
    """A road strip whose crossfall grows 2 % a row: its quads twist, and the cut one keeps every small quad under the
    limit, lies on the bilinear patches (its edges the strip's own) and covers the same area, facing the same way"""
    n, ncol = 6, 7
    V = np.zeros((n, ncol, 3))
    for i in range(n):
        for c in range(ncol):
            lat = -10 + c * 20 / 6
            V[i, c] = (lat, 0.02 * i * lat, i * 5.0)
    P = V.reshape(-1, 3)
    F = []
    for i in range(n - 2):  # the last interval missing, as a skipped stretch leaves it
        for c in range(ncol - 1):
            v00, v01, v10, v11 = i * ncol + c, i * ncol + c + 1, (i + 1) * ncol + c, (i + 1) * ncol + c + 1
            F += [v00, v10, v01, v01, v10, v11]
    F = np.array(F, np.uint32)
    P2, F2 = bt.subdivide_twisted_road(P, F, ncol, 0.005)
    T0, T2 = P[F.reshape(-1, 3)], P2[F2.reshape(-1, 3)]
    assert np.abs(P2[:, 1] - 0.02 * (P2[:, 2] / 5) * P2[:, 0]).max() < 1e-9
    fn0 = np.cross(T0[:, 1] - T0[:, 0], T0[:, 2] - T0[:, 0])
    fn2 = np.cross(T2[:, 1] - T2[:, 0], T2[:, 2] - T2[:, 0])
    assert (fn0[:, 1] > 0).all() == (fn2[:, 1] > 0).all()
    area = lambda fn: 0.5 * np.linalg.norm(fn, axis=1).sum()
    assert abs(area(fn0) - area(fn2)) < 0.05, (area(fn0), area(fn2))
    # nothing drawn over the missing interval
    assert T2[:, :, 2].max() <= (n - 2) * 5.0 + 1e-9
    # each small quad (two triangles) twists less than the limit
    Q = T2.reshape(-1, 2, 3, 3)
    a, b, c, d = Q[:, 0, 0], Q[:, 0, 2], Q[:, 0, 1], Q[:, 1, 2]  # v00, v01, v10, v11
    assert np.abs(a[:, 1] - b[:, 1] - c[:, 1] + d[:, 1]).max() <= 0.005 + 1e-9


def test_upsample_rows():
    """A circle of radius 40 m sampled every ~5 m, heights a parabola along it: the cut rows lie on the circle (the
    chords between the samples sag 8 cm inside it), face across it, keep the samples where they were, and their heights
    follow the parabola closer than straight lines between the samples do"""
    R = 40.0
    n = int(2 * np.pi * R / 5)
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    xz = np.stack([R * np.cos(a), R * np.sin(a)], 1)
    rgt = cl.rights(cl.tangents(xz))
    h = lambda ang: 0.5 * np.sin(ang) ** 2
    yprof = np.tile(h(a)[:, None], (1, 9))
    z2 = np.zeros((n, 2))
    out = bt.upsample_rows(4, xz, rgt, yprof, np.full(n, 12.0), np.zeros(n), np.zeros(n, bool), np.zeros(n, bool),
                           z2, z2, z2 + 10, np.zeros((n, 2), bool), np.zeros((n, 2), bool))
    xz_u, rgt_u, yprof_u = out[0], out[1], out[2]
    r = np.linalg.norm(xz_u, axis=1)
    assert np.abs(r - R).max() < 1e-3, np.abs(r - R).max()
    assert np.abs(np.einsum('ij,ij->i', rgt_u, xz_u / r[:, None])).min() > 0.9999
    assert np.einsum('ij,ij->i', rgt_u[::4], rgt).min() > 0.99
    assert np.allclose(xz_u[::4], xz) and np.allclose(yprof_u[::4], yprof)
    ang = np.arctan2(xz_u[:, 1], xz_u[:, 0])
    lin = np.repeat(yprof[:, 0], 4) + (np.roll(yprof[:, 0], -1) - yprof[:, 0]).repeat(4) * np.tile(np.arange(4) / 4, n)
    assert np.abs(yprof_u[:, 0] - h(ang)).max() < 0.3 * np.abs(lin - h(ang)).max()
    assert len(out[10]) == 4 * n and out[10].dtype == bool


def test_recentre_wide_road():
    """A 12 m stadium whose bottom straight widens asymmetrically to 24 m (bowing +12 m right): default `recentre`
    rejects the wide stretch as a merge apron, while `max_width_ratio=2.2, max_local_ratio=2.2` centres it between
    the wide edges; `refine_ac_width` with `max_w=26.0` tracks the 24 m width instead of clipping at 22 m"""
    import port_ac_track as pat
    from surface import TriSoup

    P, Rt, s = stadium(120.0, 200.0, n=600)
    # Widen the first straight smoothly from 12 m (-6..+6) to 24 m (-6..+18) over s in [100, 300]
    t = np.clip(np.minimum((s - 100.0) / 30.0, (300.0 - s) / 30.0), 0.0, 1.0)
    ramp = t * t * (3.0 - 2.0 * t)
    oL = np.full(len(P), -6.0)
    oR = 6.0 + 12.0 * ramp
    n = len(P)
    V = np.empty((2 * n, 3))
    V[0::2] = np.column_stack([P[:, 0] + Rt[:, 0] * oL, np.zeros(n), P[:, 1] + Rt[:, 1] * oL])
    V[1::2] = np.column_stack([P[:, 0] + Rt[:, 0] * oR, np.zeros(n), P[:, 1] + Rt[:, 1] * oR])
    i = np.arange(n)
    j = (i + 1) % n
    F = np.stack([2 * i, 2 * j, 2 * i + 1, 2 * i + 1, 2 * j, 2 * j + 1], 1).reshape(-1, 3)
    T = V[F]

    R, _, road = cl.build_masks(T, np.zeros(len(T), np.int32), [0], [])
    xz, L = cl.resample_closed(P, 5.0)
    ds = L / len(xz)
    # Default ratios reject the 24 m wide stretch (keeps line near the original spine, z ≈ -120)
    xz_def = cl.recentre(R, road, xz, ds, iters=2, max_shift=3.0, keep_radius=True)
    # Raised ratios accept the 24 m stretch and move the centreline +6 m right (z ≈ -126 on the bottom straight)
    xz_wide = cl.recentre(R, road, xz, ds, iters=3, max_shift=3.0, keep_radius=True,
                          max_width_ratio=2.2, max_local_ratio=2.2)
    mid_def = xz_def[(np.abs(xz_def[:, 0]) < 30.0) & (xz_def[:, 1] < 0)]
    mid_wide = xz_wide[(np.abs(xz_wide[:, 0]) < 30.0) & (xz_wide[:, 1] < 0)]
    # Default ratios reject everything past ~15.4 m so the centreline stalls 3+ m short of the wide stretch's centre
    assert mid_def[:, 1].mean() > -123.0, mid_def[:, 1].mean()
    assert abs(mid_wide[:, 1].mean() - (-126.0)) < 0.6, mid_wide[:, 1].mean()

    # refine_ac_width tracks the 24 m width when max_w=26.0 (instead of clipping at 22.0)
    soup = TriSoup(T, np.ones(len(T), np.int32), np.zeros((len(T), 3), np.uint8))
    rgt_w = cl.rights(cl.tangents(xz_wide))
    w_init = np.where((np.abs(xz_wide[:, 0]) < 80.0) & (xz_wide[:, 1] < 0), 23.0, 12.0)
    w_ref, _ = pat.refine_ac_width(soup, {1}, {2}, xz_wide, rgt_w, np.zeros(len(xz_wide)), np.zeros(len(xz_wide)),
                                   w_init, 8.5, 26.0, med_samples=3, smooth_sigma=0.8)
    wide_sel = (np.abs(xz_wide[:, 0]) < 30.0) & (xz_wide[:, 1] < 0)
    assert abs(w_ref[wide_sel].mean() - 24.0) < 0.6, w_ref[wide_sel].mean()


def test_erp_texture_warnings():
    """decode_surface_pil logs a warning with format code and dimensions before returning None."""
    import extract_erp_track as erp

    # decode_surface_pil logs warning with format code and size before returning None
    hdr = struct.pack('<7I', 0, 0, 99, 256, 128, 0, 0)
    data = b'\x00' * 16
    tbuf = io.BytesIO(hdr + data)
    frags = [
        (b'hdr ', 0, len(hdr), 0, 0, len(hdr)),
        (b'dat ', len(hdr), len(data), 0, 0, len(data)),
    ]
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        im = erp.decode_surface_pil(tbuf, 0, frags)
    assert im is None
    msg = out.getvalue()
    assert 'fmt=99' in msg and '256x128' in msg, msg


def _write_synthetic_erp(path, resources):
    """Write a minimal uncompressed ERPK v3 archive from [(res_id, res_type, [frag_bytes, ...]), ...]."""
    info = bytearray()
    res_data = bytearray()
    info.extend(struct.pack('<II', len(resources), 0))
    for res_id, res_type, frag_blobs in resources:
        id_b = res_id.encode('utf-8') + b'\x00'
        rt_b = res_type.encode('utf-8').ljust(16, b'\x00')[:16]
        entry = bytearray()
        entry.extend(struct.pack('<H', len(id_b)))
        entry.extend(id_b)
        entry.extend(rt_b)
        entry.extend(struct.pack('<IB', 0, len(frag_blobs)))
        for fb in frag_blobs:
            foff = len(res_data)
            res_data.extend(fb)
            entry.extend(struct.pack('<4sQQIBQ', b'temp', foff, len(fb), 0, 0, len(fb)))
        entry.extend(b'\x00' * 16)  # hash
        info.extend(struct.pack('<I', len(entry)))
        info.extend(entry)

    info_off = 48
    res_off = info_off + len(info)
    header = b'ERPK' + struct.pack('<IQQQQQ', 3, 0, info_off, len(info), res_off, 0)
    with open(path, 'wb') as f:
        f.write(header)
        f.write(info)
        f.write(res_data)


def test_erp_profile_and_extraction():
    """Qiddiya defaults apply only to 'qiddiya'; non-Qiddiya tracks use neutral defaults, support --profile
    overrides, handle missing optional pit splines cleanly, preserve the mod-only prefix filter, and log
    skipped unsupported texture counts."""
    import extract_erp_track as erp

    q_prof = erp.load_profile('qiddiya')
    assert 'v12s_asphalt_d' in q_prof['surfaces']['road']
    assert 'v12s_roaddark_d' in q_prof['surfaces']['pit_lane']
    assert q_prof['settings']['name'] == 'Qiddiya Speed Park'

    n_prof = erp.load_profile('monza')
    assert n_prof['surfaces']['road'] == () and n_prof['surfaces']['pit_lane'] == ()
    assert n_prof['settings']['name'] == 'Monza'
    assert n_prof['settings']['country'] == ''
    assert 'nightLighting' not in n_prof['settings'] and 'turns_override' not in n_prof['settings']
    assert erp.classify_texture('v12s_asphalt_d.tif', surfaces=n_prof['surfaces']) == 'Scenery'

    # Build a minimal synthetic ERPK v3 archive for a non-Qiddiya track without pit_1
    spline_blob = (
        b'TrackSpaceSpline\x00name\x00custom_main\x00'
        b'position\x000.0, 0.0, 0.0\x00'
        b'position\x0010.0, 0.0, 0.0\x00'
        b'position\x0010.0, 0.0, 10.0\x00'
        b'position\x000.0, 0.0, 10.0\x00'
    )
    pos = np.array([[0, 0, 0], [5, 0, 0], [0, 0, 5]], dtype=np.float32).tobytes()
    ib_hdr = struct.pack('<II', 0, 2) + struct.pack('<I', 3)
    ib_dat = np.array([0, 1, 2], dtype=np.uint16).tobytes()
    bad_tex_hdr = struct.pack('<7I', 0, 0, 99, 64, 32, 0, 0)
    bad_tex_dat = b'\x00' * 16

    resources = [
        ('eaid://environment_package/tracks/monza/ai/monza_ai_track.trackspacespline', 'TrackSpaceSpline', [spline_blob]),
        ('eaid://environment_package/tracks/monza/materials/mnz_mat_road.material', 'GfxMaterialRes',
         [b'eaid://shader/road.shader\x00eaid://environment_package/tracks/monza/textures/monza_asphalt.tif\x00']),
        ('eaid://environment_package/tracks/monza/materials/base_mat_road.material', 'GfxMaterialRes',
         [b'eaid://shader/road.shader\x00eaid://environment_package/tracks/monza/textures/base_asphalt.tif\x00']),
        ('eaid://environment_package/tracks/monza/textures/monza_asphalt.tif.image', 'GfxSurfaceRes',
         [bad_tex_hdr, bad_tex_dat]),
        ('eaid://environment_package/tracks/monza/objects/road_chunk.emb', 'GfxMatBindRes',
         [b'eaid://environment_package/tracks/monza/materials/mnz_mat_road.material\x00']),
        ('eaid://environment_package/tracks/monza/objects/idf/road_chunk.idf?lod=all&vb=0', 'GfxVertexBuf',
         [b'\x00' * 16, pos]),
        ('eaid://environment_package/tracks/monza/objects/idf/road_chunk.idf?lod=all&ib=0', 'GfxIndexBuf',
         [ib_hdr, ib_dat]),
        ('eaid://environment_package/tracks/monza/objects/base_chunk.emb', 'GfxMatBindRes',
         [b'eaid://environment_package/tracks/monza/materials/base_mat_road.material\x00']),
        ('eaid://environment_package/tracks/monza/objects/idf/base_chunk.idf?lod=all&vb=0', 'GfxVertexBuf',
         [b'\x00' * 16, pos]),
        ('eaid://environment_package/tracks/monza/objects/idf/base_chunk.idf?lod=all&ib=0', 'GfxIndexBuf',
         [ib_hdr, ib_dat]),
    ]

    with tempfile.TemporaryDirectory() as tmp:
        erp_path = os.path.join(tmp, 'monza.erp')
        prof_path = os.path.join(tmp, 'monza_profile.json')
        out_glb = os.path.join(tmp, 'monza.glb')
        out_settings = os.path.join(tmp, 'monza.json')
        _write_synthetic_erp(erp_path, resources)
        with open(prof_path, 'w', encoding='utf-8') as pf:
            json.dump({
                'mat_prefix': 'mnz_mat_',
                'splines': {'main': 'custom_main', 'pit': None},
                'surfaces': {'road': ['monza_asphalt']},
                'settings': {
                    'name': 'Autodromo Nazionale Monza',
                    'country': 'Italy',
                    'city': 'Monza',
                },
            }, pf)

        saved_argv = sys.argv
        sys.argv = [
            'extract_erp_track.py',
            '--erp', erp_path,
            '--track', 'monza',
            '--profile', prof_path,
            '--out-glb', out_glb,
            '--out-settings', out_settings,
            '--no-simplify',
        ]
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                erp.main()
        finally:
            sys.argv = saved_argv

        log_text = out.getvalue()
        assert 'fmt=99' in log_text and '64x32' in log_text, log_text
        assert '1 unsupported skipped' in log_text, log_text

        with open(out_settings, encoding='utf-8') as sf:
            settings = json.load(sf)
        assert settings['name'] == 'Autodromo Nazionale Monza', settings
        assert settings['country'] == 'Italy' and settings['city'] == 'Monza', settings
        assert 'nightLighting' not in settings and 'turns_override' not in settings, settings

        j, _b = glbio.load(out_glb)
        mesh_names = {m['name'] for m in j['meshes']}
        assert 'Road_001_monza_asphalt' in mesh_names, mesh_names
        assert 'Track_Centreline' in mesh_names, mesh_names
        assert 'Track_PitLane' not in mesh_names, mesh_names
        assert not any('base_asphalt' in name for name in mesh_names), mesh_names


def _pack_kn5_str(s):
    b = s.encode('utf-8')
    return struct.pack('<i', len(b)) + b


def _make_minimal_kn5(textures_raw, mat_name='MAT_A', shader='ksPerPixel'):
    """Build a minimal valid KN5 v6 binary with arbitrary raw texture section bytes, 1 material, and 1 transform node."""
    buf = bytearray(b'sc6969')
    buf += struct.pack('<ii', 6, 0)  # version 6 + unknown int
    buf += textures_raw
    # 1 material: name, shader, blend=0, alpha_tested=0, int=0, 0 props, 0 maps
    buf += struct.pack('<i', 1)
    buf += _pack_kn5_str(mat_name) + _pack_kn5_str(shader)
    buf += struct.pack('<BBi', 0, 0, 0)
    buf += struct.pack('<ii', 0, 0)
    # 1 transform node (kind=1): name, 0 children, active=1, 4x4 identity float32 matrix
    buf += struct.pack('<i', 1) + _pack_kn5_str('ROOT') + struct.pack('<iB', 0, 1)
    buf += np.eye(4, dtype=np.float32).tobytes()
    return bytes(buf)


def test_read_kn5_full_empty_texture_record():
    """read_kn5_full skips a 4-byte zero texture record when followed by a valid texture record or material header."""
    import port_ac_track as pat
    from PIL import Image

    png_buf = io.BytesIO()
    Image.new('RGBA', (2, 2), (10, 20, 30, 255)).save(png_buf, 'PNG')
    png_bytes = png_buf.getvalue()

    # Case 1: count=2, first entry is 4 zero bytes, second is a valid texture record
    tex_sec_1 = (
        struct.pack('<i', 2)
        + b'\x00\x00\x00\x00'
        + struct.pack('<i', 1) + _pack_kn5_str('a.png') + struct.pack('<i', len(png_bytes)) + png_bytes
    )
    # Case 2: count=1, single entry is 4 zero bytes followed directly by material section
    tex_sec_2 = struct.pack('<i', 1) + b'\x00\x00\x00\x00'

    with tempfile.TemporaryDirectory() as tmp:
        p1 = os.path.join(tmp, 'empty_then_tex.kn5')
        p2 = os.path.join(tmp, 'empty_then_mat.kn5')
        open(p1, 'wb').write(_make_minimal_kn5(tex_sec_1))
        open(p2, 'wb').write(_make_minimal_kn5(tex_sec_2))

        t1, m1, n1 = pat.read_kn5_full(p1)
        assert list(t1.keys()) == ['a.png'] and t1['a.png'] == png_bytes, list(t1.keys())
        assert len(m1) == 1 and m1[0]['name'] == 'MAT_A' and len(n1) == 1

        t2, m2, n2 = pat.read_kn5_full(p2)
        assert t2 == {}, t2
        assert len(m2) == 1 and m2[0]['name'] == 'MAT_A' and len(n2) == 1


def _make_dds_header(w, h, pfflags, fourcc=b'\x00\x00\x00\x00', bitcount=0, masks=(0, 0, 0, 0)):
    hdr = bytearray(128)
    hdr[0:4] = b'DDS '
    struct.pack_into('<III', hdr, 4, 124, 0x1007, h)
    struct.pack_into('<I', hdr, 16, w)
    struct.pack_into('<II', hdr, 76, 32, pfflags)
    if isinstance(fourcc, int):
        struct.pack_into('<I', hdr, 84, fourcc)
    else:
        hdr[84:88] = fourcc
    struct.pack_into('<IIIII', hdr, 88, bitcount, *masks)
    return bytes(hdr)


def test_decode_dds_and_png_fallbacks():
    """decode_rgba, encode_webp_tex, and mod_texture_webp handle uncompressed RGB DDS, wide float DDS, DX10
    BGRA/BGRX DDS, and PNGs with corrupt ancillary chunks, while keeping mid-grey fallback for corrupt bytes."""
    import port_ac_track as pat
    from PIL import Image

    # 1. Uncompressed A8R8G8B8 DDS (2x2)
    dds_rgb_hdr = _make_dds_header(2, 2, 0x41, bitcount=32, masks=(0x00FF0000, 0x0000FF00, 0x000000FF, 0xFF000000))
    # Pixel in little-endian BGRA byte order for A8R8G8B8: R=200, G=100, B=50, A=128
    px_argb = struct.pack('<I', (128 << 24) | (200 << 16) | (100 << 8) | 50) * 4
    im_rgb = pat.decode_rgba(dds_rgb_hdr + px_argb)
    assert im_rgb.size == (2, 2) and im_rgb.getpixel((0, 0)) == (200, 100, 50, 128), im_rgb.getpixel((0, 0))

    # 2. Wide float DX10 DDS (DXGI format 2: R32G32B32A32_FLOAT)
    dds_dx10_hdr = _make_dds_header(2, 2, 0x4, fourcc=b'DX10') + struct.pack('<IIIII', 2, 3, 0, 1, 0)
    px_f32 = np.tile(np.array([1.0, 0.5, 0.0, 0.5], dtype='<f4'), (2, 2, 1)).tobytes()
    im_wide = pat.decode_rgba(dds_dx10_hdr + px_f32)
    assert im_wide.size == (2, 2) and im_wide.getpixel((0, 0))[0] == 255 and im_wide.getpixel((0, 0))[2] == 0

    # 3. DX10 BGRA (87) and BGRX (88)
    dds_bgra = _make_dds_header(2, 2, 0x4, fourcc=b'DX10') + struct.pack('<IIIII', 87, 3, 0, 1, 0) + bytes([10, 20, 30, 40]) * 4
    im_bgra = pat.decode_rgba(dds_bgra)
    assert im_bgra.getpixel((0, 0)) == (30, 20, 10, 40), im_bgra.getpixel((0, 0))
    dds_bgrx = _make_dds_header(2, 2, 0x4, fourcc=b'DX10') + struct.pack('<IIIII', 88, 3, 0, 1, 0) + bytes([10, 20, 30, 40]) * 4
    im_bgrx = pat.decode_rgba(dds_bgrx)
    assert im_bgrx.getpixel((0, 0)) == (30, 20, 10, 255), im_bgrx.getpixel((0, 0))

    # 4. PNG with corrupt iCCP chunk (bad zlib/CRC) rejected by Pillow, decoded by _decode_png_bare
    base_buf = io.BytesIO()
    Image.new('RGBA', (2, 2), (40, 80, 120, 255)).save(base_buf, 'PNG')
    raw_png = base_buf.getvalue()
    # Inject a corrupt iCCP chunk right after IHDR (8 + 25 = 33 bytes)
    bad_iccp_data = b'bad\x00\x00\x78\x9c\xff\xff\xff\xff'
    bad_iccp = struct.pack('>I4s', len(bad_iccp_data), b'iCCP') + bad_iccp_data + b'\x00\x00\x00\x00'
    corrupt_iccp_png = raw_png[:33] + bad_iccp + raw_png[33:]
    im_bare = pat.decode_rgba(corrupt_iccp_png)
    assert im_bare.size == (2, 2) and im_bare.getpixel((0, 0)) == (40, 80, 120, 255), im_bare.getpixel((0, 0))

    # 5. encode_webp_tex and mod_texture_webp succeed on fallback inputs
    for sample in (dds_rgb_hdr + px_argb, dds_dx10_hdr + px_f32, dds_bgra, corrupt_iccp_png):
        webp, problem = pat.mod_texture_webp(sample, True, 256)
        assert problem is None and len(webp) > 0, (problem, len(webp))

    # 6. Truly corrupt bytes still fail decode_rgba and produce 4x4 mid-grey WebP in mod_texture_webp
    raised = False
    try:
        pat.decode_rgba(b'definitely-not-an-image')
    except Exception:
        raised = True
    assert raised, 'expected decode_rgba to raise on corrupt bytes'
    grey_webp, problem = pat.mod_texture_webp(b'definitely-not-an-image', False, 256)
    assert problem is not None, 'expected problem string for corrupt texture'
    grey_im = Image.open(io.BytesIO(grey_webp)).convert('RGB')
    assert grey_im.size == (4, 4) and grey_im.getpixel((0, 0)) == (128, 128, 128), (grey_im.size, grey_im.getpixel((0, 0)))


def test_alpha_test_shader_regex():
    """_is_at_shader matches Kunos and CSP alpha-test shaders and excludes ksWater and ksPerPixelFlat."""
    import port_ac_track as pat

    for sh in ('ksPerPixelAT', 'ksPerPixelAT_NM', 'stPerPixelAT', 'nePerPixelAT_NM',
               'ksPerPixelMultiMap_AT', 'ksPerPixelMultiMap_AT_NMDetail'):
        assert pat._is_at_shader(sh), f'expected alpha-test match for {sh}'
    for sh in ('ksWater', 'ksPerPixelFlat', 'ksPerPixel', 'ksPerPixelMultiMap', 'smWaterSurface', ''):
        assert not pat._is_at_shader(sh), f'unexpected alpha-test match for {sh}'


def test_ac_mod_entry_ini_and_models():
    """ac_mod_entry reads CP1252 and lowercase-key INIs, resolves case-mismatched models INIs and folder KN5s, and
    keeps transformed-only placements when no untransformed model is listed"""
    import ac_mod_entry as ame

    with tempfile.TemporaryDirectory() as root:
        src = os.path.join(root, 'mytrack')
        os.makedirs(os.path.join(src, 'data'))
        with open(os.path.join(src, 'MyTrack.KN5'), 'wb') as f:
            f.write(b'sc6969')
        with open(os.path.join(src, 'Extra.KN5'), 'wb') as f:
            f.write(b'sc6969')

        # No models INI: <folder>.kn5 resolves case-insensitively via on_disk
        kn5, ini, _, placed = ame.models(src, '')
        assert kn5 == ['MyTrack.KN5'] and ini is None and placed == [], (kn5, ini, placed)

        # Case-mismatched MODELS_GP.INI with CP1252 comment and lowercase keys
        ini_bytes = '; Nürburgring\n[model_0]\nfile=mytrack.kn5\nposition=0,0,0\nrotation=0,0,0\n'.encode('cp1252')
        with open(os.path.join(src, 'MODELS_GP.INI'), 'wb') as f:
            f.write(ini_bytes)
        kn5, ini, _, placed = ame.models(src, 'gp')
        assert kn5 == ['MyTrack.KN5'] and ini == 'MODELS_GP.INI' and placed == [], (kn5, ini, placed)

        # Transformed-only placements: out is empty, placed is non-empty and must be returned
        placed_ini = '[MODEL_0]\nfile=extra.kn5\nposition=10,2,5\nrotation=0,90,0\n'.encode('cp1252')
        with open(os.path.join(src, 'MODELS_PLACED.INI'), 'wb') as f:
            f.write(placed_ini)
        kn5, ini, _, placed = ame.models(src, 'placed')
        assert kn5 == [] and ini == 'MODELS_PLACED.INI', (kn5, ini, placed)
        assert placed == [{'file': 'Extra.KN5', 'position': [10.0, 2.0, 5.0], 'rotation': [0.0, 90.0, 0.0]}], placed

        # CP1252 surfaces.ini with lowercase keys for surface_overrides and surface_keys
        surf_bytes = (
            '; Nürburgring surfaces\n'
            '[SURFACE_0]\nkey=shldr\nfriction=0.96\nis_valid_track=1\nis_pitlane=0\n'
            '[SURFACE_1]\nkey=pitbox\nfriction=0.95\nis_valid_track=1\nis_pitlane=1\n'
        ).encode('cp1252')
        with open(os.path.join(src, 'data', 'surfaces.ini'), 'wb') as f:
            f.write(surf_bytes)
        overrides, _, _ = ame.surface_overrides(os.path.join(src, 'data'), lambda _: None)
        by_key = {rx: kind for rx, kind in overrides}
        assert any('SHLDR' in rx and kind == 'road' for rx, kind in by_key.items()), overrides
        assert any('PITBOX' in rx and kind == 'pit' for rx, kind in by_key.items()), overrides
        keys = ame.surface_keys(os.path.join(src, 'data'))
        assert keys == [['SHLDR', True, False], ['PITBOX', True, True]], keys


def test_ac_mod_entry_zip_aip_lane():
    """lane_shape extracts .ai data from ZIP-wrapped .aip lanes and returns None on malformed ZIPs"""
    import zipfile
    import ac_mod_entry as ame

    n = 24
    raw_ai = bytearray(struct.pack('<4i', 7, n, 0, 0))
    for i in range(n):
        ang = 2 * np.pi * i / n
        raw_ai += struct.pack('<4fi', float(50 * np.cos(ang)), 0.0, float(50 * np.sin(ang)), float(i * 10), i)

    with tempfile.TemporaryDirectory() as src:
        ai_dir = os.path.join(src, 'ai')
        os.makedirs(ai_dir)
        aip = os.path.join(ai_dir, 'fast_lane.aip')
        with zipfile.ZipFile(aip, 'w') as z:
            z.writestr('fast_lane.ai', bytes(raw_ai))
        got = ame.lane_shape(src, '')
        assert got is not None and len(got[0]) == n and got[1] > 250.0, got

        # Valid ZIP with no .ai entry -> None
        with zipfile.ZipFile(aip, 'w') as z:
            z.writestr('readme.txt', b'no lane here')
        assert ame.lane_shape(src, '') is None

        # Malformed ZIP -> None
        with open(aip, 'wb') as f:
            f.write(b'PK\x03\x04corrupted_zip_payload')
        assert ame.lane_shape(src, '') is None


def test_optimise_lines_validation_and_no_shell():
    """optimise_lines validates track_id and edge_m (rejecting strings, booleans, non-finite and negative values)
    and invokes subprocess.Popen with an argument list and shell=False; load_settings rejects bad lineMarginM early"""
    import subprocess
    from unittest import mock
    import build_blender_track as bbt

    with tempfile.TemporaryDirectory() as tmp:
        canary = os.path.join(tmp, 'canary')
        for bad_edge in (f'0.5; touch {canary} #', '1.4', True, False, float('nan'), float('inf'), float('-inf'), -0.1, []):
            try:
                bt.optimise_lines('nonexistent_verify_track', bad_edge, light=True)
                raise AssertionError(f'expected ValueError for edge_m={bad_edge!r}')
            except ValueError:
                pass
        assert not os.path.exists(canary), 'canary file must not be created'

        for bad_id in ('bad;id', '../track', 'Upper', '', 123, None):
            try:
                bt.optimise_lines(bad_id, 1.4, light=True)
                raise AssertionError(f'expected ValueError for track_id={bad_id!r}')
            except ValueError:
                pass

        calls = []

        class FakeProc:
            stdout = iter(['Wrote line\n'])
            returncode = 0

            def wait(self):
                return 0

        def fake_popen(cmd, **kwargs):
            calls.append((cmd, kwargs))
            return FakeProc()

        with mock.patch.object(subprocess, 'Popen', side_effect=fake_popen):
            with contextlib.redirect_stdout(io.StringIO()):
                bt.optimise_lines('sample_track', 1.4, light=True)
                bt.optimise_lines('sample_track', None, light=False)

        assert len(calls) == 4, len(calls)
        for cmd, kwargs in calls:
            assert isinstance(cmd, list), f'expected list cmd, got {type(cmd)}'
            assert kwargs.get('shell') is False, f'expected shell=False, got {kwargs.get("shell")!r}'
        assert '--edge' in calls[0][0] and calls[0][0][calls[0][0].index('--edge') + 1] == '1.4', calls[0][0]
        assert '--edge' not in calls[2][0], calls[2][0]

        # load_settings rejects invalid lineMarginM and accepts valid numeric / null values
        good_path = os.path.join(tmp, 'good.json')
        with open(good_path, 'w', encoding='utf-8') as f:
            json.dump({'name': 'Test', 'lineMarginM': 1.4}, f)
        with contextlib.redirect_stdout(io.StringIO()):
            assert bbt.load_settings('test_track', good_path)['lineMarginM'] == 1.4

        for bad_edge in ('0.5; id', True, -1.0):
            bad_path = os.path.join(tmp, 'bad.json')
            with open(bad_path, 'w', encoding='utf-8') as f:
                json.dump({'name': 'Test', 'lineMarginM': bad_edge}, f)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    bbt.load_settings('test_track', bad_path)
                raise AssertionError(f'expected SystemExit for lineMarginM={bad_edge!r}')
            except SystemExit:
                pass

        # ac_mod_entry.auto_entry rejects invalid lineMarginM in settings overrides
        import ac_mod_entry as ame
        mod_dir = os.path.join(tmp, 'ac_mod')
        os.makedirs(os.path.join(mod_dir, 'ai'))
        os.makedirs(os.path.join(mod_dir, 'ui'))
        with open(os.path.join(mod_dir, 'ai', 'fast_lane.ai'), 'wb') as f:
            f.write(b'\x00' * 16)
        with open(os.path.join(mod_dir, 'track.kn5'), 'wb') as f:
            f.write(b'sc6969')
        with open(os.path.join(mod_dir, 'ui', 'ui_track.json'), 'w', encoding='utf-8') as f:
            json.dump({'name': 'Test Ring'}, f)
        assert ame.auto_entry('test_ring', mod_dir, settings=good_path)['lineMarginM'] == 1.4
        try:
            ame.auto_entry('test_ring', mod_dir, settings=bad_path)
            raise AssertionError('expected EntryError for invalid lineMarginM')
        except ame.EntryError:
            pass


def test_physics_patch_path_containment():
    """port_ac_track.apply_physics_patch only opens relative paths canonically contained inside scripts/tracks/patches/
    and raises ValueError without leaking host paths for absolute paths, .. traversals, symlinks outside, and bad types"""
    import port_ac_track as pat

    with tempfile.TemporaryDirectory() as tmp:
        patches_dir = os.path.join(tmp, 'scripts', 'tracks', 'patches')
        os.makedirs(patches_dir, exist_ok=True)
        valid_patch = os.path.join(patches_dir, 'valid.json')
        with open(valid_patch, 'w', encoding='utf-8') as f:
            json.dump({'nodes': {}}, f)
        outside_file = os.path.join(tmp, 'outside.json')
        with open(outside_file, 'w', encoding='utf-8') as f:
            json.dump({'nodes': {}}, f)
        escape_link = os.path.join(patches_dir, 'escape.json')
        os.symlink(outside_file, escape_link)

        saved_root = pat.ROOT
        pat.ROOT = tmp
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                pat.apply_physics_patch([], 'scripts/tracks/patches/valid.json')

            bad_inputs = [
                '/etc/passwd',
                outside_file,
                valid_patch,
                '../outside.json',
                'scripts/tracks/patches/../../../outside.json',
                'scripts/tracks/patches/escape.json',
                'scripts/tracks/patches',
                '',
                None,
                123,
                ['scripts/tracks/patches/valid.json'],
            ]
            for bad in bad_inputs:
                try:
                    pat.apply_physics_patch([], bad)
                    raise AssertionError(f'expected ValueError for {bad!r}')
                except ValueError as exc:
                    assert tmp not in str(exc), f'error message leaked host path: {exc!r}'
        finally:
            pat.ROOT = saved_root


TESTS = [test_route_start_cut, test_wall_lane_oval, test_glb_sparse_accessors, test_turn_names_over_the_start_line,
         test_carry_previous_lines, test_road_profile_height, test_subdivide_twisted_road, test_upsample_rows,
         test_recentre_wide_road, test_ac_mod_entry_ini_and_models, test_ac_mod_entry_zip_aip_lane,
         test_optimise_lines_validation_and_no_shell, test_physics_patch_path_containment,
         test_read_kn5_full_empty_texture_record, test_decode_dds_and_png_fallbacks, test_alpha_test_shader_regex,
         test_erp_texture_warnings, test_erp_profile_and_extraction]

if __name__ == '__main__':
    failed = 0
    for t in TESTS:
        try:
            t()
            print('PASS', t.__name__)
        except AssertionError as e:
            failed += 1
            print('FAIL', t.__name__, e)
    print(f'{failed} failed' if failed else 'all passed')
    sys.exit(1 if failed else 0)
