"""Fit dated PARBAR scenes without editing the supported scene or moving planting markers."""
import argparse
import base64
import json
import re
import uuid
from pathlib import Path

import numpy as np

from fit_tau_parbar_supports import SUPPORTED_SCENE, extend_pole, matrix_entry, read_scene, supported_bar_reference

DATA = Path(__file__).resolve().parent / 'tau_diurnal'
FLIGHTS = {'2021-07-26': ('2021-07-21', .47776), '2021-09-21': ('2021-09-20', .48489)}
LENGTH = 1.22
PANEL_SIZE = (.45, .28)  # Provisional outer envelope, not the white frame midline spacing.
# Local terrain interpolated at the four fixed station anchors on the centered Position-Y mesh.
GROUND = {'BTX': {'top': -.00445958, 'middle': .00252030}, 'Pawaga': {'top': .00248746, 'middle': -.00302770}}


def bar_frame(measured):
    az, tilt = np.radians([measured['angle_to_rows_deg'], measured['tilt_positive_east_up_deg']])
    along = np.array([np.cos(az)*np.cos(tilt), np.sin(tilt), np.sin(az)*np.cos(tilt)])
    across = np.array([-np.sin(az), 0., np.cos(az)])
    return np.column_stack((along, across, np.cross(along, across)))


def panel_pose(panel, top, row_deg):
    # Grid north to row-relative coordinates. Scene +X follows rows and +Z points east.
    a, t, f, r = np.radians([panel['long_axis_grid_deg'] - row_deg, panel['tilt_deg'],
                             panel['facing_azimuth_grid_deg'] - row_deg, row_deg])
    normal = np.array([np.sin(t)*np.cos(f), np.cos(t), np.sin(t)*np.sin(f)])
    along = np.array([np.cos(a), -np.tan(t)*np.cos(a-f), np.sin(a)])
    along /= np.linalg.norm(along)
    north, east = panel['centre_north_of_bar_m'], panel['centre_east_of_bar_m']
    face = top + [north*np.cos(r)+east*np.sin(r), panel['height_above_bar_m'], east*np.cos(r)-north*np.sin(r)]
    return face, np.column_stack((along, normal, np.cross(along, normal)))


def fit_devices(project, date):
    flight, row_deg = FLIGHTS[date]
    targets = json.loads((DATA/'drone_devices.json').read_text())[flight]
    reference = supported_bar_reference(json.loads((DATA/'measured_bars.json').read_text()))
    assets = project/'Assets'
    text, entities = read_scene(assets/SUPPORTED_SCENE)
    output = (assets/SUPPORTED_SCENE).with_name(f'PARBAR_drone_{date}.evescene')
    result = dict(date=date, flight=flight, scene=output.relative_to(assets).as_posix(), bars={}, panels={})
    for cultivar, rig in targets.items():
        parts = {e['name']: (h, e) for h, e in entities.items()
                 if entities[e['root']]['name'] == f'PARBAR_{cultivar}' and e['mesh']}

        def mesh(name):
            h, e = parts[name]
            path = assets/f"ManualAssets/Context/Mesh_{e['mesh']}.evemesh"
            data = re.search(r'^vertices_: !!binary "([^"]+)"', path.read_text(), re.M)[1]
            vertices = np.frombuffer(base64.b64decode(data), '<f4').reshape(-1, 20)[:, :3].astype(float)
            return h, e['world'].copy(), vertices

        def place(h, world):
            nonlocal text
            local = np.linalg.solve(entities[entities[h]['parent']]['world'], world)
            blobs = [base64.b64encode(m.T.astype('<f4').tobytes()).decode() for m in (local, world)]
            text, count = matrix_entry(h).subn(lambda m: m[1]+blobs[0]+m[3]+blobs[1]+m[5], text)
            if count != 1:
                raise ValueError(f'Invalid scene transform for {h}')

        for level in ('top', 'middle', 'bottom'):
            key = f'{cultivar}:{level}'
            h, world, vertices = mesh(f'PARBAR_{cultivar}_{level.title()}SensorBarMesh')
            center = np.array(reference[key]['center'])
            pivot = np.linalg.solve(world, [*center, 1.])[:3]
            scales = np.linalg.norm(world[:3, :3], axis=0)
            frame = world[:3, :3] / scales
            if level != 'bottom':
                frame = bar_frame(rig[level])
                center[1] = GROUND[cultivar][level] + rig[level]['local_height_m']
            scales[0] = LENGTH / np.ptp(vertices[:, 0])
            world[:3, :3] = frame * scales
            world[:3, 3] = center - world[:3, :3] @ pivot
            place(h, world)
            result['bars'][key] = dict(center=center.tolist(), axis=frame[:, 0].tolist(), length=LENGTH)

        top = np.array(result['bars'][cultivar+':top']['center'])
        face, frame = panel_pose(rig['panel'], top, row_deg)
        h, world, v = mesh('model.003')
        dimensions = np.ptp(v, axis=0)
        thickness = np.linalg.norm(world[:3, 1])*dimensions[1]
        world[:3, :3] = frame * ([PANEL_SIZE[0], thickness, PANEL_SIZE[1]] / dimensions)
        pivot = (v.min(0)+v.max(0))/2
        pivot[1] = v[:, 1].max()
        world[:3, 3] = face - world[:3, :3] @ pivot
        place(h, world)
        result['panels'][cultivar] = dict(face=face.tolist(), normal=frame[:, 1].tolist(), size=PANEL_SIZE)

        # Reuse the existing cap as the short bracket between pole and panel underside.
        h, world, v = mesh('modular_metal_gutter_section.004')
        points = v @ world[:3, :3].T + world[:3, 3]
        pole = (points.min(0)+points.max(0))/2
        attach = face - frame[:, 0]*(PANEL_SIZE[0]/2-.025) - frame[:, 1]*(thickness-.005)
        pole[1] = attach[1]
        place(h, extend_pole(points[:, 1].min(), points[:, 1].max(), pole[1]-points[:, 1].max()) @ world)
        h, world, v = mesh('modular_metal_gutter_coupler.001')
        along = attach-pole
        width = np.linalg.norm(along)
        along /= width
        up = np.array([0., 1., 0.])
        world[:3, :3] = np.column_stack((along, up, np.cross(along, up))) * (
            [width+.04, .023, .045] / np.ptp(v, axis=0))
        world[:3, 3] = (attach+pole)/2 - world[:3, :3] @ ((v.min(0)+v.max(0))/2)
        place(h, world)

        h, world, v = mesh('modular_metal_gutter_section.007')
        y = v @ world[1, :3] + world[1, 3]
        rise = result['bars'][cultivar+':middle']['center'][1] - .8
        place(h, extend_pole(y.min(), y.max(), rise) @ world)

    output.write_text(text, encoding='utf-8')
    meta = Path(str(output)+'.evefilemeta')
    if not meta.exists():
        meta.write_text(f'asset_extension_: .evescene\nasset_file_name_: {output.stem}\n'
                        f'asset_type_name_: Scene\nasset_handle_: {uuid.uuid4().int & ((1<<63)-1)}\n')
    return result


def verify_devices(records, devices, ground):
    corners = np.array(ground['world_corners'])
    np.testing.assert_allclose(corners.mean(0), [0, 0, 4], atol=1.e-5)
    report = {}
    for key, bar in devices['bars'].items():
        group = sorted((p for p in records if p.cultivar+':'+p.sensor_bar_level == key), key=lambda p: p.column)
        xyz = np.array([[p.position.x, p.position.y, p.position.z] for p in group])
        center = xyz.mean(0)
        span = np.linalg.norm(xyz[-1]-xyz[0])
        axis = (xyz[-1]-xyz[0])/span
        np.testing.assert_allclose(center, bar['center'], atol=.001)
        np.testing.assert_allclose(axis, bar['axis'], atol=.001)
        np.testing.assert_allclose(span, LENGTH*(1-1/len(group)), atol=.005)
        if min(p.normal.y for p in group) < .99 or np.max(np.linalg.norm(np.cross(xyz-center, axis), axis=1)) > .001:
            raise ValueError(f'Invalid PARBAR sensing face or centerline for {key}')
        report[key] = dict(center=center.tolist(), count=len(group), span_m=float(span),
                           axis_deg=float(np.degrees(np.arctan2(axis[2], axis[0]))),
                           tilt_deg=float(np.degrees(np.arcsin(axis[1]))))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('project', type=Path, help='DigitalAgricultureProject folder')
    parser.add_argument('date', choices=FLIGHTS)
    args = parser.parse_args()
    print(json.dumps(fit_devices(args.project, args.date), indent=2))
