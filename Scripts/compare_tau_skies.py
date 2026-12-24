"""Render both OptiX skies on one July field and retain the corresponding PARbar RGB."""

import argparse
import csv
import json
from pathlib import Path
import shutil

import numpy as np

import run_tau_paired_pilots as pilot
from run_tau_hdr_pair import validate_archived_plants


def plot_comparison(out):
    import matplotlib.pyplot as plt

    data = pilot.read(out / 'comparison.json')
    fig, axes = plt.subplots(3, 2, figsize=(13, 12))
    fig.subplots_adjust(left=.05, right=.995, top=.956, bottom=.008, wspace=.012, hspace=.02)
    for row, elevation in enumerate(data['elevations']):
        for col, model in enumerate(('nishita', 'hosek')):
            ax = axes[row, col]
            ax.imshow(plt.imread(out / f'{model}_{elevation}.png'))
            ax.set_axis_off()
            if row == 0:
                ax.set_title(('Nishita', 'Hošek–Wilkie  ·  makesky')[col], fontsize=16, pad=10)
            if col == 0:
                ax.text(-.018, .5, f'{elevation}°', ha='right', va='center', transform=ax.transAxes, fontsize=15)
    fig.savefig(out / 'comparison.png', dpi=135)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project-dir', type=Path, default=pilot.ROOT / 'out/tau_current/btf_paired_30_20261123/projects/2021-07-26')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--samples', type=int, default=128)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--across', action='store_true', help='Look across the rows toward the sun')
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    seed, date = 7101, '2021-07-26'
    reference = pilot.baseline(date, seed)
    meta = pilot.read(reference / 'run.json')
    project = out / 'project' / Path(meta['project']).name
    shutil.copytree(args.project_dir, project.parent)
    runtime = pilot.ROOT / 'out/install/vs2026-x64/python'
    evo = pilot.load_engine(runtime)

    def vec(x, y, z):
        v = evo.Vec3()
        v.x, v.y, v.z = x, y, z
        return v

    sensor = None
    eye, target = (.02, 1.2, -5.85), (.02, 2.25, 0.)
    yaw, fov, elevations = 180, 60, (10, 22, 34)
    if args.across:
        eye, target, yaw = (4.4, .93, 3.77), (0., 1.77, 3.77), 90
    leaf = 'modified.cbtf'
    try:
        plants = pilot.grow(evo, project, runtime, meta, seed)
        assert len(plants) == 204
        validate_archived_plants(plants, pilot.read(reference / 'plants.json'))
        pilot.save(out / 'plants.json', plants)
        assert evo.SetSorghumLeafBtf(leaf, seed=seed) == 204
        state = dict(evo.GetSorghumLeafBtfState())
        assert len(state) == 204 and set(state.values()) == {leaf}
        assert evo.SetMainCameraLookAt(vec(*eye), vec(*target), vec(0, 1, 0), fov)
        sensor = evo.CreateParbarTopFaceSensorGroup(50)
        layout = None
        with (out / 'probes.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['elevation_deg', 'model', 'cultivar', 'level', 'column', 'x', 'y', 'z',
                             'energy_r', 'energy_g', 'energy_b'])
            for angle in elevations:
                for model, configure in [('nishita', evo.ConfigureRayTracerSkydome),
                                         ('hosek', evo.ConfigureRayTracerHosekSky)]:
                    assert configure(vec(angle, yaw, 0))
                    print(f'{model} {angle} degrees', flush=True)
                    name = out / f'{model}_{angle}.png'
                    assert evo.CaptureCurrentSceneCuda(args.width, args.width * 5 // 8, str(name),
                                                       args.samples, 4, 2.2, .65)
                    evo.EstimatePARSensors(sensor, 128, 4, .001, 18, 1)
                    rows = list(evo.GetParbarTopFaceSensorResults(sensor, 50))
                    positions = [(r.cultivar, r.sensor_bar_level, r.column, r.position.x, r.position.y, r.position.z)
                                 for r in rows]
                    if layout is None:
                        layout = positions
                    assert positions == layout and len(rows) == 300
                    rgb = np.array([(r.energy.x, r.energy.y, r.energy.z) for r in rows])
                    assert np.isfinite(rgb).all() and rgb.min() >= 0 and rgb.max() > 0
                    writer.writerows((angle, model, *p, *energy) for p, energy in zip(positions, rgb))
                    stream.flush()
        validate_archived_plants(json.loads(json.dumps(list(evo.GetSorghumLsFieldState()))), plants)
        pilot.save(out / 'comparison.json', dict(date=date, seed=seed, binding=evo.__file__, plants=len(plants),
                   leaf=leaf, leaf_sha256=pilot.digest(project.parent / 'Assets' / leaf), eye=eye, target=target,
                   fov=fov, yaw=yaw, elevations=elevations, gamma=2.2, denoiser=.65, camera_samples=args.samples,
                   probe_samples=128, probe_seed=18, bounces=4, turbidity=3., ground_albedo=.5))
    finally:
        if sensor is not None:
            evo.DeleteRuntimeAsset(sensor)
        evo.Terminate()
    plot_comparison(out)


if __name__ == '__main__':
    main()
