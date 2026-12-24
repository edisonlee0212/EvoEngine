"""Run independent middle-height, RGB-response and sensor-density PARbar pilots."""
import argparse
import base64
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from fit_tau_parbar_supports import matrix_entry, read_scene
from run_tau_diurnal import ARCHIVED_GENOTYPES, SCENE
from tau_probe_processing import legacy_illumination_scalar

ROOT = next(p for p in Path(__file__).resolve().parents if (p/'PythonBinding/src/PySorghumField.cpp').is_file())
BASE = ROOT / 'out/tau_current/panicle50_rgb_campaign_20261108'
DATES = {'2021-07-26': 'july_panicle50', '2021-09-21': 'september_panicle100'}
SEEDS = range(7101, 7131)
RGB = ['energy_r', 'energy_g', 'energy_b']
LEVELS = ('top', 'middle', 'bottom')
G = ('BTX', 'Pawaga')


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def save(path, value):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')
    tmp.replace(path)


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def baseline(date, seed):
    return BASE / DATES[date] / 'runs' / date / f's{seed}'


def ground_elevations(assets, run, entities):
    ground = next(e for e in entities.values() if e['name'] == 'Ground Mesh')
    mesh = assets / 'ManualAssets/Context/Mesh_7895692069869720144.evemesh'
    with mesh.open('rb') as stream:
        for line in stream:
            if line.startswith(b'vertices_:'):
                vertices = np.frombuffer(base64.b64decode(line.split(b'"')[1]), '<f4').reshape(-1, 20)[:, :3]
            if line.startswith(b'triangles_:'):
                triangles = np.frombuffer(base64.b64decode(line.split(b'"')[1]), '<u4').reshape(-1, 3)
                break
    matrix = ground['world'].copy()
    # EnsureIlluminationSoilContext translates the terrain in XZ; the run saves its fitted corners.
    first_corner = np.array(run['ground_after_fit']['world_corners'][0])
    xmin, zmin = vertices[:, [0, 2]].min(axis=0)
    matrix[:3, 3] = first_corner - matrix[:3, :3] @ [xmin, 0., zmin]
    low = vertices.min(axis=0)
    high = vertices.max(axis=0)
    corners = [(matrix @ [x, 0, z, 1])[:3] for x in (low[0], high[0]) for z in (low[2], high[2])]
    np.testing.assert_allclose(corners, run['ground_after_fit']['world_corners'], atol=1e-5)
    world = vertices @ matrix[:3, :3].T + matrix[:3, 3]
    result = {}
    for cultivar in G:
        x, _, z = run['probe_layout'][cultivar + ':middle']['center']
        xs, zs = world[:, 0][triangles], world[:, 2][triangles]
        candidate = triangles[(xs.min(1) <= x) & (x <= xs.max(1)) & (zs.min(1) <= z) & (z <= zs.max(1))]
        hits = []
        for a, b, c in world[candidate]:
            edges = np.stack((b-a, c-a), axis=1)[[0, 2], :]
            if abs(np.linalg.det(edges)) < 1e-14:
                continue
            u, v = np.linalg.solve(edges, [x-a[0], z-a[2]])
            if min(u, v, 1-u-v) >= -1e-9:
                hits.append(a[1] + u*(b[1]-a[1]) + v*(c[1]-a[1]))
        if not hits:
            raise ValueError(f'No ground below {cultivar} middle')
        result[cultivar] = float(max(hits))
    return result


def middle_scene(source, destination, shifts):
    text, entities = read_scene(source)
    for cultivar, dy in shifts.items():
        (handle, e), = [(h, e) for h, e in entities.items() if e['name'] == f'PARBAR_{cultivar}_MiddleSensorBarMesh']
        world = e['world'].copy()
        world[1, 3] += dy
        local = np.linalg.solve(entities[e['parent']]['world'], world)
        blobs = [base64.b64encode(m.T.astype('<f4').tobytes()).decode() for m in (local, world)]
        text, count = matrix_entry(handle).subn(lambda m: m[1]+blobs[0]+m[3]+blobs[1]+m[5], text)
        assert count == 1
    destination.write_text(text, encoding='utf-8')


def prepare(out):
    assert read(BASE/'validation.json')['status'] == 'passed'
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise FileExistsError(f'Preparation requires an empty directory: {out}')
    config = dict(seeds=list(SEEDS), dates=DATES, samples=128, bounces=4, hemisphere_directions=1,
                  sensors_per_bar=[50, 100, 200], representative_nm=[650, 550, 450],
                  middle='half the median per-plant highest vegetative Y minus planting-point Y, above soil at bar center',
                  ground={}, scripts={}, baseline=str(BASE), baseline_hashes={}, runtime_hashes={})
    source_runtime = Path(read(baseline(next(iter(DATES)), 7101)/'run.json')['binding']).parent
    ignore = shutil.ignore_patterns('*.pdb', 'PipelineCache', '*.log', '__pycache__')
    shutil.copytree(source_runtime, out/'runtime', ignore=ignore)
    shutil.copytree(out/'runtime', out/'height_runtime')
    reader, = (ROOT/'out/install/vs2026-x64/python').glob('PyDigitalAgriculture*.pyd')
    shutil.copy2(reader, out/'height_runtime'/reader.name)
    for date, condition in DATES.items():
        run = read(baseline(date, 7101)/'run.json')
        project = Path(run['project']).parent
        shutil.copytree(project, out/'projects'/date)
        scene = project/'Assets'/SCENE
        _, entities = read_scene(scene)
        config['ground'][date] = ground_elevations(project/'Assets', run, entities)
        for seed in SEEDS:
            ref = baseline(date, seed)
            meta = read(ref/'run.json')
            assert meta['status'] == 'complete' and meta['samples'] == 128 and meta['bounces'] == 4
            for item in ['plants.json', 'run.json', 'probes.csv']:
                config['baseline_hashes'][str(ref/item)] = digest(ref/item)
        for p, h in run['hashes'].items():
            assert digest(p) == h, p
    for p in (out/'runtime').rglob('*'):
        if p.is_file() and p.suffix in ('.dll', '.pyd', '.bin'):
            config['runtime_hashes'][str(p)] = digest(p)
    for name in ['run_tau_paired_pilots.py', 'run_tau_diurnal.py', 'fit_tau_parbar_supports.py', 'tau_probe_processing.py']:
        p = Path(__file__).with_name(name)
        config['scripts'][name] = digest(p)
    save(out/'configuration.json', config)


def load_engine(runtime):
    global _dlls
    _dlls = [os.add_dll_directory(str(p)) for p in (runtime, runtime/'Packages')]
    sys.path.insert(0, str(runtime))
    os.chdir(runtime)
    import PyDigitalAgriculture as evo
    assert Path(evo.__file__).resolve().parent == runtime
    return evo


def grow(evo, project, runtime, meta, seed):
    assert evo.RunLSystemSorghumProject(str(project), str(runtime/'Packages'), SCENE)
    assert evo.ConfigureSorghumLsPlantingGrid(ARCHIVED_GENOTYPES, 12, .3, 1., 0., 4.) == 204
    assert evo.InstantiateSorghumLsPlantsFromPlantingMarkers() == 204
    assert evo.EnsureIlluminationSoilContext() and evo.ValidateIlluminationContext()
    assert evo.ConformSorghumLsPlantsToGroundMesh() == 204
    assert evo.SetSorghumLsGenotypeDescriptors(meta['descriptors'], False, seed) == 204
    assert evo.ConfigureSorghumLsLeafMeshQuality(.02, 4, False, True, False) == 204
    assert evo.GrowSorghumLsPlantsToAdulthood(seed, '', False, True) == 204
    assert evo.WaitForProjectIdle() and evo.ValidateIlluminationContext()
    return json.loads(json.dumps(list(evo.GetSorghumLsFieldState())))


def bounds_for_date(out, date):
    """Measure the actual 30 grown fields in one session, reusing geometry entities."""
    runtime = out/'height_runtime'
    meta = read(baseline(date, 7101)/'run.json')
    project = out/'projects'/date/Path(meta['project']).name
    shutil.copyfile(Path(meta['project']).parent/'Assets'/SCENE, project.parent/'Assets'/SCENE)
    ground = read(out/'configuration.json')['ground'][date]
    remaining = [s for s in SEEDS if not (out/'bounds'/date/f's{s}'/'complete.json').exists()]
    if not remaining:
        return
    evo = load_engine(runtime)
    try:
        for index, seed in enumerate(remaining):
            if index == 0:
                plants = grow(evo, project, runtime, meta, seed)
            else:
                # Height comes from CPU vertices. Keep the previous GPU upload out of this readback.
                assert evo.GrowSorghumLsPlantsToAdulthood(seed, '', True, False) == 204
                plants = json.loads(json.dumps(list(evo.GetSorghumLsFieldState())))
            original = read(baseline(date,seed)/'plants.json')
            for p, expected in zip(plants, original, strict=True):
                assert all(p[k] == v for k,v in expected.items()
                           if index == 0 or k != 'published_triangles'), f'Height stand differs at {seed}: {p["name"]}'
            bounds = dict(evo.GetSorghumLsVegetativeYBounds())
            assert len(bounds) == len(plants) == 204
            folder = out/'bounds'/date/f's{seed}'
            folder.mkdir(parents=True, exist_ok=True)
            leaves = dict(evo.GetSorghumLsVegetativeYBounds(False)) if seed == 7101 else {}
            with (folder/'plants.csv').open('w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['name','genotype','seed','min_y','max_y','vegetative_height_m','leaf_only_height_m'])
                for p in plants:
                    lo, hi = bounds[p['name']]
                    assert np.isfinite([lo, hi]).all() and hi > lo
                    leaf_height = np.ptp(leaves[p['name']]) if leaves else ''
                    w.writerow([p['name'], p['genotype'], p['seed'], lo, hi, hi-lo, leaf_height])
            half = {g: float(np.median([np.ptp(bounds[p['name']]) for p in plants if p['genotype'] == g]))/2 for g in G}
            save(folder/'complete.json', dict(half_height=half, ground=ground, world_y={g: ground[g]+half[g] for g in G},
                                             geometry_binding=digest(evo.__file__), matched_plants=len(plants)))
            print(date, 'vegetative bounds', seed, half, flush=True)
    finally:
        evo.Terminate()


def half_above_ground(plants, bounds):
    """One above-ground height per plant, then one half-median per cultivar."""
    if {p['name'] for p in plants} != set(bounds) or len(plants) != len(bounds):
        raise ValueError('Vegetative bounds and baseline stand do not correspond')
    heights = {g: [] for g in G}
    for plant in plants:
        row = bounds[plant['name']]
        if row['genotype'] != plant['genotype'] or int(row['seed']) != plant['seed']:
            raise ValueError(f'Mismatched plant {plant["name"]}')
        height = float(row['max_y']) - plant['position'][1]
        if not np.isfinite(height) or height <= 0:
            raise ValueError(f'Invalid above-ground height for {plant["name"]}')
        heights[plant['genotype']].append(height)
    return {g: float(np.median(heights[g])) / 2 for g in G}


def worker(out, phase, date, seed):
    if phase == 'bounds':
        bounds_for_date(out, date)
        return
    ref = baseline(date, seed)
    meta = read(ref/'run.json')
    project = out/'projects'/date/Path(meta['project']).name
    scene = project.parent/'Assets'/SCENE
    source = Path(meta['project']).parent/'Assets'/SCENE
    runtime = out/'runtime'
    folder = out/phase/date/f's{seed}'
    folder.mkdir(parents=True, exist_ok=True)
    if (folder/'complete.json').exists():
        return
    targets = {}
    if phase in ('middle','middle_above_ground'):
        bounds_dir = out/'bounds'/date/f's{seed}'
        geometry = read(bounds_dir/'complete.json')
        targets = geometry['world_y']
        if phase == 'middle_above_ground':
            with (bounds_dir/'plants.csv').open(newline='') as stream:
                bounds = {p['name']: p for p in csv.DictReader(stream)}
            half = half_above_ground(read(ref/'plants.json'), bounds)
            targets = {g: geometry['ground'][g]+half[g] for g in G}
            save(folder/'height.json',dict(half_above_ground_m=half, ground_y=geometry['ground'], bar_world_y=targets))
        middle_scene(source, scene, {g: targets[g] - meta['probe_layout'][g+':middle']['center'][1] for g in G})
    else:
        shutil.copyfile(source, scene)
    start = time.monotonic()
    evo = load_engine(runtime)
    try:
        plants = grow(evo, project, runtime, meta, seed)
        assert plants == read(ref/'plants.json'), 'Plant states differ from baseline'
        with Path(meta['sun_csv']).open() as f:
            bins = [b for b in csv.DictReader(f) if b['valid'] == 'True']
        counts = [100, 200] if phase == 'density' else [50]
        handles = {n: evo.CreateParbarTopFaceSensorGroup(n) for n in counts}
        with (ref/'probes.csv').open() as f:
            original = list(csv.DictReader(f))
        if phase == 'control':
            bins = bins[:1]
        with (folder/'probes.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time_mst','cultivar','level','column','x','y','z','scalar',*RGB,'count'])
            for i, b in enumerate(bins):
                angles = evo.Vec3()
                angles.x, angles.y, angles.z = float(b['elevation_deg']), 270-float(b['azimuth_deg']), 0.
                evo.SetSunDirection(angles)
                for n, handle in handles.items():
                    evo.EstimatePARSensors(handle, 128, 4, .001, i+1)
                    probes = list(evo.GetParbarTopFaceSensorResults(handle, n))
                    assert len(probes) == 6*n
                    if i == 0:
                        verify_layout(probes, original[:300], targets, n)
                    for k, r in enumerate(probes):
                        energy = [r.energy.x, r.energy.y, r.energy.z]
                        if phase == 'control':
                            np.testing.assert_array_equal(energy, [float(original[k][c]) for c in RGB])
                        if not all(np.isfinite(energy)) or min(energy) < 0:
                            raise ValueError('Invalid probe energy')
                        w.writerow([b['time_mst'],r.cultivar,r.sensor_bar_level,r.column,
                                    r.position.x,r.position.y,r.position.z,legacy_illumination_scalar(r.energy),*energy,n])
                f.flush()
        for handle in handles.values():
            evo.DeleteRuntimeAsset(handle)
        save(folder/'complete.json', dict(matched_plants=204, seed=seed, date=date, phase=phase, times=len(bins),
                                         rows=6*sum(counts)*len(bins), world_y=targets,
                                         scene_sha256=digest(scene), elapsed_s=time.monotonic()-start))
    finally:
        evo.Terminate()


def verify_layout(probes, original, targets, n):
    for g in G:
        for level in LEVELS:
            old = np.array([[float(p[a]) for a in 'xyz'] for p in original if p['cultivar'] == g and p['level'] == level])
            block = [r for r in probes if r.cultivar == g and r.sensor_bar_level == level]
            assert [r.column for r in block] == list(range(n)) and all(r.normal.y > .99 for r in block)
            pos = np.array([[r.position.x,r.position.y,r.position.z] for r in block])
            if g in targets and level == 'middle':
                old[:, 1] += targets[g] - old[:, 1].mean()
            if n == 50:
                np.testing.assert_allclose(pos, old, atol=1e-4, rtol=0)
            else:
                np.testing.assert_allclose(pos.mean(0), old.mean(0), atol=.001, rtol=0)
                expected_span = np.linalg.norm(old[-1]-old[0]) * (1-1/n)/(1-1/50)
                assert abs(np.linalg.norm(pos[-1]-pos[0])-expected_span) < .002
                assert np.max(np.linalg.norm(np.diff(pos, axis=0), axis=1)) < 1.2/n


def run_date(out, phase, date):
    seeds = [7101] if phase in ('control','bounds') else SEEDS
    for seed in seeds:
        folder = out/phase/date/f's{seed}'
        if (folder/'complete.json').exists() and phase != 'bounds':
            continue
        folder.mkdir(exist_ok=True, parents=True)
        with (folder/'worker.log').open('a', encoding='utf-8') as log:
            cmd = [sys.executable, str(Path(__file__).resolve()), 'worker', '--out', str(out),
                   '--phase', phase, '--date', date, '--seed', str(seed)]
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=3600 if phase=='bounds' else 900)
        if not (folder/'complete.json').exists():
            raise RuntimeError(f'Missing completion record in {folder}')
        print(phase, date, seed, flush=True)


def run(out, revised_only=False):
    config = read(out/'configuration.json')
    code = Path(__file__).resolve().parent
    if revised_only and read(out/'progress.json')['status'] != 'complete':
        raise RuntimeError('Finish the active campaign before reusing its private scenes')
    record_name = 'above_ground_execution_sources.json' if revised_only else 'execution_sources.json'
    progress = out/('above_ground_progress.json' if revised_only else 'progress.json')
    save(out/record_name, {p.name:digest(p) for p in code.glob('*.py')
                                        if p.name in (Path(__file__).name, 'analyze_tau_paired_pilots.py',
                                                      'run_tau_diurnal.py','fit_tau_parbar_supports.py','tau_probe_processing.py')})
    for p, h in config['runtime_hashes'].items():
        assert digest(p) == h, p
        if Path(p).suffix != '.pyd' or not Path(p).name.startswith('PyDigitalAgriculture'):
            paired = out/'height_runtime'/Path(p).relative_to(out/'runtime')
            assert digest(paired) == h, paired
    phases = ['middle_above_ground'] if revised_only else ['control','bounds','middle_above_ground','weights','density']
    for phase in phases:
        save(progress, dict(phase=phase, status='running', pid=os.getpid()))
        if phase != 'weights':
            with ThreadPoolExecutor(max_workers=2) as pool:
                list(pool.map(lambda date: run_date(out, phase, date), DATES))
        if phase in ['middle_above_ground', 'weights', 'density']:
            subprocess.run([sys.executable, str(Path(__file__).with_name('analyze_tau_paired_pilots.py')),
                            '--out', str(out), '--phase', phase], check=True)
    for p, h in config['baseline_hashes'].items():
        assert digest(p) == h, p
    save(progress, dict(phase='middle_above_ground' if revised_only else 'all', status='complete',
                        validated_baseline_files=len(config['baseline_hashes'])))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['prepare','run','run-above-ground','worker'])
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--phase', choices=['control','bounds','middle','middle_above_ground','density'])
    parser.add_argument('--date', choices=DATES)
    parser.add_argument('--seed', type=int)
    a = parser.parse_args()
    out = a.out.resolve()
    if a.action == 'prepare':
        prepare(out)
    elif a.action == 'worker':
        worker(out, a.phase, a.date, a.seed)
    else:
        try:
            run(out, a.action == 'run-above-ground')
        except Exception as exc:
            progress = out/('above_ground_progress.json' if a.action == 'run-above-ground' else 'progress.json')
            status = read(progress) if progress.exists() else {}
            save(progress, dict(status, status='failed', error=str(exc)))
            raise
