"""Paired hemisphere-sampling ablation on frozen July/September baseline stands."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import numpy as np

from run_tau_diurnal import ARCHIVED_GENOTYPES, PROBES, SCENE, check_probe_positions, summarize
from fit_tau_parbar_supports import supported_bar_reference
from tau_probe_processing import legacy_illumination_scalar

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT/'out/tau_current/panicle50_rgb_campaign_20261108'
CONDITIONS = {'july_panicle50': '2021-07-26', 'september_panicle100': '2021-09-21'}
DIRECTIONS = [1, 4, 16, 64, 256, 1024]


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2), encoding='utf-8')
    temporary.replace(path)


def selected_indices(count):
    if count < 10:
        raise ValueError('At least ten valid solar times are required')
    return np.rint(np.linspace(0, count-1, 10)).astype(int).tolist()


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    config = dict(status='prepared', plant_seed=7101, samples=128, bounces=4,
                  hemisphere_samples=DIRECTIONS, ray_seeds=list(range(1001, 1011)),
                  baseline=str(BASELINE), expected_measurements=1200, conditions={},
                  worker_timeout_seconds=14400,
                  purpose='Sampling count ablation, fixed canopy per date; descriptive numerical noise and runtime.')
    runtime = ROOT/'out/install/vs2026-x64/python'
    shutil.copytree(runtime, output/'runtime', ignore=shutil.ignore_patterns('*.pdb', 'PipelineCache', '*.log'))
    scripts = output/'Scripts'
    scripts.mkdir()
    for name in [Path(__file__).name, 'run_tau_diurnal.py', 'fit_tau_parbar_supports.py', 'tau_probe_processing.py']:
        shutil.copy2(Path(__file__).with_name(name), scripts/name)
    data = scripts/'tau_diurnal'
    data.mkdir()
    shutil.copy2(Path(__file__).parent/'tau_diurnal/measured_bars.json', data/'measured_bars.json')
    for name, date in CONDITIONS.items():
        reference = BASELINE/name/'runs'/date/'s7101'
        old = json.loads((reference/'run.json').read_text())
        if old['status'] != 'complete':
            raise ValueError(f'Incomplete baseline: {reference}')
        for path, expected in old['hashes'].items():
            if digest(path) != expected:
                raise ValueError(f'Baseline input changed: {path}')
        project = output/'projects'/name
        shutil.copytree(Path(old['project']).parent, project)
        sun = data/Path(old['sun_csv']).name
        shutil.copy2(old['sun_csv'], sun)
        with sun.open(newline='') as f:
            bins = [row for row in csv.DictReader(f) if row['valid'] == 'True']
        indices = selected_indices(len(bins))
        config['conditions'][name] = dict(date=date, reference=str(reference),
            project=str(project/Path(old['project']).name), sun_csv=str(sun), indices=indices,
            times=[bins[i]['time_mst'] for i in indices], descriptors=old['descriptors'],
            reference_hashes={str(p): digest(p) for p in reference.iterdir() if p.is_file()})
    files = [p for folder in ['runtime', 'projects', 'Scripts'] for p in (output/folder).rglob('*')
             if p.is_file() and p.suffix not in ['.ini', '.pyc']]
    config['hashes'] = {str(p): digest(p) for p in files}
    save(output/'configuration.json', config)
    print(json.dumps({name: c['times'] for name, c in config['conditions'].items()}), flush=True)


def verify_inputs(config):
    for path, expected in config['hashes'].items():
        if digest(path) != expected:
            raise ValueError(f'Frozen input changed: {path}')
    for condition in config['conditions'].values():
        for path, expected in condition['reference_hashes'].items():
            if digest(path) != expected:
                raise ValueError(f'Baseline record changed: {path}')


def worker(output, condition, phase):
    config = json.loads((output/'configuration.json').read_text())
    verify_inputs(config)
    setting = config['conditions'][condition]
    folder = output/phase/condition
    folder.mkdir(parents=True, exist_ok=False)
    runtime = output/'runtime'
    dlls = [os.add_dll_directory(str(p)) for p in [runtime, runtime/'Packages']]
    sys.path.insert(0, str(runtime))
    os.chdir(runtime)
    import PyDigitalAgriculture as evo
    if Path(evo.__file__).resolve().parent != runtime:
        raise RuntimeError('Unexpected Python binding')
    with Path(setting['sun_csv']).open(newline='') as f:
        bins = [row for row in csv.DictReader(f) if row['valid'] == 'True']
    reference = Path(setting['reference'])
    with (reference/'probes.csv').open(newline='') as f:
        old_probes = list(csv.DictReader(f))
    old_states = json.loads((reference/'plants.json').read_text())
    manifest = dict(status='running', phase=phase, condition=condition, date=setting['date'],
                    plant_seed=config['plant_seed'], measurements=0, controls=[],
                    started_at=time.time(), process_id=os.getpid())
    handle = None
    started = time.monotonic()

    def state():
        return json.loads(json.dumps(list(evo.GetSorghumLsFieldState())))

    def set_sun(index):
        sun = bins[index]
        angles = evo.Vec3()
        angles.x, angles.y, angles.z = float(sun['elevation_deg']), 270-float(sun['azimuth_deg']), 0
        evo.SetSunDirection(angles)

    def measure(directions, ray_seed, explicit=True):
        start = time.perf_counter()
        args = [handle, config['samples'], config['bounces'], .001, ray_seed]
        evo.EstimatePARSensors(*args, **({'hemisphere_samples': directions} if explicit else {}))
        elapsed = time.perf_counter()-start
        records = list(evo.GetParbarTopFaceSensorResults(handle, PROBES))
        rgb = np.array([[p.energy.x, p.energy.y, p.energy.z] for p in records])
        if rgb.shape != (300, 3) or not np.isfinite(rgb).all() or (rgb < 0).any():
            raise ValueError('Invalid RGB probe output')
        return records, rgb, elapsed

    try:
        assert evo.RunLSystemSorghumProject(setting['project'], str(runtime/'Packages'), SCENE)
        assert evo.ConfigureSorghumLsPlantingGrid(ARCHIVED_GENOTYPES, 12, .3, 1., 0., 4.) == 204
        assert evo.InstantiateSorghumLsPlantsFromPlantingMarkers() == 204
        assert evo.EnsureIlluminationSoilContext() and evo.ValidateIlluminationContext()
        assert evo.ConformSorghumLsPlantsToGroundMesh() == 204
        assert evo.SetSorghumLsGenotypeDescriptors(setting['descriptors'], False, config['plant_seed']) == 204
        assert evo.ConfigureSorghumLsLeafMeshQuality(.02, 4, False, True, False) == 204
        assert evo.GrowSorghumLsPlantsToAdulthood(config['plant_seed'], '', False, True) == 204
        assert evo.WaitForProjectIdle() and evo.ValidateIlluminationContext()
        plants = state()
        assert plants == old_states, 'Plant state differs from baseline'
        save(folder/'plants.json', plants)
        save(folder/'leaf_azimuths.json', dict(evo.GetSorghumLsInitialLeafAzimuths()))
        handle = evo.CreateParbarTopFaceSensorGroup(PROBES)
        manifest['probe_layout'] = check_probe_positions(list(evo.GetParbarTopFaceSensorResults(handle, PROBES)),
            supported_bar_reference(json.loads((output/'Scripts/tau_diurnal/measured_bars.json').read_text())))
        for invalid in [0, -1]:
            try:
                evo.EstimatePARSensors(handle, hemisphere_samples=invalid)
            except ValueError:
                pass
            else:
                raise AssertionError('Invalid hemisphere count was accepted')
        if phase == 'checks':
            for index in setting['indices']:
                set_sun(index)
                records, rgb, elapsed = measure(1, index+1, explicit=False)
                expected = [p for p in old_probes if p['time_mst'] == bins[index]['time_mst']]
                assert [(p.cultivar,p.sensor_bar_level,p.column) for p in records] == [
                    (p['cultivar'],p['level'],int(p['column'])) for p in expected]
                old_rgb = np.array([[float(p['energy_'+c]) for c in 'rgb'] for p in expected])
                error = float(np.max(np.abs(rgb-old_rgb)))
                manifest['controls'].append(dict(time_mst=bins[index]['time_mst'], max_rgb_error=error))
                save(folder/'run.json', manifest)
                assert np.array_equal(rgb, old_rgb), f'M=1 baseline RGB mismatch: {error}'
            set_sun(setting['indices'][0])
            _, implicit, _ = measure(1, 1001, explicit=False)
            _, explicit, _ = measure(1, 1001)
            assert np.array_equal(implicit, explicit), 'Default/explicit M=1 differs'
        indices = setting['indices'][:1] if phase == 'checks' else setting['indices']
        seeds = config['ray_seeds'][:1] if phase == 'checks' else config['ray_seeds']
        with (folder/'measurements.csv').open('w', newline='') as f, (folder/'probes.csv').open('w', newline='') as pf:
            base = ['date','time_mst','plant_seed','samples','hemisphere_samples','ray_seed']
            columns = base+['elapsed_seconds']+[f'{g}_{k}' for g in ['BTX','Pawaga'] for k in ['top','bottom','tau','bottom_cv']]
            writer = csv.DictWriter(f, fieldnames=columns)
            writer.writeheader()
            pw = csv.writer(pf)
            pw.writerow(base+['cultivar','level','column','x','y','z','energy_r','energy_g','energy_b','scalar'])
            for time_order, index in enumerate(indices):
                set_sun(index)
                for repetition, ray_seed in enumerate(seeds):
                    order = config['hemisphere_samples']
                    shift = (time_order+repetition) % len(order)
                    for directions in order[shift:]+order[:shift]:
                        records, _, elapsed = measure(directions, ray_seed)
                        keys = dict(date=setting['date'],time_mst=bins[index]['time_mst'],plant_seed=config['plant_seed'],
                                    samples=config['samples'],hemisphere_samples=directions,ray_seed=ray_seed)
                        writer.writerow(dict(**keys,elapsed_seconds=elapsed,**summarize(records)))
                        pw.writerows([*[keys[k] for k in base],p.cultivar,p.sensor_bar_level,p.column,
                                      p.position.x,p.position.y,p.position.z,p.energy.x,p.energy.y,p.energy.z,
                                      legacy_illumination_scalar(p.energy)] for p in records)
                        f.flush()
                        pf.flush()
                        manifest['measurements'] += 1
                        manifest['last_measurement'] = dict(**keys,elapsed_seconds=elapsed)
                        manifest['updated_at'] = time.time()
                        save(folder/'run.json', manifest)
                        print(f'{condition} {bins[index]["time_mst"]} M={directions} ray_seed={ray_seed} '
                              f'{elapsed:.3f}s count={manifest["measurements"]}', flush=True)
        assert state() == plants, 'Plants changed during measurement'
        verify_inputs(config)
        manifest.update(status='complete',elapsed_seconds=time.monotonic()-started,
                        plant_state_matches_baseline=True,inputs_unchanged=True)
    except BaseException as error:
        manifest.update(status='failed',error=str(error),elapsed_seconds=time.monotonic()-started)
        raise
    finally:
        save(folder/'run.json', manifest)
        if handle is not None:
            evo.DeleteRuntimeAsset(handle)
        evo.Terminate()


def run(output, phase):
    config = json.loads((output/'configuration.json').read_text())
    verify_inputs(config)
    path = output/('checks.json' if phase == 'checks' else 'experiment.json')
    if path.exists():
        raise FileExistsError(f'Preserve existing run: {path}')
    manifest = dict(status='running',phase=phase,started_at=time.time(),process_id=os.getpid(),conditions={})
    save(path, manifest)
    try:
        if phase != 'checks':
            checks = json.loads((output/'checks.json').read_text())
            assert checks['status'] == 'complete', 'Compatibility checks must pass first'
        for condition in config['conditions']:
            command = [sys.executable,str(output/'Scripts'/Path(__file__).name),'worker',
                       '--output',str(output),'--condition',condition,'--phase',phase]
            with (output/f'{phase}_{condition}.log').open('w') as log:
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                           env={**os.environ, 'PYTHONDONTWRITEBYTECODE': '1'})
                manifest.update(active_condition=condition,worker_pid=process.pid)
                save(path, manifest)
                try:
                    code = process.wait(timeout=config['worker_timeout_seconds'])
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    raise TimeoutError(f'{condition} exceeded its {config["worker_timeout_seconds"]}s hard timeout')
                if code:
                    raise RuntimeError(f'{condition} exited {code}; see {phase}_{condition}.log')
            manifest['conditions'][condition] = json.loads((output/phase/condition/'run.json').read_text())
            assert manifest['conditions'][condition]['status'] == 'complete'
            save(path, manifest)
        manifest.update(status='complete',elapsed_seconds=time.time()-manifest['started_at'])
    except BaseException as error:
        manifest.update(status='failed',error=str(error))
        raise
    finally:
        save(path, manifest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['prepare','checks','run','worker'])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--condition', choices=list(CONDITIONS))
    parser.add_argument('--phase', choices=['checks','runs'], default='runs')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.mode == 'prepare':
        prepare(output)
    elif args.mode == 'worker':
        worker(output, args.condition, args.phase)
    else:
        run(output, 'checks' if args.mode == 'checks' else 'runs')


if __name__ == '__main__':
    main()
