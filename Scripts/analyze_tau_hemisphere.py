"""Validate fixed-canopy direction-count ablations and plot numerical noise/cost."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from diagnose_tau_hemisphere import digest, verify_inputs, save
from tau_probe_processing import legacy_illumination_scalar


def analyze(output):
    config = json.loads((output/'configuration.json').read_text())
    experiment = json.loads((output/'experiment.json').read_text())
    assert experiment['status'] == 'complete'
    checks = json.loads((output/'checks.json').read_text())
    controls = [x for c in checks['conditions'].values() for x in c['controls']]
    assert checks['status'] == 'complete' and len(controls) == 20
    assert all(x['max_rgb_error'] == 0 for x in controls)
    verify_inputs(config)
    result = output/'analysis'
    result.mkdir(exist_ok=True)
    frames, bar_frames = [], []
    total_probes = 0
    for condition, settings in config['conditions'].items():
        folder = output/'runs'/condition
        state = json.loads((folder/'run.json').read_text())
        assert state['status'] == 'complete' and state['measurements'] == 600
        assert state['plant_state_matches_baseline'] and state['inputs_unchanged']
        frame = pd.read_csv(folder/'measurements.csv')
        probes = pd.read_csv(folder/'probes.csv')
        keys = ['date','time_mst','plant_seed','samples','hemisphere_samples','ray_seed']
        assert len(frame) == 600 and not frame.duplicated(keys).any()
        assert set(frame.time_mst) == set(settings['times'])
        assert set(frame.hemisphere_samples) == set(config['hemisphere_samples'])
        assert set(frame.ray_seed) == set(config['ray_seeds'])
        assert frame.samples.eq(128).all() and frame.plant_seed.eq(7101).all()
        assert len(probes) == 180000 and not probes.duplicated(keys+['cultivar','level','column']).any()
        assert probes.groupby(keys).size().eq(300).all()
        assert np.isfinite(probes[['energy_r','energy_g','energy_b','scalar']]).all().all()
        # Compare float32 brightness exactly after parsing decimal CSV round trips.
        from types import SimpleNamespace
        derived = np.array([legacy_illumination_scalar(SimpleNamespace(x=r,y=g,z=b))
                            for r,g,b in probes[['energy_r','energy_g','energy_b']].itertuples(index=False,name=None)])
        assert np.array_equal(derived.astype('float32'),probes.scalar.to_numpy().astype('float32'))
        bars = probes.groupby(keys+['cultivar','level'],as_index=False)[['energy_r','energy_g','energy_b','scalar']].mean()
        for genotype in ['BTX','Pawaga']:
            wide = bars[bars.cultivar == genotype].pivot(index=keys,columns='level',values='scalar')
            reference = frame.set_index(keys).loc[wide.index]
            assert np.allclose(wide.bottom/wide.top,reference[genotype+'_tau'],rtol=0,atol=1e-12)
        bar_frames.append(bars)
        frames.append(frame)
        total_probes += len(probes)
    frame = pd.concat(frames,ignore_index=True)
    bars = pd.concat(bar_frames,ignore_index=True)
    frame.to_csv(result/'measurements.csv',index=False)
    bars.to_csv(result/'bar_readings.csv',index=False)
    time_stats, aggregate = [], []
    for date in sorted(frame.date.unique()):
        for genotype in ['BTX','Pawaga']:
            values = frame[frame.date == date]
            for directions in config['hemisphere_samples']:
                selected = values[values.hemisphere_samples == directions]
                grouped = selected.groupby('time_mst')[genotype+'_tau'].agg(['mean','std','min','max','count'])
                assert grouped['count'].eq(10).all()
                reference = values[values.hemisphere_samples == 1024].groupby('time_mst')[genotype+'_tau'].mean()
                delta = grouped['mean']-reference.loc[grouped.index]
                aggregate.append(dict(date=date,genotype=genotype,hemisphere_samples=directions,
                    rms_repeat_sd=float(np.sqrt(np.mean(grouped['std']**2))),
                    mean_repeat_range=float(np.mean(grouped['max']-grouped['min'])),
                    mean_tau=float(grouped['mean'].mean()),
                    mean_abs_delta_to_m1024=float(delta.abs().mean()),max_abs_delta_to_m1024=float(delta.abs().max()),
                    median_seconds=float(selected.elapsed_seconds.median()),
                    mean_seconds=float(selected.elapsed_seconds.mean())))
                grouped=grouped.reset_index().assign(date=date,genotype=genotype,hemisphere_samples=directions)
                time_stats.append(grouped)
    stats = pd.DataFrame(aggregate)
    per_time = pd.concat(time_stats,ignore_index=True)
    stats.to_csv(result/'sampling_summary.csv',index=False)
    per_time.to_csv(result/'tau_time_summary.csv',index=False)
    bar_summary = bars.groupby(['date','time_mst','cultivar','level','hemisphere_samples']).agg(
        mean_scalar=('scalar','mean'),sd_scalar=('scalar','std'),
        mean_r=('energy_r','mean'),sd_r=('energy_r','std'),
        mean_g=('energy_g','mean'),sd_g=('energy_g','std'),
        mean_b=('energy_b','mean'),sd_b=('energy_b','std')).reset_index()
    bar_summary.to_csv(result/'bar_time_summary.csv',index=False)
    comparisons = []
    for (date, genotype, level), group in bar_summary.groupby(['date','cultivar','level']):
        baseline = group[group.hemisphere_samples == 1].set_index('time_mst')
        for directions in config['hemisphere_samples'][1:]:
            selected = group[group.hemisphere_samples == directions].set_index('time_mst').loc[baseline.index]
            row = dict(date=date,genotype=genotype,level=level,hemisphere_samples=directions)
            for channel in 'rgb':
                means, deviations = 'mean_'+channel, 'sd_'+channel
                row['baseline_mean_'+channel] = baseline[means].mean()
                row['mean_'+channel] = selected[means].mean()
                row[f'mean_change_{channel}_percent'] = 100*(selected[means].mean()/baseline[means].mean()-1)
                row[f'max_time_relative_change_{channel}_percent'] = 100*(selected[means]/baseline[means]-1).abs().max()
                row[f'rms_repeat_sd_reduction_{channel}_percent'] = 100*(1-np.sqrt(
                    (selected[deviations]**2).mean()/(baseline[deviations]**2).mean()))
            comparisons.append(row)
    pd.DataFrame(comparisons).to_csv(result/'bar_rgb_comparison.csv',index=False)
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    colors = {'BTX':'#2469a0','Pawaga':'#b35d27'}
    fig, axes = plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for row,date in enumerate(sorted(frame.date.unique())):
        for genotype in ['BTX','Pawaga']:
            s=stats[(stats.date==date)&(stats.genotype==genotype)]
            label='BTx623' if genotype=='BTX' else genotype
            axes[row,0].plot(s.hemisphere_samples,s.rms_repeat_sd,'o-',color=colors[genotype],label=label)
        runtime=frame[frame.date==date].groupby('hemisphere_samples').elapsed_seconds.median()
        axes[row,1].plot(runtime.index,runtime.values,'o-',color='#363636')
        for col in range(2):
            axes[row,col].set_xscale('log',base=4)
            axes[row,col].set_xticks(config['hemisphere_samples'],[str(n) for n in config['hemisphere_samples']])
            axes[row,col].set_xlabel('Hemisphere directions per sample, M')
            axes[row,col].set_title(date)
            axes[row,col].grid(alpha=.2)
        axes[row,0].set_ylabel('RMS repeat SD of Ï„ across 10 times')
        axes[row,0].legend()
        axes[row,1].set_ylabel('Median measurement time (s)')
    fig.suptitle('Fixed-canopy sampling: repeatability and runtime')
    fig.savefig(result/'sampling_noise_and_runtime.png',dpi=180)
    fig.savefig(result/'sampling_noise_and_runtime.pdf')
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained',sharey=True)
    for row,date in enumerate(sorted(frame.date.unique())):
        for col,genotype in enumerate(['BTX','Pawaga']):
            ax=axes[row,col]
            for directions,color in [(1,'#b35d27'),(64,'#2469a0'),(1024,'#307d59')]:
                s=per_time[(per_time.date==date)&(per_time.genotype==genotype)&(per_time.hemisphere_samples==directions)]
                x=np.array([int(t[:2])+int(t[3:])/60 for t in s.time_mst])
                ax.plot(x,s['mean'],marker='o',markersize=3,color=color,label=f'M={directions}')
                ax.fill_between(x,s['min'],s['max'],color=color,alpha=.14)
            ticks=np.arange(9,16)
            ax.set_xticks(ticks,[f'{t:02}:00' for t in ticks])
            ax.set_xlim(min(x)-.12,max(x)+.12)
            ax.set_ylim(bottom=0)
            ax.set_title(f'{date} â€” {"BTx623" if genotype=="BTX" else genotype}')
            ax.set_xlabel('Time (MST)')
            ax.set_ylabel('Transmittance Ï„')
            ax.grid(alpha=.2)
            ax.legend()
    fig.suptitle('Fixed canopy: mean and minâ€“max across 10 measurement seeds')
    fig.savefig(result/'sampling_tau_time_comparison.png',dpi=180)
    fig.savefig(result/'sampling_tau_time_comparison.pdf')
    plt.close(fig)
    save(result/'validation.json',dict(passed=True,measurements=len(frame),probe_rows=total_probes,
        conditions=2,field_seeds_per_date=1,times_per_date=10,measurement_seeds=10,hemisphere_samples=config['hemisphere_samples'],
        raw_rgb_finite=True,scalar_matches=True,bar_tau_recomputed=True,inputs_unchanged=True,
        baseline_control_count=len(controls),max_baseline_rgb_error=0,
        interpretation='Descriptive fixed-canopy numerical noise, not 270-stand uncertainty or agreement improvement. M=1024 is a sampled reference, not exact truth.'))
    sources = [Path(__file__),Path(__file__).with_name('tau_probe_processing.py'),
               output/'configuration.json',output/'checks.json',output/'experiment.json']
    sources += [p for condition in config['conditions'] for p in (output/'runs'/condition).iterdir() if p.is_file()]
    save(result/'analysis_provenance.json',dict(
        analysis_sources_and_results={str(p.resolve()):digest(p) for p in sources},
        bar_rgb_comparison_definition='Paired times: per-channel ten-time mean change relative to M=1; RMS repeat SD calculated within each time across ten ray seeds.'))
    print(stats.to_string(index=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    analyze(parser.parse_args().output.resolve())
