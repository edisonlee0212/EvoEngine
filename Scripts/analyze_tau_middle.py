"""Reprocess saved PARbar probes and audit real middle/top inversions; no engine calls."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
CAMPAIGN = ROOT/'out/tau_current/panicle50_rgb_campaign_20261108'
ABLATION = ROOT/'out/tau_current/hemisphere_sampling_quick_20261109'
DATES = {'july_panicle50': '2021-07-26', 'september_panicle100': '2021-09-21'}
FAULT_DAYS = {'2021-07-30', '2021-08-30'}
EXCLUDED_SEGMENTS = {'A_X_2','A_X_7','B_X_0','B_X_1','B_X_6','B_X_7','B_X_8'}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def minute_values(raw):
    raw = raw.sort_values('timestamp').reset_index(drop=True)
    segments = raw.timestamp.diff().dt.total_seconds().gt(1).cumsum()
    raw = raw.assign(minute=raw.timestamp.dt.floor('min'), segment_index=segments)
    return raw.groupby('minute', as_index=False).agg(
        bottom=('bottom','median'), middle=('middle','median'), top=('top','median'),
        n_samples=('timestamp','size'), segment_index=('segment_index','first'))


def ratios(frame):
    frame = frame.copy()
    frame['middle_top'] = frame.middle / frame.top.where(frame.top > 0)
    frame['top_middle'] = frame.top / frame.middle.where(frame.middle > 0)
    frame['bottom_top'] = frame.bottom / frame.top.where(frame.top > 0)
    return frame


def load_field(source, output, hashes):
    try:
        import pvlib
    except ImportError:
        sys.path.insert(0,str(ROOT/'out/tau_fork_repro/plot_dependencies'))
        import pvlib
    parts, raw_checks = [], []
    for device, genotype in [('A','Pawaga'),('B','BTx623')]:
        for position in ['X','Y']:
            path = source/f't{device.lower()}{position}_cal.csv'
            hashes[str(path)] = digest(path)
            raw = pd.read_csv(path, parse_dates=['timestamp'])
            raw = raw.rename(columns={next(c for c in raw if label in c): level for label,level in
                                     [('BelowCanopy','bottom'),('AtCanopy','middle'),('AboveCanopy','top')]})
            assert raw.timestamp.notna().all() and not raw.timestamp.duplicated().any()
            if position == 'Y':
                for date in DATES.values():
                    selected = raw[raw.timestamp.between(pd.Timestamp(date),pd.Timestamp(date)+pd.Timedelta(days=1),inclusive='left') & raw.top.gt(50)]
                    raw_checks.append(dict(date=date,genotype=genotype,position=position,
                        seconds_with_top_above_50=len(selected),middle_exceeding_top_seconds=int(selected.middle.gt(selected.top).sum()),
                        max_middle_top=float((selected.middle/selected.top).max())))
            minutes = minute_values(raw)
            minutes['segment'] = device+'_'+position+'_'+minutes.segment_index.astype(str)
            parts.append(minutes.assign(device=device,position=position,genotype=genotype))
            print(f'{path.name}: {len(raw)} seconds -> {len(minutes)} minutes',flush=True)
    field = pd.concat(parts,ignore_index=True)
    pd.DataFrame(raw_checks).to_csv(output/'target_dates_second_level_check.csv',index=False)
    index = pd.DatetimeIndex(sorted(field.minute.unique())).tz_localize('Etc/GMT+7')
    solar = pvlib.location.Location(33.0685,-111.9727,tz='Etc/GMT+7',altitude=356).get_solarposition(index)
    geometry = pd.DataFrame(dict(minute=index.tz_localize(None),elevation_deg=solar.apparent_elevation.to_numpy(),
                                 azimuth_deg=solar.azimuth.to_numpy()))
    field = ratios(field.merge(geometry,on='minute',validate='many_to_one'))
    field['date'] = field.minute.dt.strftime('%Y-%m-%d')
    field['daylight'] = (field.elevation_deg > 0) & (field.top > 50)
    field['quality_valid'] = ((field.elevation_deg > 30) & (field.azimuth_deg < 245) & (field.top > 50)
                              & ~field.date.isin(FAULT_DAYS) & ~field.segment.isin(EXCLUDED_SEGMENTS))
    field['legacy_valid'] = field.quality_valid & field.bottom_top.gt(.001) & field.bottom_top.lt(1.5)
    # Retain middle/top >1 (and >1.5) for this channel audit; do not hide the target anomaly.
    field['middle_finite_positive'] = np.isfinite(field.middle_top) & field.middle.gt(0)
    field['middle_exceeds_top'] = field.middle > field.top
    field.to_csv(output/'field_all_minutes.csv',index=False)
    summaries, episodes = [], []
    for scope in ['daylight','quality_valid','legacy_valid']:
        selected = field[field[scope] & field.middle_finite_positive]
        for keys, g in selected.groupby(['date','genotype','position','segment']):
            excess = g[g.middle_exceeds_top].sort_values('minute')
            summaries.append(dict(zip(['date','genotype','position','segment'],keys),scope=scope,
                                  minutes=len(g),exceeding_minutes=len(excess),max_middle_top=g.middle_top.max()))
            groups = excess.minute.diff().ne(pd.Timedelta(minutes=1)).cumsum()
            for _, e in excess.groupby(groups):
                peak = e.loc[e.middle_top.idxmax()]
                episodes.append(dict(zip(['date','genotype','position','segment'],keys),scope=scope,
                    start=str(e.minute.min()),end=str(e.minute.max()),minutes=len(e),
                    peak_time=str(peak.minute),peak_middle_top=peak.middle_top,
                    peak_top=peak.top,peak_middle=peak.middle,peak_azimuth_deg=peak.azimuth_deg))
    pd.DataFrame(summaries).to_csv(output/'field_inversion_daily.csv',index=False)
    pd.DataFrame(episodes).to_csv(output/'field_inversion_episodes.csv',index=False)
    field[field.daylight & field.middle_exceeds_top].to_csv(output/'field_inversion_minutes.csv',index=False)
    reference_path = CAMPAIGN/'field_minutes_screening.csv'
    hashes[str(reference_path)] = digest(reference_path)
    old = pd.read_csv(reference_path,parse_dates=['minute'])
    check = field.merge(old,on=['minute','genotype','position','date'],suffixes=('','_old'),validate='one_to_one')
    assert len(check) == len(old)
    for current, previous in [('top','above'),('bottom','below'),('bottom_top','tau'),
                              ('elevation_deg','elevation_deg_old'),('azimuth_deg','azimuth_deg_old')]:
        np.testing.assert_allclose(check[current],check[previous],rtol=0,atol=1e-10)
    assert check.legacy_valid.equals(check.valid)
    return field, dict(pvlib_version=pvlib.__version__,old_screening_minutes_reproduced=len(check))


def load_simulation(output, hashes):
    parts, probe_rows = [], 0
    for condition,date in DATES.items():
        folder = CAMPAIGN/condition
        ensemble = json.loads((folder/'ensemble.json').read_text())
        assert ensemble['status'] == 'complete' and ensemble['completed_pairs'] == 270
        days=sorted(p for p in (folder/'runs'/date).glob('s*') if p.is_dir())
        assert len(days)==270
        for day in days:
            run = json.loads((day/'run.json').read_text())
            assert run['status']=='complete'
            path=day/'probes.csv'
            hashes[str(path)] = digest(path)
            probes = pd.read_csv(path,float_precision='round_trip')
            assert not probes.duplicated(['time_mst','cultivar','level','column']).any()
            group = probes.groupby(['time_mst','cultivar','level'])
            assert group.size().eq(50).all()
            means = group.scalar.mean().unstack('level').reset_index()
            means['genotype'] = means.cultivar.map({'BTX':'BTx623','Pawaga':'Pawaga'})
            means = ratios(means.assign(date=date,seed=run['seed']))
            old = pd.read_csv(day/'tau.csv').set_index('time_mst')
            for cultivar,g in means.groupby('cultivar'):
                np.testing.assert_allclose(g.bottom_top,old.loc[g.time_mst,cultivar+'_tau'],rtol=0,atol=1e-12)
            parts.append(means)
            probe_rows += len(probes)
        print(f'{condition}: all 270 seeds reprocessed',flush=True)
    values = pd.concat(parts,ignore_index=True).drop(columns='cultivar')
    assert len(values)==28080 and np.isfinite(values[['middle_top','top_middle']]).all().all()
    assert values.groupby(['date','genotype','time_mst']).size().eq(270).all()
    values.to_csv(output/'simulation_seed_values.csv',index=False)
    bands = []
    for ratio in ['middle_top','top_middle','bottom_top']:
        b=values.groupby(['date','genotype','time_mst'])[ratio].agg(n='size',minimum='min',median='median',maximum='max').reset_index()
        bands.append(b.assign(ratio=ratio))
    band = pd.concat(bands,ignore_index=True)
    band.to_csv(output/'simulation_time_ranges.csv',index=False)
    return values,band,probe_rows


def compare(field,band,output):
    fields,bands,summary=[],[],[]
    for (date,genotype), group in band.groupby(['date','genotype']):
        times=pd.to_datetime(group.date+' '+group.time_mst)
        f=field[(field.date==date)&(field.genotype==genotype)&field.position.eq('Y')&field.legacy_valid&field.middle_finite_positive].copy()
        start,end=max(times.min(),f.minute.min()),min(times.max(),f.minute.max())
        f=f[f.minute.between(start,end)]
        group=group[times.between(start,end)]
        group=group[pd.to_datetime(group.date+' '+group.time_mst).isin(f.minute)]
        fields.append(f)
        bands.append(group)
        for ratio,g in group.groupby('ratio'):
            aligned=g.assign(minute=pd.to_datetime(g.date+' '+g.time_mst)).merge(f[['minute',ratio]],on='minute',validate='one_to_one')
            summary.append(dict(date=date,genotype=genotype,ratio=ratio,field_minutes=len(f),
                simulation_times=len(g),field_exceeding_minutes=int(f.middle_exceeds_top.sum()),
                field_middle_top_max=float(f.middle_top.max()),
                median_curve_mae=float((aligned['median']-aligned[ratio]).abs().mean()),
                field_times_inside_range=int(aligned[ratio].between(aligned.minimum,aligned.maximum).sum())))
    selected=pd.concat(fields,ignore_index=True)
    visible=pd.concat(bands,ignore_index=True)
    selected.to_csv(output/'field_minutes_used.csv',index=False)
    pd.DataFrame(summary).to_csv(output/'comparison_summary.csv',index=False)
    for ratio in ['middle_top','top_middle']:
        label='Middle / top' if ratio=='middle_top' else 'Top / middle'
        limit=max(1.05,selected[ratio].max()*1.05,visible[visible.ratio==ratio].maximum.max()*1.05)
        for date in DATES.values():
            fig,axes=plt.subplots(1,2,figsize=(13,5.2),sharey=True)
            for ax,genotype,color in zip(axes,['BTx623','Pawaga'],['#2777b5','#d98124']):
                b=visible[(visible.date==date)&(visible.genotype==genotype)&(visible.ratio==ratio)].sort_values('time_mst')
                f=selected[(selected.date==date)&(selected.genotype==genotype)].set_index('minute').sort_index()
                t=pd.to_datetime(b.date+' '+b.time_mst)
                ax.fill_between(t,b.minimum,b.maximum,color=color,alpha=.22,linewidth=0)
                ax.plot(t,b['median'],color=color,linewidth=2.2,marker='o',markersize=3)
                f=f[ratio].reindex(pd.date_range(t.min(),t.max(),freq='min'))
                ax.plot(f.index,f,color='#242424',linewidth=1.3)
                ax.axhline(1,color='#777777',ls='--',lw=.8)
                ax.set(title=genotype,xlabel='Local time (MST, UTC−7)',ylim=(0,limit),
                       xlim=(pd.Timestamp(date+' 08:00'),pd.Timestamp(date+' 16:00')))
                ax.xaxis.set_major_locator(mdates.HourLocator())
                ax.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M'))
                ax.grid(axis='y',alpha=.17)
            axes[0].set_ylabel(label)
            fig.suptitle(f'{date} | {"50% panicle probability" if date=="2021-07-26" else "With panicles"}',fontsize=18,y=.975)
            fig.legend(handles=[Line2D([],[],color='#242424',label='Field'),
                Line2D([],[],color='#666666',label='Simulation: median'),
                Patch(facecolor='#999999',alpha=.22,label='Simulation: min–max (270 seeds)')],
                loc='upper center',bbox_to_anchor=(.5,.91),ncol=3,frameon=False,fontsize=10)
            fig.subplots_adjust(left=.075,right=.985,top=.76,bottom=.14,wspace=.12)
            for extension in ['png','pdf']:
                fig.savefig(output/f'{date}_{ratio}.{extension}',dpi=180)
            plt.close(fig)
    return selected


def plot_field(field,output):
    fig,axes=plt.subplots(2,2,figsize=(13,8),sharey=True)
    visible=field[field.date.isin(DATES.values())&field.position.eq('Y')]
    upper=float(visible[['top','middle','bottom']].max().max())*1.05
    for row,date in enumerate(DATES.values()):
        for col,genotype in enumerate(['BTx623','Pawaga']):
            ax=axes[row,col]
            f=field[(field.date==date)&field.genotype.eq(genotype)&field.position.eq('Y')].set_index('minute')
            for level,color in [('top','#333333'),('middle','#2474ad'),('bottom','#d17a29')]:
                ax.plot(f.index,f[level],label=level.title(),color=color,lw=1.2)
            ax.set(title=f'{date} | {genotype}',xlabel='Local time (MST, UTC−7)',ylabel='PPFD (µmol m⁻² s⁻¹)',
                   xlim=(pd.Timestamp(date+' 07:00'),pd.Timestamp(date+' 18:00')),ylim=(0,upper))
            ax.xaxis.set_major_locator(mdates.HourLocator(interval=2))
            ax.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M'))
            ax.legend(frameon=False)
            ax.grid(alpha=.17)
    fig.tight_layout()
    fig.savefig(output/'field_three_heights.png',dpi=180)
    plt.close(fig)


def ablation(field,output,hashes):
    path=ABLATION/'analysis/bar_readings.csv'
    hashes[str(path)]=digest(path)
    bars=pd.read_csv(path)
    keys=['date','time_mst','plant_seed','samples','hemisphere_samples','ray_seed','cultivar']
    values=ratios(bars.pivot(index=keys,columns='level',values='scalar').reset_index())
    values['genotype']=values.cultivar.map({'BTX':'BTx623','Pawaga':'Pawaga'})
    assert len(values)==2400
    values.to_csv(output/'ablation_seed_values.csv',index=False)
    band=values.groupby(['date','time_mst','genotype','hemisphere_samples']).middle_top.agg(
        n='size',minimum='min',median='median',maximum='max').reset_index()
    assert band.n.eq(10).all()
    band.to_csv(output/'ablation_time_ranges.csv',index=False)
    fig,axes=plt.subplots(2,2,figsize=(13,8),sharey=True)
    upper=max(1.,band.maximum.max()*1.05,field.middle_top.max()*1.05)
    for row,date in enumerate(DATES.values()):
        for col,genotype in enumerate(['BTx623','Pawaga']):
            ax=axes[row,col]
            for m,g in band[(band.date==date)&band.genotype.eq(genotype)].groupby('hemisphere_samples'):
                t=pd.to_datetime(g.date+' '+g.time_mst)
                line,=ax.plot(t,g['median'],lw=1.3,marker='.',label=f'M={m}')
                ax.fill_between(t,g.minimum,g.maximum,color=line.get_color(),alpha=.10,linewidth=0)
            f=field[(field.date==date)&field.genotype.eq(genotype)].set_index('minute').sort_index()
            ax.plot(f.index,f.middle_top,color='black',lw=1.2,label='Field')
            ax.set(title=f'{date} | {genotype}',xlabel='Local time (MST, UTC−7)',ylabel='Middle / top',ylim=(0,upper))
            ax.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M'))
            ax.grid(alpha=.17)
    fig.suptitle('Fixed canopy: middle/top across 10 measurement seeds',y=.985,fontsize=17)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.945),ncol=7,frameon=False)
    fig.subplots_adjust(left=.075,right=.985,top=.85,bottom=.08,hspace=.4,wspace=.13)
    fig.savefig(output/'ablation_middle_top.png',dpi=180,bbox_inches='tight')
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=Path('D:/SorghumFieldsData'))
    parser.add_argument('--output',type=Path,default=ROOT/'out/tau_current/middle_bar_processing_20261121')
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=True)
    hashes={str(Path(__file__).resolve()):digest(__file__)}
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    field,validation=load_field(args.source,output,hashes)
    values,band,probe_rows=load_simulation(output,hashes)
    selected=compare(field,band,output)
    plot_field(field,output)
    ablation(selected,output,hashes)
    assert all(digest(path)==expected for path,expected in hashes.items())
    validation.update(passed=True,simulation_days=540,simulation_probe_rows=probe_rows,
        simulation_seed_time_genotype_rows=len(values),baseline_field_minutes=len(selected),
        raw_channel_mapping='CSV AboveCanopy=top, AtCanopy=middle, BelowCanopy=bottom; no extra B2/B3 swap',
        filtering='Unchanged legacy valid mask and real/sim valid-window intersection; positive finite middle; no middle/top upper cutoff',
        interpretation='Exploratory channel comparison. 270 stands were selected by bottom/top stopping, not middle/top convergence. Min-max bands are not confidence intervals.',
        input_hashes=hashes)
    (output/'validation.json').write_text(json.dumps(validation,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in validation.items() if k!='input_hashes'},indent=2),flush=True)


if __name__=='__main__':
    main()
