"""Verify and plot matched PARbar readings and ratios for one pilot."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from run_tau_paired_pilots import DATES, G, LEVELS, RGB, ROOT, SEEDS, baseline, read, save

KEY = ['date', 'cultivar', 'seed', 'time_mst']
MEASURES = ['top','middle','bottom','low_top','middle_top']
LABEL = {'baseline':'Baseline', 'middle':'Half vegetative mesh span','middle_above_ground':'Half above-ground height','equal':'Equal RGB',
         'photon':'Photon weighting','100':'100 sensors/bar','200':'200 sensors/bar'}
COLOR = {'baseline':'#424b56','middle':'#007e75','middle_above_ground':'#007e75','equal':'#b85c20','photon':'#176ca5',
         '100':'#b85c20','200':'#176ca5'}
NAMES = {'BTX':'BTx623','Pawaga':'Pawaga'}


def reduce_probes(path, counts, times, weighted=False):
    p = pd.read_csv(path, float_precision='round_trip')
    if 'count' not in p:
        p['count'] = 50
    idx = ['count','time_mst','cultivar','level','column']
    assert not p.duplicated(idx).any()
    assert set(p['count']) == set(counts) and set(p.time_mst) == set(times)
    assert np.isfinite(p[[*RGB,'scalar','x','y','z']]).all().all()
    assert p[RGB].min().min() >= 0
    r,g,b = p[RGB].to_numpy(dtype='float32').T
    np.testing.assert_array_equal(p.scalar, r*np.float32(.2126)+g*np.float32(.7152)+b*np.float32(.0722))
    if weighted:
        p['equal'] = p[RGB].mean(axis=1)
        p['photon'] = p[RGB].to_numpy() @ (np.array([650.,550.,450.])/1650)
    weights = ['scalar','equal','photon'] if weighted else ['scalar']
    grouped = p.groupby(idx[:-1], sort=False)
    lengths = grouped.size()
    assert len(lengths) == len(counts)*len(times)*6
    np.testing.assert_array_equal(lengths, lengths.index.get_level_values('count'))
    assert p.column.ge(0).all() and p.column.lt(p['count']).all()
    assert set(p.cultivar) == set(G) and set(p.level) == set(LEVELS)
    return grouped[weights].mean().reset_index()


def wide(bars, name, value):
    d = bars.pivot(index=['time_mst','cultivar'],columns='level',values=value).reset_index()
    assert d[list(LEVELS)].notna().all().all() and d.top.gt(0).all()
    return d.assign(low_top=d.bottom/d.top,middle_top=d.middle/d.top,setting=name)


def time_axis(ax):
    ticks=[540, 660, 780, 900]
    ax.set_xticks(ticks, [f'{t//60:02}:{t%60:02}' for t in ticks])
    ax.grid(axis='y',alpha=.2)


def mins(times):
    return np.array([int(t[:2])*60 + int(t[3:5]) for t in times])


def draw_curves(ax, data, value, settings):
    for setting in settings:
        sub=data[(data.setting==setting)&(data.measure==value)].sort_values('time_mst')
        x=mins(sub.time_mst)
        ax.fill_between(x,sub.minimum,sub.maximum,color=COLOR[setting],alpha=.12,linewidth=0)
        ax.plot(x,sub['median'],color=COLOR[setting],label=LABEL[setting],lw=1.65)
    time_axis(ax)


def plots(folder, summary, field, settings):
    for date in DATES:
        sub=summary[summary.date.eq(date)]
        real=field[field.date.eq(date)]
        fig,axes=plt.subplots(3,3,figsize=(12,7.6),sharex=True,layout='constrained')
        for i,(quantity,label) in enumerate(zip(LEVELS,['Top','Middle','Low'])):
            ax=axes[i,0]
            for g, color in zip(G,['#325792','#944818']):
                f=real[real.genotype.eq(NAMES[g])].sort_values('minute')
                ax.plot(mins(f.minute.str.slice(11)),f[quantity],label=NAMES[g],color=color,lw=1.1)
            ax.set_ylabel(f'{label} · PPFD\n(µmol m⁻² s⁻¹)')
            time_axis(ax)
            for j,g in enumerate(G,1):
                draw_curves(axes[i,j],sub[sub.cultivar.eq(g)],quantity,settings)
                axes[i,j].set_ylabel('RGB score')
            limit=max(axes[i,1].get_ylim()[1],axes[i,2].get_ylim()[1])
            for j in [1,2]:
                axes[i,j].set_ylim(0,limit)
        for ax,title in zip(axes[0],['Field measurements','BTx623 simulation','Pawaga simulation']):
            ax.set_title(title)
        for ax in axes[-1]:
            ax.set_xlabel('Time (MST)')
        handles=[]; labels=[]
        for ax in axes[0,:2]:
            h,l=ax.get_legend_handles_labels()
            handles.extend(h); labels.extend(l)
        fig.legend(handles, labels,loc='outside lower center',ncol=len(labels),frameon=False)
        fig.suptitle(f'PARbar readings by height · {date}')
        fig.savefig(folder/f'bars_{date}.png',dpi=145)
        plt.close(fig)
    for ratio, label in [('low_top','Low / top'),('middle_top','Middle / top')]:
        fig,axes=plt.subplots(2,2,figsize=(11,6.5),layout='constrained',sharey=True)
        for i,date in enumerate(DATES):
            for j,g in enumerate(G):
                ax=axes[i,j]
                f=field[(field.date==date)&(field.genotype==NAMES[g])].sort_values('minute')
                draw_curves(ax,summary[(summary.date==date)&(summary.cultivar==g)],ratio,settings)
                ax.plot(mins(f.minute.str.slice(11)),f['bottom_top' if ratio=='low_top' else ratio],
                        color='#883445',lw=1,label='Field')
                ax.set(title=f'{date} · {NAMES[g]}',ylabel=label,xlabel='Time (MST)')
        fig.legend(*axes[0,0].get_legend_handles_labels(),loc='outside lower center',ncol=len(settings)+1,frameon=False)
        fig.suptitle(f'PARbar transmittance · {label}')
        fig.savefig(folder/f'{ratio}.png',dpi=145)
        plt.close(fig)


def analyze(out, phase):
    config = read(out/'configuration.json')
    assert config['seeds'] == list(SEEDS)
    groups = [phase] if phase in ('middle','middle_above_ground') else ['equal','photon'] if phase=='weights' else ['100','200']
    field = pd.read_csv(ROOT/'out/tau_current/middle_bar_processing_20261121/field_minutes_used.csv')
    archive = pd.read_csv(ROOT/'out/tau_current/middle_bar_processing_20261121/simulation_seed_values.csv')
    frames=[]; raw_rows=0
    for date in DATES:
        times = sorted(archive[archive.date.eq(date)].time_mst.unique())
        for g in G:
            real = field[(field.date==date)&(field.genotype==NAMES[g])]
            assert set(times) <= set(real.minute.str.slice(11,16))
        for seed in SEEDS:
            old=reduce_probes(baseline(date,seed)/'probes.csv',[50],times,phase=='weights')
            ref=wide(old,'baseline','scalar')
            saved=archive[(archive.date==date)&(archive.seed==seed)].copy()
            saved['cultivar']=saved.genotype.map({v:k for k,v in NAMES.items()})
            verified=ref.merge(saved,on=['time_mst','cultivar'],suffixes=('','_old'),validate='one_to_one')
            assert len(verified) == 2*len(times)
            for k in LEVELS:
                np.testing.assert_allclose(verified[k],verified[k+'_old'],atol=1e-12,rtol=0)
            rows=[ref]
            if phase=='weights':
                rows.extend(wide(old,k,k) for k in groups)
            else:
                path=out/phase/date/f's{seed}'
                manifest=read(path/'complete.json')
                counts=[100,200] if phase=='density' else [50]
                assert manifest['matched_plants']==204 and manifest['rows']==6*sum(counts)*len(times)
                new=reduce_probes(path/'probes.csv',counts,times)
                rows.extend(wide(new[new['count'].eq(n)],setting,'scalar') for n,setting in zip(counts,groups))
                raw_rows+=manifest['rows']
            frames.extend(r.assign(date=date,seed=seed) for r in rows)
    data=pd.concat(frames,ignore_index=True)
    folder=out/'results'/phase
    folder.mkdir(parents=True,exist_ok=True)
    data.to_csv(folder/'seed_values.csv',index=False)
    tidy=data.melt(id_vars=KEY+['setting'],value_vars=MEASURES,var_name='measure')
    keys=['date','cultivar','seed','time_mst','measure']
    base=tidy[tidy.setting=='baseline'][keys+['value']].rename(columns={'value':'baseline_value'})
    paired=tidy[tidy.setting!='baseline'].merge(base,on=keys,validate='many_to_one')
    paired['delta']=paired.value-paired.baseline_value
    paired['abs_delta']=paired.delta.abs()
    paired.to_csv(folder/'paired_deltas.csv',index=False)
    summary=tidy.groupby(['date','cultivar','time_mst','setting','measure']).value.agg(
        minimum='min',median='median',maximum='max',n='size').reset_index()
    assert summary.n.eq(30).all()
    summary.to_csv(folder/'time_ranges.csv',index=False)
    grouped=['date','cultivar','setting','measure']
    paired.groupby(grouped).agg(mean_delta=('delta','mean'),mean_abs_delta=('abs_delta','mean'),
                               max_abs_delta=('abs_delta','max')).to_csv(folder/'effects.csv')
    time_delta=paired.groupby(grouped+['time_mst']).delta.median().rename('median_paired_delta').reset_index()
    time_delta.to_csv(folder/'time_effects.csv',index=False)
    real=field.assign(time_mst=field.minute.str.slice(11,16),cultivar=field.genotype.map({v:k for k,v in NAMES.items()}),
                      low_top=field.bottom_top)
    real=real.melt(id_vars=['date','cultivar','time_mst'],value_vars=['low_top','middle_top'],var_name='measure',
                   value_name='field')
    matched=summary[summary.measure.isin(['middle_top','low_top'])].merge(
        real,on=['date','cultivar','time_mst','measure'],validate='many_to_one',how='left')
    assert matched.field.notna().all()
    matched['abs_error']=(matched['median']-matched.field).abs()
    matched['covered']=matched.field.between(matched.minimum,matched.maximum)
    matched.groupby(grouped).agg(median_curve_mae=('abs_error','mean'),field_coverage=('covered','mean'),
                                matched_times=('field','size')).to_csv(folder/'field_agreement.csv')
    plots(folder,summary,field,['baseline']+groups)
    save(folder/'validation.json',dict(status='passed',seeds_each=30,dates=list(DATES),new_raw_rows=raw_rows,
                                      baseline_raw_rows=468000,matched_ratio_points=len(matched),
                                      bar_units='relative simulated RGB score',range='min-max over 30 stands'))
    print(phase,'validated',len(data),'seed/genotype/time/setting rows',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--phase',choices=['middle','middle_above_ground','weights','density'],required=True)
    args=parser.parse_args()
    analyze(args.out.resolve(),args.phase)
