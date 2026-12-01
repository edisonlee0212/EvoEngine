"""Read frozen/current scene meshes to measure poles and solar panels without rendering."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import re

import numpy as np
import pandas as pd

from fit_tau_parbar_supports import read_scene, SUPPORTED_SCENE

ROOT=Path(__file__).resolve().parents[1]
BASELINE=ROOT/'out/tau_current/panicle50_rgb_campaign_20261108'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(output):
    assets=BASELINE/'projects/july_panicle50/Assets'
    scene=assets/SUPPORTED_SCENE
    _,entities=read_scene(scene)
    mesh,hashes={}, {str(scene):digest(scene)}
    components,poles,panels=[],[],[]
    def vertices(handle):
        if handle not in mesh:
            p=assets/f'ManualAssets/Context/Mesh_{handle}.evemesh'
            hashes[str(p)]=digest(p)
            text=p.read_text()
            v=np.frombuffer(base64.b64decode(re.search(r'^vertices_: !!binary "([^"]+)"',text,re.M)[1]),dtype='<f4').reshape(-1,20)[:,:3]
            triangles=np.frombuffer(base64.b64decode(re.search(r'^triangles_: !!binary "([^"]+)"',text,re.M)[1]),dtype='<u4').reshape(-1,3)
            mesh[handle]=(v,triangles)
        return mesh[handle]
    reference=pd.read_csv(BASELINE/'july_panicle50/runs/2021-07-26/s7101/probes.csv')
    reference=reference[reference.time_mst==reference.time_mst.iloc[0]]
    for cultivar in ['BTX','Pawaga']:
        parts={}
        for h,e in entities.items():
            if entities[e['root']]['name']!=f'PARBAR_{cultivar}' or e['mesh'] is None:
                continue
            v,triangles=vertices(e['mesh'])
            p=(e['world']@np.c_[v,np.ones(len(v))].T).T[:,:3]
            low,high=p.min(0),p.max(0)
            parts[e['name']]=(low,high)
            components.append(dict(cultivar=cultivar,name=e['name'],entity=h,mesh=e['mesh'],
                **{f'min_{c}':float(low[i]) for i,c in enumerate('xyz')},
                **{f'max_{c}':float(high[i]) for i,c in enumerate('xyz')}))
            if e['name']=='model.003':
                transform=e['world'][:3,:3]
                scales=np.linalg.norm(transform,axis=0)
                axes=transform/scales
                assert np.allclose(axes.T@axes,np.eye(3),atol=1e-6)
                dimensions=np.ptp(v,axis=0)*scales
                cross=np.cross(p[triangles[:,1]]-p[triangles[:,0]],p[triangles[:,2]]-p[triangles[:,0]])
                lengths=np.linalg.norm(cross,axis=1)
                face=(lengths>0)&(cross[:,1]>.99*lengths)
                normal=cross[face].sum(0)
                normal/=np.linalg.norm(normal)
                center=(low+high)/2
                panels.append(dict(cultivar=cultivar,length_m=dimensions[0],width_m=dimensions[2],
                    full_mesh_thickness_m=dimensions[1],long_axis_azimuth_deg=float(np.degrees(np.arctan2(axes[2,0],axes[0,0]))%180),
                    transform_tilt_deg=float(np.degrees(np.arccos(np.clip(axes[1,1],-1,1)))),
                    upward_face_normal=normal.tolist(),mesh_face_tilt_deg=float(np.degrees(np.arccos(normal[1]))),
                    center_x=center[0],center_y=center[1],center_z=center[2],bottom_y=low[1],top_y=high[1]))
        for level,suffixes in [('bottom',['.008']),('middle',['.005','.006','.007']),('top',['','.001','.002','.003','.004'])]:
            bounds=[parts['modular_metal_gutter_section'+s] for s in suffixes]
            low=np.array([b[0] for b in bounds]).min(0)
            high=np.array([b[1] for b in bounds]).max(0)
            probe=reference[(reference.cultivar==cultivar)&reference.level.eq(level)]
            assert len(probe)==50
            poles.append(dict(cultivar=cultivar,level=level,pole_base_y=low[1],pole_top_y=high[1],
                pole_mesh_vertical_span_m=high[1]-low[1],pole_center_x=(low[0]+high[0])/2,
                pole_center_z=(low[2]+high[2])/2,bar_sampling_height_y=probe.y.mean()))
    for panel in panels:
        pole=next(p for p in poles if p['cultivar']==panel['cultivar'] and p['level']=='top')
        panel['offset_from_pole_north_m']=panel['center_x']-pole['pole_center_x']
        panel['offset_from_pole_east_m']=panel['center_z']-pole['pole_center_z']
    matches={}
    for name,other in [('current',ROOT/'Resources/DigitalAgricultureProject/Assets'),
                       ('september',BASELINE/'projects/september_panicle100/Assets')]:
        paths=[Path(p).relative_to(assets) for p in hashes]
        matches[name]=all(digest(other/p)==hashes[str(assets/p)] for p in paths)
        assert matches[name], f'{name} scene/meshes differ from baseline'
    output.mkdir(parents=True,exist_ok=True)
    pd.DataFrame(components).to_csv(output/'rig_mesh_bounds.csv',index=False)
    pd.DataFrame(poles).to_csv(output/'pole_dimensions.csv',index=False)
    pd.DataFrame(panels).to_csv(output/'solar_panel_dimensions.csv',index=False)
    result=dict(coordinates='+X north, +Z east, +Y up; heights are world Y relative to Y=0',
        units='metres; azimuth clockwise from north',poles=poles,solar_panels=panels,
        scene_and_mesh_matches=matches,input_hashes=hashes,
        protocol='Northmost pole; panel on its north side, face tilted slightly south. No numerical panel size or pole heights supplied.',
        discrepancy='Panel centers are north of top poles, but current panel transforms have zero tilt, unlike the southward tilt in the field protocol.')
    (output/'geometry.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k!='input_hashes'},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'out/tau_current/middle_bar_processing_20261121')
    audit(parser.parse_args().output.resolve())
