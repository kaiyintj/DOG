"""Validate quality/budget separation on a manual Gazebo recording.

Input bags/traces are read-only. Reference range compensation is an explicit,
evaluation-only option for historical biased captures, never a prediction fix.
"""

import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation, Slerp
import yaml

from semantic_mapping.offline.prepare_fusion_reference import (
    load_scene_surfaces, associate_endpoints, transform_points,
)
from semantic_mapping.offline.fusion_mechanism_probe import read_frame, subset, voxel_groups
from semantic_mapping.offline.fusion_correction_ablation import Recovery
from semantic_mapping.offline.fusion_feasibility_benchmark import (
    METHODS, method_maps, reference_metrics, quality_audit, find_cases,
    controlled_trial, stress_summary, write_rows,
)
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def compensate_radial(points, distance):
    """Adjust only reference endpoints; reject undefined rays rather than inventing them."""
    points = np.asarray(points, dtype=float)
    lengths = np.linalg.norm(points, axis=1)
    if np.any(lengths <= 0):
        raise ValueError('Reference contains a zero-length sensor return')
    return points * (1 + distance / lengths)[:, None]


def metrics(voxel_map, labels, classes):
    """Retain empty/uncovered references as counts and undefined probability metrics."""
    result = reference_metrics(voxel_map, labels, classes)
    keys = [k for k in labels if k in voxel_map.voxels]
    result['high_confidence_threshold'] = .7
    result['wrong_max_probability_at_least_0_7'] = 0
    result['wrong_mean_max_probability'] = None
    if keys:
        probability = np.asarray([voxel_map.get_probabilities(k) for k in keys])
        wrong = probability.argmax(axis=1) != [labels[k] for k in keys]
        result['wrong_max_probability_at_least_0_7'] = int(np.sum(wrong & (probability.max(axis=1) >= .7)))
        if wrong.any():
            result['wrong_mean_max_probability'] = float(probability[wrong].max(axis=1).mean())
    return result


def recovery_summary(rows):
    """Expose all initially wrong denominators and separate ever/final stability."""
    wrong = [r for r in rows if r['initial_wrong']]
    eligible = [r for r in wrong if r['eligible']]
    ever = [r['first_stable_source'] for r in eligible if r['first_stable_source'] is not None]
    final = [r['first_stable_source'] for r in eligible
             if r['stable_at_end'] and r['first_stable_source'] is not None]
    return {
        'reference_voxels': len(rows),
        'initial_covered': sum(r['initial_covered'] for r in rows),
        'initially_wrong': len(wrong),
        'initially_uncovered': sum(not r['initial_covered'] for r in rows),
        'eligible_initially_wrong': len(eligible),
        'initially_wrong_no_correct_recovery_input': sum(r['correct_recovery_inputs'] == 0 for r in wrong),
        'initially_wrong_insufficient_sources': sum(r['distinct_recovery_sources'] < 6 for r in wrong),
        'initially_wrong_not_reobserved': sum(r['distinct_recovery_sources'] == 0 for r in wrong),
        'all_initially_wrong_final_correct': sum(r['final_correct'] for r in wrong),
        'all_initially_wrong_stable_at_end': sum(r['stable_at_end'] for r in wrong),
        'final_correct': sum(r['final_correct'] for r in eligible),
        'ever_stable': len(ever),
        'stable_at_end': sum(r['stable_at_end'] for r in eligible),
        'ever_reverted': sum(r['ever_reverted'] for r in eligible),
        'median_first_stable_source_among_ever_stable': float(np.median(ever)) if ever else None,
        'median_first_stable_source_among_final_stable': float(np.median(final)) if final else None,
        'no_six_consecutive_correct_inputs': sum(r['max_correct_input_streak'] < 6 for r in eligible),
    }


class Validation:
    def __init__(self, run, output, phases, roi, specification, compensation=0.,
                 tolerance=.03, margin=.02, diagnostic_frames=()):
        self.run, self.output = Path(run).resolve(), Path(output).resolve()
        self.trace = self.run / 'fusion_trace'
        self.parameters = json.loads((self.trace / 'parameters.json').read_text())
        self.profile = open_profile(self.parameters['ontology_profile'])
        self.phases = sorted(phases, key=lambda p: p['sim_sec'])
        times = {p['phase']: float(p['sim_sec']) for p in self.phases}
        required = ('clear_1', 'transition_to_oblique', 'oblique', 'transition_to_clear', 'clear_2', 'end')
        if any(name not in times for name in required):
            raise ValueError('Phases require '+', '.join(required)+'; supply missing boundaries explicitly')
        if any(times[b] <= times[a] for a, b in zip(required, required[1:])):
            raise ValueError('Phase boundaries must be strictly ordered')
        self.start, self.end, self.recovery = times['clear_1'], times['end'], times['clear_2']
        self.recovery_inferred = bool(next(p for p in self.phases if p['phase'] == 'clear_2').get('inferred', False))
        self.roi = np.asarray(roi, dtype=float)
        if self.roi.shape != (6,) or not np.all(self.roi[:3] < self.roi[3:]):
            raise ValueError('ROI requires minimum xyz followed by larger maximum xyz')
        if compensation < 0 or tolerance <= 0 or margin < 0:
            raise ValueError('Compensation/margin must be nonnegative and tolerance positive')
        self.compensation, self.tolerance, self.margin = compensation, tolerance, margin
        self.specification = specification
        events = [json.loads(x) for x in (self.trace / 'events.jsonl').read_text().splitlines()]
        self.primary = [e for e in events if self.start <= e['processed_sim_sec'] < self.end]
        self.observations = [e for e in self.primary if e['event'] == 'observation']
        if not self.observations:
            raise ValueError('No observations within the requested phase window')
        if self.parameters.get('evidence_decay', 1.) != 1. or self.parameters.get('voxel_ttl_sec', 0.) != 0.:
            raise ValueError('Validation requires the recorded static no-decay/no-TTL configuration')
        if diagnostic_frames:
            self.diagnostic_frames = tuple(diagnostic_frames)
        else:
            available = [e for e in self.observations if e.get('source_rgb_file')]
            indices = np.linspace(0, len(available)-1, min(3, len(available)), dtype=int)
            self.diagnostic_frames = tuple(int(available[i]['file'].split('_')[1].split('.')[0]) for i in indices)

    def phase(self, stamp):
        return next(p['phase'] for p in reversed(self.phases) if stamp >= p['sim_sec'])

    def load_bag_geometry(self):
        """Read independent truth and fixed extrinsics without starting a ROS node."""
        from rclpy.serialization import deserialize_message
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        c=sqlite3.connect(f'file:{self.run}/sensors/sensors_0.db3?mode=ro',uri=True)
        tids={n:i for i,n in c.execute('SELECT id,name FROM topics')}
        truth=[]
        for blob, in c.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(tids['/odom/ground_truth'],)):
            m=deserialize_message(blob,Odometry)
            assert m.header.frame_id=='world' and m.child_frame_id=='base_link'
            p,q=m.pose.pose.position,m.pose.pose.orientation
            truth.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9,p.x,p.y,p.z,q.x,q.y,q.z,q.w])
        truth=np.asarray(truth)
        blob=c.execute('SELECT data FROM messages WHERE topic_id=? LIMIT 1',(tids['/tf_static'],)).fetchone()[0]
        tf=deserialize_message(blob,TFMessage)
        fixed={}
        for m in tf.transforms:
            p,q=m.transform.translation,m.transform.rotation
            a=np.eye(4);a[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();a[:3,3]=[p.x,p.y,p.z]
            fixed[(m.header.frame_id,m.child_frame_id)]=a
        assert ('base_link','mid360_link') in fixed
        blob=c.execute('SELECT data FROM messages WHERE topic_id=? LIMIT 1',(tids['/robot_description'],)).fetchone()[0]
        description=deserialize_message(blob,String).data
        (self.output/'robot_description.urdf').write_text(description)
        xml=ET.fromstring(description)
        sensor=xml.find('.//gazebo[@reference="mid360_link"]/sensor/plugin/ray/range/min')
        assert sensor is not None
        minimum=float(sensor.text)
        if self.compensation and not np.isclose(minimum, self.compensation):
            raise ValueError('Explicit legacy compensation does not match recorded sensor minimum')
        c.close()
        return truth,fixed[('base_link','mid360_link')],minimum

    def prepare_reference(self):
        """Associate actual physical returns using truth; all labels are evaluation-only."""
        truth,base_from_sensor,minimum=self.load_bag_geometry()
        from ament_index_python.packages import get_package_share_directory

        manifest=yaml.safe_load((self.run/'config/small_house_manifest.yaml').read_text())
        if 'world_path' not in manifest:
            manifest['world_path']=str((Path(get_package_share_directory(manifest['world_package']))/'worlds'/manifest['world_file']).resolve())
        world=ET.parse(manifest['world_path']).getroot().find('world')
        for target in manifest['targets']:
            model=world.find(f'model[@name="{target["gazebo_model"]}"]')
            assert np.array_equal(np.fromstring(model.findtext('pose'),sep=' '),target['pose'])
            assert model.findtext('include/uri')==target['asset']
        indices,models=load_scene_surfaces(manifest,self.roi,self.tolerance+self.margin)
        rotations=Slerp(truth[:,0],Rotation.from_quat(truth[:,4:]))
        label_sets=defaultdict(set)
        unresolved=Counter();endpoint_count=Counter();distance_max=defaultdict(float)
        reasons=Counter();audit=[];overlays=[];pose_errors=[];roundtrip=[]
        representative=set(self.diagnostic_frames)
        for number,event in enumerate(self.observations):
            stamp=event['observation_ns']/1e9
            assert truth[0,0]<=stamp<=truth[-1,0]
            world_from_base=np.eye(4);world_from_base[:3,:3]=rotations(stamp).as_matrix()
            world_from_base[:3,3]=[np.interp(stamp,truth[:,0],truth[:,i]) for i in range(1,4)]
            pose_errors.append(float(np.min(np.abs(truth[:,0]-stamp))))
            with np.load(self.trace/event['file']) as a:
                raw=np.asarray(a['sensor_points'],dtype=float)
                points=np.asarray(a['points'],dtype=np.float32)
                sensor_to_map=np.asarray(a['source_to_map'])
                if len(points):
                    roundtrip.append(float(np.linalg.norm(transform_points(raw,sensor_to_map)-points,axis=1).max()))
                actual=compensate_radial(raw, self.compensation)
                world_points=transform_points(actual,world_from_base@base_from_sensor)
                select=((world_points>=self.roi[:3]).all(axis=1)&(world_points<=self.roi[3:]).all(axis=1))
                ids=np.flatnonzero(select)
                keys=np.floor(points/self.parameters['voxel_size']).astype(int)
                labels=np.full(len(points),-1,dtype=np.int16);distances=np.full(len(points),np.inf)
                lab,dist,why=associate_endpoints(world_points[ids],indices,self.tolerance,self.margin)
                labels[ids]=lab;distances[ids]=dist;reasons.update(why)
                # Include every primary-window endpoint in each map voxel. A point
                # outside the ROI is unresolved, so boundary-straddling voxels drop.
                for key,label,d in zip(map(tuple,keys),labels,distances):
                    endpoint_count[key]+=1
                    if label<0:unresolved[key]+=1
                    else:label_sets[key].add(int(label));distance_max[key]=max(distance_max[key],float(d))
                index=int(event['file'].split('_')[1].split('.')[0])
                if index in representative and event.get('source_rgb_file'):
                    uncorrected=transform_points(raw,world_from_base@base_from_sensor)
                    # A fixed stride creates the diagnostic subset; no prediction
                    # or agreement result enters point selection.
                    sample=ids[::4]
                    before,_,_=associate_endpoints(uncorrected[sample],indices,self.tolerance,self.margin)
                    audit.append({'frame':event['file'],'sampled_endpoints':len(sample),
                                  'raw_geometry_matches':int((before>=0).sum()),
                                  'range_origin_compensated_matches':int((labels[sample]>=0).sum())})
                    overlays.append({'event':event,'labels':labels.copy(),'u':a['pixel_u'].copy(),'v':a['pixel_v'].copy()})
            if (number+1)%25==0:print(f'Independent geometry reference: {number+1}/{len(self.observations)}',flush=True)
        keys=np.array(sorted(endpoint_count),dtype=np.int64).reshape(-1,3)
        class_ids=np.array([next(iter(label_sets[tuple(k)])) if len(label_sets[tuple(k)])==1 and unresolved[tuple(k)]==0 else -1 for k in keys],dtype=np.int16)
        valid=class_ids>=0
        max_dist=np.array([distance_max[tuple(k)] for k in keys])
        np.savez_compressed(self.output/'reference_labels.npz',voxel_keys=keys,class_ids=class_ids,valid_mask=valid,
                           maximum_surface_distance_m=max_dist,
                           unresolved_endpoint_count=np.array([unresolved[tuple(k)] for k in keys]),
                           endpoint_count=np.array([endpoint_count[tuple(k)] for k in keys]))
        metadata={'input':str(self.run),'batch_name':self.run.name,
                  'scope':'independent partial simulated surface labels, conservatively associated from truth poses and recorded rays',
                  'ontology_profile':self.parameters['ontology_profile'],'voxel_size':self.parameters['voxel_size'],
                  'classes':list(self.profile.classes),'roi_world_xyz':self.roi.tolist(),'reference_frame':'recorded odom voxel keys',
                  'source_world':manifest['world_path'],'models':models,'source_identity':{'bag':'sensors/sensors_0.db3','accepted_frames':len(self.observations)},
                  'label_rule':'Visual/collision surfaces agree within configured tolerance and margin; every window endpoint in each voxel resolves to one class; unresolved, mixed and outside-ROI voxels excluded',
                  'surface_tolerance_m':self.tolerance,'different_class_margin_m':self.margin,
                  'evaluation_only_radial_origin_compensation_m':self.compensation,
                  'recorded_sensor_minimum_range_m':minimum,
                  'compensation_basis':'explicit operator argument for historical biased recordings; zero by default',
                  'predictions_used_for_labels':False,'runtime_inputs_modified':False,
                  'truth_pose_max_nearest_stamp_difference_sec':max(pose_errors, default=None),'max_sensor_to_map_roundtrip_m':max(roundtrip, default=None),
                  'reference_voxels':len(keys),'valid_candidate_voxels':int(valid.sum()),'excluded_voxels':int((~valid).sum()),
                  'candidate_counts_by_class':dict(Counter(self.profile.classes[int(v)] for v in class_ids[valid])),
                  'endpoint_association_counts':dict(reasons),'fixed_geometry_diagnostic':audit,
                  'strict_full_scene_semantic_gt':False,
                  'rgb_review':{'status':'not_reviewed'},
                  'limitations':['Partial known surfaces only; not whole-scene dense labels.',
                                'Per-scan truth interpolation does not reconstruct every beam firing time during motion.',
                                'Evaluation compensation never changes recorded prediction inputs; physical sensor acceptance is separate.',
                                'Visual/collision association is a geometric reference and requires RGB review.']}
        (self.output/'reference_metadata.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2)+'\n')
        print('Reference labels',metadata['candidate_counts_by_class'],'excluded',metadata['excluded_voxels'],flush=True)
        self.plot_overlay(overlays)
        return {tuple(k):int(v) for k,v in zip(keys[valid],class_ids[valid])}, {tuple(k):float(v) for k,v in zip(keys[valid],max_dist[valid])}

    def plot_overlay(self, samples):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Patch
        if not samples:
            return
        fig,axes=plt.subplots(1,len(samples),figsize=(5*len(samples),5),layout='constrained',squeeze=False)
        axes=axes.ravel()
        for ax,s in zip(axes,samples):
            e=s['event'];ax.imshow(Image.open(self.trace/e['source_rgb_file']))
            for label in np.unique(s['labels']):
                ids=s['labels']==label
                if label<0:continue
                ax.scatter(s['u'][ids],s['v'][ids],s=5,color=np.array(self.profile.colors[label])/255,alpha=.65)
            ax.set_title(e['file']+' | '+self.phase(e['processed_sim_sec']));ax.axis('off')
        fig.legend(handles=[Patch(color=np.array(self.profile.colors[k])/255,label=self.profile.classes[k]) for k in [0,1,3,4]],loc='lower center',bbox_to_anchor=(.5,-.03),ncol=4)
        fig.suptitle('Independent geometric labels projected at the recorded runtime pixels (review alignment)')
        fig.savefig(self.output/'reference_rgb_review.png',dpi=150,bbox_inches='tight');plt.close(fig)

    def benchmark(self, labels,distances):
        maps=method_maps(self.parameters);snapshots={};observations=defaultdict(list);quality=[];seen=defaultdict(set)
        trackers={m:{k:Recovery(v) for k,v in labels.items()} for m in METHODS}
        recovery_initial={};recovering=False;cum=dict.fromkeys(METHODS,0.)
        boundaries={'after_clear_1':next(p['sim_sec'] for p in self.phases if p['phase']=='transition_to_oblique'),
                    'after_oblique':next(p['sim_sec'] for p in self.phases if p['phase']=='transition_to_clear'),
                    'before_recovery':self.recovery,'primary_end':self.end}
        curves=[];processed=0
        def sample(name,stamp):
            snapshots[name]={m:metrics(vm,labels,self.profile.classes) for m,vm in maps.items()}
            curves.append({'sim_sec':stamp,'phase':name,'methods':snapshots[name]})
        for e in self.primary:
            t=e['processed_sim_sec']
            for name,boundary in boundaries.items():
                if name not in snapshots and t>=boundary:sample(name,boundary)
            if not recovering and t>=self.recovery:
                recovery_initial={m:{k:int(np.argmax(vm.get_probabilities(k))) if k in vm.voxels else -1 for k in labels} for m,vm in maps.items()}
                recovering=True
            if e['event']=='prune':
                for vm in maps.values():
                    vm.prune(e['now_sec'],dynamic_class_ids=self.profile.dynamic_ids,dynamic_ttl_sec=self.parameters['dynamic_voxel_ttl_sec'],stale_ttl_sec=self.parameters['voxel_ttl_sec'],center=e['center'],max_distance_m=self.parameters['voxel_prune_radius_m'],max_count=self.parameters['voxel_max_count'])
                if recovering:
                    for m, vm in maps.items():
                        for key, tracker in trackers[m].items():
                            tracker.set_prediction(int(vm.get_probabilities(key).argmax()) if key in vm.voxels else -1)
                continue
            frame=read_frame(self.trace,e,self.profile.K)
            for m,vm in maps.items():
                vm.update(**frame,timestamp_sec=e['observation_ns']/1e9,source_id=tuple(e['source_id']))
                cum[m]+=sum(v[0] for v in vm.last_effective_updates.values())
            for key,ids in voxel_groups(frame,self.parameters['voxel_size']).items():
                if key not in labels:continue
                source=tuple(e['source_id'])
                local=subset(frame,ids);r=np.clip(local['reliability'],0,1)
                if r.sum()<=1e-9:continue
                p=VoxelMap.softmax(local['logits']);p=(p*r[:,None]).sum(axis=0)/r.sum()
                if source not in seen[key]:
                    seen[key].add(source)
                    observations[key].append({'event':e,'frame':local,'input_correct':int(p.argmax())==labels[key]})
                    quality.append({'frame':e['file'],'phase':self.phase(t),'voxel_x':key[0],'voxel_y':key[1],'voxel_z':key[2],
                                    'class':self.profile.classes[labels[key]],'points':len(ids),'quality':float(r.mean()),
                                    'input_correct':int(p.argmax())==labels[key],'input_reference_probability':float(p[labels[key]]),
                                    'input_max_probability':float(p.max()),'input_prediction':self.profile.classes[int(p.argmax())]})
                if recovering:
                    for m,vm in maps.items():
                        if key in vm.last_effective_updates:
                            trackers[m][key].observe(source,p,int(vm.get_probabilities(key).argmax()),t)
            processed+=1
            if processed%25==0:
                print(f'Six-method matched replay: {processed}/{len(self.observations)}',flush=True)
                curves.append({'sim_sec':t,'phase':self.phase(t),'methods':{m:metrics(vm,labels,self.profile.classes) for m,vm in maps.items()}})
        if not recovering:
            recovery_initial = {m: {k: int(vm.get_probabilities(k).argmax()) if k in vm.voxels else -1
                                    for k in labels} for m, vm in maps.items()}
        for name, boundary in boundaries.items():
            if name not in snapshots:
                sample(name, boundary)
        for m, vm in maps.items():
            for key, tracker in trackers[m].items():
                tracker.set_prediction(int(vm.get_probabilities(key).argmax()) if key in vm.voxels else -1)
        sample('primary_end',self.end)
        quality_summary, _ = quality_audit(
            observations, labels, self.profile.classes, self.specification['quality_bin_edges'])
        for class_name, summary in quality_summary.items():
            summary['observations'] = summary['frame_voxel_observations']
            summary['phases'] = {}
            for phase in ('clear_1', 'oblique', 'clear_2'):
                rows = [v for v in quality if v['class'] == class_name and v['phase'] == phase]
                summary['phases'][phase] = {
                    'observations': len(rows),
                    'input_agreement': float(np.mean([v['input_correct'] for v in rows])) if rows else None,
                    'mean_quality': float(np.mean([v['quality'] for v in rows])) if rows else None,
                }
        recovery_rows=[]
        for m in METHODS:
            for key,tracker in trackers[m].items():
                recovery_rows.append({'method':m,'voxel_x':key[0],'voxel_y':key[1],'voxel_z':key[2],'class':self.profile.classes[labels[key]],
                    'initial_wrong':recovery_initial[m][key]>=0 and recovery_initial[m][key]!=labels[key],
                    'initial_covered':recovery_initial[m][key]>=0,'eligible':tracker.eligible,'distinct_recovery_sources':len(tracker.seen),
                    'correct_recovery_inputs':tracker.correct_inputs,'max_correct_input_streak':tracker.max_input_streak,
                    'first_correct_source':tracker.first_correct,'first_stable_source':tracker.first_stable,
                    'stable_at_end':tracker.stable_at_end,'final_correct':key in maps[m].voxels and int(maps[m].get_probabilities(key).argmax())==labels[key],
                    'ever_reverted':tracker.reverted})
        recovery={m:recovery_summary([r for r in recovery_rows if r['method']==m]) for m in METHODS}
        pair_common={}
        for other in ['old_quality','source_frame_average','quality_frame_average']:
            rows_by_m={m:{(r['voxel_x'],r['voxel_y'],r['voxel_z']):r for r in recovery_rows if r['method']==m and r['initial_wrong'] and r['eligible']} for m in ['full',other]}
            common=set(rows_by_m['full'])&set(rows_by_m[other])
            pair_common[other]={m:recovery_summary([rows_by_m[m][k] for k in common]) for m in rows_by_m}
        cases,counts=find_cases(observations,labels,self.specification);stress_rows=[];stress_curves=[];provenance=[]
        settings=[('duplicates',n,n,.2,1.) for n in self.specification['duplicate_counts']]+[('gap',g,1,g,1.) for g in self.specification['gap_seconds']]+[('density',f,1,.2,f) for f in self.specification['point_fractions']]
        for i,case in enumerate(cases):
            identity={'case':i,'voxel_x':int(case['key'][0]),'voxel_y':int(case['key'][1]),'voxel_z':int(case['key'][2]),'class':self.profile.classes[case['label']],'direction':case['direction']}
            provenance.append({**identity,'prefix':[v['event']['file'] for v in case['prefix']],'second':case['second']['event']['file'],'followups':[v['event']['file'] for v in case['suffix']]})
            for family,level,repeat,gap,fraction in settings:
                rows,cs=controlled_trial(case,self.parameters,repeat,gap,fraction,self.specification['seed']+i)
                stress_rows.extend({**identity,'family':family,'level':level,**r} for r in rows)
                stress_curves.extend({**identity,'family':family,'level':level,**r} for r in cs)
            if (i+1)%20==0:print(f'Labeled controlled cases: {i+1}/{len(cases)}',flush=True)
        sensitivity={str(d):{m:metrics(vm,{k:v for k,v in labels.items() if distances[k]<=d},self.profile.classes) for m,vm in maps.items()} for d in self.specification['reference_distance_subsets_m']}
        result={'input':str(self.run),'frames':len(self.observations),'primary_window':[self.start,self.end],
                'recovery_start':self.recovery,'recovery_boundary_inferred':self.recovery_inferred,'method_order':list(METHODS),
                'recorded_prediction_inputs_modified':False,'label_predictions_used':False,'legacy_range_compensation_requested':bool(self.compensation),
                'reference':json.loads((self.output/'reference_metadata.json').read_text()),'snapshots':snapshots,
                'cumulative_pre_cap_injected':cum,'quality_audit':quality_summary,'natural_recovery':recovery,
                'common_initially_wrong_recovery':pair_common,'case_selection':counts,'controlled_case_count':len(cases),
                'stress':stress_summary(stress_rows),'stricter_distance_sensitivity':sensitivity,
                'strict_full_scene_semantic_gt':False,'independent_recordings':1,'navigation_evaluated':False,
                'specification':self.specification,'phases':self.phases,'scope':'single-record matched offline validation against independently constructed partial geometry reference'}
        write_rows(self.output/'quality_observations.csv.gz',quality);write_rows(self.output/'natural_recovery.csv',recovery_rows)
        write_rows(self.output/'stress_trials.csv.gz',stress_rows);write_rows(self.output/'stress_curves.csv.gz',stress_curves)
        write_rows(self.output/'stress_summary.csv',result['stress'])
        (self.output/'case_provenance.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2)+'\n')
        (self.output/'natural_curves.json').write_text(json.dumps(curves,ensure_ascii=False,indent=2)+'\n')
        return result


def validation_checks(result):
    """Check this run's computational consistency, never assert method efficacy."""
    reference = result['reference']
    checks = {
        'reference_predictions_not_used': reference['predictions_used_for_labels'] is False,
        'prediction_inputs_unchanged': result['recorded_prediction_inputs_modified'] is False,
        'reference_count_matches_final_metrics': all(
            row['reference'] == reference['valid_candidate_voxels']
            for row in result['snapshots']['primary_end'].values()),
        'all_requested_methods_present': set(result['snapshots']['primary_end']) == set(METHODS),
        'frame_count_matches_reference': result['frames'] == reference['source_identity']['accepted_frames'],
        'sensor_to_map_roundtrip_within_1e_4_m': (
            reference['max_sensor_to_map_roundtrip_m'] is None
            or reference['max_sensor_to_map_roundtrip_m'] < 1e-4),
    }
    return {
        'passed': all(checks.values()), 'checks': checks,
        'efficacy_metrics_available': reference['valid_candidate_voxels'] > 0,
        'scope': 'Computational consistency of this run only; not method efficacy or sensor acceptance',
    }


def run_validation(validation):
    """Own one empty output directory and publish completed status only at the end."""
    output = validation.output
    if output.exists() and any(output.iterdir()):
        raise ValueError('Existing outputs are preserved; choose an empty output directory')
    output.mkdir(parents=True, exist_ok=True)
    status = {
        'status': 'running', 'input': str(validation.run),
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'scope': 'Offline evaluation pipeline; physical sensor acceptance is separate',
    }
    write_json(output / 'validation_status.json', status)
    write_json(output / 'validation_checks.json', {'passed': False, 'status': 'incomplete'})
    try:
        labels, distances = validation.prepare_reference()
        result = validation.benchmark(labels, distances)
        checks = validation_checks(result)
        if not checks['passed']:
            write_json(output / 'validation_checks.json', checks)
            raise ValueError('Validation consistency checks failed')
        write_json(output / 'validation_summary.json', result)
        from semantic_mapping.offline.report_quality_budget import render_result
        render_result(result, output)
        write_json(output / 'validation_checks.json', checks)
        status.update(status='completed', finished_utc=datetime.now(timezone.utc).isoformat())
        write_json(output / 'validation_status.json', status)
        print('VALIDATION_COMPLETE', output, flush=True)
        return result
    except BaseException as error:
        status.update(status='failed', error=f'{type(error).__name__}: {error}',
                      finished_utc=datetime.now(timezone.utc).isoformat())
        write_json(output / 'validation_status.json', status)
        write_json(output / 'validation_checks.json', {
            'passed': False, 'status': 'failed', 'error': status['error'],
            'scope': 'This run did not complete; partial outputs are diagnostic only',
        })
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True,
                        help='New or empty directory; previous outputs are never overwritten')
    parser.add_argument('--phases', type=Path, required=True,
                        help='JSON phase array or inspection summary containing phases; inferred flags are retained')
    parser.add_argument('--roi', type=float, nargs=6, required=True,
                        metavar=('X_MIN', 'Y_MIN', 'Z_MIN', 'X_MAX', 'Y_MAX', 'Z_MAX'))
    parser.add_argument('--specification', type=Path,
                        default=Path(__file__).resolve().parents[2] / 'config/benchmark/fusion_feasibility.json')
    parser.add_argument('--reference-range-compensation-m', type=float, default=0.,
                        help='Evaluation-only historical bias correction; fixed/new sensors use default zero')
    parser.add_argument('--surface-tolerance-m', type=float, default=.03)
    parser.add_argument('--different-class-margin-m', type=float, default=.02)
    parser.add_argument('--diagnostic-frames', type=int, nargs='*', default=(),
                        help='Recorded frame indices for RGB overlays; default evenly samples available diagnostic pairs')
    args = parser.parse_args(argv)
    phases = json.loads(args.phases.read_text())
    if isinstance(phases, dict):
        phases = phases['phases']
    validation = Validation(
        args.run, args.output, phases, args.roi,
        json.loads(args.specification.read_text()),
        compensation=args.reference_range_compensation_m,
        tolerance=args.surface_tolerance_m, margin=args.different_class_margin_m,
        diagnostic_frames=args.diagnostic_frames)
    run_validation(validation)


if __name__ == '__main__':
    main()
