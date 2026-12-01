#!/usr/bin/env python3
"""Reduce paired trials to per-run physical metrics and per-snapshot, per-seed MPPI evidence."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
import yaml


def intervals(indices):
    for group in np.split(indices, np.flatnonzero(np.diff(indices) != 1)+1):
        yield int(group[0]), int(group[-1])


def occupied_rectangles(centers, resolution):
    """Merge adjacent occupied cells without adding area. Coordinates refer to cell centers."""
    centers = np.asarray(centers)
    origin = centers.min(axis=0)-resolution/2.
    cells = np.rint((centers-origin)/resolution-.5).astype(int)
    assert np.max(np.abs(origin+(cells+.5)*resolution-centers)) < 1e-5
    rows = {}
    for y in np.unique(cells[:,1]):
        for pair in intervals(np.unique(cells[cells[:,1] == y,0])):
            rows.setdefault(pair, []).append(y)
    for (left,right), ys in rows.items():
        for bottom,top in intervals(ys):
            corners = np.array([[left,bottom],[right+1,bottom],[right+1,top+1],[left,top+1]])
            yield origin+resolution*corners


def polygon_gaps(first, second):
    """Batched convex-polygon Euclidean gaps; contact and overlap give zero."""
    def edges(points):
        return np.roll(points, -1, axis=1)-points
    def point_edges(points, polygon):
        sides = edges(polygon)[:,None,:,:]
        offsets = points[:,:,None,:]-polygon[:,None,:,:]
        t = np.clip((offsets*sides).sum(-1)/(sides*sides).sum(-1), 0, 1)
        return np.sqrt(((offsets-t[:,:,:,None]*sides)**2).sum(-1).min(axis=(1,2)))
    separated = np.zeros(len(first), dtype=bool)
    for points in (first, second):
        for side in edges(points).transpose(1,0,2):
            normal = side[:,::-1]*[-1,1]
            a = (first*normal[:,None,:]).sum(-1)
            b = (second*normal[:,None,:]).sum(-1)
            separated |= (a.max(1)<b.min(1)) | (b.max(1)<a.min(1))
    return np.where(separated, np.minimum(point_edges(first,second),point_edges(second,first)), 0.)


def track(rows):
    a = np.asarray(rows)
    if np.any(np.diff(a[:,0]) < 0):
        raise ValueError('Non-monotonic pose timestamps')
    return a[np.r_[np.diff(a[:,0]) > 0, True]]


def geometry(trace, cfg, begin, end):
    robot = track(trace['robot'])
    people = [track(p) for p in trace['pedestrians'].values()]
    # Only interpolate between real observations, including for late-starting pedestrians.
    lo = max(begin, robot[0,0], *(p[0,0] for p in people))
    hi = min(end, robot[-1,0], *(p[-1,0] for p in people))
    if hi <= lo: raise ValueError('No shared ground-truth interval')
    t = np.linspace(lo,hi,int(np.ceil((hi-lo)/.01))+1)
    theta = (np.arange(8)+.5)*np.pi/4.
    octagon = np.column_stack((np.cos(theta),np.sin(theta)))/np.cos(np.pi/8.)
    outline = np.vstack((octagon*cfg['body_radius'],octagon*cfg['front_radius']+[cfg['cane_length'],0.]))
    outline = outline[ConvexHull(outline).vertices]
    angle = np.interp(t,robot[:,0],np.unwrap(robot[:,3]))
    c,s = np.cos(angle)[:,None],np.sin(angle)[:,None]
    hull = np.stack((c*outline[:,0]-s*outline[:,1],s*outline[:,0]+c*outline[:,1]), axis=-1)
    hull += np.array([np.interp(t,robot[:,0],robot[:,i]) for i in (1,2)]).T[:,None,:]
    box = np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*np.asarray(trace['pedestrian_size'])/2.
    gaps = [polygon_gaps(hull,box+np.array([np.interp(t,p[:,0],p[:,i]) for i in (1,2)]).T[:,None,:])
            for p in people]
    per_time = np.min(gaps,axis=0)
    nearest = int(np.argmin(per_time))
    gap = per_time[nearest]
    wall = min(polygon_gaps(hull,rect[None,:,:]).min()
               for rect in occupied_rectangles(trace['occupied'], trace['resolution']))
    return dict(ped_gap_m=gap, wall_gap_m=wall, collision=int(min(gap,wall)==0),
                closest_pedestrian_id=list(trace['pedestrians'])[int(np.argmin(np.array(gaps)[:,nearest]))],
                closest_at_s=t[nearest]-begin, contact_samples=np.count_nonzero(per_time==0),
                coverage_start_s=lo-begin, coverage_end_s=end-hi,
                robot_period_s=np.median(np.diff(robot[:,0])),
                pedestrian_period_s=np.median(np.diff(people[0][:,0])))


def stop_seconds(events, begin, end):
    duration = 0.
    for (stamp,reason), (following,_) in zip(events, events[1:]+[(end,'')]):
        if reason != 'OK': duration += max(0., min(end,following)-max(begin,stamp))
    return duration


def summarize(directory, row):
    report = json.loads((directory/'report.json').read_text())
    trace = json.loads((directory/'trace.json').read_text())
    cfg_bytes = (directory/'config.yaml').read_bytes()
    assert hashlib.sha256(cfg_bytes).hexdigest() == trace['config_sha256'] == report['config_sha256']
    config = yaml.safe_load(cfg_bytes)
    mpc = config['mpc']
    assert (row['seed'],row['passing'],row['margin'],row['comfort']) == (
        mpc['random_seed'],mpc['passing_mode_enable'],mpc['margin_cost_enable'],mpc[row.get('comfort_parameter', 'd_pedestrian_comfort')])
    begin = trace['goal']
    arrivals = trace['arrival']
    if not arrivals:  # rosout may be flushed after the final odometry callback.
        match = re.search(r'\[WARN\] \[[\d.]+, ([\d.]+)\]: \[MPC\] Reached final goal',
                          (directory/'ros.log').read_text(errors='replace'))
        if match: arrivals = [float(match.group(1))]
    end = arrivals[0] if arrivals else trace['robot'][-1][0]
    metrics = geometry(trace,config['human_cane'],begin,end)
    execution = [v for v in trace['execution'] if begin <= v[1] <= end and v[4]>0.]
    first_motion = execution[0][1] if execution else end
    completed = [v[1] for v in execution if abs(v[2]-v[3])<1e-9]
    robot = track(trace['robot'])
    # Heading is constant during each ideal-execution support phase. Read it at completion.
    epochs = np.array([begin]+completed)
    yaws = np.unwrap(robot[:,3])[np.abs(robot[:,0,None]-epochs).argmin(axis=0)]
    turns = np.diff(yaws)
    signs = np.sign(turns[np.abs(turns)>1e-8])
    stopped = stop_seconds(trace['stop_reasons'],begin,min(end,robot[-1,0]))
    active = stop_seconds(trace['stop_reasons'],first_motion,min(end,robot[-1,0]))
    transactions = [v for v in trace['transactions'] if begin<=v[1]<=end and v[16] is not None and v[16]>0]
    def latency(index, q):
        values = [v[index]*1000 for v in transactions if v[index] is not None]
        return np.percentile(values,q) if values else None
    # Failure reason 12 in planner3_transaction_v1 is DYNAMIC_DATA_INVALID.
    # Distinguish missing startup input from a rejection after a stamped observation.
    invalid_transactions = [v for v in trace['transactions'] if begin<=v[1]<=end and v[31]==12]
    expiries = sum('pedestrian_data=PLANNED_FRAME_EXPIRED' in s for stamp,s in trace['corridor_status'] if begin<=stamp<=end)
    return dict(**row, **metrics, config_sha256=trace['config_sha256'], arrived=int(bool(arrivals)),
                timed_out=int(not report['reached'] and not arrivals), navigation_s=end-begin, stop_s=stopped,
                stop_after_motion_s=active, weighted_checks=report['weighted_checks'], weighted_rejects=report['weighted_rejects'],
                grouped=report['grouped_iterations'] if row['passing'] else None,
                bilateral=(report['grouped_iterations']+report['sparse_bilateral_iterations']) if row['passing'] else None,
                iterations=report['passing_iterations'] if row['passing'] else None,
                grouped_median_ess=np.median(report['grouped_effective_samples']) if report['grouped_iterations'] else None,
                steering_change_rad=np.abs(np.diff(turns)).sum(), sign_flips=np.count_nonzero(np.diff(signs)),
                completed_steps=len(completed), expired_status_messages=expiries,
                invalid_before_first_frame=sum(not v[7] for v in invalid_transactions),
                invalid_with_stamped_frame=sum(bool(v[7]) for v in invalid_transactions),
                mppi_p50_ms=latency(16,50), mppi_p95_ms=latency(16,95),
                transaction_p50_ms=latency(19,50), transaction_p95_ms=latency(19,95))


def write_csv(path, rows):
    if rows:
        with path.open('w', newline='') as handle:
            fields = list(dict.fromkeys(key for row in rows for key in row))
            writer = csv.DictWriter(handle,fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    batch = parser.parse_args().batch
    trials, frozen, seen = [], [], set()
    for row in json.loads((batch/'manifest.json').read_text()):
        directory = batch/row['name']
        if row['capture']:
            for snapshot in sorted(directory.glob('*.rosbin')):
                digest = hashlib.sha256(snapshot.read_bytes()).hexdigest()
                if digest in seen: continue
                seen.add(digest)
                with snapshot.with_suffix('.csv').open() as handle:
                    for result in csv.DictReader(handle):
                        frozen.append(dict(scenario=row['scenario'],capture=snapshot.stem,sha256=digest,**result))
        elif (directory/'report.json').exists() and (directory/'trace.json').exists():
            trials.append(summarize(directory,row))
        else:
            trials.append(dict(**row, missing_metrics=True))
    # Compute differences within the same scene and MPPI seed before pooling.
    paired = []
    by_cell = {(r.get('comfort_parameter'),r['scenario'],r['seed'],r['margin'],r['passing'],r['comfort']):r for r in trials}
    for treated in trials:
        comparisons = []
        parameter = treated.get('comfort_parameter')
        default_comfort = .25 if parameter == 'd_corridor_comfort' else .35
        if treated['comfort'] != default_comfort:
            comparisons.append(('comfort',treated['margin'],treated['passing'],default_comfort))
        else:
            if treated['margin']: comparisons.append(('margin',False,treated['passing'],default_comfort))
            if treated['passing']: comparisons.append(('passing',treated['margin'],False,default_comfort))
        for effect, margin, passing, comfort in comparisons:
            control = by_cell.get((parameter,treated['scenario'],treated['seed'],margin,passing,comfort))
            if not control or control.get('missing_metrics') or treated.get('missing_metrics'): continue
            result = dict(effect=effect, scene=treated['scenario'], seed=treated['seed'],
                          control=control['name'], treated=treated['name'])
            for metric in ('ped_gap_m','wall_gap_m','arrived','stop_after_motion_s','navigation_s',
                           'steering_change_rad','mppi_p95_ms'):
                if treated[metric] is not None and control[metric] is not None:
                    result[metric+'_delta'] = treated[metric]-control[metric]
            if treated['weighted_checks'] and control['weighted_checks']:
                result['reject_fraction_delta'] = (treated['weighted_rejects']/treated['weighted_checks'] -
                                                   control['weighted_rejects']/control['weighted_checks'])
            paired.append(result)
    write_csv(batch/'paired.csv',paired)
    write_csv(batch/'closed_loop.csv',trials)
    write_csv(batch/'frozen.csv',frozen)


if __name__ == '__main__':
    main()
