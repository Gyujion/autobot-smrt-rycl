#!/usr/bin/env python3
"""sim_vla_eval_summary.py : success rates of sim_vla_collect.py --ckpt evaluations, one row per run folder.

success  = the target reaches 8 mm into the pad band with its centre between the open pads (deeper is fine), and an
           upright one did not fall over (tilt < 30 deg); it may slide (Planner.wrapped, from 2026-12-07 afternoon)
           (runs before 2026-12-07 10:30 also required moved < 10 mm)
stopped  = the policy held still for 0.5 s (its handoff signal) before the time limit (--max-t, 10 s; 15 s in runs before it was recorded) (not an adapter stop)
rejected = the robot's adapter refused a chunk (step > 0.1 rad, joint limit, fingertip height): the episode ended there
strict   = success and stopped
pushed   = the robot base moved > 5 mm (the arm pressed on the floor) / knocked = target moved > 10 mm
near1cm  = the fingertip ended within 10 mm of the teacher's end pose, the target moved < 10 mm and no adapter stop

  python3 sim_vla_eval_summary.py ~/autobot_data/sim_vla_v1/eval/v1_*
"""
import collections, glob, json, os, sys


def rows(run):
    for f in sorted(glob.glob(os.path.join(run, 'episodes', 'ep_*', 'meta.json'))):
        m = json.load(open(f)); s = m['sim']
        rejected = bool(s.get('adapter_reject'))
        stopped = s.get('stopped_s') is not None and s['stopped_s'] < (s.get('max_t') or 15.0) - 0.1 and not rejected
        near = s.get('eef_err_mm') is not None and s['eef_err_mm'] <= 10 and s['obj_moved_mm'] < 10 and not rejected
        yield dict(ok=m['success'], stopped=stopped, rejected=rejected, near=near, strict=m['success'] and stopped, pushed=s['base_moved_mm'] > 5,
                   knocked=s['obj_moved_mm'] > 10, group=f"{s['cls']}-{'up' if s['mode'] == 'up' else 'lying'}")


def pct(r, k):
    return f"{100 * sum(x[k] for x in r) / len(r):3.0f}%" if r else '  - '


def main():
    runs = [r for a in sys.argv[1:] for r in sorted(glob.glob(os.path.expanduser(a))) if os.path.isdir(r)]
    groups = ['can-up', 'can-lying', 'bottle-up', 'bottle-lying', 'carton-up', 'carton-lying']
    print(f"{'run':16s} {'n':>3s}  success near1cm stopped strict rejected pushed knocked  | " + ' '.join(f'{g:>12s}' for g in groups))
    for run in runs:
        r = list(rows(run))
        by = collections.defaultdict(list)
        for x in r:
            by[x['group']].append(x)
        print(f"{os.path.basename(run):16s} {len(r):3d}  {pct(r, 'ok'):>7s} {pct(r, 'near'):>7s} {pct(r, 'stopped'):>7s} {pct(r, 'strict'):>6s} {pct(r, 'rejected'):>8s} "
              f"{pct(r, 'pushed'):>6s} {pct(r, 'knocked'):>7s}  | " + ' '.join(f"{pct(by[g], 'ok'):>12s}" for g in groups))


if __name__ == '__main__':
    main()
