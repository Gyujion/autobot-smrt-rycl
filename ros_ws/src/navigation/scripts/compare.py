#!/usr/bin/env python3
"""Summarise patrol.py CSVs by tag (e.g. rpp vs mppi): one table row per tag.

    python3 compare.py runs/patrol_*.csv [--md]

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/compare.py. Plain Python, no ROS. Time, distance and
recoveries are averaged over the succeeded legs only, so a timed-out leg does not hide in the mean; success counts
all legs. --md prints a Markdown table (for the README / PR), otherwise plain columns.
"""
import argparse
import csv
from collections import defaultdict
from statistics import mean, pstdev

COLUMNS = ['tag', 'runs', 'legs', 'success', 'time s (mean ± sd)', 'distance m (mean)', 'recoveries / leg']


def summarise(rows):
    ok = [r for r in rows if r['result'] == 'SUCCEEDED']
    sec = [float(r['seconds']) for r in ok]
    return {
        'runs': len({r['run_id'] for r in rows}),
        'legs': len(rows),
        'success': f"{len(ok)}/{len(rows)} ({100 * len(ok) / len(rows):.0f} %)",
        'time s (mean ± sd)': f'{mean(sec):.1f} ± {pstdev(sec):.1f}' if sec else '-',
        'distance m (mean)': f"{mean(float(r['metres']) for r in ok):.2f}" if ok else '-',
        'recoveries / leg': f"{mean(int(r['recoveries']) for r in ok):.2f}" if ok else '-',
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('csvs', nargs='+')
    ap.add_argument('--md', action='store_true', help='Markdown table')
    args = ap.parse_args()

    by_tag = defaultdict(list)
    for path in args.csvs:
        with open(path, newline='') as f:
            for r in csv.DictReader(f):
                by_tag[r.get('tag') or '(none)'].append(r)

    table = [{'tag': tag, **summarise(rows)} for tag, rows in sorted(by_tag.items())]
    if args.md:
        print('| ' + ' | '.join(COLUMNS) + ' |')
        print('|' + '---|' * len(COLUMNS))
        for row in table:
            print('| ' + ' | '.join(str(row[c]) for c in COLUMNS) + ' |')
    else:
        widths = [max(len(c), *(len(str(row[c])) for row in table)) for c in COLUMNS]
        for row in [dict(zip(COLUMNS, COLUMNS)), *table]:
            print('  '.join(str(row[c]).ljust(w) for c, w in zip(COLUMNS, widths)))


if __name__ == '__main__':
    main()
