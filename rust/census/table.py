"""The census's rows by kind: `python3 -I table.py DIR` (DIR the one CENSUS named)."""
import sys, collections
Q = {'inverse, cold': 'Surface::inverse, cold', 'inverse': 'Surface::inverse, in sequence',
     'inverse_near': 'Surface::inverse_near', 'Located::uv': 'Located::uv',
     'Curve::inverse': 'Curve::inverse (the whole curve)', 'Located::nearest': 'Located::nearest (an edge)'}
rows = collections.defaultdict(lambda: collections.defaultdict(lambda: [set(), 0, 0, 0, 0, 0, 0., 0., '', 0]))
for line in open(sys.argv[1] + '/rows.tsv'):
    c = line.rstrip('\n').split('\t')
    q, kind, key, group, size, n, miss, past, worst, frac, short, blind, none, test, at, six = c
    e = rows[Q.get(q, q)][kind]
    e[0].add(key); e[1] += int(n); e[2] += int(miss); e[3] += int(six); e[4] += int(past); e[5] += int(blind); e[9] += int(none)
    if float(frac) > e[7]: e[6], e[7], e[8] = float(worst), float(frac), test
for q in sorted(rows):
    print(f'\n## {q}\n')
    print('| kind | things | feet | off > 1e-9 | off > 1e-6 | off > 1e-3 | worst, of its size | worst, length | scan worse | in |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for k, e in sorted(rows[q].items(), key=lambda x: (-x[1][2] / x[1][1], x[0])):
        w = (f'{e[7]:.1e}', f'{e[6]:.1e}', '`' + e[8] + '`') if e[2] else ('', '', '')
        print(f'| {k} | {len(e[0])} | {e[1]} | {e[2]} | {e[3]} | {e[4]} | {w[0]} | {w[1]} | {e[5]} | {w[2]} |')
