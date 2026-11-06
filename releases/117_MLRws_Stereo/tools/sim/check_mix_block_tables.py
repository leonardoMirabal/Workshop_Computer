"""Check that mix_block.c's filter tables (lpf_tanh, lpf_coef per rate)
are the same numbers as mlr.c's.  usage: check_mix_block_tables.py mlr.c mix_block.c [ref.c]
mlr.c keeps only lpf_coef now (the ladder runs in mix_block.c); the tanh
reference then comes from ref.c (test_mix_block.c's scalar copy)."""
import re, sys


def tables(path):
    src = open(path).read()
    out = {}
    m = re.search(r'lpf_tanh\[129\]\s*=\s*\{([^}]*)\}', src)
    if m:
        out['tanh'] = [int(x) for x in m.group(1).replace('\n', ' ').split(',') if x.strip()]
    else:  # mix_block.c: PK(lpf_tanh[i], lpf_tanh[i + 1]) pairs
        m = re.search(r'lpf_tanh_pk\[128\]\s*=\s*\{([^}]*)\}', src)
    if m and 'tanh' not in out:  # no match at all: no tanh here (mlr.c)
        pairs = [(int(a), int(b)) for a, b in re.findall(r'PK\((-?\d+),\s*(-?\d+)\)', m.group(1))]
        if len(pairs) != 128 or any(pairs[i][1] != pairs[i + 1][0] for i in range(127)):
            return {}
        out['tanh'] = [a for a, _ in pairs] + [pairs[-1][1]]
        mx = re.search(r'#define LPF_TANH_MAX (\d+)', src)
        if not mx or int(mx.group(1)) != out['tanh'][-1]:
            return {}
    for rate, body in re.findall(r'MLR_SAMPLE_RATE_HZ == (\d+)u\s*\n[^{]*lpf_coef\[\w+\]\s*=\s*\{([^}]*)\}', src):
        out['coef' + rate] = [int(x) for x in body.split(',') if x.strip()]
    return out


a, b = tables(sys.argv[1]), tables(sys.argv[2])
if 'tanh' not in a and len(sys.argv) > 3:
    ref = tables(sys.argv[3])
    if 'tanh' in ref:
        a['tanh'] = ref['tanh']
if a != b or len(a) < 4:
    print('filter tables differ between', sys.argv[1], 'and', sys.argv[2])
    sys.exit(1)
print('filter tables match mlr.c (%s)' % ', '.join(sorted(a)))
