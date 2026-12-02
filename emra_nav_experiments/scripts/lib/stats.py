"""Summary statistics and tests of Section 5 (unit tested in test/test_metrics.py)."""
import math

import numpy as np
from scipy import stats as S


def summary(v):
    v = np.array([x for x in v if x is not None and not (isinstance(x, float) and not math.isfinite(x))], float)
    if not len(v):
        return dict(mean=None, std=None, median=None, iqr=None, n=0)
    return dict(mean=float(v.mean()), std=float(v.std(ddof=1)) if len(v) > 1 else 0.0, median=float(np.median(v)),
                iqr=float(np.subtract(*np.percentile(v, [75, 25]))), n=int(len(v)))


def wilson(k, n, z=1.959964):
    if n == 0:
        return (None, None)
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def holm(ps):
    ps = list(ps)
    order = sorted(range(len(ps)), key=lambda i: ps[i])
    out, run = [None] * len(ps), 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, ps[i] * (len(ps) - rank)))
        out[i] = run
    return out


def rank_biserial(a, b):
    """Matched-pairs rank-biserial correlation of a - b (positive: a larger)."""
    d = np.asarray(a, float) - np.asarray(b, float)
    d = d[d != 0]
    if not len(d):
        return 0.0
    r = S.rankdata(np.abs(d))
    return float((r[d > 0].sum() - r[d < 0].sum()) / r.sum())


def wilcoxon_p(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    if len(d) < 3 or np.all(d == 0):
        return float('nan'), 1.0
    r = S.wilcoxon(a, b)
    return float(r.statistic), float(r.pvalue)


def mcnemar(a, b):
    """Exact McNemar test on paired booleans."""
    n01 = sum(1 for x, y in zip(a, b) if not x and y)
    n10 = sum(1 for x, y in zip(a, b) if x and not y)
    if n01 + n10 == 0:
        return 0.0, 1.0
    return float(min(n01, n10)), float(S.binomtest(min(n01, n10), n01 + n10, 0.5).pvalue)


def fisher(k1, n1, k2, n2):
    r = S.fisher_exact([[k1, n1 - k1], [k2, n2 - k2]])
    return float(r[0]), float(r[1])


def paired_tests(blocks, conditions, ref, metric):
    """blocks: {block_key: {condition: value}}. Friedman over the blocks complete for all conditions, then Wilcoxon of
    `ref` against every other condition (blocks complete for that pair), Holm corrected. Returns rows."""
    rows = []
    full = [b for b in blocks.values() if all(b.get(c) is not None for c in conditions)]
    if len(conditions) >= 3 and len(full) >= 3:
        cols = [[b[c] for b in full] for c in conditions]
        if len({v for col in cols for v in col}) > 1:
            r = S.friedmanchisquare(*cols)
            rows.append(dict(metric=metric, test='friedman', comparison='/'.join(conditions), statistic=float(r.statistic),
                             p=float(r.pvalue), p_holm=None, effect_size=None, n=len(full)))
    pair = []
    for c in conditions:
        if c == ref:
            continue
        pr = [(b[ref], b[c]) for b in blocks.values() if b.get(ref) is not None and b.get(c) is not None]
        if len(pr) < 3:
            continue
        a, o = zip(*pr)
        st, p = wilcoxon_p(a, o)
        pair.append(dict(metric=metric, test='wilcoxon', comparison=f'{ref} vs {c}', statistic=st, p=p,
                         effect_size=rank_biserial(a, o), n=len(pr)))
    for row, ph in zip(pair, holm([r['p'] for r in pair])):
        row['p_holm'] = ph
    return rows + pair


def success_tests(blocks, conditions, ref, metric, paired=True):
    pair = []
    for c in conditions:
        if c == ref:
            continue
        if paired:
            pr = [(b[ref], b[c]) for b in blocks.values() if b.get(ref) is not None and b.get(c) is not None]
            if not pr:
                continue
            a, o = zip(*pr)
            st, p = mcnemar(a, o)
            n, eff = len(pr), (sum(a) - sum(o)) / len(pr)
            test = 'mcnemar'
        else:
            a = [b[ref] for b in blocks.values() if b.get(ref) is not None]
            o = [b[c] for b in blocks.values() if b.get(c) is not None]
            if not a or not o:
                continue
            st, p = fisher(sum(a), len(a), sum(o), len(o))
            n, eff, test = len(a) + len(o), sum(a) / len(a) - sum(o) / len(o), 'fisher'
        pair.append(dict(metric=metric, test=test, comparison=f'{ref} vs {c}', statistic=st, p=p, effect_size=eff, n=n))
    for row, ph in zip(pair, holm([r['p'] for r in pair])):
        row['p_holm'] = ph
    return pair
