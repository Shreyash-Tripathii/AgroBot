"""Tiny pandas-free helpers: rows are lists of dicts."""
import csv, math
import numpy as np

def write_csv(path, rows, cols=None, fmt='%.4g'):
    cols = cols or list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(cols)
        for r in rows:
            w.writerow([('' if (isinstance(v, float) and math.isnan(v)) else (fmt % v if isinstance(v, float) else v)) for v in (r.get(c, '') for c in cols)])

def group(rows, *keys):
    out = {}
    for r in rows: out.setdefault(tuple(r[k] for k in keys), []).append(r)
    return out

def vals(rows, key):
    return np.array([r[key] for r in rows if key in r and r[key] is not None and not (isinstance(r[key], float) and math.isnan(r[key]))], float)

def mean(v): return float(np.mean(v)) if len(v) else float('nan')
def std(v): return float(np.std(v, ddof=1)) if len(v) > 1 else float('nan')
def pct(v, q): return float(np.percentile(v, q)) if len(v) else float('nan')
