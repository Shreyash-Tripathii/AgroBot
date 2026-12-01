#!/usr/bin/env python3
"""progress of the 4 combinations (5 runs each) and what is still missing"""
import glob, json, os
D = os.path.expanduser('~/trial_data'); tot = 0
for env in 'AB':
    for pl in ('NAVFN', 'ASEMRA'):
        runs = sorted(glob.glob(f'{D}/{env}_{pl}_*/result.json')); tot += min(len(runs), 5)
        ok = sum(json.load(open(f))['success'] for f in runs)
        print(f"Env {env} {pl:6s}: {len(runs)}/5 runs done ({ok} successful)")
print(f'overall {tot}/20')
if all(len(glob.glob(f'{D}/A_{p}_*/result.json')) >= 5 for p in ('NAVFN', 'ASEMRA')) and not glob.glob(f'{D}/B_*/result.json'):
    print('\n*** ENV A IS FINISHED (both plugins 5/5). REARRANGE THE ARENA INTO ENV B before running the B scripts. ***')
