#!/usr/bin/env python3
"""G1/G3/G4/G5 planning benchmark through planner_server's ComputePathToPose (one JSON per call).
  bench_plan.py --env A --planners ASEMRA,NAVFN --queries q1,q2,q3 --runs 30 --out raw/G1
  bench_plan.py --env B --planners ASEMRA --variant no_seed --param use_astar_seed=false --out raw/G4 ...
Output: <out>/<env>/<planner or variant>/<q>_run<k>.json   (EMRA family: the plugin's own JSON + env/query/run/variant;
built-in planners: the nav_msgs/Path in the same format, null where a field does not apply).
Before each EMRA-family call the script sets random_seed = run index (so seeds 1..N), after the last run the original
parameters are restored."""
import argparse, glob, json, math, os, shutil, sys, time
import rclpy, yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node

EMRA_FAMILY = {'ASEMRA', 'MRA', 'PSO', 'GWO', 'WOA', 'EMRA_RAND', 'SEED_ONLY'}
ROOT = os.path.expanduser('~/emra_results')

class Bench(Node):
    def __init__(self):
        super().__init__('bench_plan')
        self.ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.node_name = '/planner_server'
        self._pclients = {}

    def _call(self, cli, req, timeout=10.0):
        f = cli.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=timeout); return f.result()

    def _cli(self, node):
        if node not in self._pclients:
            self._pclients[node] = (self.create_client(SetParameters, f'{node}/set_parameters'), self.create_client(GetParameters, f'{node}/get_parameters'))
        return self._pclients[node]

    def get_param(self, name, node='/planner_server'):
        r = self._call(self._cli(node)[1], GetParameters.Request(names=[name])); v = r.values[0]
        return {ParameterType.PARAMETER_BOOL: v.bool_value, ParameterType.PARAMETER_INTEGER: v.integer_value, ParameterType.PARAMETER_DOUBLE: v.double_value,
                ParameterType.PARAMETER_STRING: v.string_value}.get(v.type), v.type

    def set_param(self, name, value, node='/planner_server'):
        cur, typ = self.get_param(name, node)
        pv = ParameterValue(type=typ)
        if typ == ParameterType.PARAMETER_BOOL: pv.bool_value = str(value).lower() in ('1', 'true', 'yes')
        elif typ == ParameterType.PARAMETER_INTEGER: pv.integer_value = int(float(value))
        elif typ == ParameterType.PARAMETER_DOUBLE: pv.double_value = float(value)
        elif typ == ParameterType.PARAMETER_STRING: pv.string_value = str(value)
        else: raise RuntimeError(f'cannot set {name} (type {typ}) - not declared?')
        r = self._call(self._cli(node)[0], SetParameters.Request(parameters=[Parameter(name=name, value=pv)]))
        if not r.results[0].successful: raise RuntimeError(f'set {name}={value} failed: {r.results[0].reason}')
        return cur

    def plan(self, start, goal, pid):
        g = ComputePathToPose.Goal(); g.planner_id = pid; g.use_start = True
        for ps, (x, y, yaw) in ((g.start, start), (g.goal, goal)):
            ps.header.frame_id = 'map'; ps.pose.position.x = x; ps.pose.position.y = y
            ps.pose.orientation.z = math.sin(yaw / 2); ps.pose.orientation.w = math.cos(yaw / 2)
        t0 = time.perf_counter()
        f = self.ac.send_goal_async(g); rclpy.spin_until_future_complete(self, f, timeout_sec=15)
        gh = f.result()
        if gh is None or not gh.accepted: return None, (time.perf_counter() - t0) * 1e3
        r = gh.get_result_async(); rclpy.spin_until_future_complete(self, r, timeout_sec=30)
        return r.result(), (time.perf_counter() - t0) * 1e3

def path_json(res, ms, pid, env, q, k):
    pts = [[round(p.pose.position.x, 4), round(p.pose.position.y, 4)] for p in res.result.path.poses] if res else []
    ok = bool(res) and res.result.error_code == 0 and len(pts) > 1
    pt = (res.result.planning_time.sec + res.result.planning_time.nanosec * 1e-9) * 1e3 if res else None
    return {'planner': pid, 'env': env, 'query': q, 'run': k, 'seed': None, 'success': ok, 'fallback_used': None,
            'time_total_ms': pt, 'time_action_ms': ms, 'time_astar_ms': None, 'time_voronoi_ms': None, 'iterations': None,
            'best_fitness_history': None, 'cost_terms_seed': None, 'cost_terms_final': None, 'control_points': None, 'seed_path': None,
            'final_path': pts if ok else [], 'error_code': res.result.error_code if res else -1, 'params': None}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--env', required=True); ap.add_argument('--planners', required=True)
    ap.add_argument('--queries', default='q1,q2,q3'); ap.add_argument('--runs', type=int, default=30)
    ap.add_argument('--out', default='raw/G1'); ap.add_argument('--variant', default='')
    ap.add_argument('--param', action='append', default=[], help='key=value applied to every selected EMRA-family planner')
    ap.add_argument('--first-seed', type=int, default=1)
    ap.add_argument('--costmap-param', action='append', default=[], help='key=value on /global_costmap/global_costmap (restored afterwards)')
    a = ap.parse_args()
    Q = yaml.safe_load(open(f'{ROOT}/env_{a.env}/queries.yaml'))
    rclpy.init(); n = Bench()
    if not n.ac.wait_for_server(timeout_sec=20): sys.exit('compute_path_to_pose not available')
    cm_saved = {}
    for kv in a.costmap_param:
        k, v = kv.split('=', 1); cm_saved[k] = n.set_param(k, v, '/global_costmap/global_costmap')
    if cm_saved:
        t0 = time.time()
        while time.time() - t0 < 4: rclpy.spin_once(n, timeout_sec=0.1)      # let the costmap re-inflate (1 Hz update)
    for pid in a.planners.split(','):
        fam = pid in EMRA_FAMILY
        name = a.variant or pid
        outdir = f'{ROOT}/{a.out}/{a.env}/{name}'; os.makedirs(outdir, exist_ok=True)
        tmp = f'{ROOT}/run/plugin_logs/{a.env}_{pid}'; shutil.rmtree(tmp, ignore_errors=True); os.makedirs(tmp)
        saved = {}
        if fam:
            for kv in a.param:
                k, v = kv.split('=', 1); saved[k] = n.set_param(f'{pid}.{k}', v)
            n.set_param(f'{pid}.log_dir', tmp)
        for q in a.queries.split(','):
            s, g = Q[q]['start'], Q[q]['goal']
            for k in range(a.first_seed, a.first_seed + a.runs):
                if fam: n.set_param(f'{pid}.random_seed', k)
                for f in glob.glob(tmp + '/*.json'): os.remove(f)
                res, ms = n.plan(s, g, pid)
                rec = path_json(res, ms, pid, a.env, q, k)
                files = sorted(glob.glob(tmp + '/*.json'))
                if fam and files:
                    rec2 = json.load(open(files[-1])); rec2.update({'planner': pid, 'env': a.env, 'query': q, 'run': k, 'time_action_ms': ms, 'variant': name})
                    rec2['error_code'] = rec['error_code']; rec2['success'] = bool(rec['success']) and rec2.get('success', False); rec = rec2
                    if not rec['success'] and 'final_path' not in rec: rec['final_path'] = []
                rec['variant'] = name
                json.dump(rec, open(f'{outdir}/{q}_run{k}.json', 'w'))
            print(f'{a.env} {name} {q}: done', flush=True)
        if fam:
            n.set_param(f'{pid}.log_dir', '')
            for k, v in saved.items(): n.set_param(f'{pid}.{k}', v)
    for k, v in cm_saved.items(): n.set_param(k, v, '/global_costmap/global_costmap')
    rclpy.shutdown()

if __name__ == '__main__':
    main()
