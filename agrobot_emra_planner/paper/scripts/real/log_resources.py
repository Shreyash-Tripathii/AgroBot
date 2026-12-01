#!/usr/bin/env python3
"""CPU % (of one core) and RSS of planner_server at 10 Hz -> raw/R3/<env>_<planner>_t<N>.csv.  Use as a library (ResourceLogger) or CLI."""
import os, subprocess, sys, threading, time
ROOT = os.path.expanduser('~/emra_results')
def pid_of(name='planner_server'):
    try: return int(subprocess.check_output(['pgrep', '-x', name]).split()[0])
    except Exception: return None
class ResourceLogger:
    def __init__(self, path): self.path = path; self._stop = threading.Event(); self.t = None
    def start(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True); self.t = threading.Thread(target=self._run, daemon=True); self.t.start()
    def _run(self):
        pid = pid_of(); hz = os.sysconf('SC_CLK_TCK'); page = os.sysconf('SC_PAGE_SIZE')
        with open(self.path, 'w') as f:
            f.write('t,cpu_percent,rss_mb\n'); last = None
            while not self._stop.is_set() and pid:
                try:
                    st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split(); cpu = (int(st[11]) + int(st[12])) / hz; rss = int(open(f'/proc/{pid}/statm').read().split()[1]) * page / 1e6
                except OSError: break
                now = time.time()
                if last: f.write(f'{now:.3f},{100 * (cpu - last[1]) / (now - last[0]):.1f},{rss:.1f}\n')
                last = (now, cpu); time.sleep(0.1)
    def stop(self):
        self._stop.set()
        if self.t: self.t.join(timeout=2)
if __name__ == '__main__':
    env, pl, n, sec = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 30
    r = ResourceLogger(f'{ROOT}/raw/R3/{env}_{pl}_t{n}.csv'); r.start(); time.sleep(sec); r.stop()
