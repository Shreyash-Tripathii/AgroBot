FOUR SCRIPTS, RUN EACH ONE 5 TIMES  (on rpi2)
===========================================
  ~/trial_scripts/A_NAVFN.sh     Env A, NavFn planner
  ~/trial_scripts/A_ASEMRA.sh    Env A, AS-EMRA plugin
  ~/trial_scripts/B_NAVFN.sh     Env B, NavFn planner
  ~/trial_scripts/B_ASEMRA.sh    Env B, AS-EMRA plugin
Do all of Env A (10 runs), then REARRANGE THE ARENA INTO ENV B, then all of Env B (10 runs).
Suggested order inside an environment (cancels drift): NAVFN, ASEMRA, ASEMRA, NAVFN, NAVFN, ASEMRA, ASEMRA, NAVFN, NAVFN, ASEMRA
(Env B: start with ASEMRA instead). Any order is fine - everything is recorded per run.

Each time you start a script it numbers the run itself (A_NAVFN_01, _02, ...). Before starting: put the robot on S1 (the script prints it), hand near the e-stop.
  Env A: S1 = x 3.10, y 2.44, facing WEST      goal = x -0.93, y 0.07
  Env B: S1 = x -0.54, y 1.27, facing EAST     goal = x 2.75, y 1.11
The script then: restarts autonomy (mode:=localization, use_emra false/true), the robot spins to localize, settles ~10 s, drives to the goal with the
default behaviour tree while recording, prints RESULT, lets you type  c  + Enter (10 s) if you saw a contact it missed, shuts autonomy down. Pick the robot up, run the next.

Results:  ~/trial_data/<ENV>_<PLUGIN>_<NN>/   and one line per run in ~/trial_data/progress.csv.   Progress:  python3 ~/trial_scripts/next_hint.py
Failures (contact, timeout, abort) still count as a run. If something outside the robot ruined a run (person walked in, robot placed wrongly, crash):
rm -r that folder and run the script again (it re-uses the number); tell Shreyash. "LOCALIZATION FAILED" = nothing recorded; check the position and run again.
NavFn = Nav2 stock NavFn (use_emra:=false); AS-EMRA = paper plugin (use_emra:=true, commit 6ff0d72).
