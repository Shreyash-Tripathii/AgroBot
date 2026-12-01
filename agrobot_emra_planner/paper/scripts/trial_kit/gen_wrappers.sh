#!/bin/bash
cd ~/trial_scripts; rm -f [AB]_[NA]*_[0-9][0-9].sh
for e in A B; do for p in NAVFN ASEMRA; do printf '#!/bin/bash\nexec ~/trial_scripts/run_trial.sh %s %s\n' $e $p > ${e}_${p}.sh; chmod +x ${e}_${p}.sh; done; done
ls [AB]_*.sh
