#!/bin/bash
# zip everything except the rosbags (raw/G6/**/bag) and run/ scratch; bags go to a cloud folder (link in NOTES.md)
cd ~; rm -f emra_results_handback.zip
zip -rq emra_results_handback.zip emra_results -x 'emra_results/run/*' -x 'emra_results/raw.zip' -x 'emra_results/raw/G6/*/*/*/bag/*' -x 'emra_results/raw/R1/*/*/*/bag/*' -x 'emra_results/raw/R1_rpi2_pull/*' -x 'emra_results/raw/R1_failed_attempts/*/bag/*' -x 'emra_results/raw/_*'
ls -la emra_results_handback.zip
