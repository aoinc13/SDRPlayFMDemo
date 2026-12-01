# Some tips for debugging 

# change pid

ps -o pid,state,etime,command -p 16401
sudo sample sdrplay_apiService 10 -file ~/sdrplay_service_sample_during_stall.txt
sudo log show --last 20m --info --debug --predicate 'process == "sdrplay_apiService"' > ~/sdrplay_service_full.log

system_profiler > system_profiler.txt
uptime now



## What to capture at the moment of the stall. Before pressing Ctrl-C, run these in a second terminal:

ioreg -p IOUSB -l | grep -i -B2 -A8 rsp
system_profiler SPUSBDataType | grep -i -B2 -A12 rsp
log show --last 10m --info --predicate 'process == "kernel" AND eventMessage CONTAINS[c] "usb"'
log show --last 10m --info --predicate 'process CONTAINS[c] "sdrplay"'

# --bulk caused problems. try without the flag
python3 rsp1b_fm_demo.py --minimal --bulk --debug --freq 105.1e6 --seconds 3600

system_profiler SPUSBDataType 2>/dev/null

## sdrplay_apiService: ... libusbDriverCallback: Warning: libusbDriverCallback() transfer overflow ... 196608 ...
