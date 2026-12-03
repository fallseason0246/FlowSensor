#!/usr/bin/env bash
# cold: CH=0; LINE=16
# hot : CH=1; LINE=26
DUTY=${1:-80}; T=${2:-60}; CH=0; LINE=16    # CH: 0 = GPIO12，1 = GPIO13
P=/sys/class/pwm/pwmchip0/pwm$CH
[ -d $P ] || echo $CH > /sys/class/pwm/pwmchip0/export; sleep 0.2
echo 0 > $P/enable
echo 50000 > $P/period; echo $((50000*DUTY/100)) > $P/duty_cycle    # 20 kHz

(sleep 1; echo 1 > $P/enable; sleep $T; echo 0 > $P/enable) &      # 1 s 后开泵，运行 T 秒后停泵
trap "kill $! 2>/dev/null; echo 0 > $P/enable" EXIT                # 按 q / Ctrl-C / 出错时也停泵
python3 count_pulse.py $((T+3)) --sensor cold --bias disabled       # 计数 T+3 秒：开泵前 1 s + 泵运行 T + 停泵后 2 s