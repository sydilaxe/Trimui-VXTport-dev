#!/bin/sh
# VXT Brick's launcher, run by MustardOS through mux_launch.sh. Keeps all four cores online at full speed while the
# app runs, and puts the governor back after.
APP=vxtbrick
cd "$(dirname "$0")" || exit 1

CPU=/sys/devices/system/cpu
gov_was=$(cat $CPU/cpu0/cpufreq/scaling_governor 2>/dev/null)
for c in 0 1 2 3; do
    [ -f $CPU/cpu$c/online ] && echo 1 > $CPU/cpu$c/online 2>/dev/null
done
echo performance > $CPU/cpu0/cpufreq/scaling_governor 2>/dev/null

# MustardOS's SETUP_APP has already put its own SDL2 first
export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:/usr/lib"

# Optional settings (remove the # to use one):
# export VX_OS=/path/to/update.zip  # Roland's OS update, if it is not in os/
# export VX_HELPERS=2          # threads that render voices beside the main one: 0 to 3, -1 for one thread in all
# export VX_BUFFER=512         # bigger audio buffers if it crackles
# export VX_AUDIO=internal     # always the speaker / headphones (default: a USB device when plugged in)
# export VX_JOYMAP=A=1,B=0     # another firmware's button numbers
# export VX_LOG=2              # performance log every second, and every button press

# MustardOS dims, mutes and sleeps after minutes without a press, also while you play a MIDI keyboard: not now.
RUN=/run/muos
coffee=
if [ -d $RUN ]; then
    echo $$ > $RUN/idle_game_inhibit
    [ -f $RUN/caffeine ] || { : > $RUN/caffeine; coffee=1; }
fi

[ "${SYSINFO:-1}" != 0 ] && [ -x ./sysinfo.sh ] && ./sysinfo.sh start "$APP"
./"$APP" > log.txt 2>&1
[ -d $RUN ] && rm -f $RUN/idle_game_inhibit
[ -n "$coffee" ] && rm -f $RUN/caffeine
[ -x ./sysinfo.sh ] && ./sysinfo.sh stop "$APP"
[ -n "$gov_was" ] && echo "$gov_was" > $CPU/cpu0/cpufreq/scaling_governor 2>/dev/null
exit 0
