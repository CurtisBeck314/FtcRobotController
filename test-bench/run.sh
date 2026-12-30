#!/bin/bash
# Tests everything on the pretend robot. Takes about four minutes. Every line should say PASS.
# Everything runs three times: with the turret standing still, with our servo turning it ("turret servos"), and as if it had a
# motor ("turret").
cd "$(dirname "$0")"; OUT=$(mktemp -d)
./build.sh || { echo "FAIL  It doesn't compile"; exit 1; }
MOST=${JOBS:-$(nproc)}; running() { while [ $(jobs -rp | wc -l) -ge $MOST ]; do sleep 0.1; done; }
for turret in no servos yes; do
  for part in 0 1 2 3 4 5 6 7; do running; ./java.sh -Dturret=$turret tests.Tele $part 8 > $OUT/tele$part-$turret 2>&1 & done
  for part in 0 1 2 3; do running; ./java.sh -Dturret=$turret tests.Broken $part 4 > $OUT/tele-broken$part-$turret 2>&1 & done
done
running; (./java.sh tests.Restart save $OUT/measured.txt; ./java.sh tests.Restart load $OUT/measured.txt) > $OUT/tele-restart 2>&1 &
running; ./java.sh tests.Taps > $OUT/tele-taps 2>&1 &
for from in 0 6 12 18; do running; ./java.sh tests.Tune $from $((from + 6)) > $OUT/tele-tune$from 2>&1 & done
for turret in 0 1 2 3 4 5; do running; ./java.sh tests.Tune trouble $turret > $OUT/tele-tune-trouble$turret 2>&1 & done
for turret in no servos yes; do running; ./java.sh -Dturret=$turret tests.Slips > $OUT/tele-slips-$turret 2>&1 & done
for what in normal circle stop again triangle; do for slow in 0 18; do for wire in yes no; do
  running; ./java.sh -Dslow=$slow -Dwire=$wire tests.Rounds $what 8 1.6 > $OUT/tele-rounds-$what-$slow-$wire 2>&1 &
done; done; done
running; ./java.sh tests.Trig > $OUT/tele-trig 2>&1 &
# One Ball while one thing goes wrong: the hub or the program stands still, a wire is loose or out, the wheel rubs, somebody is too quick
i=0; while read line; do i=$((i + 1)); running; ./java.sh $line > $OUT/tele-fault$i 2>&1 & done <<END
-Dslow=18 -Din=PUSH -Dkind=gap tests.Faults anywhere 8 1.6 0.3
-Dslow=18 -Din=PUSH -Dkind=quiet tests.Faults anywhere 8 1.6 0.3
-Dslow=18 tests.Faults anywhere 8 1.6 0.4
-Dslow=18 tests.Faults early 8 1.6 0.1
tests.Faults lastcircle 3
tests.Faults loose 8 1.6 0.6
tests.Faults once 8 1.6 0.05
tests.Faults waiting 12 1.6 0.05
-Dslow=18 tests.Faults onemotor 3 1.6 1
-Dslow=18 tests.Faults rub 3 1.6 0.07
tests.FilmStops
tests.TurretLater gear
tests.TurretLater cross
tests.TurretLater again
tests.TurretLater left
tests.TurretLater stall
END
for what in fast hits A quiet jump; do running; ./java.sh tests.Unsure $what > $OUT/tele-unsure-$what 2>&1 & done
for side in red blue; do for plan in 0 1 2 3 4; do for when in first second; do
  running; ./java.sh tests.Try $side $plan $when > $OUT/auto-$side-$plan-$when 2>&1 &
  for turret in servos yes; do running; ./java.sh -Dturret=$turret tests.Try $side $plan $when > $OUT/auto-$side-$plan-$when-turret-$turret 2>&1 & done
done; done; done
wait
cat $OUT/tele* | grep "^FAIL\|Exception"
for f in $OUT/auto-*; do
  name=$(basename $f); last=$(grep "^shot " $f); want=3; case $name in *-0-*) want=0;; *-3-first*|*-4-first*) want=4;; esac
  hits=$(echo "$last" | sed 's/.*hits \([0-9]*\).*/\1/')
  if [ -n "$last" ] && [ "${hits:-0}" -ge $want ] && ! grep -q "RULE\|Exception\|wall true" $f; then echo "PASS  $name   ($last)"; else echo "FAIL  $name   ($last)"; grep "RULE\|Exception" $f; fi
done | tee $OUT/autos | grep "^FAIL"
# One ball that bounces out is only bad luck. These twelve shoot 7 balls each, and about 5.4 go in. Fewer than 5 means that something got worse.
grep -h "^shot " $OUT/auto-*-[34]-first* | awk '{h += $4; n++} END {printf "%s  Auto, plans 4 and 5, all together   (%.1f of 7 go in)\n", (h / n >= 5 ? "PASS" : "FAIL"), h / n}' | tee -a $OUT/autos | grep "^FAIL"
echo "$(cat $OUT/tele* $OUT/autos | grep -c '^PASS') passed, $(cat $OUT/tele* $OUT/autos | grep -c '^FAIL') failed. Details are in $OUT"
