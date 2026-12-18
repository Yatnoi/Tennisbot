# Throwaway test: fetch a ball (fast settings), then turn to find the nearest person and drop it off.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
: > $S/ret.log; : > $S/last_return.log
(timeout 70 bash $D/run_fast.sh &)
python3 $D/go.py | grep -o "success=[A-Za-z]*"
for i in $(seq 32); do sleep 2; grep -qE "ball caught|gave up|failed|timed out|no ball" $S/ret.log && break; done
python3 $D/go.py /retrieve/cancel >/dev/null 2>&1; pkill -f "lib/tennisbot_mission/retrieve_node"
grep -vE "^\s*$" $S/ret.log | sed 's/\[retrieve_node\]//' | grep -E "^\[INFO|^\[WARN" | sed 's/^\[[A-Z]*\] \[[0-9.]*\] ://'
if grep -q "ball caught" $S/ret.log; then
    echo "== returning =="
    timeout 150 python3 -u $D/return_to_me.py 2>&1 | grep -v "^\s*$" | tee $S/last_return.log
else
    echo "== no ball caught, not returning =="
fi
