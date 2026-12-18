# Throwaway: fetch -> return -> wait for the throw -> repeat. Stop: kill this script.

source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
for round in $(seq 1 ${1:-10}); do
    echo "######## round $round $(date +%T)"
    bash $D/fetch.sh
    grep -q "ball caught" $S/ret.log || { echo "stopping: no catch"; break; }
    grep -q "^delivered" $S/last_return.log || { echo "stopping: ball not delivered (still in the mouth)"; break; }
    python3 $D/wait_throw.py
done
echo "######## done $(date +%T)"
