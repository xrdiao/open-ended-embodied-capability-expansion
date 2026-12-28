set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
printf '%s\n' storage-a{0,1,2}-{1,2,3} | xargs -P2 -n1 python3 -B host.py judge
python3 summarize.py
