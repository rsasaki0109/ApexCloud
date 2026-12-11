# Round "1234" raw results

- `real/`: `run_gap_round.py --only real_nanoflann --rounds 1 --baseline 16bb96c`
  (six Boreas scans, ApexCloud baseline/candidate against nanoflann).
- `basic_new/`, `basic_base/`: `run_basic_ops.py` at 9c564dc and at 16bb96c
  (ApexCloud vs Open3D 0.20.0; voxel, normals, KD build/kNN/radius).
- `features/`: `run_features.py` at 9c564dc (ApexCloud vs PCL on the Boreas scans).

Both runners build `apexcloud_features_compare` from the shared `work/build-pcl`
tree, which is configured on the current checkout, so the 16bb96c runs of the
PCL comparison measured current code and were discarded (`features_dragon` in
`basic_base/` and the baseline `run_features.py` output). The two runs of the
same binary differed by up to ±10% per scan, which bounds the run-to-run noise
of these single-round PCL timings.
