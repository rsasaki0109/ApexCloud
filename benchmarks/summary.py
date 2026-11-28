#!/usr/bin/env python3
"""Build a concise cross-project report from actual recorded CSV rows."""
import csv
from pathlib import Path
root=Path(__file__).resolve().parents[1]
data=root/'docs'/'benchmarks'
def read(name):
 with (data/name).open(newline='') as f:return list(csv.DictReader(f))
def ms(row):return f'{float(row["median_ns"])/1e6:.3f}'
lines=['# External comparison overview','','These are measurements on the recorded Linux x86-64 shared development host, not a claim of a general performance lead. Every within-pair comparison uses the same logical input and documented parameters. Inputs and scalar precision differ between experiments, so do not compare unrelated rows as a single ranking. Lower times are better.','','## PCL 1.14: one million uniform float32 XYZ points','','Leaf size 0.5, one thread, five repeats after one warmup. PCL template kernels are rebuilt with `PCL_NO_PRECOMPILE`; supporting shared libraries are distribution packages. Full coordinate outputs are compared before a pair is accepted. Timings include result consumption as documented in the full report.','','| Operation | ApexCloud median ms | PCL median ms | Output equivalence verified |','| :--- | ---: | ---: | :--- |']
rows=read('algorithms.csv')
for name in ['pass_through','voxel_downsample']:
 a=next(r for r in rows if r['run_id']=='1000000:uniform:1' and r['algorithm']==name)
 b=next(r for r in rows if r['run_id']=='1000000:uniform:1' and r['algorithm']=='pcl_'+name)
 lines.append(f'| {name} | {ms(a)} | {ms(b)} | {a["equivalence_verified"]==b["equivalence_verified"]=="true"} |')
lines+=['','[Full results, validation logs and environment](benchmark_results.md). The 10M-point clustered precision-only fixture did not meet the specified output-equivalence tolerance; its [observed difference](benchmarks/pcl_dense_validation.json) is retained, without an equivalent-accuracy speed ratio.','','## small_gicp: one million XYZ doubles','','One thread; 256 k10 queries; same coordinate matrix through upstream custom-cloud traits. All measured queries and every voxel centroid are checked against independent exhaustive references.','','| Distribution / operation | ApexCloud median ms | small_gicp median ms |','| :--- | ---: | ---: |']
rows=read('small_gicp.csv')
for dist,name in [('uniform','kdtree_snapshot_build_plus_probe'),('uniform','knn10_queries'),('skewed','knn10_queries'),('uniform','voxel_centroid_leaf0.5')]:
 group=[r for r in rows if r['input_n']=='1000000' and r['distribution']==dist and r['algorithm']==name]
 a=next(r for r in group if r['library']=='apexcloud');b=next(r for r in group if r['library']=='small_gicp')
 lines.append(f'| {dist} / {name} | {ms(a)} | {ms(b)} |')
lines+=['','[Contracts and complete results](small_gicp_comparison.md). The [widest-axis change](kdtree_optimization.md) improved the initial thin-cloud query time while adding build work; it did not make all distributions faster.','','### Registration: 100K points, known rigid transform','','The same point-to-point nearest-neighbor objective and known noiseless transform are used. ApexCloud solves each iteration with SVD; small_gicp uses LM. Stopping rules, per-iteration work and native final-metric collection differ, so this is a matched-objective experiment, not identical-algorithm timing.','','| Implementation | End-to-end median ms | Outer iterations | Final NN RMSE | Translation error |','| :--- | ---: | ---: | ---: | ---: |']
for r in read('small_gicp_icp.csv'):
 if r['input_n']=='100000' and r['operation']=='point_to_point_icp_end_to_end':lines.append(f'| {r["library"]} | {ms(r)} | {r["iterations"]} | {float(r["nn_rmse"]):.3g} | {float(r["translation_error"]):.3g} |')
lines+=['','## Bonxai: one million occupied cells','','Resolution 0.25, float values, one thread. Dense occupancy fills each 8³ block; sparse occupancy uses eight cells per block. Insertion includes allocation; grid destruction and verification are outside timers.','','| Distribution | Implementation | Insert ms | Find ms | Update ms | Full-process peak RSS MiB |','| :--- | :--- | ---: | ---: | ---: | ---: |']
rows=read('bonxai.csv');rss=read('bonxai_rss.csv')
for dist in ['dense','sparse']:
 for name,identifier in [('ApexCloudHash','apexcloud_hash'),('ApexCloudHierarchical','apexcloud_hierarchical'),('Bonxai','bonxai')]:
  values={r['kernel']:ms(r) for r in rows if r['n']=='1000000' and r['distribution']==dist and r['implementation']==name}
  memory=next(float(r['peak_rss_kib'])/1024 for r in rss if r['distribution']==dist and r['implementation']==identifier)
  lines.append(f'| {dist} | {name} | {values["insert"]} | {values["find"]} | {values["update"]} | {memory:.2f} |')
lines+=['','RSS includes generated inputs, setup and validation. Each RSS value is a single separate process, not isolated grid allocation bytes. [Methodology, upstream SHA and complete records](bonxai_comparison.md).','','## Cloudini: one million uniform float32 XYZI records','','One thread; complete independently decodable streams; all lossless float bits and schema checked on every roundtrip. Both use the recorded SSE4.1 adapter target. Different predictors, entropy coding and integrity mechanisms are part of the codecs.','','| Codec | Encode median ms | Decode median ms | Complete stream bytes | Bit-exact |','| :--- | ---: | ---: | ---: | :--- |']
rows=read('cloudini.csv')
for codec in ['apexcloud','cloudini']:
 group=[r for r in rows if r['n']=='1000000' and r['distribution']=='uniform' and r['attributes']=='xyzi' and r['codec']==codec and 'lossless' in r['mode']]
 a=next(r for r in group if r['operation']=='encode');b=next(r for r in group if r['operation']=='decode')
 lines.append(f'| {codec} / {a["mode"]} | {ms(a)} | {ms(b)} | {int(a["encoded_bytes"]):,} | {a["bit_exact"]} |')
lines+=['','Cloudini was faster and produced smaller lossless streams on these highlighted cases. Quantized Cloudini rows are reported separately with maximum coordinate/attribute error and RMSE; they are not presented as equivalent lossless speedups. [Full results and settings](cloudini_comparison.md).','','## Scope and next measurements','','- Synthetic data, warm caches, dynamic CPU frequency, no CPU affinity or isolated hardware. Raw minimum/median/maximum and source revisions accompany each experiment.','- Layout measurements cover 1K through 10M points; external algorithm comparisons currently cover 1K through 1M, and ICP through 100K. The separate dense PCL precision fixture uses 10M.','- No real LiDAR, GICP/VGICP/NDT, multi-threaded upstream registration, allocation counts, or broad per-operation memory comparison is claimed here.','- Shared CI performance is informational. Rerun on pinned hardware and real application data before deciding a performance regression or production migration.','']
(root/'docs'/'comparisons.md').write_text('\n'.join(lines))
print(root/'docs'/'comparisons.md')
