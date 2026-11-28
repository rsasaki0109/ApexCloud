#!/usr/bin/env python3
"""Run matched-objective ICP comparisons; the solvers are explicitly different."""
import argparse
import csv
import datetime
import json
import hashlib
import os
import pathlib
import platform
import subprocess
parser=argparse.ArgumentParser()
parser.add_argument('--binary',required=True)
parser.add_argument('--upstream',required=True)
parser.add_argument('--sizes',nargs='+',type=int,default=[1000,10000,100000])
parser.add_argument('--repeats',type=int,default=5)
args=parser.parse_args()
root=pathlib.Path(__file__).resolve().parents[1]
output=root/'docs'/'benchmarks'
output.mkdir(parents=True,exist_ok=True)
upstream=pathlib.Path(args.upstream).resolve()
metadata={
 'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'status':'running',
 'upstream':'https://github.com/koide3/small_gicp',
 'upstream_commit':subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip(),
 'license':'MIT; kd header retains nanoflann BSD attribution',
 'compiler':subprocess.check_output(['g++','--version'],text=True),
 'flags':'-std=c++20 -O3 -DNDEBUG; no OpenMP/TBB; /usr/include/eigen3',
 'platform':platform.platform(),'logical_cpus':os.cpu_count(),'args':vars(args),
 'threads':1,'warmups':1,'repeats':args.repeats,
 'objective':'point-to-point nearest-neighbor squared Euclidean residual; distance cutoff1; all source points; no downsampling',
 'fixture':'mt19937_64 seed42; XYZ double uniform[-10,10]; noiseless complete overlap; target=truth*source',
 'truth':'angle0.008rad about normalized(0.3,-0.4,0.5), translation(0.02,0.03,-0.01); initial identity',
 'criteria':'max50 outer iterations; translation and rotation tolerances1e-7; rotation rad',
 'solvers':'ApexCloud SVD rigid fit vs small_gicp default Levenberg-Marquardt SerialReduction ICPFactor; not equivalent algorithms',
 'iterations':'Apex completed iterations; small_gicp zero-based result.iterations+1 (outer iterations only; LM inner trials not counted)',
 'validation':'every timed result converged; GT translation/rotation<1e-6; final NN and known-pair RMSE<1e-6; fitness1; every final NN squared residual compared against corresponding known-pair squared residual within1e-14; metric KD spot-checked with8 exhaustive scans',
 'metrics':'common external final-transform evaluation after timer; excludes metric evaluation from timing; upstream error/inlier counters are not compared directly',
 'timing':'end-to-end includes owned target XYZ snapshot + index + optimizer + native final metrics if API performs them; small solver-only row excludes index; target index timings also separately recorded',
 'fairness_limitations':'ApexCloud performs final native metric collection; small_gicp does not recompute all final native metrics. Stop rules use SVD increment vs LM tangent norm. Same numeric tolerances do not guarantee identical stopping behavior.',
 'host':'shared host; no CPU pinning/cache eviction; other tasks can contend; no universal speed claims',
 'memory':'not instrumented',
}
metadata['binary_sha256']=hashlib.sha256(pathlib.Path(args.binary).read_bytes()).hexdigest()
metadata['public_header_sha256']={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((root/'include').rglob('*.hpp'))}
meta_path=output/'small_gicp_icp_environment.json'
meta_path.write_text(json.dumps(metadata,indent=2)+'\n')
rows=[]
try:
 for n in args.sizes:
  argv=[str(pathlib.Path(args.binary).resolve()),str(n),str(args.repeats)]
  print('Running',*argv,flush=True)
  result=subprocess.run(argv,capture_output=True,text=True)
  if result.returncode:raise RuntimeError(result.stderr)
  current=list(csv.DictReader(result.stdout.splitlines()))
  if not current:raise RuntimeError('no ICP rows returned')
  if any(None in row for row in current):raise RuntimeError('CSV schema mismatch')
  rows.extend(current)
  with (output/'small_gicp_icp.csv').open('w',newline='') as handle:
   writer=csv.DictWriter(handle,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
 metadata['status']='complete'
except Exception as error:
 metadata['status']='failed';metadata['error']=str(error);raise
finally:
 metadata['finished_utc']=datetime.datetime.now(datetime.timezone.utc).isoformat();metadata['rows_written']=len(rows);meta_path.write_text(json.dumps(metadata,indent=2)+'\n')
print('Saved',output/'small_gicp_icp.csv')
