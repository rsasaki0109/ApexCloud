#!/usr/bin/env python3
"""Reproducible runner. No third-party Python packages or datasets required."""
import argparse
import csv
import json
import hashlib
import os
import pathlib
import platform
import subprocess
import time

parser=argparse.ArgumentParser()
parser.add_argument('--build',default='build')
parser.add_argument('--output',default='docs/benchmarks')
parser.add_argument('--sizes',nargs='+',type=int,default=[1000,10000,100000,1000000,10000000])
parser.add_argument('--distributions',nargs='+',default=['uniform','clustered','sparse','skewed'])
parser.add_argument('--threads',nargs='+',type=int,default=[1])
parser.add_argument('--pcd',help='caller-supplied real LiDAR PCD, not downloaded')
args=parser.parse_args()
root=pathlib.Path(__file__).resolve().parents[1]
build=pathlib.Path(args.build).resolve();output=pathlib.Path(args.output).resolve()
output.mkdir(parents=True,exist_ok=True)
metadata={'timestamp_utc':time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()),
 'platform':platform.platform(),'machine':platform.machine(),'cpu':platform.processor(),
 'logical_cpus':os.cpu_count(),'sizes':args.sizes,'distributions':args.distributions,
 'threads':args.threads,'warmups':{'algorithms':1,'layout':2},'repeats':{'algorithms':5,'normals':3,'layout':7},
 'command':vars(args),'peak_rss_scope':'not measured; use /usr/bin/time -v per invocation',
 'allocations':'not measured; use heaptrack on per-kernel invocations; Eigen may bypass C++ new',
 'cache_policy':'warm cache; no eviction; input generation and index build excluded from query timing',
 'numerics':'KD queries checked against brute force; layout compares same formulas and values'}
if pathlib.Path('/proc/cpuinfo').exists():
 metadata['cpuinfo']=pathlib.Path('/proc/cpuinfo').read_text()
cache=build/'CMakeCache.txt'
if cache.exists():metadata['cmake_cache']=cache.read_text()
for name,cmd in [('compiler',['c++','--version']),('commit',['git','-C',str(root),'rev-parse','HEAD'])]:
 result=subprocess.run(cmd,capture_output=True,text=True);metadata[name]=result.stdout.strip() if result.returncode==0 else 'uncommitted'
metadata['binary_sha256']=hashlib.sha256((build/('apexcloud_bench.exe' if os.name=='nt' else 'apexcloud_bench')).read_bytes()).hexdigest()
metadata['source_sha256']=hashlib.sha256((root/'benchmarks'/'algorithms.cpp').read_bytes()).hexdigest()
if pathlib.Path('/proc/cpuinfo').exists():
 for line in metadata['cpuinfo'].splitlines():
  if line.startswith('model name'):
   metadata['cpu']=line.split(':',1)[1].strip();break
try:
 version=subprocess.run(['pkg-config','--modversion','pcl_common'],capture_output=True,text=True)
 metadata['pcl_version']=version.stdout.strip() if version.returncode==0 else 'unavailable'
except FileNotFoundError:
 metadata['pcl_version']='unavailable'
flagfile=build/'CMakeFiles/apexcloud_bench.dir/flags.make'
if flagfile.exists():metadata['compiler_definitions']=flagfile.read_text()
metadata['public_header_sha256']={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((root/'include').rglob('*.hpp'))}
metadata['measurement_limitations']='Shared development machine; CPU affinity/frequency not pinned; no dedicated-hardware claims.'
(output/'environment.json').write_text(json.dumps(metadata,indent=2)+'\n')
exesuffix='.exe' if os.name=='nt' else ''
# The layout program accepts a list of sizes (see its --help convention in docs).
rows=[]
metadata['invocations']=[]
def save():
 if rows:
  with (output/'algorithms.csv').open('w',newline='') as f:
   writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
 (output/'environment.json').write_text(json.dumps(metadata,indent=2)+'\n')
def invoke(cmd,run_id):
 print('Running',*cmd,flush=True)
 result=subprocess.run(cmd,capture_output=True,text=True)
 metadata['invocations'].append({'run_id':run_id,'returncode':result.returncode,'validation_log':result.stderr})
 if result.returncode:
  save()
  raise RuntimeError(f'{run_id} failed: {result.stderr}')
 for row in csv.DictReader(result.stdout.splitlines()):
  row['run_id']=run_id;rows.append(row)
 save()
for n in args.sizes:
 for dist in args.distributions:
  for threads in args.threads:
   invoke([str(build/('apexcloud_bench'+exesuffix)),str(n),dist,str(threads)],f'{n}:{dist}:{threads}')
if args.pcd:
 for threads in args.threads:
  invoke([str(build/('apexcloud_bench'+exesuffix)),'0','pcd',str(threads),args.pcd],f'pcd:{threads}')
metadata['finished_utc']=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime());save()
print('Saved',output/'algorithms.csv')
