"""usage: ab_eval.py <manifest> <old.txt> <new.txt>  (outputs of ab.cpp built against the old and new headers)"""
import sys, numpy as np
def load_truth(manifest):
    T=[]
    for line in open(manifest):
        p=line.split()
        if not p: continue
        m=np.eye(4); m[:3,:]=np.array([float(x) for x in p[1:13]]).reshape(3,4); T.append(m)
    return T
def load_runs(path):
    runs={}
    for line in open(path):
        p=line.split(); name=p[0]; i=int(p[1]); it=int(p[3]); conv=int(p[5])
        m=np.eye(4); m[:3,:]=np.array([float.fromhex(x) for x in p[6:18]]).reshape(3,4)
        runs.setdefault(name,[]).append((i,it,conv,m))
    return runs
def rot_angle(R): return np.arccos(np.clip((np.trace(R)-1)/2,-1,1))
for seq in [sys.argv[1]]:
    T=load_truth(sys.argv[1])
    length=sum(np.linalg.norm(T[i][:3,3]-T[i-1][:3,3]) for i in range(1,len(T)))
    old=load_runs(sys.argv[2]); new=load_runs(sys.argv[3])
    print(f'== {seq} (path {length:.1f} m)')
    print('method        capped_old capped_new  mean_trans_err_old/new (m)   drift_old/new (%)   over_limit_old/new  median_it_old/new')
    for name in old:
        def stats(rs):
            pose=T[0].copy(); te=[]; over=0
            for (i,it,conv,m) in rs:
                rel=np.linalg.inv(T[i-1])@T[i]; d=np.linalg.inv(rel)@m
                e=np.linalg.norm(d[:3,3]); te.append(e); over+= (e>0.1 or rot_angle(d[:3,:3])>0.01)
                pose=pose@m
            drift=np.linalg.norm((np.linalg.inv(T[-1])@pose)[:3,3])
            capped=sum(1 for r in rs if r[1]==64 and r[2]==0) if name!='p2l_fixed' else 0
            return capped,np.mean(te),100*drift/length,over,int(np.median([r[1] for r in rs]))
        a=stats(old[name]); b=stats(new[name])
        print(f'{name:12s} {a[0]:6d} {b[0]:10d}      {a[1]:.5f} / {b[1]:.5f}        {a[2]:.3f} / {b[2]:.3f}        {a[3]:3d} / {b[3]:3d}           {a[4]} / {b[4]}')
