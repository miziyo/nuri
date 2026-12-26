import csv,sys,subprocess,os,glob,numpy as np
env=dict(os.environ,LD_LIBRARY_PATH='/opt/oc/OpenCourant/extlib/hm_reader/linux64')
c=[f for f in glob.glob('/opt/oc/OpenCourant/exec/th_to_csv*')][0]
for p in sys.argv[1:]:
    d='/tmp/crash/v2/'+p; subprocess.run([c,'partT01'],cwd=d,env=env,capture_output=True)
    r=list(csv.reader(open(d+'/partT01.csv'))); h=[x.strip() for x in r[0]]; R=np.array([[float(v) for v in x if v.strip()] for x in r[1:] if len(x)>5]); t=R[:,0]
    cols=[i for i,x in enumerate(h) if 'nuri_node' in x]
    names=[]
    for i in cols:
        if h[i].split()[:-1] not in [q for q,_ in names]: names.append((h[i].split()[:-1],i))
    z=[R[:,i+2] for _,i in names]
    E=R[:,1]+R[:,2]
    s=[abs(z[k+1]-z[k]) if len(z)>1 else abs(z[0]) for k in range(0,len(z),2)]
    print(p,'t_end %.4f'%t[-1],[round(q.max(),2) for q in s],'E0 %.1f Eend %.1f ke %.1f'%(E[0],E[-1],R[-1,2]),[h[i] for _,i in names][:4])
