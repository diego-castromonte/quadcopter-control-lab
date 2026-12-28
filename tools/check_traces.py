"""Run from repo root with path to traces.mat from final_quad_comparison."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from scipy.io import loadmat

def verify(path):
    D = loadmat(path, variable_names=['D'], simplify_cells=True)['D']
    engine = ''.join(Path('docs', name + '.js').read_text() for name in ['gains','engine'])
    with open('validation/engine_errors.csv','w',newline='') as out:
        rows = csv.writer(out)
        rows.writerow(['Controller','Test','MaxAngle_rad','MaxBodyRate_rad_s','MaxCommand_N'])
        passed = True
        for i, name in enumerate(['PID','Enhanced SF']):
            for j, test in enumerate(['Clean','Nominal','Stress']):
                command = f'console.log(JSON.stringify(simulate({i},true,[.5,.3,.2],{6 if j==2 else "2*hover"},{-.01 if j else 0},5).points))'
                x = np.asarray(json.loads(subprocess.check_output(['node'],input=(engine+command).encode())))
                v = D[i,j]
                errors = [max(float(np.max(abs(x[:,k+n]-np.interp(x[:,0],y[:,0],y[:,1]))))
                              for k,y in enumerate(group))
                          for n,group in [(1,v.att),(4,v.rate),(7,v.motor)]]
                rows.writerow([name,test,*errors])
                print(name,test,errors)
                passed &= bool(np.all(np.array(errors)<[1e-5,1e-4,1e-3]))
    if not passed:
        raise SystemExit('Mismatch. Check the selected gains and simulation settings.')

if __name__=='__main__':
    verify(sys.argv[1])
