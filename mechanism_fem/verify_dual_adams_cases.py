from pathlib import Path
import csv,json,math,importlib.util,subprocess,os,argparse
p=Path(r'D:\Workspace\fourbar_model\mechanism_fem')
parser=argparse.ArgumentParser()
parser.add_argument('--suffix',default='',help='结果目录后缀，例如 _1')
args=parser.parse_args()
root=p/'build/工况计算结果'
def read(file):
 with file.open(encoding='utf-8-sig',newline='') as f:return list(csv.reader(f))
def numbers(file):
 a=read(file)
 for row in a[1:]:
  assert len(row)==len(a[0]),str(file)
 return a
summary={}
for tag,expected in [('01',121),('02',361)]:
 d=root/('fourbar_'+tag+args.suffix)
 sample={}
 for name in ['01_铰链反力X.csv','02_铰链反力Y.csv','03_铰链合力.csv','04_驱动力矩.csv','05_构件角速度.csv','06_构件角加速度.csv','铰链运动时程.csv','铰链反力时程.csv','驱动力矩时程.csv','求解诊断.csv']:
  a=numbers(d/name);assert len(a)==expected+1,(name,len(a));v=[[float(x) for x in row] for row in a[1:]]
  assert all(math.isfinite(x) for row in v for x in row),name
  assert all(v[k+1][0]>v[k][0] for k in range(len(v)-1)),name
  sample[name]=v
 b=numbers(d/'构件平衡校核.csv')[1:]
 force=max(abs(float(row[i])) for row in b for i in [-3,-2]);moment=max(abs(float(row[-1])) for row in b)
 assert force<1e-8 and moment<1e-8
 joints={}
 for row in numbers(d/'端口反力.csv')[1:]:
  key=(float(row[0]),row[1]);joints[key]=joints.get(key,0j)+complex(float(row[5]),float(row[6]))
 pin=max(map(abs,joints.values()));assert pin<1e-8
 residual=max(row[-1] for row in sample['求解诊断.csv']);assert residual<1e-8
 info={'samples':expected,'max_body_force_residual_N':force,'max_body_moment_residual_Nm':moment,'max_joint_force_sum_N':pin,'max_equation_relative_residual':residual,'passed':True}
 differences=[]
 if tag=='01':
  spec=importlib.util.spec_from_file_location('cmp',p/'compare_adams01.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
  info['reference_comparison']=mod.compare(p/'data/adams01/四点铰链反力数据.xls',d/'03_铰链合力.csv',1e-7)
  assert info['reference_comparison']['passed']
  ref=mod.reference_rows(p/'data/adams01/四点铰链反力数据.xls')
  for k,row in enumerate(ref):
   for i,name in enumerate('OPQR',1):
    value=sample['03_铰链合力.csv'][k][i]
    differences.append([row[0],name+'_合力_N',row[i],value,value-row[i],1e-7])
 else:
  ref=read(p/'data/adams02/逐时计算结果.csv');assert len(ref)==362
  # 历史数学计算序列，受力侧为O对曲柄、P对连杆、Q对连杆、R对摇杆。
  pairs=[('01_铰链反力X.csv',[18,10,14,22],1e-7),('02_铰链反力Y.csv',[19,11,15,23],1e-7),('04_驱动力矩.csv',[26],1e-8),('05_构件角速度.csv',[4,5,6],1e-7),('06_构件角加速度.csv',[7,8,9],1e-7)]
  maxima={}
  for file,cols,tol in pairs:
   maxima[file]=0
   for k,row in enumerate(ref[1:]):
    assert abs(float(row[0])-sample[file][k][0])<1e-10
    for col,index in enumerate(cols,1):
     value=sample[file][k][col];target=float(row[index]);delta=value-target
     maxima[file]=max(maxima[file],abs(delta));assert abs(delta)<=tol,(file,k,delta)
     differences.append([float(row[0]),ref[0][index],target,value,delta,tol])
  info['reference_comparison']={'source':'data/adams02/逐时计算结果.csv','scope':'历史数学计算序列的一致性，非Adams原生结果验证','max_errors':maxima,'count':len(differences),'passed':True,'rounding':'02保留本次原生导出的质量和惯量显示值，历史CSV采用更高精度输入，允许上述绝对误差'}
 with (d/'逐项核验差值.csv').open('w',encoding='utf-8-sig',newline='') as f:
  writer=csv.writer(f);writer.writerow(['时间_s','核对量','参考值','本次计算','计算减参考','绝对容差']);writer.writerows(differences)
 # 后生成的参考差值也同步整理成可直接制图的分量表。
 runtime=Path('C:/Program Files (x86)/Intel/oneAPI')
 env=os.environ.copy()
 env['PATH']=str(runtime/'2026.1/bin')+';'+str(runtime/'mkl/latest/bin')+';'+env.get('PATH','')
 subprocess.run([str(p/'build/Release/FourBarTest.exe'),'--export-origin',str(d)],env=env,check=True)
 (d/'核验摘要.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
 summary[tag]=info
 print(tag,json.dumps(info,ensure_ascii=False))
(root/('双案例核验摘要'+args.suffix+'.json')).write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
