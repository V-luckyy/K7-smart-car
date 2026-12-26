"""Read-only ROS graph discovery and staged, all-board releases (host side)."""
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import secrets
import shlex
import subprocess
import tarfile
import tempfile
import threading

HERE=Path(__file__).resolve().parent
WORKSPACE=HERE.parents[1]/'ROS2_src/K7_ros2'
CARS=('car1','car2','car3')

JOURNAL=Path.home()/'.local/state/k7-panel/pending-versions.json'

def pending_versions():
    if not JOURNAL.exists():return set()
    return set(json.loads(JOURNAL.read_text()))

def persist_pending(ips):
    JOURNAL.parent.mkdir(parents=True,exist_ok=True)
    tmp=JOURNAL.with_suffix('.tmp');tmp.write_text(json.dumps(sorted(ips)));tmp.replace(JOURNAL)

def targets(values):
    if not isinstance(values,dict) or not values or set(values)-set(CARS):raise ValueError('请选择有效的目标车辆')
    result={k:str(ipaddress.IPv4Address(v)) for k,v in values.items()}
    if len(set(result.values()))!=len(result):raise ValueError('车辆 IP 重复')
    return result

def options():
    opts=['-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=4','-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2']
    key=Path.home()/'.ssh/codex_kickpi_ed25519'
    return opts+(['-i',str(key)] if key.is_file() else [])

def graph(car,ip):
    source=(WORKSPACE/'src/k7_control/k7_control/graph.py').read_text()
    cmd=f'source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID={70+int(car[-1])} && exec python3 - {car}'
    p=subprocess.run(['ssh',*options(),'kickpi@'+ip,'bash -c '+shlex.quote(cmd)],input=source,text=True,capture_output=True,timeout=9)
    if p.returncode:raise ValueError(p.stderr.strip()[-400:] or 'ROS 巡检失败')
    return json.loads(p.stdout)

def archive(path):
    # Stable digest identifies the actual working tree, including uncommitted sources.
    with tarfile.open(path,'w') as tar:
        for file in sorted(WORKSPACE.rglob('*')):
            rel=file.relative_to(WORKSPACE)
            if (rel.parts[0] not in ('src','setup','setup_env.sh','README.md') or
                any(n.startswith('.') or n in ('build','install','log','__pycache__') for n in rel.parts) or
                not file.is_file() or file.suffix=='.pyc'):continue
            if file.is_symlink(): raise ValueError('源码包含符号链接：'+str(rel))
            info=tar.gettarinfo(str(file),str(rel))
            info.mtime=info.uid=info.gid=0;info.uname=info.gname=''
            with file.open('rb') as f:tar.addfile(info,f)
    digest=hashlib.sha256()
    with open(path,'rb') as f:
        for block in iter(lambda:f.read(1048576),b''):digest.update(block)
    return digest.hexdigest()

class Deployment:
    def __init__(self,ips):
        self.ips=targets(ips);self.id=secrets.token_hex(10);self.digest=''
        self.phase='准备';self.active=True;self.log={k:deque(maxlen=180) for k in ips}
        self.status=dict.fromkeys(ips,'等待');self.lock=threading.RLock()
        self.uncertain=set()

    def view(self):
        with self.lock:return dict(id=self.id,path=str(WORKSPACE),digest=self.digest,phase=self.phase,active=self.active,
            cars={k:dict(ip=v,state=self.status[k],log=list(self.log[k])) for k,v in self.ips.items()})

    def command(self,k,args,script=None):
        with tempfile.TemporaryFile(mode='w+',encoding='utf8') as stdin:
            if script:stdin.write(script);stdin.seek(0)
            with subprocess.Popen(args,stdin=stdin,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace') as p:
                for line in p.stdout:
                    with self.lock:self.log[k].append(line.rstrip()[-500:])
                if p.wait()!=0:raise RuntimeError('命令失败，见该车日志')

    def remote(self,k,step):
        cmd=shlex.join(['bash','-s','--',step,self.id,k,self.digest])
        self.command(k,['ssh',*options(),'kickpi@'+self.ips[k],cmd],(HERE/'board_release.sh').read_text())

    def stage(self,k,stage,fn):
        with self.lock:self.status[k]=stage
        try:fn(k)
        except Exception as e:
            with self.lock:self.status[k]=stage+'失败';self.log[k].append(str(e))
            return False
        return True

    def run(self):
        attempted=[]
        try:
            with tempfile.TemporaryDirectory() as tmp,ThreadPoolExecutor(max_workers=3) as pool:
                file=Path(tmp)/'source.tar';self.digest=archive(file)
                for label,fn in [('预检',lambda k:self.remote(k,'preflight')),
                                 ('上传',lambda k:self.command(k,['scp',*options(),str(file),'kickpi@'+self.ips[k]+':/tmp/k7-'+self.id+'.tar'])),
                                 ('编译与验证',lambda k:self.remote(k,'build'))]:
                    self.phase=label
                    if not all(list(pool.map(lambda k:self.stage(k,label,fn),self.ips))):
                        self.phase='失败，活动版本未切换';return
                self.phase='启用'
                before=pending_versions()
                persist_pending(before|set(self.ips.values()))
                for k in self.ips:
                    attempted.append(k)
                    if not self.stage(k,'启用',lambda car:self.remote(car,'activate')):
                        for car in reversed(attempted):
                            if self.stage(car,'回退核对',lambda c:self.remote(c,'rollback')):self.status[car]='已核对旧版'
                            else:self.status[car]='版本待确认';self.uncertain.add(self.ips[car])
                        persist_pending(before|self.uncertain)
                        self.phase='切换失败';return
                    self.status[k]='已启用'
                persist_pending(before-set(self.ips.values()))
                self.phase='完成'
        except Exception as e:self.phase='失败：'+str(e)
        finally:self.active=False
