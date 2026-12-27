"""Loopback route editor for War Thunder. No joystick is opened by this service."""
import argparse
import json
import io
import mimetypes
import math
import os
import subprocess
import sys
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Lock, Thread
import time
import webbrowser

import requests
from PIL import Image
from tools.compass.terrain_data import load_grid, LEVELS
from .route import World, compile_plan, defaults, AIRCRAFT
from .tracking import BOMB_TARGET_TYPES
from .geometry import minimum_runway

ROOT=Path(__file__).resolve().parents[2]
STORE=Path(os.environ.get('WT_PLANNER_STORE') or ROOT/'flight_records/planner')
WEB=Path(__file__).with_name('planner')
LOCK=Lock()


def save(path,data):
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False),encoding='utf8')
    os.replace(tmp,path)


def fetch(session, name):
    r=session.get('http://127.0.0.1:8111/'+name,timeout=2)
    r.raise_for_status()
    return r.content if name=='map.img' else r.json()


def snapshot(session,level=None):
    info=fetch(session,'map_info.json')
    state=fetch(session,'state')
    indicators=fetch(session,'indicators')
    objs=fetch(session,'map_obj.json')
    if not level:
        import win32gui, win32process
        from tools.compass.game_level import GameLevelLog
        pid=win32process.GetWindowThreadProcessId(win32gui.FindWindow('DagorWClass',None))[1]
        level=GameLevelLog().current_level(pid)
    if level not in LEVELS: raise ValueError('未识别地图，请用 --level 指定已导出地形')
    width,height=[b-a for a,b in zip(info['map_min'],info['map_max'])]
    strips=[[ [o['sx'],o['sy']], [o['ex'],o['ey']] ] for o in objs
            if o.get('type')=='airfield' and o.get('color')=='#174DFF'
            and math.hypot((o['ex']-o['sx'])*width,(o['ey']-o['sy'])*height)>=minimum_runway(indicators.get('type'))]
    targets=[[o['x'],o['y']] for o in objs if o.get('type') in BOMB_TARGET_TYPES]
    if not strips or indicators.get('type') not in AIRCRAFT: raise ValueError('当前未找到友方跑道或支持的飞机')
    image=fetch(session,'map.img')
    Image.open(io.BytesIO(image)).verify()
    data=dict(level=level,bounds=[info['map_min'],info['map_max']],strips=strips,
              targets=targets,model=indicators['type'],fuel=state['Mfuel, kg'])
    (STORE/'map.img').write_bytes(image)
    save(STORE/'world.json',data)
    return data


def relief(w):
    # Use the same world-to-grid transform as the flight profile.
    import numpy as np
    g=w.grid
    lo,hi=w.bounds
    size=800
    x=((np.linspace(lo[0],hi[0],size,endpoint=False)-g.origin_x)/g.cell_size).astype(int)
    y=((np.linspace(hi[1],lo[1],size,endpoint=False)-g.origin_z)/g.cell_size).astype(int)
    raw=np.asarray(g.image)
    mask=(y[:,None]>=0)&(y[:,None]<len(raw))&(x>=0)&(x<raw.shape[1])
    heights=raw[np.clip(y,0,len(raw)-1)[:,None],np.clip(x,0,raw.shape[1]-1)]
    if not g.fully_covered: mask &= heights!=0
    h=heights*g.height_scale+g.height_min
    if g.water_level is not None: h=np.maximum(h,g.water_level)
    low,high=h[mask].min(),h[mask].max()
    t=(h-low)/max(1,high-low)
    colors=np.array([[12,70,98],[39,135,128],[185,174,90],[240,144,68],[251,242,203]])
    rgb=np.stack([np.interp(t*4,range(5),c) for c in colors.T],axis=2)
    img=Image.fromarray(np.dstack([rgb,mask*255]).astype('uint8'))
    img.save(STORE/'relief.png')
    return [round(low),round(high)]


class Planner:
    def __init__(self, data):
        self.world=World(grid=load_grid(data['level']),**data)
        if not self.world.grid: raise ValueError('请先导出这张地图的高程')
        self.meta=dict(data,range=relief(self.world),key=self.world.key)
        self.path=STORE/'active.json'
        self.position=None
        self.active=None
        if self.path.exists():
            old=json.loads(self.path.read_text(encoding='utf8'))
            if old['key']==self.world.key:
                self.active=old
                if 'landing' not in old:
                    self.publish(old['plan'])
        if not self.active: self.publish(defaults(self.world))

    def publish(self,plan):
        result=compile_plan(self.world,plan)
        item=dict(plan=plan,revision=time.time_ns()//1000,key=self.world.key,**result)
        save(self.path,item)
        self.active=item
        return item

    def watch(self):
        with requests.Session() as s:
            s.trust_env=False
            while True:
                try:
                    objs=fetch(s,'map_obj.json')
                    state=fetch(s,'state')
                    player=next(o for o in objs if o.get('icon')=='Player')
                    if not any(o.get('sx')==self.world.strips[0][0][0] and o.get('sy')==self.world.strips[0][0][1] for o in objs):
                        raise ValueError('map changed')
                    self.position=dict(x=player['x'],y=player['y'],dx=player.get('dx'),dy=player.get('dy'),
                                       altitude=state.get('H, m'),speed=state.get('IAS, km/h'),fuel=state.get('Mfuel, kg'))
                except (requests.RequestException,ValueError,StopIteration,KeyError,TypeError):
                    self.position=None
                time.sleep(.6)


class ServiceControl:
    """Allow one web-requested restart or shutdown; the main thread owns the process."""
    def __init__(self, server, delay=.15):
        self.server=server
        self.action=None
        self._delay=delay
        self._lock=Lock()
        self._triggered=False

    def claim(self, action):
        if action not in ('restart','shutdown'): return False
        with self._lock:
            if self.action is not None: return False
            self.action=action
            return True

    def trigger(self):
        with self._lock:
            if self._triggered or self.action is None: return
            self._triggered=True
        Thread(target=self._stop,daemon=True).start()

    def _stop(self):
        time.sleep(self._delay)   # Let the HTTP response reach the browser first.
        self.server.shutdown()


def replacement_command(port,level=None,offline=False):
    # --open is deliberately omitted: the existing page reloads itself once the new process is up.
    cmd=[sys.executable,'-X','utf8','-u','-m','src.flight_v2.planner_server','--port',str(port)]
    if level: cmd+=['--level',level]
    if offline: cmd.append('--offline')
    return cmd


def spawn_replacement(port,level=None,offline=False):
    cmd=replacement_command(port,level,offline)
    options=dict(cwd=str(ROOT),env=os.environ.copy(),stdin=subprocess.DEVNULL,
                 stderr=subprocess.STDOUT,close_fds=True)
    if os.name=='nt':
        options['creationflags']=subprocess.CREATE_NEW_PROCESS_GROUP|subprocess.CREATE_NO_WINDOW
    else:
        options['start_new_session']=True
    log_path=STORE/'server.log'
    with open(log_path,'ab') as log:
        stamp=time.strftime('%Y-%m-%d %H:%M:%S')
        log.write(f'\n[{stamp}] restart: {subprocess.list2cmdline(cmd)}\n'.encode('utf8'))
        log.flush()
        options['stdout']=log
        proc=subprocess.Popen(cmd,**options)
    return proc


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args): pass

    def send_data(self,d,code=200,mime='application/json'):
        if not isinstance(d,bytes): d=json.dumps(d,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(d)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(d)
        self.wfile.flush()

    def do_GET(self):
        p=self.server.planner
        url=self.path.split('?')[0]
        if url=='/api/world':
            draft=STORE/'draft.json'
            plan=json.loads(draft.read_text(encoding='utf8'))['plan'] if draft.exists() else None
            if plan and (plan['level'],plan['model'])!=(p.world.level,p.world.model): plan=None
            return self.send_data(dict(p.meta,draft=plan))
        if url=='/api/route': return self.send_data(p.active)
        if url=='/api/status':
            status=STORE/'status.json'
            info=json.loads(status.read_text(encoding='utf8')) if status.exists() and time.time()-status.stat().st_mtime<3 else None
            return self.send_data(dict(revision=p.active['revision'],player=p.position,flight=info,
                                       boot=getattr(self.server,'boot',None)))
        if url=='/api/plan': return self.send_data(dict(plan=p.active['plan'],revision=p.active['revision']))
        static={'/':WEB/'index.html','/app.js':WEB/'app.js','/style.css':WEB/'style.css',
                '/map.jpg':STORE/'map.img','/map.img':STORE/'map.img','/relief.png':STORE/'relief.png'}
        if url in static:
            path=static[url]
            mime='image/jpeg' if path.name=='map.img' else mimetypes.guess_type(path)[0]
            return self.send_data(path.read_bytes(),mime=mime)
        self.send_error(404)

    def do_POST(self):
        p=self.server.planner
        port=self.server.server_port
        hosts=(f'127.0.0.1:{port}',f'localhost:{port}')
        if self.headers.get('Host') not in hosts or self.headers.get('Origin') not in (None,*(f'http://{h}' for h in hosts)):
            return self.send_error(403)
        if self.headers.get_content_type()!='application/json': return self.send_error(415)
        try:
            size=int(self.headers.get('Content-Length',0))
            if not 0<size<=131072: raise ValueError('请求长度不合适')
            body=json.loads(self.rfile.read(size))
            with LOCK:
                if self.path in ('/api/restart','/api/shutdown'):
                    control=getattr(self.server,'control',None)
                    if control is None: return self.send_data(dict(error='当前服务不支持此操作'),503)
                    if not control.claim(self.path.rsplit('/',1)[1]):
                        return self.send_data(dict(error='服务正在切换，请稍候'),409)
                    try:
                        self.send_data(dict(ok=True,action=control.action))
                    finally:
                        control.trigger()
                    return
                if self.path=='/api/check':
                    out=compile_plan(p.world,body['plan'])
                elif self.path in ('/api/route','/api/confirm'):
                    if body['revision']!=p.active['revision']:
                        return self.send_data(dict(error='路线已更新，请重新载入'),409)
                    if self.path=='/api/confirm':
                        status=json.loads((STORE/'status.json').read_text(encoding='utf8'))
                        if not status.get('waiting') or status['revision']!=body['revision'] or status['index']!=body['index'] or time.time()-status['time']>3:
                            raise ValueError('当前没有等待弹舱确认的节点')
                        save(STORE/'confirm.json',status)
                        out={'ok':True}
                    else:
                        out=p.publish(body['plan'])
                else: return self.send_error(404)
            self.send_data(out)
        except (ValueError,TypeError,KeyError,IndexError,AttributeError,OSError,OverflowError) as e:
            self.send_data(dict(error=str(e)),400)

    do_PUT=do_POST


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--level')
    parser.add_argument('--offline',action='store_true')
    parser.add_argument('--open',action='store_true')
    parser.add_argument('--port',type=int,default=8765)
    args=parser.parse_args()
    STORE.mkdir(exist_ok=True,parents=True)
    server=ThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    port=server.server_port
    server.boot=f'{os.getpid()}-{time.time_ns()}'
    server.control=ServiceControl(server)
    try:
        if args.offline: raise ValueError('使用离线快照')
        with requests.Session() as s:
            s.trust_env=False
            data=snapshot(s,args.level)
    except (requests.RequestException,ValueError,KeyError,OSError) as e:
        print(e,flush=True)
        if not (STORE/'world.json').exists(): raise SystemExit('请进入单机试飞后重新启动')
        data=json.loads((STORE/'world.json').read_text(encoding='utf8'))
        data['cached']=True
    cached=data.pop('cached',False)
    server.planner=Planner(data)
    server.planner.meta['cached']=cached
    if not cached: Thread(target=server.planner.watch,daemon=True).start()
    url=f'http://127.0.0.1:{args.port}/'
    print(url,data['level'],flush=True)
    if args.open: webbrowser.open(url)
    try:
        server.serve_forever()
    finally:
        server.server_close()
    if server.control.action=='restart':
        try:
            spawn_replacement(port,level=args.level,offline=args.offline)
        except OSError as e:
            print(f'重启失败：{e}',flush=True)
