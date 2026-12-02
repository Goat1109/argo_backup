#!/usr/bin/env python3
"""Private-LAN ARGO dashboard. Startup subscribes to status, never starts flight.

Standard library HTTP + static assets; ROS is imported only in live mode.
Use run_web_remote.sh from the argo container. --demo cannot launch ROS jobs.
"""
if __package__ in (None,''):
    import sys
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    __package__='web_control'

import argparse
from collections import defaultdict,deque
import fcntl
import hashlib
import hmac
from http import cookies
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import ipaddress
import json
import mimetypes
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
import urllib.request

from .camera_preview import CameraPreview
from .catalog import catalogue,DIAGNOSTICS,DASHBOARD_HIDDEN_ACTIONS
from .runtime import Manager,Telemetry,RosTelemetry,Rejected,atomic_json,read_proc
from .system_metrics import SystemMetrics
from .epic_map import EpicMapReader
from .speed_setting import speed_setting

VERSION='argo-control-1'
STATIC=Path(__file__).resolve().parent/'static'


def access_code(runtime):
    """Keep the pairing URL valid across boots; migrate the existing live code."""
    runtime=Path(runtime);path=runtime/'access.json'
    if path.exists():
        code=json.loads(path.read_text())['code']
        if not isinstance(code,str) or not re.fullmatch(r'[A-Za-z0-9_-]{4,128}',code):
            raise ValueError('Invalid saved web access code: '+str(path))
        os.chmod(path,0o600)
        return code
    code=None
    try:
        candidate=json.loads((runtime/'server.json').read_text()).get('code')
        if isinstance(candidate,str) and re.fullmatch(r'[A-Za-z0-9_-]{4,128}',candidate):code=candidate
    except (OSError,ValueError):pass
    code=code or secrets.token_urlsafe(16)
    atomic_json(path,{'code':code})
    return code


class Auth:
    def __init__(self,code):
        self.code=code;self.sessions={};self.failures=defaultdict(deque);self.lock=threading.RLock()
    def login(self,code,address):
        with self.lock:
            now=time.monotonic();attempts=self.failures[address]
            while attempts and now-attempts[0]>60:attempts.popleft()
            if len(attempts)>=5:raise Rejected('접속 코드 입력을 잠시 멈추고 1분 후 다시 시도하세요.')
            if not isinstance(code,str) or not code.isascii() or not hmac.compare_digest(code,self.code):
                attempts.append(now);raise Rejected('접속 코드가 맞지 않습니다.')
            for key,value in list(self.sessions.items()):
                if now-value['created']>43200:del self.sessions[key]
            if len(self.sessions)>=128:raise Rejected('접속 세션이 너무 많습니다.')
            token=secrets.token_urlsafe(32);csrf=secrets.token_urlsafe(24)
            self.sessions[token]={'csrf':csrf,'created':now};attempts.clear()
            return token,csrf
    def session(self,header):
        jar=cookies.SimpleCookie()
        try:jar.load(header or '')
        except cookies.CookieError:return None,None
        token=jar['argo_session'].value if 'argo_session' in jar else None
        with self.lock:
            value=self.sessions.get(token)
            return (token,value) if value and time.monotonic()-value['created']<43200 else (None,None)


class Application:
    def __init__(self,workspace,runtime,*,demo=False,code=None,telemetry=None):
        self.ws=Path(workspace).resolve();self.runtime=Path(runtime).resolve();self.demo=demo
        self.code=code or access_code(self.runtime);self.auth=Auth(self.code)
        self.telemetry=telemetry or (Telemetry() if demo else RosTelemetry())
        self.actions=catalogue(self.ws,Path.home()/'.bashrc')
        self.manager=Manager(self.ws,self.actions,self.telemetry,self.runtime,demo=demo)
        self.requests={};self.request_lock=threading.RLock();self.downloads=threading.BoundedSemaphore(2)
        self.speed_file=self.ws/'src/zav_super/config/common.yaml'
        if demo:
            demo_config=self.runtime/'demo-common.yaml'
            if self.speed_file.exists() and not demo_config.exists():
                shutil.copyfile(self.speed_file,demo_config)
            self.speed_file=demo_config
        self.started=time.time()
        self.system_metrics=SystemMetrics(storage_path=self.ws)
        self.epic_map=EpicMapReader(self.manager.epic_map_job)
        self.camera=CameraPreview()
        self.rear_camera=CameraPreview('-rear')
    def start(self):
        if isinstance(self.telemetry,RosTelemetry):
            self.telemetry.start(self.epic_map)
    def close(self):
        self.manager.close()
        if isinstance(self.telemetry,RosTelemetry):self.telemetry.close()
    def state(self):
        result=self.manager.snapshot();result['telemetry']=self.telemetry.snapshot()
        result['system']=self.system_metrics.snapshot()
        result['camera']={**self.camera.snapshot(), 'rear':self.rear_camera.snapshot()}
        result.update(demo=self.demo,hostname=socket.gethostname(),domain=os.environ.get('ROS_DOMAIN_ID','120'),started=self.started,
            diagnostics=DIAGNOSTICS)
        return result
    def mutate(self,path,body,session):
        if not isinstance(body,dict):raise Rejected('JSON 객체가 필요합니다.')
        request_id=body.get('request_id')
        if not isinstance(request_id,str) or not re.fullmatch('[a-f0-9]{32}',request_id):raise Rejected('요청 ID가 필요합니다.')
        key=(session,request_id);fingerprint=hashlib.sha256((path+json.dumps(body,sort_keys=True)).encode()).hexdigest()
        with self.request_lock:
            now=time.monotonic()
            self.requests={k:v for k,v in self.requests.items() if now-v[0]<600}
            if key in self.requests:
                _,previous,response=self.requests[key]
                if previous!=fingerprint:raise Rejected('같은 요청 ID를 다른 명령에 사용할 수 없습니다.')
                return response
            if len(self.requests)>=512:raise Rejected('요청이 너무 많습니다. 잠시 후 다시 시도하세요.')
            confirmed=body.get('ground_confirmed') is True
            if path=='/api/start':
                if set(body)-{'request_id','action','ground_confirmed','distance_m','hover_thrust','epic_profile'}:raise Rejected('허용되지 않은 실행 옵션입니다.')
                if body.get('action') in DASHBOARD_HIDDEN_ACTIONS:
                    raise Rejected('기체 운용 화면에서 센서·추정기 구성을 선택하세요.')
                if 'distance_m' in body and body.get('action')!='super_example':raise Rejected('SUPER 전방 이동에만 거리를 지정할 수 있습니다.')
                if body.get('action') in ('super','super_takeoff') and self.speed_file.exists():
                    speed=speed_setting(self.speed_file)
                    if not speed['profile_default'] and speed['max_vel']==0:
                        raise Rejected('최대 속도가 0 m/s입니다. SUPER를 실행하려면 양수로 저장하세요.')
                response={'job':self.manager.start(body.get('action'),confirmed,distance_m=body.get('distance_m'),hover_thrust=body.get('hover_thrust'),epic_profile=body.get('epic_profile'))}
            elif path=='/api/speed':
                if set(body)!={'request_id','max_vel'} or body['max_vel'] is None:
                    raise Rejected('최대 속도를 입력하세요.')
                response=speed_setting(self.speed_file,body['max_vel'])
            elif path=='/api/epic-boundary':
                if set(body) != {'request_id', 'profile', 'boxes'}:
                    raise Rejected('탐사 설정과 경계값을 입력하세요.')
                response = self.manager.save_epic_boundary(body['profile'], body['boxes'])
            elif path=='/api/stop':
                if set(body)-{'request_id','job','ground_confirmed'}:raise Rejected('허용되지 않은 종료 옵션입니다.')
                response={'job':self.manager.stop(body.get('job'),confirmed)}
            elif path=='/api/diagnostic':
                self.manager.diagnostic(body.get('job'),body.get('command'));response={'ok':True}
            elif path=='/api/demo/state' and self.demo:
                mode=body.get('mode')
                if mode not in ('disarmed','position','offboard','stale'):raise Rejected('잘못된 데모 상태입니다.')
                with self.manager.lock:
                    self.manager.demo_mode=mode;self.manager._demo_status()
                    if mode=='stale':self.telemetry.rx=time.monotonic()-10
                response={'ok':True}
            else:raise Rejected('허용된 동작이 아닙니다.')
            self.requests[key]=(now,fingerprint,response)
            return response
    def bag_files(self,bag):
        root=(self.ws/'bags').resolve()
        if not isinstance(bag,str) or Path(bag).name!=bag or bag in ('.','..'):raise Rejected('잘못된 bag 경로입니다.')
        folder=(root/bag).resolve()
        if folder.parent!=root or not folder.is_dir():raise Rejected('bag 폴더를 찾을 수 없습니다.')
        return folder
    def bags(self):
        root=self.ws/'bags';result=[]
        if not root.is_dir():return result
        def newest(folder):
            stamp=re.search(r'(?<!\d)(\d{6}_\d{6})(?!\d)',folder.name)
            if stamp:return (1,stamp.group(1),folder.name)
            return (0,'',folder.name)
        for folder in sorted(root.iterdir(),key=newest,reverse=True):
            if len(result)==10:break
            if not folder.is_dir() or folder.is_symlink():continue
            metadata=folder/'metadata.yaml'
            if metadata.is_symlink() or not metadata.is_file():continue
            files=[]
            for path in sorted(folder.iterdir()):
                if path.is_file() and not path.is_symlink() and path.suffix in ('.db3','.yaml','.mcap'):
                    files.append({'name':path.name,'bytes':path.stat().st_size})
            if any(Path(f['name']).suffix in ('.db3','.mcap') for f in files):result.append({'name':folder.name,'files':files,'bytes':sum(f['bytes'] for f in files),'saved':(folder/'metadata.yaml').is_file()})
        return result


class Handler(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.1'
    server_version='ArgoControl'
    def setup(self):
        super().setup();self.connection.settimeout(10.)
    @property
    def app(self):return self.server.app
    def log_message(self,format,*args):
        # No access codes, cookies, bodies or URL fragments in server logs.
        if args and str(args[0]).startswith(('POST /api/login','GET /api/')):return
        sys.stderr.write('%s %s\n'%(self.address_string(),format%args))
    def send_headers(self,code,length,content_type='application/json; charset=utf-8',extra=None):
        self.send_response(code);self.send_header('Content-Type',content_type)
        if length is not None:self.send_header('Content-Length',str(length))
        self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Referrer-Policy','no-referrer');self.send_header('X-Frame-Options','DENY')
        self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'")
        for key,value in (extra or {}).items():self.send_header(key,value)
        self.end_headers()
    def reply(self,code,value,extra=None):
        data=json.dumps(value,ensure_ascii=False,allow_nan=False).encode()
        self.send_headers(code,len(data),extra=extra)
        try:self.wfile.write(data)
        except (BrokenPipeError,ConnectionResetError):pass
    def authenticated(self):
        token,value=self.app.auth.session(self.headers_in('Cookie'))
        if not value:self.reply(401,{'error':'접속 코드로 연결해 주세요.'})
        return token,value
    def headers_in(self,name):return self.headers.get(name)
    def origin_ok(self):
        origin=self.headers_in('Origin');host=self.headers_in('Host')
        return origin is not None and origin==f'http://{host}'
    def do_GET(self):
        request=urllib.parse.urlsplit(self.path);path=request.path;query=urllib.parse.parse_qs(request.query)
        if path=='/api/health':
            return self.reply(200,{'app':VERSION,'demo':self.app.demo})
        if path in ('/','/app.js','/style.css','/epic-map.js','/camera-preview.js','/home.css','/home.js'):
            file=STATIC/('index.html' if path=='/' else path[1:]);data=file.read_bytes()
            self.send_headers(200,len(data),mimetypes.guess_type(file)[0] or 'text/plain');self.wfile.write(data);return
        token,session=self.authenticated()
        if not session:return
        try:
            if path=='/api/session':return self.reply(200,{'csrf':session['csrf'],'demo':self.app.demo})
            if path=='/api/speed':return self.reply(200,speed_setting(self.app.speed_file))
            if path=='/api/epic-boundary':
                return self.reply(200, self.app.manager.epic_boundary(query.get('profile', ['gym'])[0]))
            if path=='/api/state':return self.reply(200,self.app.state())
            if path=='/api/epic-map':return self.reply(200,self.app.epic_map.snapshot())
            if path in ('/api/camera/live','/api/camera/live/rear'):
                camera=self.app.rear_camera if path.endswith('/rear') else self.app.camera
                return camera.stream(self, token, framed=query.get('format')==['frames'])
            if path=='/api/logs':return self.reply(200,self.app.manager.logs(query.get('job',[''])[0],int(query.get('offset',['0'])[0])))
            if path=='/api/bags':return self.reply(200,{'bags':self.app.bags()})
            if path=='/api/download':
                folder=self.app.bag_files(query.get('bag',[''])[0]);name=query.get('file',[''])[0]
                if not (folder/'metadata.yaml').is_file():raise Rejected('녹화 종료·저장이 완료된 bag만 다운로드할 수 있습니다.')
                file=(folder/name).resolve()
                if Path(name).name!=name or file.parent!=folder or file.suffix not in ('.db3','.yaml','.mcap') or not file.is_file() or (folder/name).is_symlink():
                    raise Rejected('허용된 bag 파일이 아닙니다.')
                if not self.app.downloads.acquire(blocking=False):return self.reply(429,{'error':'다운로드 2개가 진행 중입니다.'})
                try:
                    size=file.stat().st_size;start=0;end=size-1;code=200
                    request_range=self.headers_in('Range')
                    extra={'Accept-Ranges':'bytes','Content-Disposition':"attachment; filename*=UTF-8''"+urllib.parse.quote(file.name,safe='')}
                    if request_range:
                        match=re.fullmatch(r'bytes=(\d+)-(\d*)',request_range)
                        if not match:return self.reply(416,{'error':'지원하지 않는 범위입니다.'})
                        start=int(match[1]);end=min(int(match[2]) if match[2] else size-1,size-1)
                        if start>end:return self.reply(416,{'error':'파일 범위를 벗어났습니다.'})
                        code=206;extra['Content-Range']=f'bytes {start}-{end}/{size}'
                    length=max(0,end-start+1);self.send_headers(code,length,'application/octet-stream',extra)
                    with open(file,'rb') as source:
                        source.seek(start)
                        while length:
                            chunk=source.read(min(length,262144))
                            if not chunk:break
                            self.wfile.write(chunk);length-=len(chunk)
                finally:self.app.downloads.release()
                return
            self.reply(404,{'error':'찾을 수 없습니다.'})
        except (Rejected,ValueError) as error:self.reply(409,{'error':str(error)})
        except (BrokenPipeError,ConnectionResetError):pass
    def do_POST(self):
        if not self.origin_ok():return self.reply(403,{'error':'다른 사이트에서 보낸 요청은 실행하지 않습니다.'})
        try:
            length=int(self.headers_in('Content-Length') or '-1')
            if not 0<=length<=4096 or self.headers_in('Content-Type')!='application/json':
                return self.reply(400,{'error':'작은 JSON 요청만 허용됩니다.'})
            body=json.loads(self.rfile.read(length))
            if not isinstance(body,dict):raise Rejected('JSON 객체가 필요합니다.')
            if self.path=='/api/login':
                token,csrf=self.app.auth.login(body.get('code'),self.client_address[0])
                return self.reply(200,{'csrf':csrf,'demo':self.app.demo},{'Set-Cookie':f'argo_session={token}; HttpOnly; SameSite=Strict; Path=/; Max-Age=43200'})
            token,session=self.authenticated()
            if not session:return
            if not hmac.compare_digest(self.headers_in('X-CSRF-Token') or '',session['csrf']):
                return self.reply(403,{'error':'세션을 새로 연결하세요.'})
            if self.path=='/api/logout':
                with self.app.auth.lock:self.app.auth.sessions.pop(token,None)
                return self.reply(200,{'ok':True},{'Set-Cookie':'argo_session=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0'})
            self.reply(200,self.app.mutate(self.path,body,token))
        except (Rejected,ValueError,TypeError) as error:self.reply(409,{'error':str(error)})
        except OSError as error:self.reply(500,{'error':'작업 실행 실패: '+str(error)})


class WebServer(ThreadingHTTPServer):
    daemon_threads=True
    allow_reuse_address=True
    def __init__(self,address,app):self.app=app;super().__init__(address,Handler)


def addresses(port,bind):
    if bind not in ('0.0.0.0',''):return [f'http://{bind}:{port}']
    result=['http://127.0.0.1:'+str(port)]
    try:
        for raw in subprocess.check_output(['hostname','-I'],timeout=2).decode().split():
            address=ipaddress.ip_address(raw)
            if address.version==4 and not address.is_loopback and not address.is_link_local:
                result.append(f'http://{address}:{port}')
    except (OSError,ValueError,subprocess.TimeoutExpired):pass
    return list(dict.fromkeys(result))


def existing(runtime):
    try:
        info=json.loads((runtime/'server.json').read_text());proc=read_proc(info['pid'])
        if not proc or proc['start']!=info['proc_start']:return None
        with urllib.request.urlopen(f'http://127.0.0.1:{info["port"]}/api/health',timeout=1) as response:
            if json.load(response).get('app')!=VERSION:return None
        return info
    except (OSError,ValueError,KeyError):return None


def show(info):
    print('ARGO 웹 제어 '+('(DEMO)' if info['demo'] else '(실기 모드: 작업은 버튼을 눌러야 시작)'),flush=True)
    for url in info['urls']:print('  '+url,flush=True)
    print('접속 코드: '+info['code'],flush=True)
    if info.get('public_url'):
        print('고정 접속: '+info['public_url'],flush=True)
        print('개인 북마크: '+info['public_url']+'/#code='+urllib.parse.quote(info['code'],safe=''),flush=True)
    print('휴대폰은 같은 핫스팟/Wi-Fi에서 접속하세요.\n웹 창/SSH를 닫아도 ROS 작업은 유지됩니다. 비행 중단은 RC8 LOW.',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind',default='0.0.0.0');parser.add_argument('--port',type=int,default=8088)
    parser.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parents[2])
    parser.add_argument('--runtime',type=Path);parser.add_argument('--demo',action='store_true')
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--background',action='store_true');modes.add_argument('--foreground',action='store_true')
    parser.add_argument('--stop',action='store_true')
    args=parser.parse_args();runtime=args.runtime or args.workspace/'log'/('web_control_demo' if args.demo else 'web_control')
    runtime=runtime.resolve();runtime.mkdir(parents=True,exist_ok=True)
    if not 1<=args.port<=65535:parser.error('Invalid port')
    previous=existing(runtime)
    if args.stop:
        if previous:os.kill(previous['pid'],signal.SIGTERM);print('웹 서버만 종료 요청했습니다. ROS 작업은 계속 실행됩니다.')
        else:print('웹 서버가 실행 중이지 않습니다.')
        return 0
    if previous:
        if args.foreground:
            print('웹 서버가 이미 실행 중입니다. 기존 웹 서버만 종료한 뒤 서비스를 시작하세요.',file=sys.stderr)
            return 1
        show(previous);return 0
    if args.background:
        command=[sys.executable,str(Path(__file__).resolve()),'--bind',args.bind,'--port',str(args.port),
                 '--workspace',str(args.workspace.resolve()),'--runtime',str(runtime)]
        if args.demo:command.append('--demo')
        with open(runtime/'server.log','ab',buffering=0) as output:
            os.chmod(output.name,0o600)
            process=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        for _ in range(80):
            if process.poll() is not None:break
            info=existing(runtime)
            if info and info['pid']==process.pid:show(info);return 0
            time.sleep(.1)
        print('웹 서버 시작 실패. 확인: '+str(runtime/'server.log'),file=sys.stderr);return 1
    lock=open(runtime/'server.lock','w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:print('동일한 웹 서버가 이미 시작 중입니다.',file=sys.stderr);return 1
    app=Application(args.workspace,runtime,demo=args.demo)
    server=None
    try:
        server=WebServer((args.bind,args.port),app);app.start()
        info={'pid':os.getpid(),'proc_start':read_proc(os.getpid())['start'],'port':args.port,'demo':args.demo,
              'urls':addresses(args.port,args.bind),'code':app.code}
        public_url=os.environ.get('ARGO_WEB_PUBLIC_URL','').rstrip('/')
        if public_url:info['public_url']=public_url
        atomic_json(runtime/'server.json',info);show(info)
        def shutdown(signum,frame):threading.Thread(target=server.shutdown,daemon=True).start()
        signal.signal(signal.SIGINT,shutdown);signal.signal(signal.SIGTERM,shutdown)
        server.serve_forever(poll_interval=.25)
    finally:
        if server:server.server_close()
        app.close();lock.close()
        print('웹 서버 종료. 시작했던 ROS 프로세스는 자동 종료하지 않았습니다.',flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())
