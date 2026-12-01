param([string]$Compiler = '')
$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Compiler)) {
    $gcc = Get-Command gcc -ErrorAction SilentlyContinue
    if ($gcc) { $Compiler = $gcc.Source }
}
if ([string]::IsNullOrWhiteSpace($Compiler) -or
    -not (Test-Path -LiteralPath $Compiler -PathType Leaf)) {
    throw 'GCC not found. Pass -Compiler <path-to-gcc.exe> or add gcc to PATH.'
}
$raceRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
Push-Location $raceRoot
try {
    $common = @('-std=c99', '-Wall', '-Wextra', '-Werror', '-Itests/race/stubs', '-IConfig', '-IControl', '-IApp', '-IHardware', '-include', 'tests/race/stubs/board.h')
    $cases = @(
        @{ Name = 'test_race'; Extra = @(); Sources = @('App/race_fsm.c', 'Hardware/vision.c', 'App/race_task_plan.c') },
        @{ Name = 'test_uart'; Extra = @(); Sources = @('App/race_fsm.c', 'Hardware/vision.c', 'Hardware/bsp_uart_router.c') },
        @{ Name = 'test_ring'; Extra = @(); Sources = @('App/race_fsm.c', 'Hardware/vision.c', 'App/app_ring_align.c') },
        @{ Name = 'test_app'; Extra = @('-include', 'tests/race/stubs/board.h', '-include', 'tests/race/stubs/config.h'); Sources = @('App/race_fsm.c', 'App/app_race.c', 'App/race_ui.c', 'App/app_pick_fsm.c', 'App/app_pick_motion.c', 'App/race_task_plan.c') }
    )
    foreach ($case in $cases) {
        $source = 'tests/race/' + $case.Name + '.c'
        $binary = 'tests/race/' + $case.Name + '.exe'
        $compileArgs = $common + $case.Extra + @($source) + $case.Sources + @('-lm', '-o', $binary)
        & $Compiler @compileArgs
        if ($LASTEXITCODE -ne 0) { throw ('Compile failed: ' + $case.Name) }
        & (Join-Path $raceRoot $binary)
        if ($LASTEXITCODE -ne 0) { throw ('Test failed: ' + $case.Name) }
    }
    # PID_Test shares the existing USART3 router rather than adding callbacks.
    & $Compiler @common -DAPP_RUN_MODE=4 -DAPP_PID_TEST_ENABLE=1 tests/race/test_uart.c App/race_fsm.c Hardware/vision.c Hardware/bsp_uart_router.c -lm -o tmp/test_uart_pid.exe
    if ($LASTEXITCODE) { throw 'PID_Test USART3 router compile failed' }
    & (Join-Path $raceRoot 'tmp/test_uart_pid.exe')
    if ($LASTEXITCODE) { throw 'PID_Test USART3 router test failed' }
    if (Get-Command python -ErrorAction SilentlyContinue) {
@'
# Run the real OpenMV command loop; camera/recognition are mocked.
import ast, runpy
from pathlib import Path
from types import SimpleNamespace as NS
config=NS(**runpy.run_path('vision_openmv_stm32_v4_redownload/OpenMV/config.py'))
class Finished(Exception): pass
class Clock:
    now=0
    def ticks_ms(self): self.now+=50;return self.now
    def ticks_diff(self,a,b): return a-b
    def ticks_add(self,a,b): return a+b
    def sleep_ms(self,n): pass
clock=Clock()
packets=[[('ALIGN','2','1')],[('CANCEL',)],[('CANCEL',)],
         [('ALIGN','2','2')],[('STEP_DONE','0','1')],[],
         [('ARRIVED','RING','2','0','0','2','4')],[('STATUS',)]]
class Serial:
    sent=[]
    def poll(self):
        if not packets: raise Finished()
        if len(packets)==3:
            assert len([p for p in self.sent if p[0]=='POS' and p[-2]==2])==1, 'cached pre-STEP_DONE coordinates retransmitted as a new sample'
        return packets.pop(0)
    def send(self,*args): self.sent.append(args)
class Board:
    completed=0
    def locked(self): return False
class LCD:
    def update(self,*a): pass
class Area:
    confirmed=False
    def __init__(self,*a): pass
class Track:
    hits=3;miss=0;last_measured=0
    def __init__(self): self.x=NS(x=160);self.y=NS(x=120)
    def voted_digit(self,now): return 2
class Finder:
    def __init__(self): self.reset()
    def reset(self): self.tracks=[Track()];self.cycle=0
    def process(self,img):
        self.cycle+=1
        if self.cycle%2:
            self.tracks[0].last_measured=clock.now
            self.tracks[0].x.x=160 if self.cycle==1 else 150
utils=NS(PacketSerial=Serial,TaskBoard=Board,TaskLCD=LCD,
         PersistentDiskGate=lambda:None,MaterialTracker=lambda:None,
         MaterialArea=Area,RingFinder=Finder)
tree=ast.parse(Path('vision_openmv_stm32_v4_redownload/OpenMV/main.py').read_text(encoding='utf-8'))
tree.body=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('Job','choose_ring','main')]
env=dict(C=config,U=utils,time=clock,camera_create=lambda:NS(snapshot=lambda:None),camera_mode=lambda *a:None)
exec(compile(tree,'actual_openmv_main','exec'),env)
try: env['main']()
except Finished: pass
sent=Serial.sent
assert ('CANCELLED','RING_ALIGN',2) in sent and ('ACK','IDLE') in sent
assert ('ACK','ALIGN',2,2) in sent and ('ACK','STEP_DONE',0) in sent
assert ('POS','RING',2,0,0,160,120,2,0) in sent
assert ('POS','RING',2,-10,0,150,120,2,1) in sent
assert ('ACK','ARRIVED',2) in sent and sent[-1][0:2]==('STATUS','IDLE')
print('PASS: actual OpenMV ALIGN/CANCEL/idle ACK/restart/STEP_DONE/ARRIVED/STATUS loop (mock camera)')
# Run the same real loop for static colour material with a measured top-face stub.
class StaticImage:
    def to_grayscale(self,copy=True): return object()
class StaticTracker:
    def __init__(self): self.clear()
    def clear(self): self.items=[];self.hits=0
    def update(self,detections,now):
        assert all(d[0]==6 for d in detections), "unrequested colours occupied tracker slots"
        self.hits+=1
        self.items=[NS(seen=True,fresh_hits=self.hits,label=6,id=19,measured_x=172,measured_y=115,kx=NS(x=99),ky=NS(x=99))]
def detect_static(img,gray,disk,static_test=False):
    assert disk is None and static_test
    return [(1,20,20,12,90),(2,30,30,12,90),(3,40,40,12,90),(6,172,115,12,90)]
clock=Clock();Serial.sent=[]
packets=[[('ALIGN_MATERIAL','6','3')],[],[],[('STEP_DONE','0','1')],[],
         [('ARRIVED','RING','6','0','0','3','4')],[('STATUS',)],
         [('ALIGN_MATERIAL','6','4')],[],[],
         [('ARRIVED','MATERIAL_STATIC','6','0','0','4','4')],[('STATUS',)]]
# First job intentionally sends the wrong subject: ERR but remains active until cancel.
# Explicitly cancel before starting the next job.
packets.insert(7,[('CANCEL',)])
class StaticSerial(Serial):
    def poll(self):
        if not packets: raise Finished()
        return packets.pop(0)
utils=NS(PacketSerial=StaticSerial,TaskBoard=Board,TaskLCD=LCD,
         PersistentDiskGate=lambda:None,MaterialTracker=StaticTracker,
         material_candidates=detect_static,MaterialArea=Area,RingFinder=Finder)
tree=ast.parse(Path('vision_openmv_stm32_v4_redownload/OpenMV/main.py').read_text(encoding='utf-8'))
tree.body=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('Job','choose_ring','choose_static_material','main')]
env=dict(C=config,U=utils,time=clock,camera_create=lambda:NS(snapshot=StaticImage),camera_mode=lambda *a:None)
exec(compile(tree,'actual_openmv_static_main','exec'),env)
try: env['main']()
except Finished: pass
sent=StaticSerial.sent
assert ('ACK','ALIGN_MATERIAL',6,3) in sent
assert ('POS','MATERIAL_STATIC',6,12,-5,172,115,3,0) in sent
assert ('POS','MATERIAL_STATIC',6,12,-5,172,115,3,1) in sent
assert ('ERR','ALIGN_SESSION') in sent and ('ACK','ARRIVED',3) not in sent
assert ('ACK','ARRIVED',4) in sent and sent[-1][0:2]==('STATUS','IDLE')
job=env['Job']('MATERIAL_STATIC_ALIGN',6,8,8,0,35000,4)
choose=env['choose_static_material']
a=NS(seen=True,fresh_hits=3,label=6,id=1); b=NS(seen=True,fresh_hits=3,label=6,id=2)
assert choose(NS(items=[a]),job) is a
assert choose(NS(items=[]),job) is None and job.track_id==1
for items,expected in [([a,b],'MATERIAL_AMBIGUOUS'),([b],'MATERIAL_TARGET_CHANGED')]:
    try: choose(NS(items=items),job);raise AssertionError('identity guard bypassed')
    except ValueError as exc: assert str(exc)==expected
# Real tracker: missed frames cannot count toward consecutive confirmation;
# raw measurement remains independent of Kalman motion history.
import math
tracktree=ast.parse(Path('vision_openmv_stm32_v4_redownload/OpenMV/utils.py').read_text(encoding='utf-8'))
tracktree.body=[n for n in tracktree.body if isinstance(n,ast.ClassDef) and n.name in ('KF','Track','MaterialTracker')]
trackenv=dict(time=clock,math=math,clamp=lambda x,a,b:max(a,min(b,x)),
              MOVE_PX_S=10,STILL_PX_S=3,MOVE_MS=200,STILL_MS=200,TRACK_MISSES=5)
exec(compile(tracktree,'actual_material_tracker','exec'),trackenv)
tracker=trackenv['MaterialTracker']()
for tick,x in [(0,160),(50,161),(100,162)]: tracker.update([(6,x,120,12,90)],tick)
assert tracker.items[0].fresh_hits==3
tracker.update([],150);tracker.update([(6,170,120,12,90)],200)
assert tracker.items[0].hits==4 and tracker.items[0].fresh_hits==1
assert tracker.items[0].measured_x==170 and tracker.items[0].kx.x!=170
freshjob=env['Job']('MATERIAL_STATIC_ALIGN',6,8,8,0,35000,5)
assert choose(tracker,freshjob) is None
tracker.update([(6,170,120,12,90)],250);tracker.update([(6,170,120,12,90)],300)
assert choose(tracker,freshjob) is tracker.items[0]
# Detector exceptions must report failure/IDLE and still process STATUS.
clock=Clock();Serial.sent=[];packets=[[('ALIGN_MATERIAL','6','7')],[('STATUS',)]]
def broken_detector(*a,**kw): raise MemoryError('test allocation failure')
utils.material_candidates=broken_detector
env.update(U=utils,time=clock)
try: env['main']()
except Finished: pass
assert ('ERR','MATERIAL_DETECT_FAILED') in Serial.sent
assert Serial.sent[-1][0:2]==('STATUS','IDLE')
utils.material_candidates=detect_static
class BrokenGray(StaticImage):
    def to_grayscale(self,copy=True): raise MemoryError('gray allocation')
def broken_snapshot(): raise RuntimeError('camera capture')
for snapshot,error in [(BrokenGray,'MATERIAL_DETECT_FAILED'),(broken_snapshot,'MATERIAL_CAMERA_FAILED')]:
    clock=Clock();Serial.sent=[];packets=[[('ALIGN_MATERIAL','6','8')],[('STATUS',)]]
    env.update(time=clock,camera_create=lambda:NS(snapshot=snapshot))
    try: env['main']()
    except Finished: pass
    assert ('ERR',error) in Serial.sent
    assert Serial.sent[-1][0:2]==('STATUS','IDLE')
clock=Clock();Serial.sent=[];packets=[[('ALIGN_MATERIAL','6','9')],[('STATUS',)]]
env.update(time=clock,camera_create=lambda:NS(snapshot=StaticImage),camera_mode=lambda *a:broken_snapshot())
try: env['main']()
except Finished: pass
assert ('ERR','MATERIAL_CAMERA_FAILED') in Serial.sent
assert ('ACK','ALIGN_MATERIAL',6,9) not in Serial.sent
assert Serial.sent[-1][0:2]==('STATUS','IDLE')
print('PASS: real material tracker consecutive sightings/raw coordinates and detector failure recovery')
# Idle preview is optional. A capture exception must not terminate UART
# processing, repeat every poll, or emit unsolicited READY during an ALIGN.
clock=Clock();Serial.sent=[];packets=[[],[],[('CANCEL',)],[('STATUS',)]]
preview_calls=[]
def broken_idle_preview():
    preview_calls.append(1)
    raise RuntimeError('idle preview capture failed')
env.update(time=clock,camera_create=lambda:NS(snapshot=broken_idle_preview),camera_mode=lambda *a:None)
try: env['main']()
except Finished: pass
assert len(preview_calls)==1
assert Serial.sent.count(('READY','IDLE'))==1
assert ('ACK','IDLE') in Serial.sent and Serial.sent[-1][0:2]==('STATUS','IDLE')
print('PASS: idle preview failure preserves CANCEL/STATUS and disables repeated capture')
# Execute the actual top-face detector: explicit static mode alone may omit disk.
tree=ast.parse(Path('vision_openmv_stm32_v4_redownload/OpenMV/utils.py').read_text(encoding='utf-8'))
tree.body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='material_candidates']
import math
detenv=dict(math=math,color_blobs=lambda img:[(6,100,100,85,85,30,30,700)],
            a=lambda obj,k,default=0:getattr(obj,k,default),MATERIAL_HOUGH_THRESHOLD=1200,CAP_R_MIN=7,CAP_R_MAX=31)
exec(compile(tree,'actual_top_face','exec'),detenv)
class Img:
    def width(self): return 320
    def height(self): return 240
    def find_circles(self,**kw): return [NS(x=100,y=100,r=12,magnitude=2000)]
find=detenv['material_candidates'];img=Img()
assert find(img,img,None)==[]
assert find(img,img,(100,100,100))==[] # centre of disk is not its material ring
assert len(find(img,img,None,static_test=True))==1
img.find_circles=lambda **kw:[]
assert find(img,img,None,static_test=True)==[] # colour blob alone is not a top face
print('PASS: actual static-colour command loop, post-step samples, ARRIVED subject, identity/ambiguity/loss guards and original top-face/disk gate')

# Exercise the real framed UART decoder, not just decoded command tuples.
tree=ast.parse(Path('vision_openmv_stm32_v4_redownload/OpenMV/utils.py').read_text(encoding='utf-8'))
tree.body=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PacketSerial']
class UART:
    pending=b''
    def __init__(self,*a,**kw): pass
    def any(self): return len(self.pending)
    def read(self,n): data=self.pending[:n];self.pending=self.pending[n:];return data
env=dict(C=config,UART=UART)
exec(compile(tree,'actual_openmv_serial','exec'),env)
serial=env['PacketSerial']()
def wire(seq,body):
    header='%d,%d,%s'%(seq,len(body),body);crc=0
    for ch in header: crc^=ord(ch)
    return ('@%s*%02X\n'%(header,crc)).encode('ascii')
serial.uart.pending=wire(100,'STATUS');assert serial.poll()==[['STATUS']]
serial.uart.pending=wire(0,'ALIGN,2,1');assert serial.poll()==[]
serial.uart.pending=wire(0,'CANCEL')[:-3]+b'ZZ\n';assert serial.poll()==[]
serial.uart.pending=wire(0,'CANCEL')+wire(1,'ALIGN,2,1')
assert serial.poll()==[['CANCEL'],['ALIGN','2','1']]
serial.uart.pending=wire(1,'ALIGN,2,1');assert serial.poll()==[]
serial.uart.pending=wire(0,'CANCEL');assert serial.poll()==[['CANCEL']]
print('PASS: actual V4 UART sequence recovery after MCU-only reset via valid CANCEL; corrupt CANCEL and replayed motion rejected')
'@ | python -
        if ($LASTEXITCODE) { throw 'OpenMV ring command-loop regression failed' }
    }
} finally {
    Pop-Location
}
