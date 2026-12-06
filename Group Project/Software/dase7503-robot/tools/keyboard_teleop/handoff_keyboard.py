"""Keyboard window. Only keys delivered to this foreground window control the car."""
import json
import math
import queue
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

FORWARD = {"w","up"}
BACK = {"s","down"}
LEFT = {"a"}
RIGHT = {"d"}
CCW = {"q","left"}
CW = {"e","right"}
DRIVE_KEYS = FORWARD|BACK|LEFT|RIGHT|CCW|CW
BOARD_READY = ("READY DASE7503-PI-KEYS-4 READY", "READY DASE7503-PI-KEYS-5 READY")
LIFT_KEYS = {"1":"INIT", "2":"UP", "3":"DOWN", "4":"STOP", "5":"RESET",
             "kp_1":"INIT", "kp_2":"UP", "kp_3":"DOWN", "kp_4":"STOP", "kp_5":"RESET"}
LIFT_NAMES = {"INIT":"低位初始化", "UP":"抬升", "DOWN":"下降",
              "STOP":"停止升降输出", "RESET":"复位升降故障"}
LIFT_PHASES = {"idle":"升降空闲", "assumed":"低位已初始化", "moving":"升降动作中",
               "complete":"升降完成", "stopped":"升降已停止", "fault":"升降故障",
               "unknown":"升降状态未知"}
KEY_ALIASES = {"up":"w", "down":"s", "left":"q", "right":"e",
               "kp_1":"1", "kp_2":"2", "kp_3":"3", "kp_4":"4", "kp_5":"5"}


def command(keys):
    x = int(bool(keys & FORWARD))-int(bool(keys & BACK))
    y = int(bool(keys & LEFT))-int(bool(keys & RIGHT))
    r = int(bool(keys & CCW))-int(bool(keys & CW))
    scale = 60 / max(1, math.hypot(x,y))
    return round(x*scale), round(y*scale), 350*r


def failure_text(line):
    lower=line.lower()
    if "timed out" in lower or "no route" in lower or "unreachable" in lower:
        return "SSH 暂时连不到树莓派"
    if "permission denied" in lower: return "SSH 或串口访问被拒绝"
    if "host key" in lower: return "树莓派 SSH 主机指纹未通过核对"
    if "expected one esp32" in lower or "usb disconnected" in lower: return "树莓派尚未连到 ESP32 串口"
    return line[:140] if line else "等待树莓派恢复连接"


class KeyboardWindow:
    def __init__(self, root, argv, trace_path=None, target=""):
        self.root = root
        root.title("DASE7503 小车遥控")
        root.minsize(460, 300)
        self.keys, self.blocked = set(), set()
        self.ready = self.closed = False
        self.identified = False
        self.last_state = 0.
        self.board_version = 0
        self.lift_phase = "unknown"
        self.lift_estimate = "unknown"
        self.lift_fault = False
        self.lift_down = set()
        self.display_keys = True
        self.last_keys_tx = 0.
        self.lift_state = tk.StringVar(value="升降：等待 v5 反馈")
        self.argv, self.target = argv, target
        self.ending=threading.Event()
        self.proc=None
        self.proc_session=0
        self.ui_session=0
        self.lock=threading.Lock()
        self.inbox = queue.Queue()
        self.status = tk.StringVar(value="正在连接树莓派…")
        self.state = tk.StringVar(value="等待 ESP32")
        panel = ttk.Frame(root,padding=20)
        panel.pack(fill="both",expand=True)
        ttk.Label(panel,textvariable=self.status,font=("Microsoft YaHei UI",14,"bold")).pack(anchor="w")
        ttk.Label(panel,textvariable=self.state).pack(anchor="w",pady=(3,15))
        for label in ("W / S 或 ↑ / ↓     前进、后退", "A / D                    向左、向右平移",
                      "Q / E 或 ← / →     原地左转、右转", "W + Q / W + E       行驶中左转、右转",
                      "1 低位初始化（人工把平台放最低）  ·  2 抬升  ·  3 下降",
                      "4 停止升降输出  ·  5 复位升降故障（v5 固件）",
                      "空格停车保位  ·  松键停车  ·  Esc 退出"):
            ttk.Label(panel,text=label,font=("Microsoft YaHei UI",11)).pack(anchor="w",pady=1)
        ttk.Label(panel,textvariable=self.lift_state,font=("Microsoft YaHei UI",11,"bold")).pack(anchor="w",pady=(8,0))
        ttk.Button(panel,text="停车",command=self.stop).pack(anchor="w",pady=(12,0))
        root.bind("<KeyPress>",self.press)
        root.bind("<KeyRelease>",self.release)
        root.bind("<FocusOut>",lambda event: self.stop())
        root.protocol("WM_DELETE_WINDOW",self.close)
        self.trace = open(trace_path,"w",encoding="utf-8",buffering=1) if trace_path else None
        self.trace_left = 1200
        threading.Thread(target=self.read_ssh,daemon=True).start()
        root.after(15,self.poll)

    def read_ssh(self):
        session=0
        while not self.ending.is_set():
            session+=1
            self.inbox.put((session,"trying",""))
            proc=None
            error=""
            try:
                if self.ending.is_set(): break
                proc=subprocess.Popen(self.argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT,encoding="utf-8",errors="replace",
                                      bufsize=1,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
                with self.lock:
                    if self.ending.is_set():
                        proc.terminate()
                    else:
                        self.proc,self.proc_session=proc,session
                for line in proc.stdout:
                    line=line.strip()
                    self.inbox.put((session,"line",line))
                    if line and not line.startswith(("READY ","P ","STATE ","FAULT ","LIFT ")): error=line
                proc.wait()
            except (OSError,subprocess.SubprocessError) as exc:
                error=str(exc)
            finally:
                with self.lock:
                    if self.proc is proc: self.proc=None
                if proc:
                    if proc.poll() is None: proc.terminate()
                    for stream in (proc.stdin, proc.stdout):
                        try:
                            stream.close()
                        except (OSError, ValueError):
                            pass
            self.inbox.put((session,"lost",failure_text(error)))
            if self.ending.wait(2.): break

    def send(self,line):
        with self.lock:
            proc=self.proc
            valid_session=self.proc_session==self.ui_session
        if self.closed or not valid_session or proc is None or proc.poll() is not None: return
        try:
            proc.stdin.write(line+"\n")
            proc.stdin.flush()
        except (BrokenPipeError,OSError,ValueError):
            self.ready=False

    def stop(self):
        self.blocked.update(self.keys)
        self.keys.clear()
        self.send("STOP")
        self.publish_keys()

    def halt(self):
        """Stop wheels without disarming, so INIT/UP/DOWN do not need a re-enable."""
        self.blocked.update(self.keys)
        self.keys.clear()
        self.send("STOP")

    def lift(self,action):
        """One-shot lift request. The Pi bridge adds the request id and keepalive."""
        if not self.identified or self.board_version<5:
            self.lift_state.set("升降：本车固件没有升降接口（需要 v5）")
            return False
        if not self.ready or time.monotonic()-self.last_state>1.0:
            self.lift_state.set("升降：没有新鲜的车况反馈，未发送")
            return False
        if self.lift_phase=="moving":
            self.lift_state.set("升降：动作进行中，等它结束")
            return False
        if action in ("INIT","UP","DOWN") and not getattr(self,"armed",False):
            self.lift_state.set("升降：先点“启用键盘”，再操作升降")
            return False
        if action=="UP" and self.lift_estimate=="unknown":
            self.lift_state.set("升降：先按 1 做低位初始化")
            return False
        if action=="UP" and self.lift_estimate=="up":
            self.lift_state.set("升降：已在抬升位")
            return False
        if action=="DOWN" and self.lift_estimate=="down":
            self.lift_state.set("升降：已在低位")
            return False
        self.halt()
        self.send("LIFT "+action)
        self.lift_state.set(f"已请求{LIFT_NAMES[action]}：先停车，约 1 秒后执行")
        return True

    def on_lift_state(self,row):
        try:
            fields=dict(p.split("=",1) for p in row.split()[1:] if "=" in p)
        except ValueError:
            return
        self.lift_phase=fields.get("phase","unknown")
        self.lift_estimate=fields.get("estimate","unknown")
        self.lift_fault=fields.get("fault")=="1"
        label=LIFT_PHASES.get(self.lift_phase,self.lift_phase)
        if self.lift_phase=="complete":
            label+=" · "+("抬升位保持中" if self.lift_estimate=="up" else "低位")
        error=fields.get("error","none")
        if error not in ("","none"):
            label+=" · "+error
        self.lift_state.set(label)
        self.publish_keys()

    def keyboard_state(self):
        keys = sorted({KEY_ALIASES.get(k, k) for k in set(self.keys) | set(self.lift_down)})
        return {"keys":keys, "armed":bool(getattr(self,"armed",False)),
                "lift":self.lift_phase, "fault":bool(self.lift_fault),
                "version":self.board_version}

    def publish_keys(self):
        if not getattr(self,"display_keys",False):
            return
        self.send("K "+json.dumps(self.keyboard_state(),separators=(",",":"),ensure_ascii=False))

    def press(self,event):
        key=event.keysym.lower()
        if key=="escape": self.close(); return "break"
        if key=="space": self.stop(); return "break"
        if key in LIFT_KEYS:
            if key not in self.lift_down:
                self.lift_down.add(key)
                self.lift(LIFT_KEYS[key])
            self.publish_keys()
            return "break"
        if key in DRIVE_KEYS:
            if not self.ready: self.blocked.add(key)
            elif key not in self.blocked: self.keys.add(key)
            self.publish_keys()
            return "break"

    def release(self,event):
        key=event.keysym.lower()
        if key in LIFT_KEYS:
            self.lift_down.discard(key)
            return "break"
        self.blocked.discard(key)
        old=command(self.keys)
        self.keys.discard(key)
        if old!=(0,0,0) and command(self.keys)==(0,0,0):
            self.send("STOP")
        self.publish_keys()

    def poll(self):
        ticket=None
        while True:
            try: session,event,row=self.inbox.get_nowait()
            except queue.Empty: break
            if event in ("trying","lost"):
                self.ui_session=session
                self.ready=self.identified=False
                self.lift_down.clear()
                self.blocked.update(self.keys)
                self.keys.clear()
                ticket=None
                self.status.set("正在连接树莓派…" if session==1 and event=="trying" else "正在自动重连 · 小车待机")
                if event=="lost":
                    self.state.set(row)
                    if self.trace and self.trace_left:
                        self.trace.write("LINK "+row+"\n"); self.trace_left-=1
                continue
            if session!=self.ui_session: continue
            if self.trace and self.trace_left and row and not row.startswith("P "):
                self.trace.write(row+"\n")
                self.trace_left -= 1
            if row.startswith("READY "):
                self.keys.clear()
                self.lift_down.clear()
                self.lift_fault=False
                self.ready=False
                self.identified=row in BOARD_READY
                self.board_version=((5 if "KEYS-5" in row else 4) if self.identified else 0)
                if self.identified:
                    self.state.set("已连树莓派，正在接收小车状态")
                    self.lift_state.set("升降：等待状态" if self.board_version>=5
                                        else "升降：本车为 v4，没有升降接口")
                else:
                    self.stop()
                    self.status.set("车板固件版本不匹配")
                    self.state.set("车板回报了其他版本")
            elif row.startswith("P ") and row[2:].isdigit():
                ticket=row[2:]
            elif row.startswith("STATE "):
                if not self.identified: continue
                self.last_state=time.monotonic()
                self.ready=True
                self.status.set("已连接 · v5 底盘 · 可升降" if self.board_version>=5
                                else "已连接 · v4 底盘 · 无升降")
                state=dict(p.split("=",1) for p in row.split()[1:] if "=" in p)
                mv=int(state.get("mv","0"))
                mode="驱动中" if state.get("active")=="1" else "静止"
                if state.get("fault")=="1": mode="车轮/升降保护，请松键停车"
                elif mv<6100: mode="等待电机电池"
                self.state.set(f"{mode}     板载电压 {mv/1000:.2f} V")
            elif row.startswith("LIFT STATE "):
                self.on_lift_state(row)
            elif row.startswith("LIFT REFUSED "):
                fields=dict(p.split("=",1) for p in row.split()[1:] if "=" in p)
                self.lift_state.set("升降被拒绝："+fields.get("reason","unknown"))
            elif row:
                self.state.set(failure_text(row))
        if self.ready and time.monotonic()-self.last_state>1.0:
            self.stop()
            self.ready=False
            self.status.set("等待小车实时状态 · 已停车")
        now=time.monotonic()
        if (getattr(self,"display_keys",False) and now-getattr(self,"last_keys_tx",0.)>=.15):
            self.last_keys_tx=now
            self.publish_keys()
        if ticket is not None and self.identified:
            x,y,r=command(self.keys) if self.ready else (0,0,0)
            self.send(f"V {ticket} {x} {y} {r}")
        if not self.closed: self.root.after(15,self.poll)

    def close(self):
        if self.closed: return
        self.stop()
        self.closed=True
        self.ending.set()
        with self.lock: proc=self.proc
        if proc is not None:
            try:
                proc.stdin.close()
                proc.wait(timeout=.8)
            except (OSError,ValueError,subprocess.TimeoutExpired):
                if proc.poll() is None: proc.terminate()
        if self.trace: self.trace.close()
        self.root.destroy()
