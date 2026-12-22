"""events - post mission "thinking / execution" events to the R1-D robot-POV dashboard (r1d-pov, port 8099; was ev.py,
same code as the dashboard's own ~/r1d_pov/ev.py of 2026-11-14; only the docstring and the self-test text differ).

    from r1d_plates.events import ev, ev_flush
    ev("perceive", "3 plates found", "pink 200 mm @ (0.52, 0.10) ...", level="ok", image=overlay_bgr)
    ev("plan", "grasp pink plate", level="plan", code=plan_text)

ev(phase, title, detail="", level="info", image=None, code=None, t=None, what=None, how=None, changed=None) -> None
    level  : info | plan | act | ok | warn | error   (colour on the dashboard)
    image  : optional perception overlay, numpy BGR array (JPEG-encoded here, longest side <= 1280) or JPEG bytes
    code   : optional text snippet (shown collapsible)
    t      : event time (epoch s), default now
    what   : optional, what the robot is doing (e.g. "把蓝色盘子从桌沿拉出来")
    how    : optional, how: "joint move" | "lift" | "drive" | "turn" | "gripper" (or Chinese; the dashboard translates)
    changed: optional, what was corrected (e.g. "左手向内 10 mm") - shown as a "修正" chip on the dashboard
    The dashboard (pov.py) translates known English phrases to Chinese and keeps the original in the event's "en".
Never raises and never blocks the caller: events go through a bounded queue (newest are dropped if the dashboard is
unreachable for long) and are POSTed by one daemon thread with a 2 s timeout, bypassing any HTTP proxy.
Target URL: env R1D_POV_EVENTS (default http://127.0.0.1:8099/events; from the laptop use
http://<NX_HOST>:8099/events). ev_flush(timeout_s) waits until the queue is drained (e.g. at mission end).
Only the standard library is required; numpy/cv2 only when image= is a numpy array.
"""
import base64
import json
import os
import queue
import threading
import time
import urllib.request

URL = os.environ.get("R1D_POV_EVENTS", "http://127.0.0.1:8099/events")
_Q = queue.Queue(maxsize=300)
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))
_STARTED = threading.Event()
_LOCK = threading.Lock()
dropped = 0


def _encode(image):
    if image is None:
        return None
    if isinstance(image, (bytes, bytearray, memoryview)):
        return bytes(image)
    import cv2  # noqa: PLC0415  (only needed for numpy images)
    h, w = image.shape[:2]
    s = 1280.0 / max(h, w)
    if s < 1.0:
        image = cv2.resize(image, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, enc = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return enc.tobytes() if ok else None


def _worker():
    while True:
        e, image = _Q.get()
        try:
            jpg = _encode(image)
            if jpg:
                e["image_b64"] = base64.b64encode(jpg).decode("ascii")
            req = urllib.request.Request(URL, data=json.dumps(e, ensure_ascii=False, default=str).encode("utf-8"),
                                         headers={"Content-Type": "application/json"}, method="POST")
            _OPENER.open(req, timeout=2.0).read()
        except Exception:  # noqa: BLE001  (dashboard down / bad image: never disturb the mission)
            pass
        finally:
            _Q.task_done()


def _start():
    with _LOCK:
        if not _STARTED.is_set():
            threading.Thread(target=_worker, daemon=True, name="r1d-pov-ev").start()
            _STARTED.set()


# ---- 面板显示汉化: 路点名 / 备注 / 阶段名等英文 -> 中文 (所有任务脚本都经 ev() 发送, 这里统一处理) ----
import re as _re

_PHRASES = [  # (正则, 替换) 先长后短; 数字原样保留
    (r"(\d+) cm above the press point, jaws closed, fingertips down", r"按压点上方 \1 cm，夹爪闭合，指尖朝下"),
    (r"pre-grasp: jaws open beside the rim, (\d+) cm out along the approach", r"预抓取：夹爪张开，在盘沿旁，沿接近方向外退 \1 cm"),
    (r"taught posture, forearms raised ([\d.]+) rad \(elbow\) to clear the desk; jaws opening", r"示教姿态，前臂（肘）抬高 \1 rad 避开桌面；夹爪张开中"),
    (r"close \(([\d.]+)\): contact stops the jaws", r"闭合（\1）：接触后夹爪停止"),
    (r"pull (\d+) mm toward the robot at <= (\d+) mm/s", r"向机器人方向拉 \1 mm，速度 ≤ \2 mm/s"),
    (r"plate (\d+) cm up; hold, check the grip", r"盘子抬起 \1 cm；保持，检查夹持"),
    (r"(\d+) cm above the pre-grasp", r"预抓取点上方 \1 cm"),
    (r"(\d+) cm above the press point", r"按压点上方 \1 cm"),
    (r"(\d+) cm straight up", r"垂直上抬 \1 cm"),
    (r"(\d+) cm up", r"上抬 \1 cm"),
    (r"fingertips ([\d.]+) mm into the well floor", r"指尖压入盘底 \1 mm"),
    (r"lower finger under the lip, upper over it", r"下指在盘沿下方，上指在盘沿上方"),
    (r"back out along the approach", r"沿接近方向退出"),
    (r"back: set the plate down", r"退回：把盘子放下"),
    (r"open to the pinch gap", r"张开到捏取间距"),
    (r"ready \(taught family\), jaws closed", r"预备位（示教系列），夹爪闭合"),
    (r"ready \(taught family\)", r"预备位（示教系列）"),
    (r"via \(tool straight line\)", r"途经点（工具直线）"),
    (r"to_(hover|ready)_via(\d+)", lambda m: "前往" + {"hover": "悬停", "ready": "预备"}[m.group(1)] + "途经点" + m.group(2)),
    (r"pull_via(\d+)", r"拉盘途经点\1"),
    (r"lift(\d+)", r"抬起\1"),
]
_WORDS = {
    "above_press": "按压点上方", "above": "上方", "clear": "离开", "close": "闭合", "hover": "悬停", "insert": "伸入",
    "lift_off": "抬离", "lift_low": "低抬", "lower": "下降", "open": "张开", "pre": "预抓取", "press": "按压",
    "pull": "拉盘", "pick": "抓取", "coop": "协同", "ready_end": "预备结束", "ready": "预备", "retreat": "退出",
    "up": "上抬", "via": "途经点", "contact": "接触", "near": "靠近", "touch": "触碰",
}
_PH = [(_re.compile(r"(?<![A-Za-z_])" + a + r"(?![A-Za-z_])"), b) for a, b in _PHRASES]
_WD = _re.compile(r"(?<![A-Za-z_/.\-])(" + "|".join(sorted(_WORDS, key=len, reverse=True)) + r")(?![A-Za-z_/.\-])")


def zh(text):
    """仅替换已知的英文路点名/备注片段, 其余内容(含中文、数字、单位)原样保留。"""
    text = str(text)
    if not _re.search(r"[A-Za-z]{2,}", text):
        return text
    for rx, rep in _PH:
        text = rx.sub(rep, text)
    return _WD.sub(lambda m: _WORDS[m.group(1)], text)


def ev(phase, title, detail="", level="info", image=None, code=None, t=None, what=None, how=None, changed=None):
    global dropped
    try:
        _start()
        e = {"t": float(t) if t is not None else time.time(), "phase": zh(phase), "title": zh(title),
             "detail": zh(detail or ""), "level": str(level)}
        if code:
            e["code"] = str(code)
        for k, v in (("what", what), ("how", how), ("changed", changed)):
            if v:
                e[k] = zh(v)
        raw = {"phase": phase, "title": title, "detail": detail, "what": what, "how": how, "changed": changed}
        en = {k: str(v) for k, v in raw.items() if v and str(v) != e.get(k)}
        if en:
            e["en"] = en               # the untouched original text (dashboard: tooltip / grey line)
        if image is not None and not isinstance(image, (bytes, bytearray, memoryview)):
            image = image.copy()       # the caller may reuse its buffer; encoding happens on the worker thread
        _Q.put_nowait((e, image))
    except queue.Full:
        dropped += 1
    except Exception:  # noqa: BLE001
        pass


def ev_flush(timeout_s=3.0):
    """Wait (at most timeout_s) until queued events were sent. Returns True if the queue drained."""
    end = time.time() + timeout_s
    while time.time() < end:
        if _Q.unfinished_tasks == 0:
            return True
        time.sleep(0.05)
    return False


if __name__ == "__main__":   # quick test: python -m r1d_plates.events [phase title detail level]
    import sys
    a = sys.argv[1:] + ["test", "events.py self-test", "hello from events.py", "info"][len(sys.argv[1:]):]
    ev(a[0], a[1], a[2], a[3])
    print("sent" if ev_flush(5) else "not sent (dashboard unreachable?)", URL)
