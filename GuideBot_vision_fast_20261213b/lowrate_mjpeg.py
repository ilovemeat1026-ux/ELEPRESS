#!/usr/bin/env python3
"""Low-bitrate wall-camera viewer for a lossy WiFi link.

Serves small, individually-requested JPEG frames instead of a long-lived
multipart MJPEG stream. Each frame is its own short HTTP response, so a lost
packet only stalls that one frame (browser just requests the next) rather than
head-of-line-blocking the whole stream the way a persistent multipart stream
does over a 10-16% loss link.

Frame source (read-only, upstream service untouched):
    http://127.0.0.1:8765/wall/frame.jpg   (640x480 JPEG, ~16KB)

Standard library only. New file; does not modify any existing code.
"""
import os, io, time, threading, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT   = int(os.environ.get('PORT', 8770))
CAPFPS = float(os.environ.get('CAPFPS', 10))   # upstream capture/encode rate
W      = int(os.environ.get('W', 320))
H      = int(os.environ.get('H', 240))
Q      = int(os.environ.get('Q', 45))
UP     = os.environ.get('UP', 'http://127.0.0.1:8765/wall/frame.jpg')

_lock = threading.Lock()
_latest = b''
_latest_ts = 0.0
_last_size = 0
_last_up_ok = 0.0
_up_err = ''


def _encode(src_bytes):
    try:
        import cv2
        import numpy as np
        arr = np.frombuffer(src_bytes, np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            return None
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), Q])
        return enc.tobytes() if ok else None
    except Exception:
        try:
            from PIL import Image
            im = Image.open(io.BytesIO(src_bytes)).convert('RGB').resize((W, H))
            buf = io.BytesIO(); im.save(buf, 'JPEG', quality=Q); return buf.getvalue()
        except Exception:
            return None


def _pump():
    global _latest, _latest_ts, _last_size, _last_up_ok, _up_err
    period = 1.0 / max(1.0, CAPFPS)
    while True:
        t0 = time.time()
        try:
            with urllib.request.urlopen(UP, timeout=2.0) as r:
                src = r.read()
            out = _encode(src)
            if out:
                with _lock:
                    _latest = out
                    _latest_ts = time.time()
                    _last_size = len(out)
                    _last_up_ok = time.time()
                    _up_err = ''
        except Exception as e:
            _up_err = str(e)[:120]
        dt = time.time() - t0
        if dt < period:
            time.sleep(period - dt)


PAGE = b"""<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>wall low</title>
<style>html,body{margin:0;background:#111;color:#8f8;font:12px monospace}
#s{position:fixed;top:4px;left:6px;z-index:2;text-shadow:0 0 3px #000}
img{width:100vw;height:auto;display:block}</style></head><body>
<div id=s>connecting...</div><img id=i alt=waiting>
<script>
var iv=%d, frames=0, bytes=0, t0=performance.now(), url=null;
function tick(){
  var now=performance.now(), el=(now-t0)/1000;
  if(el>0.05) document.getElementById('s').textContent=
    (frames/el).toFixed(1)+' fps  '+((bytes/1024/el)|0)+' KB/s';
}
function loop(){
  fetch('/f.jpg?t='+Date.now(),{cache:'no-store'}).then(function(r){
    if(!r.ok) throw 0;
    return r.arrayBuffer();
  }).then(function(b){
    frames++; bytes+=b.byteLength;
    var nu=URL.createObjectURL(new Blob([b],{type:'image/jpeg'}));
    document.getElementById('i').src=nu;
    if(url) URL.revokeObjectURL(url);
    url=nu; tick();
    setTimeout(loop, iv);
  }).catch(function(){ setTimeout(loop, 400); });
}
loop(); setInterval(tick, 500);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'
    def log_message(self, *a):
        pass

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path == '/':
            iv = int(1000 / max(1.0, CAPFPS))
            body = PAGE % iv
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif path == '/f.jpg':
            with _lock:
                data = _latest
            if not data:
                self.send_error(503, 'no frame yet')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store, max-age=0')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(data)
        elif path == '/health':
            with _lock:
                age = time.time() - _latest_ts if _latest_ts else -1
                body = ('{"size":%d,"age":%.2f,"up_err":"%s","w":%d,"h":%d,"q":%d}'
                        % (_last_size, age, _up_err, W, H, Q)).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404)


def main():
    threading.Thread(target=_pump, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    srv.daemon_threads = True
    print('lowrate_mjpeg on :%d  W=%d H=%d Q=%d CAPFPS=%g  UP=%s'
          % (PORT, W, H, Q, CAPFPS, UP), flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
