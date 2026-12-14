#!/usr/bin/env python3
"""Sharp, HOL-free wall viewer.

Browser polls /f?t=N: each frame is its own small HTTP request, so there is no
persistent MJPEG connection and no TCP head-of-line stall on lossy WiFi (the
cause of the intermittent freezes on the old /wall/stream page). The server
proxies the full-resolution panel frame. New file; does not modify panel_web.
"""
import os
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

UP = os.environ.get('UP', 'http://127.0.0.1:8765/wall/frame.jpg')
PORT = int(os.environ.get('PORT', '8771'))

PAGE = """<!doctype html><meta charset=utf-8><title>wall sharp</title>
<style>
html,body{margin:0;height:100%;background:#000;overflow:hidden}
img{position:absolute;inset:0;width:100%;height:100%;object-fit:contain}
#s{position:fixed;left:6px;top:4px;color:#0f0;font:12px monospace;background:#000a;padding:2px 7px;border-radius:4px;z-index:9}
#s.off{color:#f55}
</style>
<div id=s>连接中…</div><img id=v alt=wall>
<script>
const v=document.getElementById('v'),s=document.getElementById('s');
let n=0,last=0,fps=0;
function tick(){v.src='/f?t='+(++n);}
v.onload=function(){const t=performance.now();if(last)fps=.8*fps+.2*1000/(t-last);last=t;s.className='';s.textContent='帧 '+n+' · '+fps.toFixed(1)+' fps';};
v.onerror=function(){s.className='off';s.textContent='断线重连…';};
setInterval(tick,70);tick();
document.onclick=function(){if(!document.fullscreenElement)document.documentElement.requestFullscreen();};
</script>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith('/f'):
            try:
                data = urllib.request.urlopen(UP, timeout=4).read()
            except Exception:
                self.send_response(503)
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        body = PAGE.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)


ThreadingHTTPServer(('0.0.0.0', PORT), H).serve_forever()
