"""Live 2-D map viewer for the swarm-search demo.

A dependency-free HTTP server (Python stdlib) that serves a canvas page and a /data endpoint.
It subscribes to /map (the shared occupancy grid), /swarm/state (drones, frontiers, centroids,
A* paths) and /swarm/coverage, and the page renders them top-down: the revealed area filling in,
the drones, the frontier cells, the cluster goals and each drone's planned path.

Chosen over RViz because this host is Wayland-only (RViz/Gazebo GUIs need X11/GLX, unavailable here);
a browser page renders natively on Wayland. The simulation still runs in Gazebo underneath.
"""
from __future__ import annotations

import base64
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>Swarm Search</title>
<style>
 html,body{margin:0;height:100%;background:#15181f;color:#e8ebf0;font:14px system-ui,sans-serif;overflow:hidden}
 #c{display:block}
 #hud{position:fixed;top:10px;left:12px;background:rgba(15,18,24,.75);padding:10px 14px;border-radius:8px;line-height:1.5}
 #hud b{font-size:18px}
 #cov{color:#4dff66;font-variant-numeric:tabular-nums}
 #legend{position:fixed;bottom:10px;left:12px;background:rgba(15,18,24,.75);padding:8px 12px;border-radius:8px;font-size:12px}
 .sw{display:inline-block;width:11px;height:11px;border-radius:2px;margin:0 4px -1px 10px}
 #off{position:fixed;top:10px;right:12px;color:#ff6b6b;display:none}
</style></head><body>
<canvas id="c"></canvas>
<div id="hud"><b>Frontier swarm search</b><br>coverage <span id="cov">--</span> · <span id="st">connecting…</span><span id="loc"></span></div>
<div id="legend">
 <span class="sw" style="background:#dfe4ea"></span>free
 <span class="sw" style="background:#0b0e13"></span>wall
 <span class="sw" style="background:#3a4150"></span>unknown
 <span class="sw" style="background:#0ae6e6"></span>frontier
 <span class="sw" style="background:#ffffff"></span>goal
</div>
<div id="off">disconnected</div>
<script>
const PAL=['#ffd91a','#1a99ff','#4dff66','#ff66cc','#e68033','#9999ff'];
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
let grid=document.createElement('canvas'),gctx=grid.getContext('2d');
function resize(){cv.width=innerWidth;cv.height=innerHeight;}
addEventListener('resize',resize);resize();
let M=null,S=null,lastMapData=null;
function buildGrid(m){
  grid.width=m.w;grid.height=m.h;
  const raw=atob(m.data),img=gctx.createImageData(m.w,m.h);
  for(let r=0;r<m.h;r++)for(let c=0;c<m.w;c++){
    const v=raw.charCodeAt(r*m.w+c);
    const o=((m.h-1-r)*m.w+c)*4;  // flip so north is up
    let col; if(v===255)col=[58,65,80]; else if(v>=50)col=[11,14,19]; else col=[223,228,234];
    img.data[o]=col[0];img.data[o+1]=col[1];img.data[o+2]=col[2];img.data[o+3]=255;
  }
  gctx.putImageData(img,0,0);
}
function draw(){
  ctx.fillStyle='#15181f';ctx.fillRect(0,0,cv.width,cv.height);
  if(!M){return;}
  const worldW=M.w*M.res,worldH=M.h*M.res;
  const pad=40,scale=Math.min((cv.width-2*pad)/worldW,(cv.height-2*pad)/worldH);
  const offx=(cv.width-worldW*scale)/2,offy=(cv.height-worldH*scale)/2;
  const X=x=>offx+(x-M.ox)*scale, Y=y=>cv.height-(offy+(y-M.oy)*scale); // flip y
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(grid,offx,offy,worldW*scale,worldH*scale);
  ctx.strokeStyle='#3a4150';ctx.strokeRect(offx,offy,worldW*scale,worldH*scale);
  if(S){
    // frontier cells
    ctx.fillStyle='#0ae6e6';
    for(const f of S.frontiers){ctx.fillRect(X(f[0])-1.5,Y(f[1])-1.5,3,3);}
    // cluster centroids (goals pool)
    ctx.strokeStyle='#ffffff';ctx.lineWidth=1.5;
    for(const c of S.centroids){ctx.beginPath();ctx.arc(X(c[0]),Y(c[1]),6,0,7);ctx.stroke();}
    S.drones.forEach((d,i)=>{
      const col=PAL[i%PAL.length];
      if(d.path&&d.path.length){ctx.strokeStyle=col;ctx.lineWidth=2;ctx.globalAlpha=.85;
        ctx.beginPath();ctx.moveTo(X(d.pos[0]),Y(d.pos[1]));
        for(const p of d.path)ctx.lineTo(X(p[0]),Y(p[1]));ctx.stroke();ctx.globalAlpha=1;}
      if(d.goal){ctx.strokeStyle=col;ctx.lineWidth=2;const gx=X(d.goal[0]),gy=Y(d.goal[1]);
        ctx.beginPath();ctx.moveTo(gx-6,gy-6);ctx.lineTo(gx+6,gy+6);ctx.moveTo(gx+6,gy-6);ctx.lineTo(gx-6,gy+6);ctx.stroke();}
      ctx.fillStyle=col;ctx.beginPath();ctx.arc(X(d.pos[0]),Y(d.pos[1]),7,0,7);ctx.fill();
      ctx.fillStyle='#15181f';ctx.font='bold 11px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';
      ctx.fillText(String(i+1),X(d.pos[0]),Y(d.pos[1]));
    });
  }
}
async function poll(){
  try{
    const r=await fetch('/data',{cache:'no-store'});const j=await r.json();
    document.getElementById('off').style.display='none';
    if(j.map){M=j.map; if(j.map.data!==lastMapData){lastMapData=j.map.data; buildGrid(j.map);}}
    S=j.state;
    document.getElementById('cov').textContent=(j.coverage||0).toFixed(1)+'%';
    document.getElementById('st').textContent=(S&&S.done)?'area explored ✓':'exploring';
    const L=j.slam;
    document.getElementById('loc').innerHTML = L ? ('<br>localization (no ground truth) — SLAM <b style="color:#4dff66">'+L.slam.toFixed(2)+' m</b> vs raw odometry '+L.odom.toFixed(2)+' m') : '';
  }catch(e){document.getElementById('off').style.display='block';}
  draw();
  setTimeout(poll,150);
}
poll();
addEventListener('resize',draw);
</script></body></html>"""


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.map = None       # dict or None
        self.state = {}
        self.coverage = 0.0
        self.slam = None      # {"slam": m, "odom": m} in SLAM mode, else None


class Handler(BaseHTTPRequestHandler):
    shared: Shared = None

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/data"):
            with self.shared.lock:
                payload = {"map": self.shared.map, "state": self.shared.state,
                           "slam": self.shared.slam,
                           "coverage": self.shared.coverage}
            self._send(200, json.dumps(payload).encode(), "application/json")
        elif self.path in ("/", "/index.html"):
            self._send(200, PAGE.encode(), "text/html; charset=utf-8")
        else:
            self._send(404, b"not found", "text/plain")


class WebViewer(Node):
    def __init__(self):
        super().__init__("web_viewer")
        self.declare_parameter("port", 8088)
        port = int(self.get_parameter("port").value)
        self.shared = Shared()

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.create_subscription(String, "/swarm/state", self._on_state, 10)
        self.create_subscription(Float32, "/swarm/coverage", self._on_cov, 10)
        self.create_subscription(String, "/swarm/slam_eval", self._on_slam, 10)

        Handler.shared = self.shared
        self.httpd = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f"web viewer on http://localhost:{port}/")

    def _on_map(self, m: OccupancyGrid):
        data = np.asarray(m.data, dtype=np.int8).astype(np.uint8).tobytes()
        with self.shared.lock:
            self.shared.map = {"w": m.info.width, "h": m.info.height,
                               "res": m.info.resolution,
                               "ox": m.info.origin.position.x,
                               "oy": m.info.origin.position.y,
                               "data": base64.b64encode(data).decode()}

    def _on_state(self, msg: String):
        try:
            s = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.shared.lock:
            self.shared.state = s

    def _on_slam(self, msg: String):
        try:
            with self.shared.lock:
                self.shared.slam = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_cov(self, msg: Float32):
        with self.shared.lock:
            self.shared.coverage = float(msg.data)


def main():
    rclpy.init()
    node = WebViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
