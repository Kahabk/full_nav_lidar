"""Make maps/map.html: the saved map with the room labels.
    python tools/map_view.py      (run again after adding or moving rooms)"""
import base64
import html
import json
import math
from pathlib import Path

import cv2
import yaml

MAPS = Path(__file__).resolve().parent.parent / "maps"
meta = yaml.safe_load((MAPS / "home.yaml").read_text())
rooms = yaml.safe_load((MAPS / "rooms.yaml").read_text()) or {}
img = cv2.imread(str(MAPS / meta["image"]), cv2.IMREAD_GRAYSCALE)
h, w = img.shape
res, (ox, oy) = meta["resolution"], meta["origin"][:2]
png = base64.b64encode(cv2.imencode(".png", img)[1]).decode()

pins, rows = "", ""
for name, r in rooms.items():
    left = (r["x"] - ox) / res / w * 100
    top = (1 - (r["y"] - oy) / res / h) * 100          # image row 0 is the map's top
    deg = math.degrees(r["yaw"])
    n = html.escape(name)
    cmd = html.escape(f"ros2 run robot_nav rooms go {name}", quote=True)
    pins += (f'<button class="pin" data-n="{n}" data-c="{cmd}" style="left:{left:.2f}%;top:{top:.2f}%">'
             f'<i style="transform:rotate({-deg:.0f}deg)">&#10148;</i><span>{n}</span></button>')
    rows += (f'<tr data-n="{n}" data-c="{cmd}"><td>{n}</td><td>{r["x"]:+.2f}</td>'
             f'<td>{r["y"]:+.2f}</td><td>{deg:+.0f}&deg;</td></tr>')

(MAPS / "map.html").write_text(f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Robot map</title><style>
body{{margin:0;font:15px sans-serif;background:#111;color:#eee;display:flex;flex-wrap:wrap;gap:20px;padding:20px}}
#map{{position:relative;flex:1 1 520px;max-width:900px;align-self:flex-start}}
#map img{{width:100%;display:block;image-rendering:pixelated;border-radius:8px}}
.pin{{position:absolute;width:0;height:0;border:0;padding:0;background:none;cursor:pointer}}
.pin i{{position:absolute;left:-11px;top:-11px;width:22px;height:22px;line-height:22px;text-align:center;
  border-radius:50%;background:#d32f2f;color:#fff;font-style:normal;font-size:13px}}
.pin span{{position:absolute;left:14px;top:-10px;white-space:nowrap;background:#0d47a1;color:#fff;
  padding:2px 6px;border-radius:4px;font-size:13px}}
.pin.on i,.pin.on span{{background:#2e7d32}}
aside{{flex:0 1 320px}} table{{width:100%;border-collapse:collapse}}
td,th{{padding:8px;border-bottom:1px solid #333;text-align:left}} tbody tr{{cursor:pointer}} tr.on{{background:#1b5e20}}
code{{display:block;background:#222;padding:10px;border-radius:6px;margin-top:14px;word-break:break-all}}
</style></head><body>
<div id="map"><img src="data:image/png;base64,{png}" alt="map of the home">{pins}</div>
<aside><h2>Rooms</h2><p>Map {w * res:.1f} m x {h * res:.1f} m. Arrow = direction the robot will face.</p>
<table><thead><tr><th>Room</th><th>x (m)</th><th>y (m)</th><th>Facing</th></tr></thead><tbody>{rows}</tbody></table>
<code id="cmd">Click a room to get its command.</code></aside>
<script>
document.querySelectorAll('[data-n]').forEach(function (el) {{
  el.onclick = function () {{
    document.querySelectorAll('[data-n]').forEach(function (o) {{
      o.classList.toggle('on', o.dataset.n === el.dataset.n); }});
    document.getElementById('cmd').textContent = el.dataset.c;
  }};
}});
</script></body></html>""")
print(f"{len(rooms)} rooms -> {MAPS / 'map.html'}")
