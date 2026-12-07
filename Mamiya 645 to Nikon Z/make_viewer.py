"""Write viewer.html: self-contained interactive 3D preview (three.js from CDN) of the adapter."""
import base64
from pathlib import Path

ROOT = Path(__file__).resolve().parent
parts = [
    ("adapter", ROOT / "STL/adapter_M645_to_nikonZ.stl", "0x3a3d45", 0.0),
    ("flange", ROOT / "STL/flange_M3_insert_M645.stl", "0xc07030", 44.2),
]
js_parts = ",\n".join(
    f'{{name:"{n}", color:{c}, z:{z}, data:"{base64.b64encode(p.read_bytes()).decode()}"}}'
    for n, p, c, z in parts)

html = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>M645 to Nikon Z adapter</title>
<style>body{margin:0;background:#e8e8ea;font:14px sans-serif;overflow:hidden}
#ui{position:absolute;top:10px;left:10px;background:#fffd;padding:8px 12px;border-radius:6px}
label{display:block;margin:3px 0}</style>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
"three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script></head>
<body><div id="ui"><b>Mamiya 645 &rarr; Nikon Z</b><br>
Left drag: rotate &middot; right drag: pan &middot; wheel: zoom
<label><input type="checkbox" id="sec"> Half section</label>
<label><input type="checkbox" id="fl" checked> Show M645 flange (orange)</label>
<label><input type="checkbox" id="ad" checked> Show adapter (dark)</label></div>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
const PARTS=[__PARTS__];
const r=new THREE.WebGLRenderer({antialias:true}); r.setSize(innerWidth,innerHeight); r.setPixelRatio(devicePixelRatio);
r.localClippingEnabled=true; document.body.appendChild(r.domElement);
const s=new THREE.Scene(); s.background=new THREE.Color(0xe8e8ea);
const cam=new THREE.PerspectiveCamera(35,innerWidth/innerHeight,1,2000); cam.up.set(0,0,1); cam.position.set(140,-180,120);
const ctl=new OrbitControls(cam,r.domElement); ctl.target.set(0,0,22); ctl.update();
s.add(new THREE.HemisphereLight(0xffffff,0x555566,1.6));
const d=new THREE.DirectionalLight(0xffffff,2.2); d.position.set(100,-150,200); s.add(d);
const d2=new THREE.DirectionalLight(0xffffff,0.8); d2.position.set(-150,100,-50); s.add(d2);
const clip=new THREE.Plane(new THREE.Vector3(-1,0,0),0); const meshes={};
const loader=new STLLoader();
for(const p of PARTS){
  const bin=Uint8Array.from(atob(p.data),c=>c.charCodeAt(0));
  const g=loader.parse(bin.buffer); g.translate(0,0,p.z); g.computeVertexNormals();
  const m=new THREE.Mesh(g,new THREE.MeshStandardMaterial({color:p.color,roughness:.6,metalness:.1,side:THREE.DoubleSide,clippingPlanes:[]}));
  s.add(m); meshes[p.name]=m;
}
const grid=new THREE.GridHelper(200,20,0x999999,0xcccccc); grid.rotation.x=Math.PI/2; grid.position.z=-6; s.add(grid);
document.getElementById('sec').onchange=e=>{for(const m of Object.values(meshes)) m.material.clippingPlanes=e.target.checked?[clip]:[];};
document.getElementById('fl').onchange=e=>{meshes.flange.visible=e.target.checked;};
document.getElementById('ad').onchange=e=>{meshes.adapter.visible=e.target.checked;};
addEventListener('resize',()=>{cam.aspect=innerWidth/innerHeight;cam.updateProjectionMatrix();r.setSize(innerWidth,innerHeight);});
(function loop(){requestAnimationFrame(loop);r.render(s,cam);})();
</script></body></html>
"""
(ROOT / "viewer.html").write_text(html.replace("__PARTS__", js_parts), encoding="utf-8")
print("viewer.html written")
