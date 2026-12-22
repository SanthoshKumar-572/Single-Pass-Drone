// Minimal Three.js point-cloud viewer with drag-rotate + wheel zoom.
const box = document.getElementById('viewer');
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(55, box.clientWidth/box.clientHeight, 0.01, 1000);
camera.position.set(0, 0, 4);
const renderer = new THREE.WebGLRenderer({antialias:true});
renderer.setSize(box.clientWidth, box.clientHeight);
box.appendChild(renderer.domElement);
let cloud = null, rx = 0.4, ry = 0.6, dragging = false, px = 0, py = 0;
renderer.domElement.addEventListener('pointerdown', e => {dragging=true; px=e.clientX; py=e.clientY;});
window.addEventListener('pointerup', () => dragging=false);
window.addEventListener('pointermove', e => {
  if (!dragging) return;
  ry += (e.clientX-px)*0.01; rx += (e.clientY-py)*0.01; px=e.clientX; py=e.clientY;
});
renderer.domElement.addEventListener('wheel', e => {
  camera.position.z = Math.max(0.5, Math.min(30, camera.position.z + e.deltaY*0.01));
});
function animate(){ requestAnimationFrame(animate);
  if (cloud){ cloud.rotation.x=rx; cloud.rotation.y=ry; }
  renderer.render(scene,camera); }
animate();

async function loadPoints(url){
  const data = await (await fetch(url)).json();
  const pos = new Float32Array(data.points.flat());
  const col = new Float32Array(data.colors.flatMap(c => c.map(v => v/255)));
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos,3));
  geo.setAttribute('color', new THREE.BufferAttribute(col,3));
  geo.computeBoundingSphere();
  const r = geo.boundingSphere.radius || 1;
  camera.position.z = r*2.6;
  if (cloud) scene.remove(cloud);
  cloud = new THREE.Points(geo, new THREE.PointsMaterial({size:r*0.012, vertexColors:true}));
  scene.add(cloud);
}
async function submit(demo){
  const status=document.getElementById('status');
  status.textContent='Processing… extracting frames and reconstructing 3D model.';
  const fd=new FormData();
  fd.append('scale_factor', document.getElementById('scale').value || '1');
  if (demo) fd.append('demo','1');
  else {
    const f=document.getElementById('video').files[0];
    if(!f){status.textContent='Please choose a video file first.';return;}
    fd.append('video', f);
  }
  const res=await fetch('/api/reconstruct',{method:'POST',body:fd});
  const data=await res.json();
  if(!res.ok){status.textContent='Error: '+(data.error||res.status);return;}
  status.textContent='Done ✅ Model generated.';
  document.getElementById('metrics').textContent=JSON.stringify(data.metrics,null,2);
  document.getElementById('downloads').innerHTML=
    `<a href="${data.ply_url}" download>⬇ model.ply</a> &nbsp; <a href="${data.obj_url}" download>⬇ model.obj</a>`;
  loadPoints(data.points_url);
}
document.getElementById('run').onclick=()=>submit(false);
document.getElementById('demo').onclick=()=>submit(true);
