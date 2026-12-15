// KROKİ 3D simülasyonu: WASD + fare ile sürülen robot, kamerası karta gider (araclar/app_sim.py),
// kartın zemin modeli + kroki + A* sonuçları geri gelir ve sahnede/haritada çizilir.
// Koordinatlar: three.js (x sağ, y yukarı, z) → zemin G = (x, -z) (kartın dünya çerçevesi: x, y, z yukarı);
// robot baş açısı psi (three rotation.y) → kart yaw = psi + π/2.
import * as THREE from 'three';

// ---------- sabitler (app_sim.py ile aynı olmalı) ----------
const W = 512, H = 288, FOV_YATAY = 70;
const FOV_DIKEY = 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(FOV_YATAY / 2)) * H / W) * 180 / Math.PI;
const KAMERA_H = 0.5;            // kamera yüksekliği (m) — kartta --h 0.5
const ROBOT_R = 0.22;            // çarpışma yarıçapı (m)
const HEDEF_FPS = 30;            // karta gönderim hızı
const ODA = { x0: -7, x1: 7, z0: -5, z1: 5, yuk: 2.6 };

// ---------- tohumlu rastgele (harita her açılışta aynı) ----------
function mulberry32(a) { return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
let rnd = mulberry32(7);

// ---------- çizici, sahne, kameralar ----------
const tuval = document.getElementById('sahne');
const cizici = new THREE.WebGLRenderer({ canvas: tuval, antialias: true });
cizici.setPixelRatio(1);
cizici.shadowMap.enabled = true;
cizici.shadowMap.type = THREE.PCFSoftShadowMap;
const sahne = new THREE.Scene();
sahne.background = new THREE.Color(0xdfe3e8);

const robotKam = new THREE.PerspectiveCamera(FOV_DIKEY, W / H, 0.05, 40);   // karta giden görüntü (yalnız katman 0)
robotKam.rotation.order = 'YXZ';
const anaKam = new THREE.PerspectiveCamera(FOV_DIKEY + 12, 1, 0.05, 60);     // ekrandaki birinci şahıs görünüm
anaKam.rotation.order = 'YXZ';
anaKam.layers.enable(1);
const ustKam = new THREE.PerspectiveCamera(50, 1, 0.1, 80);
ustKam.layers.enable(1);
let gorunum = 0;   // 0 birinci şahıs, 1 üstten takip

// ---------- dokular (prosedürel) ----------
const anizo = cizici.capabilities.getMaxAnisotropy();
function doku(px, py, tekrarX, tekrarY, ciz) {
  const c = document.createElement('canvas'); c.width = px; c.height = py;
  ciz(c.getContext('2d'), px, py);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.repeat.set(tekrarX, tekrarY); t.anisotropy = anizo;
  return t;
}
function gurultu(g, w, h, miktar, yogunluk = 0.5) {
  const im = g.getImageData(0, 0, w, h), d = im.data;
  for (let i = 0; i < d.length; i += 4) {
    if (rnd() > yogunluk) continue;
    const n = (rnd() - 0.5) * miktar;
    d[i] += n; d[i + 1] += n; d[i + 2] += n;
  }
  g.putImageData(im, 0, 0);
}
function hsl(h, s, l) { return `hsl(${h},${s}%,${l}%)`; }

// parke: 2 m × 2 m'lik karo, tahta genişliği ~0,14 m
const parkeDoku = (ton, l0) => doku(1024, 1024, 1, 1, (g, w, h) => {
  const satir = 14, sh = h / satir;
  for (let r = 0; r < satir; r++) {
    let x = -rnd() * w * 0.5;
    while (x < w) {
      const uz = w * (0.35 + rnd() * 0.35), l = l0 + (rnd() - 0.5) * 12;
      g.fillStyle = hsl(ton + (rnd() - 0.5) * 6, 42 + rnd() * 12, l); g.fillRect(x, r * sh, uz, sh);
      g.strokeStyle = hsl(ton, 40, l - 9); g.lineWidth = 1;
      for (let k = 0; k < 7; k++) {         // damarlar
        const y0 = r * sh + rnd() * sh; g.beginPath(); g.moveTo(x, y0);
        for (let xx = x; xx < x + uz; xx += 16) g.lineTo(xx, y0 + Math.sin(xx * 0.02 + k) * 2.5);
        g.globalAlpha = 0.25 + rnd() * 0.3; g.stroke(); g.globalAlpha = 1;
      }
      if (rnd() < 0.25) { g.fillStyle = hsl(ton, 45, l - 14); g.beginPath(); g.ellipse(x + rnd() * uz, r * sh + sh / 2, 6, 3, 0, 0, 7); g.fill(); }
      g.fillStyle = 'rgba(40,25,10,.75)'; g.fillRect(x, r * sh, 2, sh);
      x += uz;
    }
    g.fillStyle = 'rgba(40,25,10,.75)'; g.fillRect(0, r * sh, w, 2);
  }
  gurultu(g, w, h, 18, 0.6);
});
const fayansDoku = doku(512, 512, 1, 1, (g, w, h) => {
  const n = 4, s = w / n;
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { g.fillStyle = hsl(40, 12, 80 + (rnd() - 0.5) * 5); g.fillRect(i * s, j * s, s, s); }
  gurultu(g, w, h, 14, 0.7);
  g.fillStyle = '#8d8a84'; for (let i = 0; i <= n; i++) { g.fillRect(i * s - 2, 0, 4, h); g.fillRect(0, i * s - 2, w, 4); }
});
const haliDoku = doku(512, 512, 1, 1, (g, w, h) => {
  g.fillStyle = '#7a2f2a'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#d8b46a'; g.lineWidth = 14; g.strokeRect(24, 24, w - 48, h - 48);
  g.strokeStyle = '#2a3c63'; g.lineWidth = 8; g.strokeRect(52, 52, w - 104, h - 104);
  for (let k = 0; k < 9; k++) { g.fillStyle = k % 2 ? '#2a3c63' : '#d8b46a'; g.beginPath(); const r = 150 - k * 15; g.moveTo(w / 2, h / 2 - r); g.lineTo(w / 2 + r, h / 2); g.lineTo(w / 2, h / 2 + r); g.lineTo(w / 2 - r, h / 2); g.fill(); }
  gurultu(g, w, h, 40, 0.9);
});
const duvarDoku = doku(256, 256, 4, 1, (g, w, h) => { g.fillStyle = '#e9e5dc'; g.fillRect(0, 0, w, h); gurultu(g, w, h, 10, 0.8); });
const kartonDoku = doku(256, 256, 1, 1, (g, w, h) => {
  g.fillStyle = '#b08850'; g.fillRect(0, 0, w, h); gurultu(g, w, h, 22, 0.8);
  g.fillStyle = 'rgba(220,210,170,.85)'; g.fillRect(w * 0.42, 0, w * 0.16, h);
  g.fillStyle = '#333'; g.font = 'bold 26px sans-serif'; g.fillText('KROKI ↑', 20, h - 24);
});
const kumasDoku = (renk) => doku(256, 256, 2, 2, (g, w, h) => { g.fillStyle = renk; g.fillRect(0, 0, w, h); gurultu(g, w, h, 30, 0.9); });
const ahsapDoku = doku(256, 256, 1, 1, (g, w, h) => {
  g.fillStyle = '#5b3a22'; g.fillRect(0, 0, w, h); g.strokeStyle = 'rgba(30,15,5,.5)';
  for (let k = 0; k < 30; k++) { g.beginPath(); const y = rnd() * h; g.moveTo(0, y); g.bezierCurveTo(w / 3, y + 6, w / 2, y - 6, w, y + 3); g.stroke(); }
  gurultu(g, w, h, 16, 0.6);
});

const mat = {
  parke: new THREE.MeshStandardMaterial({ map: parkeDoku(30, 52), roughness: 0.55 }),
  fayans: new THREE.MeshStandardMaterial({ map: fayansDoku, roughness: 0.35 }),
  hali: new THREE.MeshStandardMaterial({ map: haliDoku, roughness: 1 }),
  duvar: new THREE.MeshStandardMaterial({ map: duvarDoku, roughness: 0.95 }),
  supurgelik: new THREE.MeshStandardMaterial({ color: 0x3b3430, roughness: 0.6 }),
  tavan: new THREE.MeshStandardMaterial({ color: 0xf4f4f2, roughness: 1 }),
  karton: new THREE.MeshStandardMaterial({ map: kartonDoku, roughness: 0.9 }),
  ahsap: new THREE.MeshStandardMaterial({ map: ahsapDoku, roughness: 0.6 }),
  beyaz: new THREE.MeshStandardMaterial({ color: 0xf0f0ee, roughness: 0.5 }),
  metal: new THREE.MeshStandardMaterial({ color: 0x9aa0a6, roughness: 0.35, metalness: 0.7 }),
  siyah: new THREE.MeshStandardMaterial({ color: 0x222222, roughness: 0.6 }),
  kanepe: new THREE.MeshStandardMaterial({ map: kumasDoku('#4d6a8a'), roughness: 1 }),
  yatak: new THREE.MeshStandardMaterial({ map: kumasDoku('#c9c2b4'), roughness: 1 }),
  saksi: new THREE.MeshStandardMaterial({ color: 0xa0522d, roughness: 0.8 }),
  yaprak: new THREE.MeshStandardMaterial({ color: 0x2f7a35, roughness: 0.9 }),
  yesilKutu: new THREE.MeshStandardMaterial({ color: 0x3c8d5a, roughness: 0.7 }),
};

// ---------- sahne kurulumu ----------
const carpisma = [];          // zemin ayak izleri: {x0, x1, z0, z1} (çarpışma + harita çizimi)
const zeminler = [];          // hedef seçimi için ışın hedefleri
function ekle(m, golge = true) { m.castShadow = golge; m.receiveShadow = true; sahne.add(m); return m; }
function kutu(gx, gy, gz, malz, x, z, y0 = 0, carp = true, ad = '') {
  const m = ekle(new THREE.Mesh(new THREE.BoxGeometry(gx, gy, gz), malz));
  m.position.set(x, y0 + gy / 2, z);
  if (carp) carpisma.push({ x0: x - gx / 2, x1: x + gx / 2, z0: z - gz / 2, z1: z + gz / 2, ad });
  return m;
}
function silindir(r, h, malz, x, z, y0 = 0, carp = true, ad = '') {
  const m = ekle(new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 24), malz));
  m.position.set(x, y0 + h / 2, z);
  if (carp) carpisma.push({ x0: x - r, x1: x + r, z0: z - r, z1: z + r, ad, yuvarlak: true });
  return m;
}
function zemin(x0, x1, z0, z1, malz, y, metre) {
  const g = new THREE.PlaneGeometry(x1 - x0, z1 - z0);
  const m = ekle(new THREE.Mesh(g, malz.clone()), false);
  m.material.map = malz.map.clone(); m.material.map.needsUpdate = true;
  m.material.map.repeat.set((x1 - x0) / metre, (z1 - z0) / metre);
  m.rotation.x = -Math.PI / 2; m.position.set((x0 + x1) / 2, y, (z0 + z1) / 2);
  m.userData.zemin = true; zeminler.push(m);
  return m;
}
function duvar(x0, z0, x1, z1) {   // eksene paralel duvar + süpürgelik
  const kal = 0.12, yatay = Math.abs(z1 - z0) < 1e-6;
  const gx = yatay ? Math.abs(x1 - x0) : kal, gz = yatay ? kal : Math.abs(z1 - z0);
  const cx = (x0 + x1) / 2, cz = (z0 + z1) / 2;
  const m = kutu(gx, ODA.yuk, gz, mat.duvar.clone(), cx, cz, 0, true, 'duvar');
  m.material.map = mat.duvar.map.clone(); m.material.map.needsUpdate = true; m.material.map.repeat.set(Math.max(gx, gz) / 2, 1);
  kutu(gx + 0.02, 0.09, gz + 0.02, mat.supurgelik, cx, cz, 0, false);
}
function masa(x, z, gx, gz, yuk, malz = mat.ahsap, ayakMalz = mat.metal) {
  kutu(gx, 0.04, gz, malz, x, z, yuk - 0.04, false);
  const a = 0.045;
  for (const [sx, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1]])
    kutu(a, yuk - 0.04, a, ayakMalz, x + sx * (gx / 2 - 0.06), z + sz * (gz / 2 - 0.06), 0, true, 'masa ayağı');
}
function sandalye(x, z, yon) {   // yon: sırtlığın tarafı (radyan, three y ekseni etrafında)
  const s = 0.44, yk = 0.45;
  kutu(s, 0.05, s, mat.ahsap, x, z, yk, false);
  for (const [sx, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) kutu(0.035, yk, 0.035, mat.siyah, x + sx * (s / 2 - 0.03), z + sz * (s / 2 - 0.03), 0, true, 'sandalye');
  const sirt = kutu(s, 0.45, 0.04, mat.ahsap, x + Math.sin(yon) * (s / 2 - 0.02), z + Math.cos(yon) * (s / 2 - 0.02), yk + 0.05, false);
  sirt.rotation.y = yon;
}
function bitki(x, z) {
  silindir(0.18, 0.35, mat.saksi, x, z, 0, true, 'saksı');
  const t = ekle(new THREE.Mesh(new THREE.IcosahedronGeometry(0.33, 1), mat.yaprak)); t.position.set(x, 0.75, z);
}

// zeminler
zemin(ODA.x0, ODA.x1, ODA.z0, ODA.z1, mat.parke, 0, 2);
zemin(3.0, ODA.x1, ODA.z0, -0.6, mat.fayans, 0.002, 2);        // mutfak fayansı
zemin(-5.0, -1.6, 1.0, 3.9, mat.hali, 0.006, 3.4);              // salon halısı (zemin sayılır)
const tavan = new THREE.Mesh(new THREE.PlaneGeometry(14, 10), mat.tavan);
tavan.rotation.x = Math.PI / 2; tavan.position.set(0, ODA.yuk, 0); sahne.add(tavan);

// dış duvarlar
duvar(ODA.x0, ODA.z0, ODA.x1, ODA.z0); duvar(ODA.x0, ODA.z1, ODA.x1, ODA.z1);
duvar(ODA.x0, ODA.z0, ODA.x0, ODA.z1); duvar(ODA.x1, ODA.z0, ODA.x1, ODA.z1);
// iç duvarlar: yatak odası (sol üst), kapı boşlukları
duvar(ODA.x0, -1.5, -3.5, -1.5); duvar(-2.3, -1.5, 1.0, -1.5);   // kapı x ∈ [-3.5, -2.3]
duvar(1.0, ODA.z0, 1.0, -1.5);
duvar(1.0, 0.0, 1.0, 1.6);                                          // salon–yemek arası kısa duvar

// salon
kutu(2.1, 0.42, 0.9, mat.kanepe, -5.0, 4.45); kutu(2.1, 0.45, 0.2, mat.kanepe, -5.0, 4.8, 0.42, false);
masa(-3.3, 2.45, 1.0, 0.6, 0.45, mat.ahsap, mat.ahsap);            // halı üstünde sehpa
kutu(0.4, 1.85, 1.6, mat.ahsap, -6.75, 0.6, 0, true, 'kitaplık');
silindir(0.025, 1.6, mat.metal, -6.4, -0.9, 0, true, 'lambader');    // ince direk: zor engel
silindir(0.18, 0.03, mat.metal, -6.4, -0.9, 0, false);
bitki(-0.4, 4.4);
kutu(0.6, 0.1, 0.4, mat.yesilKutu, -0.6, 1.0, 0, true, 'alçak engel');  // 10 cm: çok alçak engel
// yatak odası
kutu(1.7, 0.5, 2.1, mat.yatak, -5.8, -3.85);
kutu(1.3, 2.0, 0.6, mat.beyaz, 0.25, -4.6, 0, true, 'dolap');
kutu(0.5, 0.45, 0.5, mat.karton, -1.6, -3.0); kutu(0.45, 0.4, 0.45, mat.karton, -1.55, -3.0, 0.45, false);
kutu(0.5, 0.45, 0.4, mat.karton, -2.4, -2.4);
// yemek + mutfak
masa(3.6, 2.6, 1.6, 0.9, 0.75);
sandalye(3.1, 1.85, Math.PI); sandalye(4.1, 1.85, Math.PI); sandalye(3.1, 3.35, 0); sandalye(4.1, 3.35, 0);
kutu(0.6, 0.9, 4.2, mat.beyaz, 6.65, -2.9, 0, true, 'tezgâh'); kutu(0.64, 0.04, 4.24, mat.siyah, 6.65, -2.9, 0.9, false);
kutu(0.7, 1.8, 0.7, mat.metal, 6.6, -0.1, 0, true, 'buzdolabı');
silindir(0.17, 0.5, mat.siyah, 5.3, -4.6, 0, true, 'çöp kutusu');
kutu(0.55, 0.5, 0.55, mat.karton, 2.6, -2.6); kutu(0.6, 0.35, 0.45, mat.karton, 4.6, -1.2);
kutu(0.35, ODA.yuk, 0.35, mat.duvar, 2.2, 0.9, 0, true, 'kolon');
bitki(6.4, 4.4);

// ışıklar
sahne.add(new THREE.HemisphereLight(0xffffff, 0x8a7560, 1.1));
const gunes = new THREE.DirectionalLight(0xfff4e0, 1.6);
gunes.position.set(5, 9, 4); gunes.castShadow = true;
Object.assign(gunes.shadow.camera, { left: -9, right: 9, top: 7, bottom: -7, near: 1, far: 25 });
gunes.shadow.mapSize.set(2048, 2048); gunes.shadow.bias = -0.0005; gunes.shadow.radius = 4;
sahne.add(gunes);
for (const [x, z] of [[-4, 2], [-4, -3.3], [3.8, 2.4], [4.5, -2.5]]) {
  const l = new THREE.PointLight(0xfff0d8, 2.2, 9, 1.4); l.position.set(x, ODA.yuk - 0.15, z); sahne.add(l);
}

// ---------- işaretler (katman 1: karta giden görüntüde görünmez) ----------
function katman1(o) { o.traverse(c => c.layers.set(1)); sahne.add(o); return o; }
const robotGovde = katman1(new THREE.Group());
{ const g = new THREE.Mesh(new THREE.CylinderGeometry(ROBOT_R, ROBOT_R, 0.3, 24), new THREE.MeshStandardMaterial({ color: 0xe07b00 }));
  g.position.y = 0.17; robotGovde.add(g);
  const k = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.06, 0.12), new THREE.MeshStandardMaterial({ color: 0x222 }));
  k.position.set(0, KAMERA_H, -0.1); robotGovde.add(k); katman1(robotGovde); }
const hedefIsaret = katman1(new THREE.Group());
{ const h = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 1.2, 12), new THREE.MeshBasicMaterial({ color: 0xff2050 }));
  h.position.y = 0.6; hedefIsaret.add(h);
  const r = new THREE.Mesh(new THREE.RingGeometry(0.18, 0.26, 32), new THREE.MeshBasicMaterial({ color: 0xff2050, side: THREE.DoubleSide }));
  r.rotation.x = -Math.PI / 2; r.position.y = 0.012; hedefIsaret.add(r); katman1(hedefIsaret); }
hedefIsaret.visible = false;
const odoIsaret = katman1(new THREE.Mesh(new THREE.ConeGeometry(0.12, 0.3, 12), new THREE.MeshBasicMaterial({ color: 0xffaa33 })));
odoIsaret.rotation.order = 'YXZ'; odoIsaret.visible = false;
let yolNesne = null;
const yolMalz = new THREE.MeshBasicMaterial({ color: 0x33ddff });

// ---------- robot durumu ----------
const robot = { x: -2.5, z: 0.4, psi: -Math.PI / 2, egim: 15, v: 0 };
const tus = {};
let kilitli = false, otopilot = false;
let hedefG = null;           // hedef, G çerçevesinde [x, y]
let istenenMod = 'nokta';
let durum = null, kartAyar = null, kartURL = null;
const iz = [];               // gerçek iz (G)

function carpiyorMu(x, z) {
  for (const b of carpisma) {
    const cx = Math.max(b.x0, Math.min(x, b.x1)), cz = Math.max(b.z0, Math.min(z, b.z1));
    if ((x - cx) ** 2 + (z - cz) ** 2 < ROBOT_R ** 2) return true;
  }
  return false;
}
function hareket(dx, dz) {
  if (!carpiyorMu(robot.x + dx, robot.z)) robot.x += dx;
  if (!carpiyorMu(robot.x, robot.z + dz)) robot.z += dz;
}
const G = (x, z) => [x, -z];
const yawG = () => robot.psi + Math.PI / 2;
function kartaG(p, th = 0) {     // kart çerçevesi → G
  if (!durum) return null;
  if (durum.poz_turu === 'gercek') return [p[0], p[1], th];
  const b = durum.baslangic; if (!b) return null;
  const c = Math.cos(b[2]), s = Math.sin(b[2]);
  return [b[0] + c * p[0] - s * p[1], b[1] + s * p[0] + c * p[1], b[2] + th];
}
function odoG(p) {               // odometri pozu her zaman başlangıç çerçevesinde
  const b = durum && durum.baslangic; if (!b) return null;
  const c = Math.cos(b[2]), s = Math.sin(b[2]);
  return [b[0] + c * p[0] - s * p[1], b[1] + s * p[0] + c * p[1], b[2] + p[2]];
}
function Gdenkarta(g) {
  if (!durum) return null;
  if (durum.poz_turu === 'gercek') return g;
  const b = durum.baslangic; if (!b) return null;
  const c = Math.cos(b[2]), s = Math.sin(b[2]), dx = g[0] - b[0], dy = g[1] - b[1];
  return [c * dx + s * dy, -s * dx + c * dy];
}

// ---------- girdi ----------
const mesajEl = document.getElementById('mesaj');
let mesajZaman = 0;
function mesaj(t) { mesajEl.textContent = t; mesajEl.style.display = 'block'; mesajZaman = performance.now(); }
document.getElementById('basla').onclick = () => tuval.requestPointerLock();
tuval.addEventListener('click', () => { if (!kilitli) tuval.requestPointerLock(); });
document.addEventListener('pointerlockchange', () => {
  kilitli = document.pointerLockElement === tuval;
  document.getElementById('basla').style.display = kilitli ? 'none' : 'flex';
});
document.addEventListener('mousemove', e => {
  if (!kilitli) return;
  robot.psi -= e.movementX * 0.0025;
  robot.egim = Math.min(35, Math.max(0, robot.egim + e.movementY * 0.04));
});
document.addEventListener('contextmenu', e => e.preventDefault());
tuval.addEventListener('mousedown', e => {
  if (!kilitli) return;
  if (e.button === 0) nisanHedef(); else if (e.button === 2) hedefSil();
});
addEventListener('keydown', e => {
  tus[e.code] = true;
  if (e.repeat) return;
  switch (e.code) {
    case 'KeyG': nisanHedef(); break;
    case 'KeyC': hedefSil(); break;
    case 'KeyO': otopilot = !otopilot; mesaj(otopilot ? 'otopilot AÇIK: robot kartın A* yolunu izliyor' : 'otopilot kapalı'); break;
    case 'KeyK': istenenMod = 'kesif'; kartIste(`/mod?hedef=kesif`); mesaj('keşif modu: kart hedefi kendi seçiyor'); break;
    case 'KeyB': istenenMod = 'baslangic'; kartIste(`/mod?hedef=baslangic`); mesaj('başlangıca dönüş modu'); break;
    case 'KeyP': { const t = durum && durum.poz_turu === 'gercek' ? 'odo' : 'gercek';
      kartIste(`/poz?tur=${t}`); mesaj(t === 'gercek' ? 'poz: GERÇEK (A* odometriden bağımsız)' : 'poz: ODOMETRİ (gerçek sistem gibi)'); break; }
    case 'KeyR': kartIste('/sifirla'); iz.length = 0; mesaj('kroki sıfırlandı'); break;
    case 'KeyV': gorunum = 1 - gorunum; break;
  }
});
addEventListener('keyup', e => { tus[e.code] = false; });

function nisanHedef() {
  const ray = new THREE.Raycaster(); ray.setFromCamera(new THREE.Vector2(0, 0), gorunum ? ustKam : anaKam);
  ray.layers.set(0);
  const vur = ray.intersectObjects(sahne.children, true).filter(v => v.object !== tavan)[0];
  if (!vur) return;
  if (!vur.object.userData.zemin) { mesaj('hedef zemine konmalı (nişangâh bir engelin üstünde)'); return; }
  hedefKoy(G(vur.point.x, vur.point.z));
}
function hedefKoy(g) {
  hedefG = g; istenenMod = 'nokta';
  hedefIsaret.position.set(g[0], 0, -g[1]); hedefIsaret.visible = true;
  hedefGonder(); mesaj(`hedef: (${g[0].toFixed(2)}, ${g[1].toFixed(2)}) m`);
}
function hedefSil() { hedefG = null; hedefIsaret.visible = false; otopilot = false; kurtarma = null; kartIste('/hedef?temizle=1'); }
function hedefGonder() {
  const k = hedefG && Gdenkarta(hedefG);
  if (k) kartIste(`/hedef?x=${k[0].toFixed(3)}&y=${k[1].toFixed(3)}`);
}

// ---------- kart iletişimi ----------
async function kartIste(yol) {
  if (!kartURL) return null;
  try { return await (await fetch(kartURL + yol, { cache: 'no-store' })).json(); } catch { return null; }
}
async function ayarYokla() {
  try { kartAyar = await (await fetch('/ayar', { cache: 'no-store' })).json(); kartURL = kartAyar.kart; } catch { kartAyar = null; }
  const pano = document.getElementById('pano');
  if (kartURL && !pano.src) pano.src = kartURL + '/';
}
setInterval(ayarYokla, 1000); ayarYokla();
let durumZaman = 0;
async function durumYokla() {
  const d = await kartIste('/durum');
  if (d && !d.hata) { durum = d; durumZaman = performance.now(); senkron(); yolCiz(); yolSurus = surusYolu(); }
  setTimeout(durumYokla, 150);
}
durumYokla();
function senkron() {                       // kart sıfırlanınca/çerçeve değişince hedefi ve modu yeniden bildir
  if (istenenMod === 'nokta' && hedefG) {
    const k = Gdenkarta(hedefG);
    if (k && (!durum.hedef || Math.hypot(durum.hedef[0] - k[0], durum.hedef[1] - k[1]) > 0.05)) hedefGonder();
  } else if (durum.mod !== istenenMod && istenenMod !== 'nokta') kartIste(`/mod?hedef=${istenenMod}`);
}
let yolG = null;
function yolCiz() {
  if (yolNesne) { sahne.remove(yolNesne); yolNesne.geometry.dispose(); yolNesne = null; }
  yolG = null;
  if (durum.yol && durum.yol.length > 1) {
    yolG = durum.yol.map(p => kartaG(p)).filter(Boolean);
    if (yolG.length > 1) {
      const noktalar = yolG.map(p => new THREE.Vector3(p[0], 0.03, -p[1]));
      const egri = new THREE.CatmullRomCurve3(noktalar, false, 'centripetal', 0.1);
      yolNesne = new THREE.Mesh(new THREE.TubeGeometry(egri, Math.min(400, noktalar.length * 2), 0.025, 6, false), yolMalz);
      yolNesne.layers.set(1); sahne.add(yolNesne);
    }
  }
  const o = durum.poz_odo && odoG(durum.poz_odo);
  odoIsaret.visible = !!o;
  if (o) { odoIsaret.position.set(o[0], 0.15, -o[1]); odoIsaret.rotation.set(-Math.PI / 2, o[2] - Math.PI / 2, 0); }
}

// ---------- otopilot: A* yolunu izle (saf takip) + kurtarma ----------
// Robot, gerçek bir robot gibi KENDİ inandığı poza (kartın durum.poz'u) göre sürer: yol, kartın çerçevesinden
// "inanılan poz → gerçek poz" dönüşümüyle sahneye taşınır (odometri kayarsa robot da kayan yola göre gider).
// Yol yoksa yerinde dönerek etrafa bakar (yeni görüntü → yanlış engel silinir); sıkışırsa geri çekilip döner.
let kurtarma = null, yolsuzT = 0, takiliT = 0, yolSurus = null;
function surusYolu() {                     // durum.yol (kart çerçevesi) → G, inanılan poza göre hizalı
  if (!durum || !durum.yol || durum.yol.length < 2 || !durum.poz) return null;
  const [bx, by, bt] = durum.poz, [tx, ty] = G(robot.x, robot.z), tt = yawG();
  const cb = Math.cos(bt), sb = Math.sin(bt), ct = Math.cos(tt), st = Math.sin(tt);
  return durum.yol.map(q => {
    const dx = q[0] - bx, dy = q[1] - by, lx = cb * dx + sb * dy, ly = -sb * dx + cb * dy;
    return [tx + ct * lx - st * ly, ty + st * lx + ct * ly];
  });
}
function otopilotAdim(dt) {
  if (!otopilot || !hedefG || tus.KeyW || tus.KeyA || tus.KeyS || tus.KeyD) return false;   // WASD her zaman öncelikli
  if (durum && durum.oneri === 'hedefe varildi') return true;          // dur (WASD'yi de kilitle)
  if (kurtarma) {
    kurtarma.kalan -= dt;
    if (kurtarma.tur === 'geri') hareket(Math.sin(robot.psi) * 0.25 * dt, Math.cos(robot.psi) * 0.25 * dt);
    else robot.psi += kurtarma.yon * 0.9 * dt;
    if (kurtarma.kalan <= 0) kurtarma = kurtarma.sonra || null;
    return true;
  }
  const yol = yolSurus;
  if (!yol || (durum && durum.oneri && durum.oneri.startsWith('yol bulunamadi'))) {
    yolsuzT += dt;
    if (yolsuzT > 0.6) robot.psi += 0.6 * dt;                         // yerinde dönerek etrafa bak
    return true;
  }
  yolsuzT = 0;
  const [gx, gy] = G(robot.x, robot.z);
  let i = 0, enk = 1e9;
  yol.forEach((p, k) => { const d = Math.hypot(p[0] - gx, p[1] - gy); if (d < enk) { enk = d; i = k; } });
  let j = i; while (j < yol.length - 1 && Math.hypot(yol[j][0] - gx, yol[j][1] - gy) < 0.35) j++;
  const hedefAci = Math.atan2(yol[j][1] - gy, yol[j][0] - gx);
  const fark = Math.atan2(Math.sin(hedefAci - yawG()), Math.cos(hedefAci - yawG()));
  robot.psi += Math.max(-1.2 * dt, Math.min(1.2 * dt, fark * 2.0 * dt));
  const v = Math.abs(fark) > 0.5 ? 0.0 : 0.4 * (1 - Math.abs(fark) / 0.5) + 0.05;
  const ox = robot.x, oz = robot.z;
  hareket(-Math.sin(robot.psi) * v * dt, -Math.cos(robot.psi) * v * dt);
  const ilerleme = Math.hypot(robot.x - ox, robot.z - oz);
  takiliT = v > 0.1 && ilerleme < v * dt * 0.3 ? takiliT + dt : 0;
  if (takiliT > 0.5) {                                                 // duvara/eşyaya sürtüyor: geri çekil, dön
    takiliT = 0;
    kurtarma = { tur: 'geri', kalan: 0.8, sonra: { tur: 'don', yon: fark >= 0 ? 1 : -1, kalan: 0.6 } };
    mesaj('otopilot: sıkıştı, geri çekiliyor');
  }
  return true;
}

// ---------- karta görüntü gönderimi ----------
const kartGoz = document.getElementById('kartgoz');
const kg = kartGoz.getContext('2d');
let bekleyen = false, sonGonderim = 0, gonderimSay = 0, gonderimFps = 0, gonderimT0 = performance.now();
function yakala(simdi) {
  if (bekleyen || simdi - sonGonderim < 1000 / HEDEF_FPS) return;
  sonGonderim = simdi;
  cizici.setScissorTest(true); cizici.setViewport(0, 0, W, H); cizici.setScissor(0, 0, W, H);
  cizici.render(sahne, robotKam);
  kg.drawImage(tuval, 0, tuval.height - H, W, H, 0, 0, W, H);
  cizici.setScissorTest(false);
  const [gx, gy] = G(robot.x, robot.z);
  const bas = { 'X-Poz': `${gx.toFixed(4)},${gy.toFixed(4)},${yawG().toFixed(5)}`,
                'X-Zaman': (simdi / 1000).toFixed(4), 'X-Egim': robot.egim.toFixed(2) };
  bekleyen = true;
  kartGoz.toBlob(b => {
    fetch('/kare', { method: 'POST', body: b, headers: bas }).catch(() => {}).finally(() => { bekleyen = false; });
    gonderimSay++;
  }, 'image/jpeg', 0.9);
}

// ---------- harita (2B, gerçek) ----------
const hc = document.getElementById('harita'), hg = hc.getContext('2d');
const HO = Math.min(hc.width / 14.6, hc.height / 10.6);
const hX = x => hc.width / 2 + x * HO, hY = z => hc.height / 2 + z * HO;   // three (x, z) → piksel
hc.addEventListener('click', e => {
  const r = hc.getBoundingClientRect();
  const x = ((e.clientX - r.left) * hc.width / r.width - hc.width / 2) / HO;
  const z = ((e.clientY - r.top) * hc.height / r.height - hc.height / 2) / HO;
  hedefKoy(G(x, z));
});
function haritaCiz() {
  hg.fillStyle = '#1b1f26'; hg.fillRect(0, 0, hc.width, hc.height);
  hg.fillStyle = '#6b5236'; hg.fillRect(hX(ODA.x0), hY(ODA.z0), 14 * HO, 10 * HO);
  hg.fillStyle = '#8c8a84'; hg.fillRect(hX(3), hY(ODA.z0), 4 * HO, 4.4 * HO);
  hg.fillStyle = '#7a2f2a'; hg.fillRect(hX(-5), hY(1), 3.4 * HO, 2.9 * HO);
  for (const b of carpisma) {
    hg.fillStyle = b.ad === 'duvar' ? '#e9e5dc' : b.ad === 'alçak engel' ? '#3c8d5a' : '#111';
    hg.fillRect(hX(b.x0), hY(b.z0), Math.max(2, (b.x1 - b.x0) * HO), Math.max(2, (b.z1 - b.z0) * HO));
  }
  hg.strokeStyle = 'rgba(255,255,255,.35)'; hg.beginPath();
  iz.forEach((p, k) => k ? hg.lineTo(hX(p[0]), hY(-p[1])) : hg.moveTo(hX(p[0]), hY(-p[1]))); hg.stroke();
  if (yolG) {
    hg.strokeStyle = '#33ddff'; hg.lineWidth = 2.5; hg.beginPath();
    yolG.forEach((p, k) => k ? hg.lineTo(hX(p[0]), hY(-p[1])) : hg.moveTo(hX(p[0]), hY(-p[1]))); hg.stroke(); hg.lineWidth = 1;
  }
  if (hedefG) { hg.strokeStyle = '#ff2050'; hg.lineWidth = 3; const x = hX(hedefG[0]), y = hY(-hedefG[1]);
    hg.beginPath(); hg.moveTo(x - 6, y - 6); hg.lineTo(x + 6, y + 6); hg.moveTo(x + 6, y - 6); hg.lineTo(x - 6, y + 6); hg.stroke(); hg.lineWidth = 1; }
  const o = durum && durum.poz_odo && odoG(durum.poz_odo);
  if (o) ok(o[0], o[1], o[2], '#ffaa33');
  ok(...G(robot.x, robot.z), yawG(), '#ffffff');
  // görüş konisi
  const [gx, gy] = G(robot.x, robot.z), y = yawG(), a = THREE.MathUtils.degToRad(FOV_YATAY / 2);
  hg.fillStyle = 'rgba(255,255,255,.08)'; hg.beginPath(); hg.moveTo(hX(gx), hY(-gy));
  hg.lineTo(hX(gx + 4 * Math.cos(y + a)), hY(-(gy + 4 * Math.sin(y + a)))); hg.lineTo(hX(gx + 4 * Math.cos(y - a)), hY(-(gy + 4 * Math.sin(y - a)))); hg.fill();
}
function ok(gx, gy, th, renk) {
  const x = hX(gx), y = hY(-gy), c = Math.cos(th), s = -Math.sin(th);
  hg.fillStyle = renk; hg.beginPath();
  hg.moveTo(x + c * 10, y + s * 10); hg.lineTo(x - c * 6 - s * 6, y - s * 6 + c * 6); hg.lineTo(x - c * 6 + s * 6, y - s * 6 - c * 6); hg.fill();
}

// ---------- istatistik paneli ----------
const kt = document.getElementById('kartTablo'), st = document.getElementById('simTablo'), oneriEl = document.getElementById('oneri');
const satir = (ad, deger, sinif = '') => `<tr><td>${ad}</td><td class="${sinif}">${deger}</td></tr>`;
const sinifla = (v, iyi, orta, ters = false) => v == null ? '' : (ters ? (v <= iyi ? 'iyi' : v <= orta ? 'orta' : 'kotu') : (v >= iyi ? 'iyi' : v >= orta ? 'orta' : 'kotu'));
function panelGuncelle(simdi) {
  if (simdi - gonderimT0 > 1000) { gonderimFps = gonderimSay * 1000 / (simdi - gonderimT0); gonderimSay = 0; gonderimT0 = simdi; }
  const d = durum, taze = d && simdi - durumZaman < 1500;
  if (!taze) {
    oneriEl.textContent = kartAyar && kartAyar.kart_cekiyor ? 'kart kare çekiyor, durum bekleniyor…' : 'kart bekleniyor… (araclar/sim_baslat.sh)';
    oneriEl.className = 'orta';
  } else { oneriEl.textContent = '➜ ' + (d.oneri || '—'); oneriEl.className = (d.oneri || '').startsWith('yol bulunamadi') ? 'kotu' : 'iyi'; }
  const f = (v, k = 1, son = '') => v == null ? '—' : Number(v).toFixed(k) + son;
  const gecikme = taze && d.sira ? (simdi / 1000 - d.sira) * 1000 : null;
  kt.innerHTML = !d ? satir('durum', 'bağlantı yok', 'kotu') :
    satir('İşlenen FPS', f(d.fps), sinifla(d.fps, 20, 10)) +
    satir(`Model (${d.model_turu}, C7x)`, f(d.model_ms, 1, ' ms'), sinifla(d.model_ms, 30, 50, true)) +
    satir('Odometri (LK, ARM)', f(d.odo_ms, 1, ' ms')) +
    satir('Kuş bakışı + kroki', f(d.kroki_ms, 1, ' ms')) +
    satir('A* planlama', f(d.a_yildiz_ms, 0, ' ms')) +
    satir('Pano çizimi', f(d.pano_ms, 0, ' ms')) +
    satir('Atlanan kare', d.atlanan ?? '—') +
    satir('Uçtan uca gecikme (≈)', f(gecikme, 0, ' ms'), sinifla(gecikme, 250, 500, true)) +
    satir('ARM CPU', f(d.cpu_yuzde, 0, ' %'), sinifla(d.cpu_yuzde, 70, 90, true)) +
    satir('Sıcaklık (en yüksek)', f(d.sicaklik_c, 1, ' °C'), sinifla(d.sicaklik_c, 70, 85, true)) +
    satir('Bellek', f(d.bellek_mb, 0, ' MB')) +
    satir('Görülen zemin', f(d.zemin_orani * 100, 0, ' %')) +
    satir('Mod / poz', `${d.mod} / ${d.poz_turu === 'gercek' ? 'GERÇEK' : 'odometri'}`) +
    satir('Odometri hatası', d.odo_hata_m == null ? '—' : `${f(d.odo_hata_m, 2, ' m')} · ${f(d.odo_hata_derece, 1, '°')}`, sinifla(d.odo_hata_m, 0.3, 0.8, true));
  const [gx, gy] = G(robot.x, robot.z);
  st.innerHTML = satir('Karta gönderim', f(gonderimFps, 1, ' FPS')) +
    satir('Kart kare çekiyor', kartAyar ? (kartAyar.kart_cekiyor ? 'evet' : 'hayır') : '—', kartAyar && kartAyar.kart_cekiyor ? 'iyi' : 'kotu') +
    satir('Robot (gerçek)', `(${gx.toFixed(2)}, ${gy.toFixed(2)}) ${(yawG() * 180 / Math.PI % 360).toFixed(0)}°`) +
    satir('Kamera', `h ${KAMERA_H} m · eğim ${robot.egim.toFixed(1)}°`) +
    satir('Hız', `${robot.v.toFixed(2)} m/sn`) +
    satir('Otopilot', otopilot ? 'AÇIK' : 'kapalı', otopilot ? 'iyi' : '');
  if (mesajEl.style.display === 'block' && simdi - mesajZaman > 2500) mesajEl.style.display = 'none';
}

// ---------- ana döngü ----------
let onceki = performance.now(), panelT = 0;
function boyutla() {
  const w = innerWidth, h = innerHeight;
  if (tuval.width !== w || tuval.height !== h) { cizici.setSize(w, h, false); anaKam.aspect = ustKam.aspect = w / h; anaKam.updateProjectionMatrix(); ustKam.updateProjectionMatrix(); }
}
function dongu(simdi) {
  requestAnimationFrame(dongu);
  if (veriModu) return;
  const dt = Math.min(0.05, (simdi - onceki) / 1000); onceki = simdi;
  boyutla();
  // sürüş
  const ox = robot.x, oz = robot.z;
  if (!otopilotAdim(dt)) {
    const hiz = (tus.ShiftLeft || tus.ShiftRight) ? 1.6 : 0.8;
    let ileri = (tus.KeyW ? 1 : 0) - (tus.KeyS ? 1 : 0), yan = (tus.KeyD ? 1 : 0) - (tus.KeyA ? 1 : 0);
    if (tus.KeyQ) robot.psi += 1.2 * dt; if (tus.KeyE) robot.psi -= 1.2 * dt;
    const n = Math.hypot(ileri, yan) || 1; ileri /= n; yan /= n;
    const fx = -Math.sin(robot.psi), fz = -Math.cos(robot.psi), sx = Math.cos(robot.psi), sz = -Math.sin(robot.psi);
    hareket((fx * ileri + sx * yan) * hiz * dt, (fz * ileri + sz * yan) * hiz * dt);
  }
  robot.v = Math.hypot(robot.x - ox, robot.z - oz) / Math.max(dt, 1e-3);
  const g = G(robot.x, robot.z);
  if (!iz.length || Math.hypot(iz[iz.length - 1][0] - g[0], iz[iz.length - 1][1] - g[1]) > 0.05) { iz.push(g); if (iz.length > 4000) iz.shift(); }
  for (const k of [robotKam, anaKam]) { k.position.set(robot.x, KAMERA_H, robot.z); k.rotation.set(-THREE.MathUtils.degToRad(robot.egim), robot.psi, 0); }
  robotGovde.position.set(robot.x, 0, robot.z); robotGovde.rotation.y = robot.psi;
  robotGovde.visible = gorunum === 1;
  ustKam.position.set(robot.x + Math.sin(robot.psi) * 3.2, 4.2, robot.z + Math.cos(robot.psi) * 3.2);
  ustKam.lookAt(robot.x - Math.sin(robot.psi) * 1.0, 0, robot.z - Math.cos(robot.psi) * 1.0);
  // önce karta giden görüntü (küçük viewport), sonra ekran
  yakala(simdi);
  cizici.setViewport(0, 0, tuval.width, tuval.height);
  cizici.render(sahne, gorunum ? ustKam : anaKam);
  if (simdi - panelT > 100) { panelT = simdi; panelGuncelle(simdi); haritaCiz(); }
}
// ---------- etiketli ölçüm verisi (?veri=N&tohum=S; sunucu --veri-dizin) ----------
// Robot kamerası evde rastgele (çarpışmasız) konum, yön ve eğime (5–30°) konur; her konumda RGB ve maske
// (zemin yüzeyleri beyaz, geri kalan her şey siyah: kusursuz etiket) kaydedilir. YALNIZ ÖLÇÜM İÇİN, eğitime girmez.
// &rastgele=1 (EĞİTİM verisi için, ölçüm setinden ayrı tohumla): her 20 karede zemin dokusu/tonu, duvar ve eşya
// renkleri, ışık rastgele; odaya rastgele kutu/silindirler (bazıları zemin desenli) eklenir; kamera yüksekliği 0,35–0,7 m.
const ekstra = new THREE.Group(); sahne.add(ekstra);
let ekstraAyak = [];
function gorunumuKaristir(r) {
  const renk = (hMin, hMax, sMax, lMin, lMax) => new THREE.Color().setHSL(hMin + r() * (hMax - hMin), r() * sMax, lMin + r() * (lMax - lMin));
  const parkeler = [mat.parke.map, parkeDoku(10 + r() * 40, 25 + r() * 50), parkeDoku(20 + r() * 25, 35 + r() * 40), fayansDoku, haliDoku];
  const gorulen = new Set();
  sahne.traverse(o => {
    if (!o.isMesh || !(o.layers.mask & 1) || o.parent === ekstra) return;
    const m = o.material;
    if (o.userData.zemin) {
      if (!o.userData.harita0) { o.userData.harita0 = m.map; o.userData.tekrar0 = m.map.repeat.clone(); }
      const t = r() < 0.4 ? o.userData.harita0 : parkeler[Math.floor(r() * parkeler.length)].clone();
      t.repeat.copy(o.userData.tekrar0); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.needsUpdate = true;
      m.map = t; m.color = renk(0, 1, 0.35, 0.45, 1.0); m.needsUpdate = true;
    } else if (!gorulen.has(m)) {
      gorulen.add(m);
      if (!m.userData.renk0) m.userData.renk0 = m.color.clone();
      m.color = m.userData.renk0.clone().multiply(renk(0, 1, 0.5, 0.4, 1.0));
    }
  });
  sahne.traverse(o => { if (o.isLight) { if (o.userData.guc0 == null) o.userData.guc0 = o.intensity; o.intensity = o.userData.guc0 * (0.35 + r() * 1.2); } });
  ekstra.clear(); ekstraAyak = [];
  const malzemeler = () => {
    const k = r();
    if (k < 0.3) { const t = parkeler[Math.floor(r() * parkeler.length)].clone(); t.needsUpdate = true;
      return new THREE.MeshStandardMaterial({ map: t, color: renk(0, 1, 0.3, 0.6, 1), roughness: 0.6 }); }   // zemin desenli engel
    if (k < 0.5) return new THREE.MeshStandardMaterial({ map: [ahsapDoku, kartonDoku, mat.kanepe.map][Math.floor(r() * 3)], color: renk(0, 1, 0.4, 0.5, 1) });
    return new THREE.MeshStandardMaterial({ color: renk(0, 1, 0.8, 0.1, 0.9), roughness: 0.3 + r() * 0.7, metalness: r() < 0.2 ? 0.6 : 0 });
  };
  for (let i = 0, n = 4 + Math.floor(r() * 8); i < n; i++) {
    const x = ODA.x0 + 0.4 + r() * (ODA.x1 - ODA.x0 - 0.8), z = ODA.z0 + 0.4 + r() * (ODA.z1 - ODA.z0 - 0.8);
    let m, yar;
    if (r() < 0.6) { const gx = 0.08 + r() * 0.9, gy = 0.04 + r() * 1.2, gz = 0.08 + r() * 0.9;
      m = new THREE.Mesh(new THREE.BoxGeometry(gx, gy, gz), malzemeler()); m.position.set(x, gy / 2, z); m.rotation.y = r() * Math.PI; yar = Math.hypot(gx, gz) / 2;
    } else { const rr = 0.015 + r() * 0.35, h = 0.08 + r() * 1.5;
      m = new THREE.Mesh(new THREE.CylinderGeometry(rr, rr, h, 20), malzemeler()); m.position.set(x, h / 2, z); yar = rr; }
    m.castShadow = m.receiveShadow = true; ekstra.add(m); ekstraAyak.push([x, z, yar]);
  }
}
async function veriUret(n, tohum, rastgele) {
  const r = mulberry32(tohum);
  const beyaz = new THREE.MeshBasicMaterial({ color: 0xffffff }), siyah = new THREE.MeshBasicMaterial({ color: 0x000000 });
  const blob = (tur) => new Promise(res => kartGoz.toBlob(res, tur));
  const ciz = () => {
    cizici.setScissorTest(true); cizici.setViewport(0, 0, W, H); cizici.setScissor(0, 0, W, H);
    cizici.render(sahne, robotKam);
    kg.drawImage(tuval, 0, tuval.height - H, W, H, 0, 0, W, H);
    cizici.setScissorTest(false);
  };
  boyutla();
  await new Promise(res => setTimeout(res, 2000));
  let k = 0, deneme = 0, sonKaristirma = -1;
  while (k < n && deneme < n * 50) {
    deneme++;
    if (rastgele && k % 20 === 0 && (k === 0 || sonKaristirma !== k)) { gorunumuKaristir(r); sonKaristirma = k; }
    const x = ODA.x0 + 0.3 + r() * (ODA.x1 - ODA.x0 - 0.6), z = ODA.z0 + 0.3 + r() * (ODA.z1 - ODA.z0 - 0.6);
    if (carpiyorMu(x, z) || ekstraAyak.some(([ex, ez, ey]) => Math.hypot(ex - x, ez - z) < ey + 0.25)) continue;
    const psi = r() * 2 * Math.PI, egim = rastgele ? r() * 35 : 5 + r() * 25;
    robotKam.position.set(x, rastgele ? 0.35 + r() * 0.35 : KAMERA_H, z); robotKam.rotation.set(-THREE.MathUtils.degToRad(egim), psi, 0);
    robotKam.updateMatrixWorld();
    ciz();
    const rgb = await blob('image/png');
    const eski = new Map();
    sahne.traverse(o => { if (o.isMesh) { eski.set(o, o.material); o.material = o.userData.zemin ? beyaz : siyah; } });
    const arka = sahne.background; sahne.background = new THREE.Color(0x000000);
    ciz();
    eski.forEach((m, o) => { o.material = m; }); sahne.background = arka;
    const maske = await blob('image/png');
    const ad = `sim_t${tohum}_${String(k).padStart(4, '0')}`;
    await fetch('/veri', { method: 'POST', body: rgb, headers: { 'X-Ad': ad + '_rgb.png' } });
    await fetch('/veri', { method: 'POST', body: maske, headers: { 'X-Ad': ad + '_maske.png' } });
    k++;
    if (k % 25 === 0) mesaj(`veri: ${k}/${n}`);
  }
  await fetch('/veri', { method: 'POST', body: `${k}`, headers: { 'X-Ad': 'BITTI.txt' } });
}
const veriModu = +(new URLSearchParams(location.search).get('veri') || 0) > 0;
if (veriModu) { const q = new URLSearchParams(location.search); veriUret(+q.get('veri'), +(q.get('tohum') || 1), q.get('rastgele') === '1'); }

// ---------- otomatik deneme (adres seçenekleri) ----------
// ?hedef=x,y  (G çerçevesi, m; ';' ile birden çok hedef, varınca sıradakine geçer)  &oto=1 otopilot  &ust=1 üstten görünüm
const secenek = new URLSearchParams(location.search);
const hedefSirasi = (secenek.get('hedef') || '').split(';').filter(Boolean).map(t => t.split(',').map(Number));
if (secenek.get('ust') === '1') gorunum = 1;
if (hedefSirasi.length) {
  hedefKoy(hedefSirasi.shift());
  if (secenek.get('oto') === '1') otopilot = true;
  let sonIlerleme = 0;
  setInterval(() => {
    if (!hedefG || !hedefSirasi.length || performance.now() - sonIlerleme < 2500) return;
    const [gx, gy] = G(robot.x, robot.z);
    if (Math.hypot(hedefG[0] - gx, hedefG[1] - gy) < 0.35 || (durum && durum.oneri === 'hedefe varildi')) { durum = null; sonIlerleme = performance.now(); hedefKoy(hedefSirasi.shift()); otopilot = secenek.get('oto') === '1'; }
  }, 500);
}
requestAnimationFrame(dongu);
