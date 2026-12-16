// Visualizações 3D da v4 (three.js), cada uma explicando uma parte do funcionamento do drone.
// Um renderizador WebGL só para a página inteira: cada cena desenha no seu próprio <canvas> 2D, porque o navegador
// limita o número de contextos WebGL por página. Só desenha a cena que está na tela.
//
// Convenções (iguais às do CAD e do SITL):
// - o glTF da v4 (cad/v4/saida) tem o nó "bicoptero" com a matriz que leva os eixos do CAD (X frente, Y esquerda,
//   Z cima, em metros) para os do three.js (x frente, y cima, z direita);
// - rotores: nós "rotor_esq" e "rotor_dir", com o pivô no eixo de inclinação; δ > 0 = empuxo para a frente
//   (rotação +δ em torno do Y do CAD); a hélice gira em torno do Z do rotor;
// - atitude em graus (NED): rolagem > 0 = asa direita desce; arfagem > 0 = nariz sobe; guinada > 0 = nariz para a
//   direita. Posição NED (x norte, y leste, z para baixo) vira (x, -z, y) no three.js.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

const DEG = Math.PI / 180;
const MM = 0.001;
const ARQ = {
  modelo: 'cad/v4/saida/bicoptero_v4_gltf.json',
  massas: 'cad/v4/saida/massas_v4.json',
  voos: 'assets/v4/voos/',
  giro: 'assets/v4/dados/giroscopio.json',
  futuro: 'assets/v4/dados/mpc_futuro.json',
};
// Medidas do CAD da v4 (cad/v4/saida/massas_v4.json), em mm
const GEO = { cgZ: -3.0, zEixo: 46.0, hEixo: 49.0, braco: 50.6, zHeliceLocal: 24.5, zHeliceBaixo: 20.9, R: 101.6, yMotor: 124.65, zChao: -61.9 };
const CG = new THREE.Vector3(0, GEO.cgZ * MM, 0);          // CG nos eixos do three.js
const DIST_CHAO = (GEO.cgZ - GEO.zChao) * MM;              // do CG até o chão: 58,9 mm
const T_PAIRADO = 0.7733 * 9.81 / 2;                       // empuxo de cada rotor no pairado (N)
const COR = { pid: '#0b3d91', mpc: '#b35806', empuxo: 0x1c64d1, momento: 0xd9480f, reacao: 0xc92a2a, giro: 0x2f9e44, cg: 0xd6336c, eixo: 0x1971c2 };
const RPM_VISUAL = 0.0035;   // hélices em câmera lenta: 8000 rpm viram ~3 rad/s na tela

// ---------------------------------------------------------------- ajudantes de página
function el(tag, cls, html) { const e = document.createElement(tag); if (cls) e.className = cls; if (html != null) e.innerHTML = html; return e; }
const fmt = (v, n = 1) => (Number.isFinite(v) ? v.toFixed(n).replace('.', ',').replace(/^-(0(,0+)?)$/, '$1') : '–');
function barra(caixa) { const b = el('div', 'v3-barra'); caixa.append(b); return b; }
function botao(pai, texto, fn, cls = 'ghost') { const b = el('button', cls, texto); b.type = 'button'; b.onclick = fn; pai.append(b); return b; }
function seletor(pai, rotulo, opcoes, valor, fn) {
  const l = el('label', null, rotulo ? `<span>${rotulo}</span>` : ''); const s = el('select');
  for (const [v, t] of opcoes) { const o = el('option', null, t); o.value = v; if (String(v) === String(valor)) o.selected = true; s.append(o); }
  s.onchange = () => fn(s.value); l.append(s); pai.append(l); return s;
}
function faixa(pai, rotulo, min, max, passo, valor, mostrar, fn) {
  const l = el('label', null, `<span>${rotulo}</span>`); const i = el('input'); Object.assign(i, { type: 'range', min, max, step: passo, value: valor });
  const o = el('b', 'v3-valor', mostrar(+valor)); i.oninput = () => { o.innerHTML = mostrar(+i.value); fn(+i.value); };
  l.append(i, o); pai.append(l); return { i, o, set(v) { i.value = v; o.innerHTML = mostrar(+v); } };
}
function marcar(pai, rotulo, valor, fn) { const l = el('label'); const c = el('input'); c.type = 'checkbox'; c.checked = valor; c.onchange = () => fn(c.checked); l.append(c, rotulo); pai.append(l); return c; }
const cache = {};
function json(url) {
  return (cache[url] ??= fetch(url).then(r => { if (!r.ok) throw new Error(`${url}: ${r.status}`); return r.json(); }));
}

// ---------------------------------------------------------------- renderizador compartilhado
const NUC = { r: null, env: null, palcos: [], t: 0 };
function renderer() {
  if (NUC.r) return NUC.r;
  const r = new THREE.WebGLRenderer({ antialias: true });
  r.setPixelRatio(1);
  r.setSize(64, 64, false);
  r.outputColorSpace = THREE.SRGBColorSpace;
  r.toneMapping = THREE.NeutralToneMapping;
  const pm = new THREE.PMREMGenerator(r);
  NUC.env = pm.fromScene(new RoomEnvironment(), 0.04).texture;
  pm.dispose();
  NUC.r = r;
  for (const p of NUC.palcos) for (const v of p.todasVistas()) v.cena.environment = NUC.env;
  requestAnimationFrame(laco);
  return r;
}
function laco(ms) {
  requestAnimationFrame(laco);
  const dt = NUC.t ? Math.min(0.1, (ms - NUC.t) / 1000) : 0;
  NUC.t = ms;
  for (const p of NUC.palcos) {
    if (!p.visivel || !p.pronto) continue;
    try { p.passo(dt); p.desenhar(NUC.r); } catch (e) { console.error(e); p.erro(e); }
  }
}
function novaCena(fundo = 0xeef1f5) {
  const c = new THREE.Scene();
  c.background = new THREE.Color(fundo);
  if (NUC.env) c.environment = NUC.env;
  c.add(new THREE.HemisphereLight(0xffffff, 0xb8c0cc, 0.9));
  const sol = new THREE.DirectionalLight(0xffffff, 1.4);
  sol.position.set(0.6, 1.4, 0.8);
  c.add(sol);
  return c;
}

class Palco {
  constructor(caixa, { altura = 430, fundo = 0xeef1f5 } = {}) {
    this.caixa = caixa;
    this.el = el('div', 'v3-palco');
    this.el.style.height = altura + 'px';
    this.cv = el('canvas');
    this.sobre = el('div', 'v3-sobre');
    this.msg = el('div', 'v3-status', 'Carregando o modelo 3D…');
    this.el.append(this.cv, this.sobre, this.msg);
    caixa.append(this.el);
    this.ctx = this.cv.getContext('2d');
    this.cena = novaCena(fundo);
    this.camera = new THREE.PerspectiveCamera(30, 1, 0.005, 500);
    this.camera.position.set(0.55, 0.32, 0.62);
    this.ctl = new OrbitControls(this.camera, this.cv);
    this.ctl.enableDamping = true;
    this.vistas = null;
    this.rotulos = [];
    this.visivel = false;
    this.pronto = false;
    new IntersectionObserver(es => { this.visivel = es[0].isIntersecting; if (this.visivel) renderer(); }, { rootMargin: '150px' }).observe(this.el);
    NUC.palcos.push(this);
  }
  todasVistas() { return this.vistas || [{ cena: this.cena, camera: this.camera, x0: 0, x1: 1 }]; }
  pronta() { this.pronto = true; this.msg.remove(); }
  erro(e) { this.pronto = false; this.msg.textContent = 'Não consegui montar esta cena: ' + (e && e.message); this.el.append(this.msg); }
  passo() { this.ctl.update(); }
  desenhar(r) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const cw = this.el.clientWidth, ch = this.el.clientHeight;
    const w = Math.max(1, Math.round(cw * dpr)), h = Math.max(1, Math.round(ch * dpr));
    if (this.cv.width !== w || this.cv.height !== h) { this.cv.width = w; this.cv.height = h; }
    const tam = r.getDrawingBufferSize(new THREE.Vector2());
    if (tam.x < w || tam.y < h) r.setSize(Math.max(tam.x, w), Math.max(tam.y, h), false);
    const H = r.domElement.height;
    r.setScissorTest(true);
    for (const v of this.todasVistas()) {
      const x = Math.round(v.x0 * w), vw = Math.round(v.x1 * w) - x;
      v.camera.aspect = vw / h;
      v.camera.updateProjectionMatrix();
      r.setViewport(x, 0, vw, h);
      r.setScissor(x, 0, vw, h);
      r.render(v.cena, v.camera);
    }
    r.setScissorTest(false);
    this.ctx.clearRect(0, 0, w, h);
    this.ctx.drawImage(r.domElement, 0, H - h, w, h, 0, 0, w, h);
    this.posicionarRotulos(cw, ch);
  }
  rotulo(html, alvo, { vista = 0, cls = '', dx = 8, dy = -9 } = {}) {
    const d = el('div', 'v3-rotulo ' + cls, html);
    this.sobre.append(d);
    const R = { d, alvo, vista, ativo: true, dx, dy };
    this.rotulos.push(R);
    return R;
  }
  posicionarRotulos(cw, ch) {
    const vs = this.todasVistas(), p = new THREE.Vector3();
    for (const R of this.rotulos) {
      const v = vs[R.vista];
      if (!R.ativo) { R.d.style.display = 'none'; continue; }
      if (R.alvo.isObject3D) { if (!visivelDeVerdade(R.alvo)) { R.d.style.display = 'none'; continue; } R.alvo.getWorldPosition(p); } else p.copy(R.alvo);
      p.project(v.camera);
      if (p.z > 1) { R.d.style.display = 'none'; continue; }
      const x = (v.x0 + (p.x + 1) / 2 * (v.x1 - v.x0)) * cw, y = (1 - p.y) / 2 * ch;
      R.d.style.display = '';
      R.d.style.transform = `translate(${Math.round(x + R.dx)}px, ${Math.round(y + R.dy)}px)`;
    }
  }
  // posição do ponteiro em coordenadas normalizadas da vista em que caiu
  ponteiro(ev) {
    const b = this.cv.getBoundingClientRect(), fx = (ev.clientX - b.left) / b.width, fy = (ev.clientY - b.top) / b.height;
    const vs = this.todasVistas(); const i = Math.max(0, vs.findIndex(v => fx >= v.x0 && fx <= v.x1));
    const v = vs[i];
    return { vista: i, ndc: new THREE.Vector2(((fx - v.x0) / (v.x1 - v.x0)) * 2 - 1, -fy * 2 + 1) };
  }
}
function visivelDeVerdade(o) { for (let a = o; a; a = a.parent) if (!a.visible) return false; return true; }

// ---------------------------------------------------------------- modelo da v4
// O modelo vem em glTF de texto (buffer em base64), porque o servidor do artefato não entrega .glb; aqui ele vira um
// GLB na memória, sem endereço "data:", que alguns servidores bloqueiam.
let promessaModelo = null;
function modelo() {
  return (promessaModelo ??= (async () => {
    const doc = await json(ARQ.modelo).then(d => structuredClone(d));
    const txt = atob(doc.buffers[0].uri.split(',')[1]);
    const bin = new Uint8Array(txt.length);
    for (let i = 0; i < txt.length; i++) bin[i] = txt.charCodeAt(i);
    delete doc.buffers[0].uri;
    const js = new TextEncoder().encode(JSON.stringify(doc));
    const pad4 = n => (n + 3) & ~3;
    const jl = pad4(js.length), bl = pad4(bin.length);
    const glb = new Uint8Array(12 + 8 + jl + 8 + bl);
    const dv = new DataView(glb.buffer);
    dv.setUint32(0, 0x46546C67, true); dv.setUint32(4, 2, true); dv.setUint32(8, glb.length, true);
    dv.setUint32(12, jl, true); dv.setUint32(16, 0x4E4F534A, true);
    glb.set(js, 20); glb.fill(0x20, 20 + js.length, 20 + jl);
    dv.setUint32(20 + jl, bl, true); dv.setUint32(24 + jl, 0x004E4942, true);
    glb.set(bin, 28 + jl);
    const gltf = await new GLTFLoader().parseAsync(glb.buffer, '');
    gltf.scene.traverse(o => {
      if (!o.isMesh) return;
      // O glTF da v4 traz as normais da superfície exata do CAD (cad/v4/bicoptero_v4.py, malha_com_normais). Se um
      // modelo vier sem elas, o GLTFLoader pinta cada triângulo chapado; aí as normais são refeitas aqui (lisas nas
      // curvas, quina viva acima de 35°).
      if (!o.geometry.attributes.normal || o.material.flatShading) {
        o.geometry = toCreasedNormals(o.geometry, 35 * DEG);
        o.material.flatShading = false;
        o.material.needsUpdate = true;
      }
      o.material.side = THREE.DoubleSide;
      if (o.name.includes('helice')) { o.material.transparent = true; o.material.depthWrite = false; }
    });
    return gltf.scene;
  })());
}
const idDe = nome => (nome.includes('__') ? nome.split('__')[1] : nome);
const baseDe = id => id.replace(/_(esq|dir)$/, '');

class Drone {
  constructor(base, { fantasma = null } = {}) {
    this.modelo = base.clone(true);
    this.malhas = [];
    this.modelo.traverse(o => {
      if (!o.isMesh) return;
      o.material = o.material.clone();
      o.userData.mat0 = o.material;
      if (fantasma) {
        o.material = new THREE.MeshBasicMaterial({ color: fantasma.cor, transparent: true, opacity: fantasma.opacidade, depthWrite: false });
      }
      this.malhas.push(o);
    });
    this.modelo.position.copy(CG).negate();          // o CG fica na origem do grupo de atitude
    this.atitude = new THREE.Group();
    this.atitude.add(this.modelo);
    this.raiz = new THREE.Group();
    this.raiz.add(this.atitude);
    this.no = {};
    this.modelo.traverse(o => { if (o.name) this.no[idDe(o.name)] = o; });
    this.rotor = { esq: this.no.rotor_esq, dir: this.no.rotor_dir };
    this.helice = { esq: this.no.helice_esq, dir: this.no.helice_dir };
    this.base = {};
    for (const [k, o] of Object.entries(this.no)) this.base[k] = o.position.clone();
    this.ang = { esq: Math.random() * 6, dir: Math.random() * 6 };
  }
  atitudeGraus(rol, arf, gui) { this.atitude.rotation.set(rol * DEG, -gui * DEG, arf * DEG, 'YZX'); }
  servos(dL, dR) {
    this.rotor.esq.rotation.y = dL * DEG; this.rotor.dir.rotation.y = dR * DEG;
    if (this.ind) { this.ind.esq.definir(dL); this.ind.dir.definir(dR); }
  }
  // leque em cada rotor: vai da vertical do corpo (tracejada) até o eixo do motor; mostra quanto o servo inclinou
  indicadores(cor = 0xf08c00) {
    this.ind = {};
    for (const [l, s] of [['esq', 1], ['dir', -1]]) {
      const b = this.base['rotor_' + l], R = 0.105;
      const g = new THREE.Group(); g.position.set(b.x, b.y + s * 0.026, b.z);   // um pouco para fora do motor, para aparecer de lado
      const mat = new THREE.MeshBasicMaterial({ color: cor, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false });
      const leque = new THREE.Mesh(new THREE.BufferGeometry(), mat); leque.rotation.x = Math.PI / 2;
      const ref = linha([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, R + 0.02)], 0x495057, true);
      const eixo = new THREE.Group(); eixo.add(linha([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, R + 0.02)], cor));
      g.add(leque, ref, eixo);
      this.rotor[l].parent.add(g);
      let ult = NaN;
      this.ind[l] = { g, definir(d) {
        if (Math.abs(d - ult) < 0.05) return; ult = d;
        eixo.rotation.y = d * DEG;
        leque.geometry.dispose();
        const a = Math.abs(d);
        leque.visible = a > 0.05;
        leque.geometry = new THREE.CircleGeometry(R, Math.max(2, Math.ceil(a / 2)), (90 - Math.max(d, 0)) * DEG, a * DEG);
      } };
    }
    return this.ind;
  }
  girar(dt, rpmE, rpmD) {   // em sentidos opostos
    this.ang.esq += rpmE * RPM_VISUAL * dt;
    this.ang.dir -= rpmD * RPM_VISUAL * dt;
    this.helice.esq.rotation.z = this.ang.esq;
    this.helice.dir.rotation.z = this.ang.dir;
  }
  posicaoNED(x, y, z) { this.raiz.position.set(x, -z, y); }
  setasEmpuxo(cor = COR.empuxo) {
    this.seta = {};
    for (const l of ['esq', 'dir']) {
      const s = new Seta(cor, 0.0034);
      s.rotation.x = Math.PI / 2;               // +Y da seta vira +Z do rotor (eixo do motor)
      s.position.set(0, 0, 0.032);
      this.rotor[l].add(s);
      this.seta[l] = s;
    }
    return this.seta;
  }
  empuxo(TL, TR, k = 0.03) { this.seta.esq.comprimento(TL * k); this.seta.dir.comprimento(TR * k); }
  // desloca peças (mm, nos eixos do CAD) a partir da posição de montagem
  deslocar(mapa, f = 1) {
    for (const [k, o] of Object.entries(this.no)) {
      const d = mapa[k], b = this.base[k];
      if (!b) continue;
      if (d) o.position.set(b.x + d[0] * MM * f, b.y + d[1] * MM * f, b.z + d[2] * MM * f);
      else o.position.copy(b);
    }
  }
}

class Seta extends THREE.Group {
  constructor(cor, raio = 0.003) {
    super();
    this.mat = new THREE.MeshStandardMaterial({ color: cor, roughness: 0.45 });
    this.haste = new THREE.Mesh(new THREE.CylinderGeometry(raio, raio, 1, 12), this.mat);
    this.ponta = new THREE.Mesh(new THREE.ConeGeometry(raio * 2.6, raio * 7, 16), this.mat);
    this.add(this.haste, this.ponta);
    this.raio = raio;
    this.comprimento(0.1);
  }
  comprimento(L) {
    const p = this.raio * 7, h = Math.max(1e-4, L - p);
    this.haste.scale.y = h;
    this.haste.position.y = h / 2;
    this.ponta.position.y = h + p / 2;
    this.visible = L > 0.004;
  }
}
// seta curva em torno do eixo Z local; paraEixo() aponta esse eixo para x, z ou -y do three.js
class SetaCurva extends THREE.Group {
  constructor(cor, raio = 0.12, arco = 1.45 * Math.PI) {
    super();
    this.mat = new THREE.MeshStandardMaterial({ color: cor, roughness: 0.5, transparent: true, opacity: 0.9, side: THREE.DoubleSide });
    const t = new THREE.Mesh(new THREE.TorusGeometry(raio, 0.0036, 8, 72, arco), this.mat);
    const c = new THREE.Mesh(new THREE.ConeGeometry(0.0095, 0.026, 14), this.mat);
    c.position.set(raio * Math.cos(arco), raio * Math.sin(arco), 0);
    c.rotation.z = arco;
    this.g = new THREE.Group();
    this.g.add(t, c);
    this.add(this.g);
  }
  valor(v, ref) {
    const a = Math.min(1, Math.abs(v) / ref);
    this.visible = a > 0.03;
    this.g.scale.x = v >= 0 ? 1 : -1;
    this.mat.opacity = 0.25 + 0.75 * a;
    return this;
  }
}
function paraEixo(g, eixo) {   // eixo: 'x' (rolagem), 'z' (arfagem), '-y' (guinada, NED para baixo)
  if (eixo === 'x') g.rotation.set(0, Math.PI / 2, 0);
  else if (eixo === '-y') g.rotation.set(Math.PI / 2, 0, 0);
  else g.rotation.set(0, 0, 0);
  return g;
}
function linha(pontos, cor, tracejada = false) {
  const g = new THREE.BufferGeometry().setFromPoints(pontos);
  const m = tracejada ? new THREE.LineDashedMaterial({ color: cor, dashSize: 0.008, gapSize: 0.006 }) : new THREE.LineBasicMaterial({ color: cor });
  const l = new THREE.Line(g, m);
  if (tracejada) l.computeLineDistances();
  return l;
}
function bola(raio, cor) { return new THREE.Mesh(new THREE.SphereGeometry(raio, 20, 14), new THREE.MeshStandardMaterial({ color: cor, roughness: 0.4 })); }
function enquadrar(p, dist = 0.8, dir = [0.62, 0.36, 0.7], alvo = [0, 0, 0]) {
  const v = new THREE.Vector3(...dir).normalize().multiplyScalar(dist);
  p.ctl.target.set(...alvo);
  p.camera.position.set(alvo[0] + v.x, alvo[1] + v.y, alvo[2] + v.z);
  p.camera.lookAt(p.ctl.target);
  p.ctl.update();
}
// relógio de reprodução comum (play, velocidade, laço)
class Relogio {
  constructor(t0, t1, { vel = 1, laco = false } = {}) { Object.assign(this, { t0, t1, t: t0, vel, laco, tocando: false }); }
  passo(dt) {
    if (!this.tocando) return;
    this.t += dt * this.vel;
    if (this.t >= this.t1) { if (this.laco) this.t = this.t0; else { this.t = this.t1; this.tocando = false; this.aoParar?.(); } }
  }
}
function controlesDeTempo(pai, rel, { velocidades, vel, rotuloT = t => fmt(t, 2) + ' s' } = {}) {
  const b = botao(pai, 'Pausar', () => { if (!rel.tocando && rel.t >= rel.t1) rel.t = rel.t0; rel.tocando = !rel.tocando; atualizar(); }, '');
  const atualizar = () => { b.textContent = rel.tocando ? 'Pausar' : 'Tocar'; };
  rel.aoParar = atualizar;
  if (velocidades) seletor(pai, 'velocidade', velocidades, vel ?? rel.vel, v => { rel.vel = +v; });
  const l = el('label', 'v3-tempo'); const i = el('input'); Object.assign(i, { type: 'range', min: rel.t0, max: rel.t1, step: (rel.t1 - rel.t0) / 2000, value: rel.t0 });
  const o = el('b', 'v3-valor'); l.append(i, o); pai.append(l);
  i.oninput = () => { rel.t = +i.value; };
  return {
    atualizar, i,
    mostrar() { i.value = rel.t; o.textContent = rotuloT(rel.t); atualizar(); },
    limites(t0, t1) { rel.t0 = t0; rel.t1 = t1; i.min = t0; i.max = t1; i.step = (t1 - t0) / 2000; },
  };
}
function interp(a, f) { const i = Math.max(0, Math.min(a.length - 2, Math.floor(f))), u = Math.min(1, Math.max(0, f - i)); return a[i] + (a[i + 1] - a[i]) * u; }
function indiceDe(ts, t) {   // índice fracionário numa série de tempos crescente
  let lo = 0, hi = ts.length - 1;
  if (t <= ts[0]) return 0;
  if (t >= ts[hi]) return hi;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (ts[m] <= t) lo = m; else hi = m; }
  return lo + (t - ts[lo]) / (ts[hi] - ts[lo]);
}
function graficoLinhas(caixa, { series, yTitulo, xTitulo = 't (s)', cursor, onClick, altura = 200, extras = [] }) {
  const Chart = window.Chart;
  const box = el('div', 'v3-grafico'); box.style.height = altura + 'px';
  const cv = el('canvas'); box.append(cv); caixa.append(box);
  if (!Chart) { box.textContent = 'Gráfico indisponível (Chart.js não carregou).'; return null; }
  const plugin = {
    id: 'cursor',
    afterDatasetsDraw(ch) {
      const { ctx, chartArea: a, scales: { x } } = ch;
      for (const e of extras) {
        const px = x.getPixelForValue(e.t);
        if (px < a.left || px > a.right) continue;
        ctx.save(); ctx.strokeStyle = 'rgba(93,100,112,0.35)'; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(px, a.top); ctx.lineTo(px, a.bottom); ctx.stroke(); ctx.restore();
      }
      const t = cursor(); const px = x.getPixelForValue(t);
      if (px < a.left || px > a.right) return;
      ctx.save(); ctx.strokeStyle = '#1d1f23'; ctx.lineWidth = 1.2; ctx.beginPath(); ctx.moveTo(px, a.top); ctx.lineTo(px, a.bottom); ctx.stroke(); ctx.restore();
    },
  };
  const ch = new Chart(cv, {
    type: 'line',
    data: { datasets: series.map(s => ({ label: s.nome, data: s.dados, borderColor: s.cor, backgroundColor: s.cor, borderWidth: s.largura ?? 1.6, pointRadius: s.pontos ?? 0, showLine: s.linha ?? true, borderDash: s.tracejado || [], order: s.ordem ?? 0 })) },
    options: {
      animation: false, responsive: true, maintainAspectRatio: false, parsing: false, normalized: true,
      interaction: { mode: 'nearest', axis: 'x', intersect: false },
      plugins: { legend: { labels: { boxWidth: 14, font: { size: 12 } } }, tooltip: { callbacks: { label: c => `${c.dataset.label}: ${fmt(c.parsed.y, 2)}` } } },
      scales: { x: { type: 'linear', title: { display: true, text: xTitulo }, ticks: { font: { size: 11 } } }, y: { title: { display: true, text: yTitulo }, ticks: { font: { size: 11 } } } },
      onClick: (e, _, c) => { if (onClick) onClick(c.scales.x.getValueForPixel(e.x)); },
    },
    plugins: [plugin],
  });
  let ult = 0;
  return { ch, redesenhar(forcar = false, dados = false) { const n = performance.now(); if (forcar || n - ult > 90) { ult = n; if (dados) ch.update('none'); else ch.draw(); } } };
}

// ---------------------------------------------------------------- porquê de cada peça da v4
const PORQUE = {
  corpo: 'Fuselagem impressa em PETG. Guarda a eletrônica na frente e a gaveta da bateria atrás. A asa é parafusada em cima com 4 parafusos M3 em insertos de latão. Estreita e de bico redondo, porque o vento bate de frente.',
  capota: 'Tampa de cima da frente. Saem 3 parafusos M2,5 e ela sai inteira: embaixo está o chassi com toda a eletrônica.',
  chassi_da_eletronica: 'Bandeja que leva a controladora, o ESC, o capacitor, o receptor, o GPS e a metade fixa do XT60. Tirada a capota, o chassi sobe inteiro: dá para mexer na eletrônica com ela fora do drone.',
  asa: 'A peça principal da v4: vai de um motor ao outro numa peça só, em "gaivota", com os servos e os rolamentos do eixo por dentro. É uma viga fechada (caixão): um tubo fechado torce cerca de dez vezes menos que duas meias-canas parafusadas, e o torque do servo chega ao corpo pela torção da asa. Com a asa aberta, a emenda viraria uma folga a mais justamente no eixo que a pesquisa estuda.',
  tampa_do_servo: 'Tampa da frente da asa, presa por 3 parafusos M2,5. Tirando a tampa, o servo sai pela frente sem mexer no motor.',
  fita_de_cima: 'Fita de carbono colada por cima da asa: 2 lâminas de 0,6 × 5 mm coladas uma na outra (a de 0,6 dobra na curva da gaivota; a de 1 mm não). As fitas são as "abas" da viga: o PETG é dezenas de vezes mais mole que o carbono, então quem segura a flexão são elas. Antes de colar, o teste de flexão: 100 g no meio de 200 mm; carbono de verdade desce menos de 4 mm.',
  fita_da_frente: 'Fita de carbono 1 × 5 mm colada na frente da asa, embaixo. Mesma função da fita de cima: é uma das "abas" da viga.',
  fita_de_tras: 'Fita de carbono 1 × 5 mm colada atrás da asa, embaixo. Mesma função da fita de cima.',
  controladora: 'Kakute H743-Wing: o cérebro. Roda o ArduPilot e, na pesquisa, o MPC. Fica sobre amortecedores de borracha; a rigidez deles decide como a vibração chega ao giroscópio.',
  esc: 'Tekko32 F4 4 em 1 (50 A): controla a rotação dos dois motores.',
  capacitor: 'Capacitor nos fios da bateria: segura os picos de tensão. Massa estimada.',
  receptor: 'RadioMaster RP2 (ELRS): recebe o rádio.',
  gps_reserva: 'Lugar reservado para um GPS pequeno (massa estimada de 12 g). Não é usado na gangorra.',
  xt60_fixo: 'Metade do XT60 presa no chassi (XT60E-M de painel). Quando a gaveta entra, a bateria encaixa sozinha.',
  cabecas_dos_parafusos_da_asa: 'Cabeças dos 4 parafusos M3 que prendem a asa no corpo. Cabeça abaulada e baixa (até 1,65 mm) para passar no canal da gaveta.',
  servo: 'KST DS215MG: inclina o rotor até ±25°. Fica dentro da asa e liga no eixo por um braço de alumínio. É a peça que a pesquisa estuda: atraso, limite de velocidade e folga.',
  rolamentos_do_eixo: '2 rolamentos MR128ZZ (8 × 12 × 3,5 mm) de cada lado seguram o eixo de inclinação. Eles carregam o empuxo e a vibração; o servo só gira.',
  gaveta: 'Bandeja da bateria. Sai por trás, guiada, puxando a cauda, sem ferramenta.',
  cauda_da_gaveta: 'O puxador da gaveta, que também fecha a traseira do corpo.',
  bateria: 'Li-ion 4S1P de células 21700, cerca de 300 g: quase 40 % do drone. Deitada embaixo e no meio, para o CG ficar logo abaixo do eixo de inclinação. Ainda não foi achada pronta no Brasil (veja a lista de peças).',
  xt60_da_bateria: 'Conector da bateria. Desencaixa sozinho quando a gaveta sai.',
  copo_do_motor: 'Copo impresso que prende o motor no eixo de inclinação. O motor fica baixo: cada milímetro de altura aumenta a inércia que o servo precisa girar.',
  motor: 'T-Motor F90 2806,5 de 1500 KV.',
  helice: 'Gemfan F8041 (8"), dobrável, de 2 pás (7,79 g). A de 3 pás é o plano B se a vibração pedir.',
  eixo: 'Eixo de inclinação: tubo de alumínio 8 × 6 mm cortado em 33,5 mm. Oco: os fios do motor passam por dentro, no centro do giro, e só torcem um pouco quando o rotor inclina.',
  acoplamento: 'Liga o eixo de inclinação ao braço do servo.',
  braco_do_servo: 'Braço de alumínio RJX para o estriado do KST, cortado curto. Um braço de plástico vai "comendo" o estriado com a vibração e cria folga, justamente o que a pesquisa quer evitar.',
};
const GRUPO = { impressa: 'peça impressa', servo: 'servo', bateria: 'bateria', eletronica: 'eletrônica', miudezas: 'miudeza', mecanismo: 'mecânica (carbono, alumínio, rolamentos)', propulsao: 'propulsão' };

// deslocamentos da vista explodida (mm, eixos do CAD: X frente, Y esquerda, Z cima)
const ELETRONICA = ['chassi_da_eletronica', 'controladora', 'esc', 'capacitor', 'receptor', 'gps_reserva', 'xt60_fixo'];
const GAVETA = ['gaveta', 'cauda_da_gaveta', 'bateria', 'xt60_da_bateria'];
function mapaExplodido() {
  const m = {};
  const soma = (k, d) => { const a = m[k] || [0, 0, 0]; m[k] = [a[0] + d[0], a[1] + d[1], a[2] + d[2]]; };
  for (const k of ['asa', 'fita_de_cima', 'fita_da_frente', 'fita_de_tras', 'tampa_do_servo_esq', 'tampa_do_servo_dir', 'servo_esq', 'servo_dir', 'rolamentos_do_eixo_esq', 'rolamentos_do_eixo_dir', 'rotor_esq', 'rotor_dir']) soma(k, [0, 0, 45]);
  soma('fita_de_cima', [0, 0, 22]); soma('fita_da_frente', [22, 0, -6]); soma('fita_de_tras', [-22, 0, -6]);
  soma('tampa_do_servo_esq', [45, 0, 0]); soma('tampa_do_servo_dir', [45, 0, 0]);
  soma('servo_esq', [22, 0, 0]); soma('servo_dir', [22, 0, 0]);
  soma('rolamentos_do_eixo_esq', [0, 14, 0]); soma('rolamentos_do_eixo_dir', [0, -14, 0]);
  soma('rotor_esq', [0, 55, 0]); soma('rotor_dir', [0, -55, 0]);
  soma('capota', [0, 0, 95]);
  for (const k of ELETRONICA) soma(k, [0, 0, 48]);
  for (const k of GAVETA) soma(k, [-95, 0, -20]);
  soma('bateria', [0, 0, -35]); soma('xt60_da_bateria', [0, 0, -35]);
  soma('cabecas_dos_parafusos_da_asa', [0, 0, 18]);
  for (const [l, s] of [['esq', 1], ['dir', -1]]) {   // dentro do rotor (eixos do rotor = eixos do CAD)
    soma('helice_' + l, [0, 0, 40]); soma('motor_' + l, [0, 0, 18]);
    soma('eixo_' + l, [0, -12 * s, 0]); soma('acoplamento_' + l, [0, -28 * s, 0]); soma('braco_do_servo_' + l, [0, -40 * s, 0]);
  }
  return m;
}
const CASCAS = ['corpo', 'capota', 'asa', 'gaveta', 'cauda_da_gaveta', 'tampa_do_servo_esq', 'tampa_do_servo_dir', 'copo_do_motor_esq', 'copo_do_motor_dir', 'chassi_da_eletronica'];
function raioX(drone, ligado) {
  for (const o of drone.malhas) {
    if (!CASCAS.includes(idDe(o.name))) continue;
    const m = o.material;
    m.transparent = ligado; m.opacity = ligado ? 0.16 : 1; m.depthWrite = !ligado; m.needsUpdate = true;
  }
}
function marcasCG(drone, p) {   // ponto do CG, eixo de inclinação e o braço até ele (no grupo de atitude)
  const g = new THREE.Group();
  const cg = bola(0.0055, COR.cg); g.add(cg);
  const hz = GEO.hEixo * MM;
  const eixo = new THREE.Mesh(new THREE.CylinderGeometry(0.0016, 0.0016, 2 * (GEO.yMotor + 18) * MM, 10), new THREE.MeshBasicMaterial({ color: COR.eixo }));
  eixo.rotation.x = Math.PI / 2; eixo.position.y = hz; g.add(eixo);
  g.add(linha([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, hz, 0)], COR.cg));
  drone.atitude.add(g);
  const r1 = p.rotulo('CG', cg, { cls: 'cg', dx: 10, dy: 2 });
  const alvo = new THREE.Object3D(); alvo.position.set(0, hz, -(GEO.yMotor + 18) * MM); g.add(alvo);
  const r2 = p.rotulo('eixo de inclinação', alvo, { cls: 'eixo' });
  const meio = new THREE.Object3D(); meio.position.set(0, hz / 2, 0); g.add(meio);
  const r3 = p.rotulo(`${fmt(GEO.hEixo, 0)} mm`, meio, { cls: 'cg', dx: -62, dy: -9 });
  return { g, rot: [r1, r2, r3], mostrar(v) { g.visible = v; for (const r of this.rot) r.ativo = v; } };
}

// ================================================================ 1. replay dos voos do SITL
const EVENTOS = { decolagem: 'decolagem', mpc_ligado: 'controlador ligado', pairado: 'pairado', rajada_arfagem: 'rajada de arfagem', rajada_rolagem: 'rajada de rolagem', rajada_guinada: 'rajada de guinada', degrau_arfagem: 'degrau de arfagem', degrau_arfagem_volta: 'volta', degrau_rolagem: 'degrau de rolagem', degrau_rolagem_volta: 'volta', degrau_guinada: 'degrau de guinada', degrau_guinada_volta: 'volta', turbulencia: 'turbulência', pouso: 'pouso', fim: 'fim' };
function prepararVoo(v) {
  const D = v.dados, n = D.t.length;
  const td = (v.eventos.find(e => e[1] === 'decolagem') || [D.t[0]])[0];
  const tau = Float64Array.from(D.t, t => t - td);
  const yaw = Float64Array.from(D.yaw);                       // desenrola a guinada (sem salto de 360°)
  for (let i = 1; i < n; i++) { let d = yaw[i] - yaw[i - 1]; while (d > 180) d -= 360; while (d < -180) d += 360; yaw[i] = yaw[i - 1] + d; }
  const i0 = Math.round(indiceDe(tau, 0));
  return { ...v, tau, yaw, chao: -D.z[0] - DIST_CHAO, yaw0: yaw[i0], eventos: v.eventos.map(([t, nome]) => ({ t: t - td, nome })) };
}
function amostrar(V, t) {
  const f = indiceDe(V.tau, t), D = V.dados, o = { f };
  for (const k of ['x', 'y', 'z', 'roll', 'pitch', 'dL', 'dR', 'rpmL', 'rpmR', 'TL', 'TR', 'Mx_ext', 'My_ext', 'Mz_ext']) o[k] = interp(D[k], f);
  o.yaw = interp(V.yaw, f);
  return o;
}

async function vizVoo(caixa) {
  const p = new Palco(caixa, { altura: 470 });
  const divisor = el('div', 'v3-divisor'); p.sobre.append(divisor);
  const paineis = ['pid', 'mpc'].map((c, i) => { const d = el('div', 'v3-painel ' + c); d.style[i ? 'right' : 'left'] = '8px'; d.style.top = 'auto'; d.style.bottom = '8px'; p.sobre.append(d); return d; });
  const b1 = barra(caixa), b2 = barra(caixa), chips = el('div', 'v3-chips'); b2.after(chips);
  const est = { caso: '20', exag: 1, exagS: 3, seguir: true, rastro: true, setas: true, eixoGraf: 'pitch', camera: 'lado' };
  const rel = new Relogio(-2, 80, { vel: 1 });
  const ct = controlesDeTempo(b1, rel, { velocidades: [[0.1, '0,1×'], [0.25, '0,25×'], [0.5, '0,5×'], [1, '1× (tempo real)'], [2, '2×'], [4, '4×']], vel: 1, rotuloT: t => `${fmt(t, 1)} s depois da decolagem` });
  const base = await modelo();
  const lados = ['pid', 'mpc'].map((ctrl, i) => {
    const cena = i ? novaCena(0xe9eef5) : p.cena;
    if (i === 0) cena.background = new THREE.Color(0xe9eef5);
    const camera = i ? new THREE.PerspectiveCamera(30, 1, 0.005, 500) : p.camera;
    const chao = new THREE.Mesh(new THREE.PlaneGeometry(400, 400), new THREE.MeshStandardMaterial({ color: 0xdde3ea, roughness: 1 }));
    chao.rotation.x = -Math.PI / 2;
    const grade = new THREE.GridHelper(40, 40, 0x8d99a6, 0xc3ccd6);
    cena.add(chao, grade);
    const d = new Drone(base);
    d.setasEmpuxo();
    d.indicadores();
    const mom = { x: paraEixo(new SetaCurva(COR.momento), 'x'), z: paraEixo(new SetaCurva(COR.momento), 'z'), '-y': paraEixo(new SetaCurva(COR.momento), '-y') };
    for (const s of Object.values(mom)) d.atitude.add(s);
    cena.add(d.raiz);
    const N = 450, pos = new Float32Array(N * 3);
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    const rastro = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: i ? COR.mpc : COR.pid }));
    rastro.frustumCulled = false;
    const prumo = linha([new THREE.Vector3(), new THREE.Vector3(0, -1, 0)], 0x868e96, true);
    cena.add(rastro, prumo);
    return { ctrl, cena, camera, d, mom, chao, grade, rastro, pos, N, prumo, V: null, ultimoPainel: 0 };
  });
  p.vistas = lados.map((l, i) => ({ cena: l.cena, camera: l.camera, x0: i * 0.5, x1: (i + 1) * 0.5 }));
  const rotServo = lados.map((l, i) => p.rotulo('', l.d.ind.dir.g, { vista: i, cls: 'servo', dx: 14, dy: -34 }));
  let grafico = null;
  const caixaGraf = el('div'); caixa.append(caixaGraf);

  async function carregar(caso) {
    p.msg.textContent = 'Carregando os voos…'; p.el.append(p.msg); p.pronto = false;
    const [vp, vm] = await Promise.all(['pid', 'mpc'].map(c => json(`${ARQ.voos}${caso}_${c}.json`)));
    lados[0].V = prepararVoo(vp); lados[1].V = prepararVoo(vm);
    const fim = Math.min(lados[0].V.tau.at(-1), lados[1].V.tau.at(-1));
    ct.limites(-2, fim);
    rel.t = Math.min(rel.t, fim);
    chips.innerHTML = '';
    for (const e of lados[0].V.eventos) {
      if (e.nome === 'fim' || e.nome.endsWith('_volta')) continue;
      botao(chips, EVENTOS[e.nome] || e.nome, () => { rel.t = Math.max(-2, e.t - 1); rel.tocando = true; ct.atualizar(); });
    }
    montarGrafico();
    const ev = lados[0].V.eventos.find(e => e.nome === 'rajada_arfagem');
    if (rel.t <= -1.99 && ev) rel.t = ev.t - 1.5;
    enquadrarVoo(true);
    p.pronta();
  }
  function montarGrafico() {
    caixaGraf.innerHTML = '';
    const k = est.eixoGraf, nomes = { pitch: 'arfagem (°)', roll: 'rolagem (°)', yaw: 'guinada (°)', dL: 'servo esquerdo (°)' };
    const serie = (V) => { const a = []; for (let i = 0; i < V.tau.length; i += 2) a.push({ x: V.tau[i], y: k === 'yaw' ? V.yaw[i] - V.yaw0 : V.dados[k][i] }); return a; };
    grafico = graficoLinhas(caixaGraf, {
      series: [{ nome: 'PID do ArduPilot', cor: COR.pid, dados: serie(lados[0].V) }, { nome: 'MPC', cor: COR.mpc, dados: serie(lados[1].V) }],
      yTitulo: nomes[k], xTitulo: 's depois da decolagem', cursor: () => rel.t, altura: 210,
      extras: lados[0].V.eventos.filter(e => /rajada|degrau|turb/.test(e.nome) && !e.nome.endsWith('volta')),
      onClick: t => { rel.t = Math.max(rel.t0, Math.min(rel.t1, t)); },
    });
  }
  // câmeras prontas, relativas ao nariz do drone: de lado (a melhor para ver a arfagem e os servos), atrás, 3/4, perto
  const CAMERAS = { lado: [0, 1.25, 0.1], atras: [-1.2, 0, 0.3], tresquartos: [-0.85, 0.75, 0.42], perto: [0.04, 0.62, 0.06] };
  const MIRA = new THREE.Vector3(0, 0.05, 0);   // a câmera mira um pouco acima do CG, perto do eixo de inclinação
  function enquadrarVoo(inicio) {
    const s = amostrar(lados[0].V, rel.t), alvo = new THREE.Vector3(s.x, -s.z - lados[0].V.chao, s.y).add(MIRA);
    if (inicio) {
      const yaw = s.yaw * DEG, frente = new THREE.Vector3(Math.cos(yaw), 0, Math.sin(yaw)), direita = new THREE.Vector3(-Math.sin(yaw), 0, Math.cos(yaw));
      const [f, dir, cima] = CAMERAS[est.camera];
      p.camera.position.copy(alvo).addScaledVector(frente, f).addScaledVector(direita, dir).add(new THREE.Vector3(0, cima, 0));
    } else p.camera.position.add(alvo.clone().sub(p.ctl.target));
    p.ctl.target.copy(alvo);
  }
  seletor(b2, 'servo', [['5', 'servo de 5 ms'], ['20', 'servo de 20 ms'], ['40', 'servo de 40 ms'], ['literatura', 'servo da literatura (30 ms)']], est.caso, c => { est.caso = c; carregar(c); });
  seletor(b2, 'exagerar o corpo', [[1, '×1 (real)'], [3, '×3'], [5, '×5'], [10, '×10']], 1, v => { est.exag = +v; });
  seletor(b2, 'exagerar os servos', [[1, '×1 (real)'], [3, '×3'], [5, '×5']], 3, v => { est.exagS = +v; });
  seletor(b2, 'câmera', [['lado', 'de lado'], ['atras', 'atrás'], ['tresquartos', '3/4'], ['perto', 'perto do rotor']], 'lado', v => { est.camera = v; enquadrarVoo(true); });
  seletor(b2, 'gráfico', [['pitch', 'arfagem'], ['roll', 'rolagem'], ['yaw', 'guinada'], ['dL', 'servo esquerdo']], 'pitch', v => { est.eixoGraf = v; montarGrafico(); });
  marcar(b2, 'câmera segue', true, v => { est.seguir = v; });
  marcar(b2, 'rastro', true, v => { est.rastro = v; for (const l of lados) l.rastro.visible = v; });
  marcar(b2, 'setas', true, v => { est.setas = v; });
  const ref = { M: 0.02 };

  p.passo = dt => {
    rel.passo(dt);
    ct.mostrar();
    lados.forEach((l, i) => {
      if (!l.V) return;
      const s = amostrar(l.V, rel.t), k = est.exag;
      const yawV = l.V.yaw0 + (s.yaw - l.V.yaw0) * k;
      l.d.posicaoNED(s.x, s.y, s.z);
      l.d.raiz.position.y -= l.V.chao;
      l.d.atitudeGraus(s.roll * k, s.pitch * k, yawV);
      l.d.servos(s.dL * est.exagS, s.dR * est.exagS);
      l.d.girar(dt * (rel.tocando ? rel.vel : 0), s.rpmL, s.rpmR);
      l.d.empuxo(est.setas ? s.TL : 0, est.setas ? s.TR : 0, 0.04);
      l.mom.x.valor(est.setas ? s.Mx_ext : 0, ref.M); l.mom.z.valor(est.setas ? s.My_ext : 0, ref.M); l.mom['-y'].valor(est.setas ? s.Mz_ext : 0, ref.M);
      const P = l.d.raiz.position;
      l.grade.position.set(Math.round(P.x), 0.001, Math.round(P.z));
      l.chao.position.set(P.x, 0, P.z);
      l.prumo.position.copy(P); l.prumo.scale.y = Math.max(0.01, P.y);
      if (est.rastro) {   // últimos ~9 s do caminho
        const D = l.V.dados, iF = Math.floor(s.f), passo = 1;
        for (let j = 0; j < l.N; j++) {
          const ii = Math.max(0, iF - (l.N - 1 - j) * passo);
          l.pos[3 * j] = D.x[ii]; l.pos[3 * j + 1] = -D.z[ii] - l.V.chao; l.pos[3 * j + 2] = D.y[ii];
        }
        l.pos[3 * (l.N - 1)] = P.x; l.pos[3 * (l.N - 1) + 1] = P.y; l.pos[3 * (l.N - 1) + 2] = P.z;
        l.rastro.geometry.attributes.position.needsUpdate = true;
      }
      if (performance.now() - l.ultimoPainel > 120) {
        l.ultimoPainel = performance.now();
        const caso = { '5': '5 ms', '20': '20 ms', '40': '40 ms', literatura: 'literatura' }[est.caso];
        rotServo[i].d.innerHTML = `servo ${fmt(s.dR)}°`;
        paineis[i].innerHTML = `<b style="color:${i ? COR.mpc : COR.pid}">${i ? 'MPC' : 'PID do ArduPilot'}</b> · servo ${caso}<br>` +
          `arfagem ${fmt(s.pitch)}° · rolagem ${fmt(s.roll)}°<br>guinada ${fmt(s.yaw - l.V.yaw0)}° (desde a decolagem)<br>` +
          `servos E/D <b>${fmt(s.dL)}° / ${fmt(s.dR)}°</b> (real)<br>rpm E/D ${fmt(s.rpmL, 0)} / ${fmt(s.rpmR, 0)}<br>altura ${fmt(-s.z - (-l.V.dados.z[0]), 2)} m` +
          (s.Mx_ext + s.My_ext + s.Mz_ext > 1e-4 ? `<br><span style="color:#d9480f">rajada: ${fmt(Math.max(s.Mx_ext, s.My_ext, s.Mz_ext), 3)} N·m</span>` : '');
      }
    });
    if (est.seguir && lados[0].V) enquadrarVoo(false);
    p.ctl.update();
    // a câmera da direita copia a da esquerda, mas centrada no seu drone
    const off = p.camera.position.clone().sub(p.ctl.target), alvo2 = lados[1].d.raiz.position.clone().add(MIRA);
    lados[1].camera.position.copy(alvo2).add(off);
    lados[1].camera.up.copy(p.camera.up);
    lados[1].camera.lookAt(alvo2);
    grafico?.redesenhar();
  };
  await carregar(est.caso);
  rel.tocando = true;
  ct.atualizar();
}

// ================================================================ 2. explorador da v4
async function vizExplorar(caixa) {
  const p = new Palco(caixa, { altura: 480 });
  const b = barra(caixa), info = el('div', 'v3-info', '<p class="meta">Clique numa peça para ver o que ela é, quanto pesa e por que está ali. Arraste para girar, role para aproximar.</p>');
  const [base, massas] = await Promise.all([modelo(), json(ARQ.massas)]);
  const d = new Drone(base);
  p.cena.add(d.raiz);
  const marcas = marcasCG(d, p);
  d.setasEmpuxo(); d.empuxo(T_PAIRADO, T_PAIRADO, 0.026);
  d.indicadores();
  const peca = Object.fromEntries(massas.pecas.map(x => [x.id, x]));
  const est = { incl: 0, modo: 'arfagem', exp: 0, expAlvo: 0, sel: null, helices: true };
  const aplicarIncl = () => d.servos(est.incl, est.modo === 'arfagem' ? est.incl : -est.incl);
  faixa(b, 'inclinação dos rotores', -25, 25, 1, 0, v => `${fmt(v, 0)}°`, v => { est.incl = v; aplicarIncl(); });
  seletor(b, null, [['arfagem', 'juntos (arfagem)'], ['guinada', 'opostos (guinada)']], 'arfagem', v => { est.modo = v; aplicarIncl(); });
  faixa(b, 'vista explodida', 0, 100, 1, 0, v => `${fmt(v, 0)} %`, v => { est.expAlvo = v / 100; });
  marcar(b, 'ver por dentro', false, v => raioX(d, v));
  marcar(b, 'CG e eixo', true, v => marcas.mostrar(v));
  marcar(b, 'setas de empuxo', true, v => { d.empuxo(v ? T_PAIRADO : 0, v ? T_PAIRADO : 0, 0.026); });
  marcar(b, 'hélices', true, v => { d.helice.esq.visible = d.helice.dir.visible = v; });
  const vistas = el('span', 'v3-vistas');
  for (const [n, dir] of [['3D', [0.62, 0.36, 0.7]], ['frente', [1, 0.02, 0]], ['lado', [0, 0.02, -1]], ['cima', [0.001, 1, 0]]]) botao(vistas, n, () => enquadrar(p, 0.85, dir));
  b.append(vistas);
  caixa.append(info);
  const mapa = mapaExplodido();
  const tot = el('div', 'grid3 v3-stats');
  for (const [v, t] of [[`${fmt(massas.massa_total_g, 1)} g`, 'massa total (CAD)'], [`${fmt(massas.braco_empuxo_mm, 1)} mm`, 'braço do empuxo usado nas simulações'], [`${fmt(massas.envergadura_com_helices_mm, 0)} mm`, 'de ponta a ponta das hélices'], [`${fmt(massas.comprimento_mm, 0)} × ${fmt(massas.largura_sem_helices_mm, 0)} × ${fmt(massas.altura_mm, 0)} mm`, 'comprimento × largura (sem hélices) × altura'], [`${fmt(massas.parte_que_gira.massa_g, 1)} g`, 'parte que gira com o servo (cada lado)'], [`${fmt(massas.massa_estimada_g, 0)} g`, 'da massa ainda é estimativa (marcada em cada peça)']]) tot.append(el('div', 'stat', `<b>${v}</b><span>${t}</span>`));
  caixa.append(tot);
  // seleção por clique
  const ray = new THREE.Raycaster();
  let baixo = null;
  p.cv.addEventListener('pointerdown', e => { baixo = [e.clientX, e.clientY]; });
  p.cv.addEventListener('pointerup', e => {
    if (!baixo || Math.hypot(e.clientX - baixo[0], e.clientY - baixo[1]) > 5) return;
    const { ndc } = p.ponteiro(e);
    ray.setFromCamera(ndc, p.camera);
    const hits = ray.intersectObjects(d.malhas.filter(m => visivelDeVerdade(m)), false);
    selecionar(hits.length ? hits[0].object : null);
  });
  function selecionar(m) {
    if (est.sel) for (const o of d.malhas) if (o === est.sel) { o.material.emissive?.setHex(0x000000); }
    est.sel = m;
    if (!m) { info.innerHTML = '<p class="meta">Clique numa peça para ver o que ela é, quanto pesa e por que está ali.</p>'; return; }
    m.material.emissive?.setHex(0x2b59c3);
    const id = idDe(m.name), x = peca[id] || {}, porque = PORQUE[id] || PORQUE[baseDe(id)] || '';
    info.innerHTML = `<h4>${x.nome || id}</h4><p class="meta">${GRUPO[x.grupo] || ''}${x.massa_g != null ? ` · <b>${fmt(x.massa_g, 2)} g</b>` : ''}${x.estimativa ? ' <span class="tag prop">estimativa</span>' : ''}${x.fonte ? ` · fonte: ${x.fonte}` : ''}</p><p>${porque}</p>`;
  }
  p.passo = dt => {
    est.exp += (est.expAlvo - est.exp) * Math.min(1, dt * 6);
    d.deslocar(mapa, est.exp);
    p.ctl.update();
  };
  enquadrar(p, 0.72);
  p.pronta();
}

// ================================================================ 3. os três eixos
const TEXTO_EIXOS = {
  rolagem: '<b>Rolar</b> é inclinar para o lado. O bicóptero faz isso como um quadricóptero: um motor gira mais rápido (mais empuxo, seta maior) e o outro mais devagar. O servo não participa. É o movimento mais "fácil": o motor responde em poucos milissegundos.',
  arfagem: '<b>Arfar</b> é levantar ou baixar o nariz. Aqui não há um motor na frente e outro atrás: os dois servos inclinam os rotores <b>juntos</b>. O empuxo passa 49 mm acima do CG; inclinado para trás, ele puxa o topo do drone para trás e o nariz sobe, como empurrar um armário pela parte de cima. É o eixo em que o atraso do servo mais pesa, e é o eixo da pesquisa.',
  guinada: '<b>Guinar</b> é girar no lugar, como um pião. Os servos inclinam os rotores em sentidos <b>opostos</b>: um empurra para a frente e o outro para trás, como remar com um remo para a frente e o outro para trás. Também depende do servo.',
};
async function vizEixos(caixa) {
  const p = new Palco(caixa, { altura: 430 });
  const b = barra(caixa), info = el('div', 'v3-info', TEXTO_EIXOS.arfagem);
  const base = await modelo();
  const d = new Drone(base);
  d.setasEmpuxo();
  d.indicadores();
  const marcas = marcasCG(d, p);
  const arcos = { rolagem: paraEixo(new SetaCurva(COR.momento, 0.15), 'x'), arfagem: paraEixo(new SetaCurva(COR.momento, 0.15), 'z'), guinada: paraEixo(new SetaCurva(COR.momento, 0.17), '-y') };
  for (const a of Object.values(arcos)) d.atitude.add(a);
  p.cena.add(d.raiz);
  const grade = new THREE.GridHelper(1.6, 16, 0xadb5bd, 0xd5dbe1); grade.position.y = -0.16; p.cena.add(grade);
  const est = { modo: 'arfagem', auto: true, cmd: 0, ang: 0, t: 0 };
  seletor(b, 'movimento', [['rolagem', 'rolagem (inclinar para o lado)'], ['arfagem', 'arfagem (nariz para cima/baixo)'], ['guinada', 'guinada (girar no lugar)']], 'arfagem', v => { est.modo = v; est.ang = 0; info.innerHTML = TEXTO_EIXOS[v]; });
  const fc = faixa(b, 'comando', -100, 100, 1, 0, v => `${fmt(v, 0)} %`, v => { est.cmd = v / 100; est.auto = false; ca.checked = false; });
  const ca = marcar(b, 'animar sozinho', true, v => { est.auto = v; });
  marcar(b, 'CG e eixo', true, v => marcas.mostrar(v));
  caixa.append(info);
  const rot = { rolagem: p.rotulo('', d.rotor.esq, { cls: 'empuxo', dx: -40, dy: 26 }), arfagem: p.rotulo('', d.rotor.dir, { cls: 'empuxo', dx: -40, dy: 26 }) };
  marcas.rot[1].ativo = false;
  p.passo = dt => {
    est.t += dt;
    if (est.auto) { est.cmd = Math.max(-1, Math.min(1, 1.6 * Math.sin(est.t * 1.1))); fc.set(Math.round(est.cmd * 100)); }
    const c = est.cmd, m = est.modo;
    est.ang += (22 * c - est.ang) * Math.min(1, dt / 0.45);          // a resposta do corpo (só para mostrar a direção)
    let TL = T_PAIRADO, TR = T_PAIRADO, dL = 0, dR = 0;
    if (m === 'rolagem') { TL *= 1 + 0.28 * c; TR *= 1 - 0.28 * c; }
    if (m === 'arfagem') { dL = dR = -20 * c; }
    if (m === 'guinada') { dL = 20 * c; dR = -20 * c; }
    d.servos(dL, dR);
    d.empuxo(TL, TR);
    d.girar(dt, 8000 * Math.sqrt(TL / T_PAIRADO), 8000 * Math.sqrt(TR / T_PAIRADO));
    d.atitudeGraus(m === 'rolagem' ? est.ang : 0, m === 'arfagem' ? est.ang : 0, m === 'guinada' ? 2.2 * est.ang : 0);
    for (const [k, a] of Object.entries(arcos)) a.valor(k === m ? c : 0, 1);
    rot.rolagem.d.innerHTML = m === 'rolagem' ? `empuxo E: ${fmt(TL, 2)} N` : `servo E: ${fmt(dL, 0)}°`;
    rot.arfagem.d.innerHTML = m === 'rolagem' ? `empuxo D: ${fmt(TR, 2)} N` : `servo D: ${fmt(dR, 0)}°`;
    p.ctl.update();
  };
  enquadrar(p, 0.95, [0.75, 0.42, 0.75]);
  p.pronta();
}

// ================================================================ 4. contraesterço em câmera lenta (gangorra)
function gangorra(cena, altura = 0.2) {   // poste e garfo, com o pivô no CG (origem)
  const m = new THREE.MeshStandardMaterial({ color: 0x868e96, roughness: 0.6, metalness: 0.2 });
  const g = new THREE.Group(), zb = 0.036, yb = -0.085;
  for (const s of [1, -1]) {   // dois braços do garfo, um de cada lado do corpo, com o pino no CG
    const braco = new THREE.Mesh(new THREE.BoxGeometry(0.012, -yb, 0.005), m); braco.position.set(0, yb / 2, s * zb); g.add(braco);
  }
  const trave = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.008, 2 * zb + 0.005), m); trave.position.y = yb; g.add(trave);
  const poste = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, altura, 14), m); poste.position.y = yb - altura / 2; g.add(poste);
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.07, 0.012, 28), m); base.position.y = yb - altura; g.add(base);
  const pino = new THREE.Mesh(new THREE.CylinderGeometry(0.0025, 0.0025, 2 * zb + 0.012, 10), new THREE.MeshStandardMaterial({ color: 0x343a40 })); pino.rotation.x = Math.PI / 2; g.add(pino);
  cena.add(g);
  return g;
}
async function vizContra(caixa) {
  const SIMg = window.SIM ?? (typeof SIM !== 'undefined' ? SIM : null);   // eslint-disable-line no-undef
  if (!SIMg) throw new Error('assets/sim.js não carregou');
  const p = new Palco(caixa, { altura: 420 });
  const b = barra(caixa), b2 = barra(caixa);
  const leitura = el('div', 'v3-painel'); leitura.style.left = '8px'; p.sobre.append(leitura);
  const base = await modelo();
  const d = new Drone(base);
  d.setasEmpuxo();
  d.indicadores();
  const arcoR = paraEixo(new SetaCurva(COR.reacao, 0.12), 'z'), arcoE = paraEixo(new SetaCurva(COR.empuxo, 0.155), 'z');
  d.atitude.add(arcoR, arcoE);
  p.cena.add(d.raiz);
  gangorra(p.cena);
  const pl = SIMg.plant({ M: 0.7733, H: GEO.braco * MM, Ib: 0.0021003088, ImSingle: 2.8496e-5 });
  const sv = SIMg.servo({ tau: 0.020, delay: 0.020 });
  const T = 0.085, t0 = 0.01;
  const r = SIMg.simulate({ Kang: 0, Kp: 0, Ki: 0, Kd: 0, sv, pl, test: { T, ref: () => 0, dist: () => 0 }, record: 1, openLoop: t => (t >= t0 ? 10 * DEG : 0) });
  const n = r.t.length, dtr = r.t[1] - r.t[0], acc = new Float64Array(n);
  for (let i = 1; i < n - 1; i++) acc[i] = (r.al[i + 1] - 2 * r.al[i] + r.al[i - 1]) * DEG / (dtr * dtr);
  const reac = Float64Array.from(acc, a => -pl.Im2 * a), emp = Float64Array.from(r.al, a => pl.G * pl.H * Math.sin(a * DEG));
  const ref = Math.max(...emp.map(Math.abs), ...reac.map(Math.abs));
  let iMin = 0; for (let i = 0; i < n; i++) if (r.th[i] < r.th[iMin]) iMin = i;
  const iZero = r.th.findIndex((v, i) => i > iMin && v >= 0);
  const rel = new Relogio(0, T, { vel: 1 / 40, laco: true });
  const ct = controlesDeTempo(b, rel, { velocidades: [[1 / 100, '1/100 da real'], [1 / 40, '1/40'], [1 / 10, '1/10'], [1, 'tempo real']], vel: 1 / 40, rotuloT: t => `${fmt(t * 1000, 1)} ms` });
  const est = { lupa: 50 };
  seletor(b2, 'lupa no ângulo do corpo', [[1, '×1 (real)'], [10, '×10'], [50, '×50'], [150, '×150']], 50, v => { est.lupa = +v; });
  b2.append(el('span', 'meta', `Servo de 20 ms recebe um degrau de 10° (para trás) em t = ${fmt(t0 * 1000, 0)} ms, sem controlador. O nariz desce ${fmt(-r.th[iMin], 2)}° até ${fmt(r.t[iMin] * 1000, 0)} ms e só volta a zero em ${fmt(r.t[iZero] * 1000, 0)} ms.`));
  const g = graficoLinhas(caixa, {
    series: [{ nome: 'ângulo do corpo θ (°)', cor: COR.pid, dados: Array.from(r.t, (t, i) => ({ x: t * 1000, y: r.th[i] })) }],
    yTitulo: 'θ (°), real', xTitulo: 'tempo (ms)', cursor: () => rel.t * 1000, altura: 190, onClick: t => { rel.t = Math.max(0, Math.min(T, t / 1000)); },
  });
  p.passo = dt => {
    rel.passo(dt); ct.mostrar();
    const f = rel.t / dtr, th = interp(r.th, f), al = interp(r.al, f), R = interp(reac, f), E = interp(emp, f);
    const thV = Math.max(-50, Math.min(50, th * est.lupa));
    d.atitudeGraus(0, thV, 0);
    d.servos(-al, -al);                      // α > 0 na gangorra = empuxo para trás (δ < 0)
    d.empuxo(T_PAIRADO, T_PAIRADO);
    d.girar(dt * 0.4, 8000, 8000);
    arcoR.valor(R, ref); arcoE.valor(E, ref);
    leitura.innerHTML = `servo: ${fmt(al, 2)}° (para trás)<br>corpo: ${fmt(th, 3)}° <span class="meta">(desenho ×${est.lupa})</span><br>` +
      `<span style="color:#c92a2a">● reação do rotor: ${fmt(R * 1000, 1)} mN·m</span><br><span style="color:#1c64d1">● empuxo inclinado: ${fmt(E * 1000, 1)} mN·m</span>`;
    g?.redesenhar();
    p.ctl.update();
  };
  enquadrar(p, 1.0, [0.05, 0.2, -1], [0, -0.04, 0]);
  rel.tocando = true; ct.atualizar();
  p.pronta();
}

// ================================================================ 5. efeito giroscópio e torque de reação
async function vizGiro(caixa) {
  const p = new Palco(caixa, { altura: 400 });
  const div = el('div', 'v3-divisor'); p.sobre.append(div);
  const pain = [0, 1].map(i => { const e = el('div', 'v3-painel'); e.style[i ? 'right' : 'left'] = '8px'; p.sobre.append(e); return e; });
  const b = barra(caixa);
  const [base, G] = await Promise.all([modelo(), json(ARQ.giro)]);
  const lados = ['com_giro', 'sem_giro'].map((k, i) => {
    const cena = i ? novaCena() : p.cena;
    const camera = i ? new THREE.PerspectiveCamera(30, 1, 0.005, 100) : p.camera;
    const d = new Drone(base);
    d.indicadores();
    const L = { esq: new Seta(COR.giro, 0.003), dir: new Seta(COR.giro, 0.003) };
    L.esq.rotation.x = Math.PI / 2; L.dir.rotation.x = -Math.PI / 2;   // giram em sentidos opostos: momentos angulares opostos
    L.esq.position.z = L.dir.position.z = 0.03;
    d.rotor.esq.add(L.esq); d.rotor.dir.add(L.dir);
    cena.add(d.raiz);
    const grade = new THREE.GridHelper(1.4, 14, 0xadb5bd, 0xd5dbe1); grade.position.y = -0.2; cena.add(grade);
    const rumo0 = linha([new THREE.Vector3(0, -0.199, 0), new THREE.Vector3(0.45, -0.199, 0)], 0x868e96, true);
    const rumo = linha([new THREE.Vector3(0, -0.198, 0), new THREE.Vector3(0.45, -0.198, 0)], i ? 0x495057 : COR.giro);
    cena.add(rumo0, rumo);
    return { k, cena, camera, d, L, rumo, s: G[k] };
  });
  p.vistas = lados.map((l, i) => ({ cena: l.cena, camera: l.camera, x0: i * 0.5, x1: (i + 1) * 0.5 }));
  const ts = lados[0].s.t, T = ts.at(-1);
  const rel = new Relogio(0, T, { vel: 0.25, laco: true });
  const ct = controlesDeTempo(b, rel, { velocidades: [[0.1, '0,1×'], [0.25, '0,25×'], [0.5, '0,5×'], [1, '1×']], vel: 0.25 });
  const eg = { s: 3 };
  seletor(b, 'exagerar os servos', [[1, '×1 (real)'], [3, '×3'], [5, '×5']], 3, v => { eg.s = +v; });
  marcar(b, 'setas do giro', true, v => { for (const l of lados) l.L.esq.visible = l.L.dir.visible = v; });
  const g = graficoLinhas(caixa, {
    series: [{ nome: 'guinada com giro e reação (°)', cor: '#2f9e44', dados: Array.from(ts, (t, i) => ({ x: t, y: lados[0].s.guinada[i] })) },
      { nome: 'guinada sem (°)', cor: '#495057', dados: Array.from(ts, (t, i) => ({ x: t, y: lados[1].s.guinada[i] })), tracejado: [5, 4] },
      { nome: 'rolagem pedida e feita (°)', cor: '#adb5bd', dados: Array.from(ts, (t, i) => ({ x: t, y: lados[0].s.rolagem[i] })) }],
    yTitulo: 'graus', cursor: () => rel.t, altura: 190, onClick: t => { rel.t = Math.max(0, Math.min(T, t)); },
  });
  p.passo = dt => {
    rel.passo(dt); ct.mostrar();
    const f = indiceDe(ts, rel.t);
    lados.forEach((l, i) => {
      const s = l.s, rol = interp(s.rolagem, f), arf = interp(s.arfagem, f), gui = interp(s.guinada, f), TL = interp(s.TL, f), TR = interp(s.TR, f);
      l.d.atitudeGraus(rol, arf, gui);
      const sL = interp(s.dL, f), sR = interp(s.dR, f);
      l.d.servos(sL * eg.s, sR * eg.s);
      const wL = Math.sqrt(TL / T_PAIRADO), wR = Math.sqrt(TR / T_PAIRADO);
      l.d.girar(dt * rel.vel * 4, 8000 * wL, 8000 * wR);
      l.L.esq.comprimento(0.11 * wL); l.L.dir.comprimento(0.11 * wR);
      l.rumo.rotation.y = -gui * DEG;
      pain[i].innerHTML = `<b>${i ? 'sem giroscópio e sem reação' : 'com giroscópio e reação (real)'}</b><br>rolagem ${fmt(rol)}°<br>guinada ${fmt(gui)}° · arfagem ${fmt(arf)}°<br>servos E/D ${fmt(sL)}° / ${fmt(sR)}° (real)<br>empuxo E/D ${fmt(TL, 2)} / ${fmt(TR, 2)} N`;
    });
    p.ctl.update();
    lados[1].camera.position.copy(p.camera.position); lados[1].camera.lookAt(p.ctl.target);
    g?.redesenhar();
  };
  enquadrar(p, 0.95, [-0.55, 0.55, 0.62]);
  rel.tocando = true; ct.atualizar();
  p.pronta();
}

// ================================================================ 6. o que o MPC prevê (gangorra)
async function vizFuturo(caixa) {
  const p = new Palco(caixa, { altura: 420 });
  const div = el('div', 'v3-divisor'); p.sobre.append(div);
  const pain = [0, 1].map(i => { const e = el('div', 'v3-painel'); e.style[i ? 'right' : 'left'] = '8px'; p.sobre.append(e); return e; });
  const b = barra(caixa);
  const [base, F] = await Promise.all([modelo(), json(ARQ.futuro)]);
  const cores = [0xe8590c, 0xf08c00, 0xf59f00, 0xfab005];
  const lados = ['pid', 'mpc'].map((k, i) => {
    const cena = i ? novaCena() : p.cena;
    const camera = i ? new THREE.PerspectiveCamera(30, 1, 0.005, 100) : p.camera;
    const d = new Drone(base);
    d.setasEmpuxo();
    d.indicadores();
    const raj = paraEixo(new SetaCurva(COR.momento, 0.14), 'z');
    d.raiz.add(raj);
    cena.add(d.raiz);
    gangorra(cena);
    const fantasmas = i ? F.passos_prev_ms.map((_, j) => { const f = new Drone(base, { fantasma: { cor: cores[j], opacidade: 0.11 - j * 0.018 } }); f.helice.esq.visible = f.helice.dir.visible = false; cena.add(f.raiz); return f; }) : [];
    return { k, cena, camera, d, raj, fantasmas, s: F[k] };
  });
  p.vistas = lados.map((l, i) => ({ cena: l.cena, camera: l.camera, x0: i * 0.5, x1: (i + 1) * 0.5 }));
  const T = F.mpc.t.at(-1);
  const rel = new Relogio(0, T, { vel: 0.25, laco: true });
  const est = { lupa: 5, fant: true, exagS: 3 };
  const ct = controlesDeTempo(b, rel, { velocidades: [[0.05, '0,05×'], [0.1, '0,1×'], [0.25, '0,25×'], [1, '1×']], vel: 0.25 });
  seletor(b, 'lupa no corpo', [[1, '×1 (real)'], [3, '×3'], [5, '×5'], [10, '×10']], 5, v => { est.lupa = +v; });
  seletor(b, 'exagerar os servos', [[1, '×1 (real)'], [3, '×3'], [5, '×5']], 3, v => { est.exagS = +v; });
  marcar(b, 'fantasmas da previsão', true, v => { est.fant = v; for (const f of lados[1].fantasmas) f.raiz.visible = v; });
  const pts = { data: [] };
  const g = graficoLinhas(caixa, {
    series: [{ nome: 'PID', cor: COR.pid, dados: Array.from(F.pid.t, (t, i) => ({ x: t, y: F.pid.th[i] })) },
      { nome: 'MPC', cor: COR.mpc, dados: Array.from(F.mpc.t, (t, i) => ({ x: t, y: F.mpc.th[i] })) },
      { nome: 'o que o MPC prevê agora', cor: '#f08c00', dados: pts.data, linha: false, pontos: 4, ordem: -1 }],
    yTitulo: 'arfagem (°), real', cursor: () => rel.t, altura: 200, extras: [{ t: F.rajada.t0 }, { t: F.rajada.t1 }], onClick: t => { rel.t = Math.max(0, Math.min(T, t)); },
  });
  p.passo = dt => {
    rel.passo(dt); ct.mostrar();
    const rajada = rel.t >= F.rajada.t0 && rel.t < F.rajada.t1 ? F.rajada.Nm : 0;
    lados.forEach((l, i) => {
      const s = l.s, f = indiceDe(s.t, rel.t), th = interp(s.th, f), al = interp(s.al, f);
      l.d.atitudeGraus(0, th * est.lupa, 0);
      l.d.servos(-al * est.exagS, -al * est.exagS);
      l.d.empuxo(T_PAIRADO, T_PAIRADO);
      l.d.girar(dt * rel.vel * 4, 8000, 8000);
      l.raj.valor(rajada, F.rajada.Nm);
      let txt = `<b style="color:${i ? COR.mpc : COR.pid}">${i ? 'MPC' : 'PID'}</b> · servo de 20 ms<br>corpo ${fmt(th, 2)}° · servo ${fmt(al, 2)}°` + (rajada ? '<br><span style="color:#d9480f">rajada de 0,02 N·m</span>' : '');
      if (i) {
        const ii = Math.min(s.prev.length - 1, Math.round(f)), pv = s.prev[ii];
        l.fantasmas.forEach((fa, j) => { fa.atitudeGraus(0, pv[j] * est.lupa, 0); fa.servos(-al * est.exagS, -al * est.exagS); });
        txt += `<br>prevê: ${F.passos_prev_ms.map((ms, j) => `${ms} ms → ${fmt(pv[j], 1)}°`).join(' · ')}`;
        txt += `<br>perturbação estimada ${fmt(s.d_est[ii] * 1000, 1)} mN·m`;
        pts.data.length = 0;
        if (est.fant) F.passos_prev_ms.forEach((ms, j) => pts.data.push({ x: rel.t + ms / 1000, y: pv[j] }));
      }
      pain[i].innerHTML = txt;
    });
    p.ctl.update();
    lados[1].camera.position.copy(p.camera.position); lados[1].camera.lookAt(p.ctl.target);
    g?.redesenhar(false, true);
  };
  enquadrar(p, 1.1, [0.05, 0.2, -1], [0, -0.04, 0]);
  rel.tocando = true; ct.atualizar();
  p.pronta();
}

// ================================================================ 7. sombra da asa embaixo da hélice
async function vizSombra(caixa) {
  const p = new Palco(caixa, { altura: 430 });
  const b = barra(caixa), info = el('div', 'v3-info');
  const inset = el('canvas', 'v3-inset'); inset.width = inset.height = 160; p.el.append(inset);
  const base = await modelo();
  const d = new Drone(base);
  p.cena.add(d.raiz);
  const R = GEO.R * MM;
  const colunas = ['esq', 'dir'].map(l => {
    const c = new THREE.Mesh(new THREE.CylinderGeometry(R * 0.82, R, 0.22, 48, 1, true), new THREE.MeshBasicMaterial({ color: 0x4dabf7, transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide }));
    c.rotation.x = Math.PI / 2; c.position.z = GEO.zHeliceBaixo * MM - 0.11;
    d.rotor[l].add(c);
    return c;
  });
  // câmera que "olha" de baixo da hélice esquerda, ao longo do eixo do motor
  const N = 160, cam = new THREE.OrthographicCamera(-R, R, R, -R, 0.0004, 0.6);
  cam.position.set(0, 0, GEO.zHeliceBaixo * MM - 0.0005);
  cam.rotation.z = -Math.PI / 2;   // a frente do drone fica para cima no quadro
  d.rotor.esq.add(cam);
  const alvo = new THREE.WebGLRenderTarget(N, N);
  const branco = new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide });
  const px = new Uint8Array(N * N * 4), ctx = inset.getContext('2d'), img = ctx.createImageData(N, N);
  const est = { incl: 0 };
  function medir() {
    const r = renderer();
    d.servos(est.incl, est.incl);
    d.raiz.updateMatrixWorld(true);
    const vis = [d.helice.esq.visible, d.helice.dir.visible, ...colunas.map(c => c.visible)];
    d.helice.esq.visible = d.helice.dir.visible = false; colunas.forEach(c => { c.visible = false; });
    const fundo = p.cena.background;
    p.cena.background = new THREE.Color(0x000000); p.cena.overrideMaterial = branco;
    r.setRenderTarget(alvo); r.render(p.cena, cam); r.readRenderTargetPixels(alvo, 0, 0, N, N, px); r.setRenderTarget(null);
    p.cena.background = fundo; p.cena.overrideMaterial = null;
    [d.helice.esq.visible, d.helice.dir.visible] = vis; colunas.forEach((c, i) => { c.visible = vis[2 + i]; });
    let tot = 0, coberto = 0;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
      const k = 4 * (j * N + i), x = (i + 0.5) / N * 2 - 1, y = (j + 0.5) / N * 2 - 1, rr = Math.hypot(x, y), q = 4 * ((N - 1 - j) * N + i);
      const dentro = rr >= 0.2 && rr <= 1, cob = px[k] > 128;
      if (dentro) { tot++; if (cob) coberto++; }
      const c = rr > 1 ? [241, 243, 245] : rr < 0.2 ? [206, 212, 218] : cob ? [201, 42, 42] : [208, 235, 255];
      img.data.set([...c, 255], q);
    }
    ctx.putImageData(img, 0, 0);
    ctx.strokeStyle = '#1d1f23'; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(N / 2, N / 2, N / 2 - 0.5, 0, 2 * Math.PI); ctx.stroke();
    ctx.fillStyle = '#1d1f23'; ctx.font = '11px system-ui'; ctx.fillText('frente ↑', 4, 12); ctx.fillText('corpo →', N - 50, N - 6);
    info.innerHTML = `<p><b>${fmt(100 * coberto / tot, 1)} %</b> da coroa da hélice esquerda (de 0,2R a R) tem peça logo embaixo, com os rotores a ${fmt(est.incl, 0)}°. ` +
      `O quadro no canto mostra o que fica embaixo da hélice, olhando do motor para baixo: vermelho = peça, azul = livre, cinza = o centro (motor e cubo, que não conta). O direito é o espelho.</p>` +
      `<p class="meta">É a área bloqueada, não a perda de empuxo. A perda calculada para a v4 é 3,9 % (seção da v4), porque o vento logo embaixo da hélice nem todo bate na peça. A conta de verdade é a bancada de empuxo.</p>`;
  }
  faixa(b, 'inclinação dos rotores', -25, 25, 1, 0, v => `${fmt(v, 0)}°`, v => { est.incl = v; medir(); });
  marcar(b, 'vento da hélice (desenho)', true, v => colunas.forEach(c => { c.visible = v; }));
  caixa.append(info);
  p.passo = dt => { d.girar(dt, 8000, 8000); p.ctl.update(); };
  enquadrar(p, 0.75, [0.55, 0.55, -0.62]);
  p.pronta();
  medir();
}

// ================================================================ 8. manutenção passo a passo
const PASSOS = [
  { nome: 'montado', texto: 'O drone montado. Escolha um passo para ver como se abre cada parte.' },
  { nome: '1. tirar a bateria', texto: '<b>Bateria:</b> puxar a cauda. A gaveta sai guiada por trás e o XT60 desencaixa sozinho. Sem ferramenta.', mapa: () => Object.fromEntries(GAVETA.map(k => [k, [-130, 0, 0]])) },
  { nome: '2. abrir a capota', texto: '<b>Capota:</b> 3 parafusos M2,5 e ela sai por cima.', mapa: () => ({ capota: [0, 0, 120] }) },
  { nome: '3. subir a eletrônica', texto: '<b>Eletrônica:</b> o chassi sobe inteiro com a controladora, o ESC, o capacitor, o receptor e o XT60. Dá para mexer em tudo fora do drone.', mapa: () => ({ capota: [0, 0, 120], ...Object.fromEntries(ELETRONICA.map(k => [k, [0, 0, 70]])) }) },
  { nome: '4. tirar um servo', texto: '<b>Servo:</b> 3 parafusos na tampa da frente da asa; a tampa sai e o servo sai pela frente, sem mexer no motor.', mapa: () => ({ tampa_do_servo_esq: [70, 0, 0], servo_esq: [45, 0, 0] }) },
];
async function vizManutencao(caixa) {
  const p = new Palco(caixa, { altura: 430 });
  const b = barra(caixa), info = el('div', 'v3-info', PASSOS[0].texto);
  const base = await modelo();
  const d = new Drone(base);
  p.cena.add(d.raiz);
  const est = { atual: {}, alvo: {} };
  for (const [i, ps] of PASSOS.entries()) botao(b, ps.nome, () => {
    info.innerHTML = ps.texto;
    est.alvo = i === 0 ? {} : ps.mapa();
    if (i === 4) enquadrar(p, 0.5, [0.9, 0.35, -0.55], [0.03, 0.05, -0.06]); else if (i === 1) enquadrar(p, 0.9, [-0.5, 0.35, 0.75]); else if (i) enquadrar(p, 0.85, [0.45, 0.7, 0.6]);
  });
  marcar(b, 'ver por dentro', false, v => raioX(d, v));
  caixa.append(info);
  p.passo = dt => {
    const a = Math.min(1, dt * 4);
    for (const k of new Set([...Object.keys(est.atual), ...Object.keys(est.alvo)])) {
      const c = est.atual[k] || [0, 0, 0], t = est.alvo[k] || [0, 0, 0];
      est.atual[k] = c.map((v, i) => v + (t[i] - v) * a);
    }
    d.deslocar(est.atual);
    d.girar(dt * 0.3, 8000, 8000);
    p.ctl.update();
  };
  enquadrar(p, 0.85);
  p.pronta();
}


// ================================================================ 9. modos de vibração da asa (elementos finitos)
const COR_PECA = { asa: 0x3d434c, tampa: 0x495057, fita_t: 0x111111, fita_f: 0x111111, fita_r: 0x111111, rol_i: 0xadb5bd, rol_o: 0xadb5bd, eixo: 0xced4da, rotor: 0x22262b, helice: 0x74c0fc, servo: 0xc92a2a, estria: 0xe03131, copo: 0xe8590c, acopl: 0xe8590c };
const NOME_MOV = { 'frente-trás (x)': 'balança para a frente e para trás', 'lado (y)': 'balança para o lado', 'sobe-desce (z)': 'sobe e desce', 'gira em x': 'gira em torno do eixo de frente', 'gira em y': 'gira em torno do eixo de inclinação', 'gira em z': 'gira em torno do eixo vertical' };
function decodificar(b, Tipo) { const s = atob(b), u = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i); return new Tipo(u.buffer); }
async function vizModos(caixa) {
  const p = new Palco(caixa, { altura: 440 });
  const b = barra(caixa), info = el('div', 'v3-info');
  const D = await json('assets/v4/dados/modos_asa.json');
  const P0 = decodificar(D.p_b64, Int16Array), tri = decodificar(D.tri_b64, D.tri_uint32 ? Uint32Array : Uint16Array), pc = decodificar(D.peca_b64, Uint8Array);
  const n = D.n_vertices, esc = D.escala_mm;
  // metade (y >= 0) + espelho (y -> -y), com a ordem dos triângulos invertida no espelho
  const pos0 = new Float32Array(6 * n), cor = new Float32Array(6 * n), cpeca = new Float32Array(6 * n);
  const idx = new Uint32Array(2 * tri.length);
  const pecaV = new Uint8Array(n);
  for (let t = 0; t < tri.length / 3; t++) for (let k = 0; k < 3; k++) pecaV[tri[3 * t + k]] = pc[t];
  const c = new THREE.Color();
  for (let i = 0; i < n; i++) {
    const x = P0[3 * i] * esc, y = P0[3 * i + 1] * esc, z = P0[3 * i + 2] * esc;
    pos0.set([x, y, z], 3 * i); pos0.set([x, -y, z], 3 * (n + i));
    c.setHex(COR_PECA[D.pecas[pecaV[i]]] ?? 0x868e96);
    cpeca.set([c.r, c.g, c.b], 3 * i); cpeca.set([c.r, c.g, c.b], 3 * (n + i));
  }
  for (let t = 0; t < tri.length / 3; t++) {
    idx.set([tri[3 * t], tri[3 * t + 1], tri[3 * t + 2]], 3 * t);
    idx.set([n + tri[3 * t], n + tri[3 * t + 2], n + tri[3 * t + 1]], tri.length + 3 * t);
  }
  const geo = new THREE.BufferGeometry();
  const pos = new Float32Array(pos0);
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(cor, 3));
  geo.setIndex(new THREE.BufferAttribute(idx, 1));
  geo.computeVertexNormals();
  const malha = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.6, side: THREE.DoubleSide }));
  const g = new THREE.Group(); g.rotation.x = -Math.PI / 2; g.scale.setScalar(MM); g.add(malha);
  const fantasma = new THREE.Mesh(geo.clone(), new THREE.MeshBasicMaterial({ color: 0x868e96, transparent: true, opacity: 0.14, depthWrite: false, polygonOffset: true, polygonOffsetFactor: 2, polygonOffsetUnits: 2 }));
  fantasma.visible = false;
  fantasma.geometry.setAttribute('position', new THREE.BufferAttribute(pos0, 3));
  g.add(fantasma);
  g.position.y = -0.03;
  p.cena.add(g);
  const teto = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.004, 0.052), new THREE.MeshStandardMaterial({ color: 0xadb5bd, roughness: 0.8 })); teto.position.set(0.011, -0.032, 0); p.cena.add(teto);   // o teto do corpo, onde a asa está presa
  const modos = D.modos.map(m => ({ ...m, u: decodificar(m.u_b64, Int16Array) }));
  const est = { i: modos.findIndex(m => m.f_Hz > 100) >= 0 ? modos.findIndex(m => m.f_Hz > 100) : 0, amp: 8, corMexe: false, t: 0, U: new Float32Array(6 * n), mag: new Float32Array(2 * n) };
  function escolher(i) {
    est.i = i; const m = modos[i], anti = m.simetria === 'antissimétrico';
    let mx = 0;
    for (let k = 0; k < n; k++) {
      const ux = m.u[3 * k] / 32767, uy = m.u[3 * k + 1] / 32767, uz = m.u[3 * k + 2] / 32767;
      est.U.set([ux, uy, uz], 3 * k);
      est.U.set(anti ? [-ux, uy, -uz] : [ux, -uy, uz], 3 * (n + k));
      est.mag[k] = est.mag[n + k] = Math.hypot(ux, uy, uz); mx = Math.max(mx, est.mag[k]);
    }
    for (let k = 0; k < 2 * n; k++) est.mag[k] /= mx || 1;
    pintar();
    const faixa = m.f_Hz >= 117 && m.f_Hz <= 158;
    const lista = o => Object.entries(o).slice(0, 4).map(([k, v]) => `${k} ${fmt(v, 0)} %`).join(', ');
    info.innerHTML = `<p><b>${fmt(m.f_Hz, 1)} Hz</b> · ${anti ? 'rotores em oposição (um vai, o outro vem)' : 'rotores em fase (os dois juntos)'} · o rotor ${NOME_MOV[m.rotor_principal] || m.rotor_principal}` +
      (faixa ? ' <span class="tag no">dentro da faixa do pairado (117–158 Hz)</span>' : m.f_Hz < 60 ? ' <span class="tag prop">abaixo de 60 Hz</span>' : ' <span class="tag ok">fora da faixa do pairado</span>') + '</p>' +
      `<p class="meta">Quem se mexe (energia de movimento): ${lista(m.quem_se_mexe_pct)}. Onde deforma: ${lista(m.onde_deforma_pct)}.</p>`;
  }
  function pintar() {
    const m = est.mag;
    for (let k = 0; k < 2 * n; k++) {
      if (est.corMexe) { c.setHSL(0.66 - 0.66 * m[k], 0.75, 0.5); cor.set([c.r, c.g, c.b], 3 * k); } else cor.set(cpeca.subarray(3 * k, 3 * k + 3), 3 * k);
    }
    geo.attributes.color.needsUpdate = true;
  }
  seletor(b, 'modo', modos.map((m, i) => [i, `${fmt(m.f_Hz, 1)} Hz · ${m.simetria}`]), est.i, v => escolher(+v));
  faixa(b, 'exagero', 0, 20, 1, est.amp, v => `${fmt(v, 0)} mm`, v => { est.amp = v; });
  marcar(b, 'cor = quanto mexe', false, v => { est.corMexe = v; pintar(); });
  marcar(b, 'contorno parado', false, v => { fantasma.visible = v; });
  caixa.append(info);
  escolher(est.i);
  p.passo = dt => {
    est.t += dt;
    const a = est.amp * Math.sin(2 * Math.PI * 0.8 * est.t);
    for (let k = 0; k < 6 * n; k++) pos[k] = pos0[k] + a * est.U[k];
    geo.attributes.position.needsUpdate = true;
    p.ctl.update();
  };
  enquadrar(p, 0.62, [0.75, 0.35, 0.6]);
  p.pronta();
}

// ---------------------------------------------------------------- arranque: cada cena só é montada perto da tela
const VIZ = { voo: vizVoo, explorar: vizExplorar, eixos: vizEixos, contraesterco: vizContra, giro: vizGiro, futuro: vizFuturo, sombra: vizSombra, manutencao: vizManutencao, modos: vizModos };
const io = new IntersectionObserver(es => {
  for (const e of es) {
    if (!e.isIntersecting) continue;
    io.unobserve(e.target);
    const f = VIZ[e.target.dataset.viz];
    if (!f) continue;
    renderer();
    f(e.target).catch(err => {
      console.error(err);
      const s = e.target.querySelector('.v3-status') || e.target.appendChild(el('div', 'v3-status'));
      s.textContent = 'Não consegui montar esta cena: ' + err.message;
    });
  }
}, { rootMargin: '600px' });
for (const c of document.querySelectorAll('.viz3d[data-viz]')) io.observe(c);
window.__v4_3d = { NUC, VIZ };
