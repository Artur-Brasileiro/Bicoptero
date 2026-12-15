// Visualizador 3D do CAD (three.js). Lê cad/bicoptero.glb e cad/massas.json.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

// Porquê de cada peça (chave = começo do id da peça)
const PORQUE = {
  viga_do_eixo: 'A espinha do drone, impressa numa peça só, deitada e sem suporte. Segura os dois servos no berço do meio e aperta os dois braços de carbono nos soquetes das pontas. Como tudo nasce na mesma peça, o eixo do servo e o eixo do braço já saem alinhados, como o eixo de um carrinho de rolimã, que trava se as duas pontas não estiverem na mesma linha. O piso dela (1,2 mm) é a tampa do corpo. Os soquetes têm um corte atrás e um parafuso M3: apertam o tubo como uma braçadeira.',
  corpo: 'Casca de 1,2 mm, estreita, com o bico redondo e a cauda afinando. Na v2.3 ficou com 27 mm de altura (eram 19,2): a controladora tem 14,6 mm pelo desenho da Holybro e precisa de pinos de 5 mm embaixo e uns 6 mm em cima para os cabos. Por dentro tem torres para os parafusos da viga e quatro assentos de 4 mm onde apoiam os pilares da bateria. Estreito porque o vento bate de frente: quanto menor a "parede" que o drone empurra, menos arrasto.',
  tampa_dos_servos: 'Fecha o berço por cima e segura os servos: os dois parafusos M2 de cima de cada orelha entram nela (o desenho da KST tem 2 furos por orelha, 7 mm entre eles). O receptor fica em cima dela, longe dos fios grossos e do carbono, que atrapalham o sinal.',
  patim_da_bateria: 'Bandeja da bateria e apoio no chão. O drone pousa no patim, nunca na bateria: LiPo amassada pode pegar fogo. A bateria fica deitada sobre uma espuma de 2 mm, presa por duas fitas que passam pelas fendas da bandeja e por baixo dela (há um vão de 1,5 mm para a fita não arrastar no chão). Nada encosta nas laterais da bateria, então tanto faz se ela vier 1 ou 5 mm mais larga (a CNHL avisa que varia). A moldura tem a mesma área de apoio de antes (12 × 8,6 cm). Imprime deitada, sem suporte.',
  pilar_da_bateria: 'Quatro pilares de tubo de carbono 12 × 10 mm ligam o patim ao corpo, dois na frente e dois atrás da bateria. Por que carbono: 30% do peso fica pendurado lá embaixo, como uma massa na ponta de uma mola. Com os espaçadores de plástico da v2.2, essa "mola" vibraria em ~215 Hz, dentro da faixa de rotação dos motores (162–358 Hz). Com os tubos, a conta dá acima de 400 Hz nas três alturas da bateria. Trocar a altura da bateria (fator do experimento) é trocar os 4 pilares: 58, 73 ou 88 mm.',
  tampao_do_pilar: 'Tampão impresso colado com epóxi em cada ponta dos pilares, com um inserto de latão M3. Em cima, o parafuso que prende a viga no corpo desce pela torre e entra nele, então os mesmos 4 parafusos seguram viga, corpo e bateria. Embaixo, um M3 × 8 entra por baixo do patim. Tudo se monta e desmonta por fora.',
  servo: 'KST DS215MG, costas com costas no centro, cada um preso por 4 parafusos M2 (2 em cada orelha). Ficam no corpo e não na ponta do braço: o servo não pesa na parte que gira e os fios dele não passam por nenhuma junta móvel.',
  bateria: 'Deitada no sentido do voo, embaixo do corpo, apoiada no patim. Assim ela mostra só a ponta para o vento e ainda abaixa o centro de gravidade, o que aumenta o braço do empuxo (a distância do CG até o eixo de inclinação) e dá mais força para corrigir a arfagem. Encosta nos pilares da frente (com a espuma), então volta sempre para o mesmo lugar: importante para o CG não mudar entre um voo e outro.',
  esc: 'Dentro do corpo, na parte de trás, sobre amortecedores (os grommets M2 que vêm com ele, em insertos M2 nos pinos). Os fios dos motores sobem pelo piso da viga e entram no eixo pela janela do cubo.',
  controladora: 'Kakute H743-Wing dentro do corpo, na frente. Os 4 furos formam um quadrado de 25 × 25 mm no centro da placa (desenho da Holybro; até a v2.2 eu tinha posto num retângulo de 38 × 23 mm, errado). Fica sobre insertos M2 com amortecedores de silicone, porque a vibração dos motores atrapalha o giroscópio. A porta USB fica numa plaquinha separada (USB-EXT), presa na parede, com um furo na lateral.',
  receptor: 'RP2 com antena cerâmica, em cima da tampa dos servos, longe do carbono e dos fios grossos.',
  capacitor: 'Capacitor de 1000 µF que vem com o ESC, deitado em cima do ESC, soldado nos fios da bateria: segura os picos de tensão.',
  xt60: 'Conector da bateria saindo pela cauda, fácil de alcançar.',
  tubo_do_braco: 'O braço: tubo de carbono 20 × 18 mm, parado, preso no soquete da viga. É a mudança principal da v2. O tubo 10 × 8 da v1 era braço e eixo ao mesmo tempo e vibrava sozinho em 122–182 Hz, em cima da rotação do motor no pairado (162 Hz). Um tubo 20 × 18 é muito mais rígido, como uma régua de pé comparada com uma régua deitada na beira da mesa. O rolamento entra direto no furo de 18 mm, sem peça de adaptação.',
  rolamento: '6701ZZ (12 × 18 × 4 mm), um em cada ponta do braço. Eles seguram o empuxo e a vibração; o servo só faz girar, sem carregar peso. É a diferença entre girar uma porta pela maçaneta (servo) e sustentá-la pelas dobradiças (rolamentos).',
  braco_do_servo: 'Braço de alumínio para o estriado KST 25T de 5 mm (RJX, 0,5 g), cortado curto. Atenção na compra: os braços "25T" comuns são de servo padrão (estriado de ~5,9 mm) e não servem no DS215MG. Liga o servo ao cubo sem folga: um braço de plástico vai "comendo" o estriado com a vibração e cria folga, justamente o que a pesquisa quer evitar. A forma exata do braço é estimativa: imprima o cubo com ele na mão.',
  cubo: 'Liga o braço do servo ao eixo. O braço entra num bolsão com a forma dele (o torque passa pela forma, não pelos parafusinhos M1,4, que só seguram no lugar). O eixo é colado e travado com um pino vertical. Tem uma janela por onde os fios do motor entram no eixo. Existe um segundo cubo, só para o tiltrotor do futuro, com o bolsão girado 32,5°: com ele o rotor chega a 90°. A pontinha dele encosta só no anel de dentro do rolamento.',
  eixo: 'Eixo de inclinação: tubo de carbono 12 × 10 mm que gira por dentro do braço, apoiado nos dois rolamentos. Leva os fios do motor por dentro, no centro do giro: quando o rotor inclina, os fios só torcem um pouco, em vez de dobrar para lá e para cá.',
  suporte_do_motor: 'Abraçadeira no eixo + prato do motor. O motor fica o mais baixo possível (0,8 mm de plástico entre o eixo e o prato), porque cada milímetro de altura aumenta a inércia que o servo precisa girar. O eixo do motor cruza o eixo de inclinação, então o empuxo não força o servo. Parafusos: os M3 × 8 do motor com uma arruela de 1 mm, para entrarem só 4 mm no motor (mais que isso pode encostar no enrolamento). Faça uma marca de tinta entre a abraçadeira e o eixo: se ela andar, a abraçadeira escorregou. Imprimir em PETG: o motor esquenta e o PLA amolece perto de 60 °C.',
  motor: 'iFlight XING2 2506 1500KV. Mais da metade da inércia que o servo precisa girar vem dele: por isso fica o mais baixo possível, logo acima do eixo.',
  helice: 'T6143 (6,1"). Pesa só 6,5 g, um sexto do motor, mas responde por uma boa parte da inércia da parte que gira, porque fica no ponto mais alto e é larga. A ponta dela passa a 20 mm da lateral do drone: espaço para o poste da gangorra sem ficar embaixo da hélice.',
  porca: 'Porca M5 com trava de náilon que vem com o motor.',
  parafusos: 'Estimativa, sem posição definida.',
  cabos: 'Estimativa, sem posição definida.',
};

const GRUPO = { impressa: 'peça impressa', servo: 'servo', bateria: 'bateria', eletronica: 'eletrônica',
  miudezas: 'miudeza', mecanismo: 'mecânica (tubos de carbono, rolamentos, braço do servo)', propulsao: 'propulsão' };

const el = document.getElementById('cad3d');
if (el) init().catch(e => { el.querySelector('.cad-status').textContent = 'Não consegui carregar o modelo 3D: ' + e.message; });

// O modelo vem em glTF de texto (o buffer em base64), porque o servidor do artefato não entrega .glb.
// Remonta um GLB na memória e entrega ao GLTFLoader: assim nada precisa buscar um endereço "data:",
// que alguns servidores bloqueiam.
async function carregarModelo(url) {
  const doc = await fetch(url).then(r => { if (!r.ok) throw new Error(url + ' ' + r.status); return r.json(); });
  const b64 = doc.buffers[0].uri.split(',')[1];
  const txt = atob(b64);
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
  return new GLTFLoader().parseAsync(glb.buffer, '');
}

function fmt(v, d = 1) { return v.toLocaleString('pt-BR', { minimumFractionDigits: d, maximumFractionDigits: d }); }

async function init() {
  const status = el.querySelector('.cad-status');
  const dados = await fetch('cad/massas.json').then(r => r.json());
  const info = Object.fromEntries(dados.pecas.map(p => [p.id, p]));
  const palco = el.querySelector('.cad-palco');
  const figura = location.hash === '#figura';

  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.95;
  palco.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const corFundo = () => (figura ? '#ffffff' : getComputedStyle(document.body).getPropertyValue('--cad-fundo').trim() || '#eef1f5');
  scene.background = new THREE.Color(corFundo());
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

  const camera = new THREE.PerspectiveCamera(30, 1, 0.005, 20);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(0, -0.02, 0);

  const sol = new THREE.DirectionalLight(0xffffff, 1.4);
  sol.position.set(0.35, 0.9, 0.45);
  sol.castShadow = true;
  sol.shadow.mapSize.set(2048, 2048);
  Object.assign(sol.shadow.camera, { left: -0.35, right: 0.35, top: 0.35, bottom: -0.35, near: 0.1, far: 3 });
  scene.add(sol, new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.5));
  const chao = new THREE.Mesh(new THREE.PlaneGeometry(3, 3), new THREE.ShadowMaterial({ opacity: 0.16 }));
  chao.rotation.x = -Math.PI / 2;
  chao.position.y = -0.0995;
  chao.receiveShadow = true;
  scene.add(chao);

  const gltf = await carregarModelo('cad/bicoptero_gltf.json');
  const modelo = gltf.scene;
  scene.add(modelo);
  const malhas = [];
  modelo.traverse(o => {
    if (o.isMesh) {
      o.castShadow = true; o.receiveShadow = true;
      o.material = o.material.clone();
      o.userData.id = o.name.split('__')[1] || o.name;
      o.userData.opac = o.material.opacity;
      malhas.push(o);
    }
  });
  const base = modelo.getObjectByName('bicoptero');
  const rotE = modelo.getObjectByName('rotor_esq');
  const rotD = modelo.getObjectByName('rotor_dir');

  // marcadores (em coordenadas do CAD, mm -> m): CG, eixo de inclinação, plano das hélices
  const mm = v => v / 1000;
  const marc = new THREE.Group();
  base.add(marc);
  const cg = dados.cg_mm;
  const bolaCG = new THREE.Mesh(new THREE.SphereGeometry(0.0045, 24, 16),
    new THREE.MeshStandardMaterial({ color: 0xd6336c, emissive: 0x7a1038, depthTest: false }));
  bolaCG.position.set(mm(cg[0]), mm(cg[1]), mm(cg[2]));
  bolaCG.renderOrder = 10;
  marc.add(bolaCG);
  const eixo = new THREE.Mesh(new THREE.CylinderGeometry(0.0008, 0.0008, mm(2 * dados.y_motor_mm + 30), 8),
    new THREE.MeshBasicMaterial({ color: 0x1971c2, depthTest: false, transparent: true, opacity: 0.85 }));
  eixo.renderOrder = 9;
  marc.add(eixo);  // cilindro do three.js já nasce ao longo de Y = eixo de inclinação no CAD
  // linha do CG até o eixo de inclinação: é esse braço que vale para o empuxo (correção de 15/12)
  const hEixo = dados.H_eixo_mm != null ? dados.H_eixo_mm : -cg[2];
  const linhaH = new THREE.Mesh(new THREE.CylinderGeometry(0.0006, 0.0006, mm(hEixo), 8),
    new THREE.MeshBasicMaterial({ color: 0xd6336c, depthTest: false }));
  linhaH.rotation.x = Math.PI / 2;
  linhaH.position.set(0, mm(cg[1]), mm(cg[2] + hEixo / 2));
  linhaH.renderOrder = 10;
  marc.add(linhaH);

  // rótulos em HTML que seguem pontos 3D
  const rotulos = [
    { txt: 'CG', p: () => bolaCG.getWorldPosition(new THREE.Vector3()) },
    { txt: 'CG → eixo: ' + fmt(hEixo, 0) + ' mm', p: () => linhaH.getWorldPosition(new THREE.Vector3()) },
    { txt: 'eixo de inclinação', p: () => base.localToWorld(new THREE.Vector3(0, mm(-dados.y_motor_mm + 25), 0)) },
  ].map(r => { const d = document.createElement('div'); d.className = 'cad-rotulo'; d.textContent = r.txt; palco.appendChild(d); return { ...r, d }; });

  // controles da página
  const $ = s => el.querySelector(s);
  const slider = $('.cad-incl'), saidaIncl = $('.cad-incl-v'), modo = $('.cad-modo');
  function inclinar() {
    const a = THREE.MathUtils.degToRad(+slider.value);
    const guinada = modo.value === 'guinada';
    rotE.rotation.y = a;
    rotD.rotation.y = guinada ? -a : a;
    saidaIncl.textContent = (+slider.value > 0 ? '+' : '') + slider.value + '°';
  }
  slider.addEventListener('input', inclinar);
  modo.addEventListener('change', inclinar);
  $('.cad-helices').addEventListener('change', e => malhas.forEach(m => { if (m.userData.id.startsWith('helice')) m.visible = e.target.checked; }));
  $('.cad-marcas').addEventListener('change', e => { marc.visible = e.target.checked; rotulos.forEach(r => r.d.hidden = !e.target.checked); });
  $('.cad-raiox').addEventListener('change', e => malhas.forEach(m => {
    const impressa = info[m.userData.id] && info[m.userData.id].grupo === 'impressa' && m.parent.name === 'fixo';
    if (!impressa) return;
    m.material.transparent = e.target.checked || m.userData.opac < 1;
    m.material.opacity = e.target.checked ? 0.22 : m.userData.opac;
    m.material.depthWrite = !e.target.checked;
  }));

  const vistas = {
    '3d': [0.42, 0.22, -0.40], frente: [0.62, 0.0, 0.0001], lado: [0.0001, 0.0, -0.62], cima: [0.0001, 0.62, 0.0002],
  };
  function vista(n) {
    const v = vistas[n];
    camera.position.set(v[0], v[1] - 0.02, v[2]);
    controls.target.set(0, -0.02, 0);
    controls.update();
  }
  el.querySelectorAll('[data-vista]').forEach(b => b.addEventListener('click', () => vista(b.dataset.vista)));
  vista('3d');

  // clicar numa peça mostra o que ela é e por que está ali
  const painel = $('.cad-info');
  const ray = new THREE.Raycaster(), ptr = new THREE.Vector2();
  let sel = null, baixo = null;
  renderer.domElement.addEventListener('pointerdown', e => { baixo = [e.clientX, e.clientY]; });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!baixo || Math.hypot(e.clientX - baixo[0], e.clientY - baixo[1]) > 5) return;
    const r = renderer.domElement.getBoundingClientRect();
    ptr.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ptr, camera);
    const hit = ray.intersectObjects(malhas.filter(m => m.visible && m.material.opacity > 0.3), false)[0];
    if (sel) sel.material.emissive.setHex(0x000000);
    sel = hit ? hit.object : null;
    if (!sel) { painel.innerHTML = '<p class="meta">Clique numa peça para ver o que ela é e por que está ali.</p>'; return; }
    sel.material.emissive.setHex(0x553300);
    const p = info[sel.userData.id] || {};
    const chave = Object.keys(PORQUE).find(k => sel.userData.id.startsWith(k));
    painel.innerHTML = `<h4>${p.nome || sel.userData.id}</h4>
      <p class="meta">${GRUPO[p.grupo] || ''} · <b>${fmt(p.massa_g || 0, 1)} g</b> ${p.estimativa ? '(estimativa)' : ''} · fonte: ${p.fonte || '—'}</p>
      <p>${chave ? PORQUE[chave] : ''}</p>`;
  });

  // laço de desenho
  function tamanho() {
    const w = palco.clientWidth, h = palco.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(tamanho).observe(palco);
  tamanho();
  const v = new THREE.Vector3();
  let ativo = true;
  function quadro() {
    if (!ativo) return;
    desenhar();
    requestAnimationFrame(quadro);
  }
  function desenhar() {
    controls.update();
    renderer.render(scene, camera);
    const w = palco.clientWidth, h = palco.clientHeight;
    for (const r of rotulos) {
      v.copy(r.p()).project(camera);
      r.d.style.transform = `translate(${(v.x * 0.5 + 0.5) * w + 8}px, ${(-v.y * 0.5 + 0.5) * h - 10}px)`;
    }
  }
  // não gasta processador com a página parada fora da tela
  new IntersectionObserver(es => { const vis = es[0].isIntersecting; if (vis && !ativo) { ativo = true; quadro(); } else if (!vis) ativo = false; }).observe(palco);
  inclinar();
  quadro();
  status.remove();
  window.cad3d = { renderer, scene, camera, controls, vista, inclinar, slider, modo, rotulos, desenhar, pausar: () => { ativo = false; } };
}
