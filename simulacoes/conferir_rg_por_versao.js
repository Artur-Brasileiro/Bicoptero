// Roda simulacoes/conferir_rg.js uma vez por versão, cada uma com os ganhos de arfagem da SUA gangorra.
// (conferir_rg.js recebe um arquivo de gangorra só, no formato {servo: {Kang, Kp, Kd}}; cad/v4/conferir_v4.json traz
// as duas versões lado a lado, em "v4" e "v3.2".)
// Uso: node simulacoes/conferir_rg_por_versao.js AJUSTE.json PLANTAS.json GANGORRA_v4.json SAIDA.json
const path = require("path"), fs = require("fs"), cp = require("child_process"), os = require("os");
const [arqAjuste, arqPlantas, arqGang, arqSaida] = process.argv.slice(2);
const ajuste = JSON.parse(fs.readFileSync(arqAjuste, "utf8"));
const gang = JSON.parse(fs.readFileSync(arqGang, "utf8"));
const chave = { v32: "v3.2", v4: "v4" };
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), "rg-"));
const out = {};
for (const op of Object.keys(ajuste)) {
  const g = gang[chave[op] || op].melhor_IAE_grade_ampliada;
  const fa = path.join(tmp, `ajuste_${op}.json`), fg = path.join(tmp, `gangorra_${op}.json`);
  fs.writeFileSync(fa, JSON.stringify({ [op]: ajuste[op] }));
  fs.writeFileSync(fg, JSON.stringify(g));
  const r = cp.spawnSync(process.execPath, [path.join(__dirname, "conferir_rg.js"), fa, arqPlantas, fg], { encoding: "utf8", maxBuffer: 1 << 28 });
  process.stderr.write(r.stderr);
  if (r.status !== 0) { process.stderr.write(`conferir_rg falhou para ${op}\n`); process.exit(1); }
  Object.assign(out, JSON.parse(r.stdout));
}
fs.writeFileSync(arqSaida, JSON.stringify(out, null, 1));
