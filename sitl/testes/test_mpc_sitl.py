"""O MPC de arfagem voa dentro do ArduCopter 4.7.3 no SITL (firmware com firmware/aplicar.sh).

Voa o roteiro de sitl/voar_v4.py com o servo de 20 ms e mpc=1, e confere:
(a) o firmware ligou o controlador personalizado ("Custom controller is ON") e o MPC mandou o tempo de cálculo;
(b) a troca PID → MPC não dá salto: a arfagem muda menos de 1° no 1 s depois da troca;
(c) o sentido está certo: na rajada de arfagem (nariz para cima) o servo inclina para baixar o nariz e o drone volta;
(d) o voo inteiro é estável pela regra de sitl/analisar_v4.py.
Uso: python3 sitl/testes/test_mpc_sitl.py   (leva ~1–2 min)
"""
import csv, json, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
import voar_v4, analisar_v4

falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


pasta = voar_v4.main("20 ms", qual="comparacao", mpc=1)
voo = json.load(open(os.path.join(pasta, "voo.json")))
txt = [t for _, t in voo["statustext"]]
confere("(a) controlador personalizado ligado", any("Custom controller is ON" in t for t in txt),
        "; ".join(t for t in txt if "ustom" in t)[:200])
mpc_txt = [t for t in txt if t.startswith("MPC:")]
confere("(a) MPC rodando (tempo de cálculo informado)", len(mpc_txt) > 0, mpc_txt[-1] if mpc_txt else "nenhuma mensagem do MPC")

rows = list(csv.DictReader(open(os.path.join(pasta, "fisica.csv"))))
for r in rows:
    for k in r:
        if k != "marca":
            r[k] = float(r[k])
ev = dict((n, t) for t, n in voo["eventos"])
liga = [r for r in rows if r["marca"] == "mpc_ligado"]
if liga:
    t0 = liga[0]["t"] + 4.0 - 0.05            # o canal 7 sobe 4 s depois da marca
    jan = [r["pitch"] for r in rows if t0 <= r["t"] <= t0 + 1.0]
    salto = max(jan) - min(jan) if jan else 99
    confere("(b) troca sem salto", salto < 1.0, f"arfagem variou {salto:.2f}° no 1 s depois da troca")
else:
    confere("(b) troca sem salto", False, "marca mpc_ligado não encontrada")

raj = [r for r in rows if r["marca"] == "rajada_arfagem"]
if raj:
    desv = max(r["pitch"] - raj[0]["pitch"] for r in raj)
    serv = min(r["cmdL"] + r["cmdR"] for r in raj[: len(raj) // 2])
    fim = raj[-1]["pitch"] - raj[0]["pitch"]
    confere("(c) sentido do comando na rajada", desv > 0.5 and abs(fim) < 1.0,
            f"subiu {desv:.2f}°, voltou a {fim:+.2f}°; soma dos comandos dos servos chegou a {serv:+.1f}°")
else:
    confere("(c) sentido do comando na rajada", False, "sem janela de rajada")

res = analisar_v4.resumo(pasta)
json.dump(res, open(os.path.join(pasta, "resumo.json"), "w"), ensure_ascii=False, indent=1)
confere("(d) voo estável", res.get("estavel", False) and voo["roteiro_ok"], res.get("motivo", "") or "ok")
print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
