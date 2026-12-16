"""Mede cada teste do voo no SITL (sitl/saida/<caso>/fisica.csv, estado verdadeiro do modelo) e grava resumo.json.

Por teste (janela entre a marca dele e a próxima): desvio máximo do eixo testado, IAE (graus·s), o que sobra de
balanço no último 1 s (desvio padrão), servo no batente (% do tempo com o comando a ±25°), maior torque no servo,
motor no máximo (% do tempo com PWM ≥ 1990). Estável = nenhum ângulo passa de 45°, o drone não bate no chão
fora do pouso e o balanço que sobra no fim de cada janela de sossego (4,5 s depois da rajada, 5 s depois de soltar
o manche) fica abaixo de 0,5°. Se o balanço só sobra no fim dos 2 s com o manche puxado, o teste entra em
"pouco_amortecido" (estável, mas demora a parar).
"""
import csv, json, math, os, statistics as st, sys

EIXO = {"arfagem": "pitch", "rolagem": "roll", "guinada": "yaw"}


def janelas(rows):
    out, atual, ini = {}, None, 0
    for i, r in enumerate(rows):
        if r["marca"] != atual:
            if atual is not None:
                out[atual] = rows[ini:i]
            atual, ini = r["marca"], i
    if atual is not None:
        out[atual] = rows[ini:]
    return out


def resumo(pasta):
    rows = list(csv.DictReader(open(os.path.join(pasta, "fisica.csv"))))
    for r in rows:
        for k in r:
            if k != "marca":
                r[k] = float(r[k])
    voo = json.load(open(os.path.join(pasta, "voo.json")))
    J = janelas(rows)
    res = {"caso": voo["caso"], "ganhos": voo["ganhos"], "ganhos_do_caso": voo.get("ganhos_do_caso", voo["caso"]), "yaw_flte": voo["yaw_flte"], "pas": voo["pas"],
           "roteiro_ok": voo["roteiro_ok"], "testes": {}}
    if "pairado" not in J:
        res["estavel"] = False
        res["motivo"] = "não chegou ao pairado"
        return res
    ar = J["pairado"]
    res["pairado"] = {"altura_m": round(-ar[-1]["z"], 2), "pwm_motores": [ar[-1]["pwm1"], ar[-1]["pwm3"]],
                      "rpm": [ar[-1]["rpmL"], ar[-1]["rpmR"]], "corrente_bateria_A": round(ar[-1]["I"], 1),
                      "inclinacao_servos_graus": [ar[-1]["dL"], ar[-1]["dR"]],
                      "sd_arfagem_graus": round(st.pstdev(r["pitch"] for r in ar), 3),
                      "sd_rolagem_graus": round(st.pstdev(r["roll"] for r in ar), 3)}
    estavel = True
    em_voo = [r for nome, w in J.items() if nome not in ("", "decolagem", "pouso", "fim") for r in w]
    if any(r["chao"] > 0 for r in em_voo):
        estavel = False
        res["motivo"] = "bateu no chão durante os testes"
    if any(abs(r["roll"]) > 45 or abs(r["pitch"]) > 45 for r in em_voo):
        estavel = False
        res["motivo"] = "passou de 45°"
    for nome, w in J.items():
        if not (nome.startswith("rajada") or nome.startswith("degrau") or nome == "turbulencia"):
            continue
        eixo = nome.split("_")[1] if "_" in nome else None
        col = EIXO.get(eixo, "pitch")
        t0 = w[0]["t"]
        base = w[0][col]

        def dev(r):
            d = r[col] - base
            return (d + 180) % 360 - 180 if col == "yaw" else d
        dt = (w[-1]["t"] - t0) / max(1, len(w) - 1)
        fim = [r for r in w if r["t"] > w[-1]["t"] - 1.0]
        item = {"desvio_max_graus": round(max(abs(dev(r)) for r in w), 2),
                "iae_graus_s": round(sum(abs(dev(r)) for r in w) * dt, 2),
                "sd_fim_graus": round(st.pstdev(r[col] if col != "yaw" else r["r"] for r in fim), 3),
                "servo_no_batente_pct": round(100 * sum(abs(r["cmdL"]) > 24.9 or abs(r["cmdR"]) > 24.9 for r in w) / len(w), 1),
                "torque_servo_max_kgfcm": round(max(r["tauS_kgfcm"] for r in w), 2),
                "motor_no_max_pct": round(100 * sum(r["pwm1"] >= 1990 or r["pwm3"] >= 1990 for r in w) / len(w), 1)}
        if nome.startswith("degrau") and not nome.endswith("volta"):
            item["chegou_graus"] = round(max(dev(r) for r in w), 2) if col != "yaw" else None
            if col == "yaw":
                item["taxa_guinada_max_graus_s"] = round(max(r["r"] for r in w), 1)
        if nome == "turbulencia":
            item = {"rms_rolagem_graus": round(math.sqrt(st.fmean((r["roll"] - st.fmean(x["roll"] for x in w)) ** 2 for r in w)), 2),
                    "rms_arfagem_graus": round(math.sqrt(st.fmean((r["pitch"] - st.fmean(x["pitch"] for x in w)) ** 2 for r in w)), 2),
                    "rms_taxa_guinada_graus_s": round(math.sqrt(st.fmean(r["r"] ** 2 for r in w)), 2),
                    "torque_servo_max_kgfcm": item["torque_servo_max_kgfcm"],
                    "servo_no_batente_pct": item["servo_no_batente_pct"]}
        elif col != "yaw" and item["sd_fim_graus"] > 0.5:
            # janelas de sossego (rajada: 4,5 s depois do fim do torque; volta do degrau: 5 s) têm de acabar paradas;
            # na janela do degrau (2 s com o manche puxado) o balanço que sobra é só falta de amortecimento
            if nome.startswith("rajada") or nome.endswith("_volta"):
                estavel = False
                res["motivo"] = f"{nome}: ainda balançando no fim ({item['sd_fim_graus']}°)"
            else:
                res.setdefault("pouco_amortecido", []).append(nome)
        res["testes"][nome] = item
    res["estavel"] = estavel and voo["roteiro_ok"]
    res["torque_servo_max_voo_kgfcm"] = round(max(r["tauS_kgfcm"] for r in em_voo), 2) if em_voo else None
    return res


if __name__ == "__main__":
    for pasta in sys.argv[1:]:
        r = resumo(pasta)
        json.dump(r, open(os.path.join(pasta, "resumo.json"), "w"), ensure_ascii=False, indent=1)
        print(os.path.basename(pasta), "estável" if r.get("estavel") else "INSTÁVEL " + r.get("motivo", ""))
