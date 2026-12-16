"""
Tabela curta dos modos em que o rotor participa (até 330 Hz), por caso, a partir de um ou mais vibracao_*.json.
Uso: python cad/v4/diag/tabela_modos.py NOME=arquivo.json [NOME=arquivo.json ...]
"""
import json, sys


def familia(m):
    mv = m["movimento_do_rotor"]
    if m["tipo"] == "inclinação sobre o servo":
        return "inclinação"
    if m["tipo"] != "estrutura com o rotor":
        return None
    if mv.startswith(("frente-trás", "inclina")):
        return "frente-trás"
    if mv.startswith(("sobe", "tomba")):
        return "sobe-desce"
    return None


arqs = [a.split("=", 1) for a in sys.argv[1:]]
dados = {n: json.load(open(f, encoding="utf-8")) for n, f in arqs}
casos = list(next(iter(dados.values()))["casos"].keys())
for c in casos:
    if "servo duro" in c:
        continue
    print(c)
    for n, d in dados.items():
        r = d["casos"][c]
        por = {}
        for m in r["modos"]:
            f = familia(m)
            if f and m["f_Hz"] <= 330:
                por.setdefault(f, []).append(f"{m['f_Hz']:.1f}{'*' if m['faixa'] == '1x' and f != 'inclinação' else ''}")
        g = r["resposta_G63"]
        print(f"   {n:14s} inclinação {', '.join(por.get('inclinação', ['-'])):14s} frente-trás {', '.join(por.get('frente-trás', ['-'])):16s} "
              f"sobe-desce {', '.join(por.get('sobe-desce', ['-'])):16s} | controladora no pairado {g['no_pairado_m_s2']:.2f}, pico na faixa {g['pico_na_faixa_do_pairado_m_s2']:.2f} m/s² | "
              f"{'passa' if r['passa'] else 'REPROVA'}")
print("(* = dentro da faixa de 1x)")
