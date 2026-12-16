"""
Teste da asa: para cada (fundo da asa, detalhe, contato) a asa e a tampa do servo têm de sair válidas, numa peça só, e
a asa tem de ser igual ao próprio espelho (menos de 2 mm³ de diferença entre os lados).
Com o fundo da v4 (-33) o volume tem de ser o da asa corrigida: 46619 mm³ a asa, 1828 mm³ a tampa. (A asa entregue na
madrugada de 16/12, commit a90e0de, tinha 45186 mm³: faltavam 1433 mm³ de casca do lado direito.)
Uso: python cad/v4/diag/teste_asa.py            (sai com código 1 se algum caso falhar)
"""
import os, subprocess, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
CASOS = [("-33", "1", "desenho"), ("-41", "1", "desenho"), ("-33", "0", "colado"), ("-41", "0", "colado"), ("-33", "0", "parafusos"), ("-41", "0", "parafusos")]
REF = {("-33", "1"): (46619.0, 1828.0)}


def um(c):
    r = subprocess.run([sys.executable, os.path.join(AQUI, "asa_zb.py"), *c], capture_output=True, text=True, timeout=900,
                       env=dict(os.environ, V4_DIAG_ASA="", V4_MEM_GB="5"))
    fim = [l for l in r.stdout.splitlines() if l.startswith(("FIM", "FALHOU"))]
    return c, r.returncode, (fim[-1] if fim else (r.stdout[-300:] + r.stderr[-300:]))


if __name__ == "__main__":
    from concurrent.futures import ThreadPoolExecutor
    ruim = 0
    with ThreadPoolExecutor(2) as ex:
        for c, rc, fim in ex.map(um, CASOS):
            ok = rc == 0 and "asa válida=True sólidos=1" in fim and "tampa válida=True" in fim
            ok = ok and float(fim.split("assimetria=")[1].split()[0]) < 2.0
            if ok and (c[0], c[1]) in REF:
                va = float(fim.split("vol=")[1].split()[0]); vt = float(fim.split("vol=")[2].split()[0])
                ra, rt = REF[(c[0], c[1])]
                ok = abs(va - ra) < 1.0 and abs(vt - rt) < 1.0
                fim += f"  [referência da v4 corrigida: {ra:.0f} e {rt:.0f} mm³]"
            ruim += not ok
            print(("PASSA " if ok else "FALHA ") + " ".join(c) + " -> " + fim, flush=True)
    sys.exit(1 if ruim else 0)
