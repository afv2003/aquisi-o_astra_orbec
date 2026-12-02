# -*- coding: utf-8 -*-
"""
metricas_linhas.py - CLRNet vs UFLDv2 nas imagens da referência marcada à mão (README 4.11).

Usa os conjuntos de referência já marcados (docs/referencia/<nome>/, anotar_referencia.py): em cada
imagem, os dois modelos recebem a MESMA imagem corrigida da distorção e as linhas de cada um são
comparadas com as linhas marcadas, com o MESMO critério do metricas_referencia.py (CULane: cada linha
desenhada com 30 px de largura numa imagem de 1640 px, ~12 px a 640 px; a mesma linha se o IoU das duas
faixas for >= 0,5; precisão, recall e F1, por câmara e no total). Mede também o tempo de cada modelo.

  python comparacao_linhas/metricas_linhas.py autoestrada_27nov estrada_27nov --geral geral_27nov
  python comparacao_linhas/metricas_linhas.py autoestrada_27nov estrada_27nov --geral geral_27nov --saida relatorio/comparacao_linhas
  python comparacao_linhas/metricas_linhas.py --de-deteccoes relatorio/comparacao_linhas    só refaz tabelas e imagens

Modelos (os do comparar_linhas.py):
  CLRNet          como no processamento (processar_bag.py, metricas_referencia.py): o corte do topo de cada
                  câmara do montagem_camaras.yaml (16 % na 5, 46 % na 8) e a confiança do linhas.json
  UFLDv2          com o MESMO corte do topo do CLRNet em cada câmara (a mesma parte da imagem)
  UFLDv2 (40 %)   com o corte do seu treino (ufld.json, 40 %), só nas tabelas

Resultados em --saida (por omissão data/comparacao/referencia):
  metricas_linhas.md / .json   tabelas por conjunto (tipo de estrada), por câmara e o geral (soma das
                               contagens dos conjuntos, como o --juntar do metricas_referencia.py)
  deteccoes.json               as linhas de cada modelo em cada imagem (para refazer tudo com --de-deteccoes)
  imagens/<conjunto>/<n>_cam<c>_<t>s.jpg   original | CLRNet | UFLDv2 | referência
"""
import argparse
import json
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(Path(__file__).resolve().parent), str(RAIZ / "src" / "va_g05"), str(RAIZ / "offline")]
import metricas_referencia as mr  # noqa: E402
import referencia  # noqa: E402
from va_g05 import caminhos, geometria, leitura_bag, linhas, visual  # noqa: E402

MODELOS = ("clrnet", "ufld", "ufld_treino")
NOMES = {"clrnet": "CLRNet", "ufld": "UFLDv2", "ufld_treino": "UFLDv2 (corte do treino, 40 %)"}


# --------------------------------------------------------------------------- deteção
def detetar_tudo(conjuntos):
    """Corre os modelos em todas as imagens marcadas; devolve {conjunto: [registo por imagem]} e a info."""
    import ufld
    montagem = geometria.carregar_montagem()
    clr = linhas.DetetorLinhas()
    try:
        uf = ufld.DetetorUFLD()
    except FileNotFoundError:
        sys.exit("Erro: falta o modelo do UFLDv2 (comparacao_linhas/modelos/ufld.onnx). Prepare-o uma vez com: "
                 "python comparacao_linhas/preparar_ufld.py")
    corte_treino = uf.cfg["corte_topo"]
    info = {"clrnet": {"modelo": clr.cfg.get("descricao", "CLRNet"), "dispositivo": clr.dispositivo,
                       "confianca": clr.cfg.get("conf_threshold")},
            "ufld": {"modelo": uf.cfg.get("descricao", "UFLDv2"), "dispositivo": uf.dispositivo},
            "ufld_treino": {"corte_topo": corte_treino}, "cortes": {}}
    print(f"CLRNet: {info['clrnet']['modelo']} · {clr.dispositivo}")
    print(f"UFLDv2: {info['ufld']['modelo']} · {uf.dispositivo} · corte do treino {corte_treino:.0%}")
    # aquecimento (a 1.ª inferência é mais lenta e não deve contar no tempo)
    falsa = np.zeros((480, 640, 3), np.uint8)
    clr.detetar(falsa)
    uf.detetar(falsa)
    res = {}
    for nome in conjuntos:
        amostra = referencia.ler_amostra(nome)
        if amostra is None:
            sys.exit(f"Erro: o conjunto '{nome}' não existe ({referencia.pasta(nome)}).")
        usadas = []
        for im in amostra["imagens"]:
            if referencia.ficheiro_anotacao(nome, im["id"]).exists():
                a = referencia.ler_anotacao(nome, im)
                if not a.get("ignorar"):
                    usadas.append((im, a))
        print(f"Conjunto {nome}: {len(usadas)} imagens marcadas.")
        registos = []
        for n, (im, a) in enumerate(usadas, 1):
            img = referencia.imagem(amostra, im)
            if img is None:
                print(f"\nAviso: {im['id']}: imagem em falta; ignorada.")
                continue
            h, w = img.shape[:2]
            cam = im["camara"]
            cal = (amostra.get("calibracao") or {}).get(cam)
            k = (geometria.matriz_intrinseca(leitura_bag.calibracao_de_dict(cal), w, h, amostra.get("corrigida"))
                 if cal else None)
            corte = geometria.corte_linhas(montagem, cam, k, h)
            corte = clr.cfg["corte_topo"] if corte is None else corte
            info["cortes"][str(cam)] = round(float(corte), 3)
            r = {"id": im["id"], "camara": cam, "t_s": im.get("t_s"), "largura": w, "altura": h,
                 "referencia": [l.tolist() for l in referencia.linhas(a)], "ms": {}, "linhas": {}}
            t0 = time.perf_counter()
            r["linhas"]["clrnet"] = clr.detetar(img, corte, cam)
            r["ms"]["clrnet"] = (time.perf_counter() - t0) * 1000
            uf.cfg["corte_topo"] = corte
            t0 = time.perf_counter()
            r["linhas"]["ufld"] = uf.detetar(img)
            r["ms"]["ufld"] = (time.perf_counter() - t0) * 1000
            uf.cfg["corte_topo"] = corte_treino
            t0 = time.perf_counter()
            r["linhas"]["ufld_treino"] = uf.detetar(img)
            r["ms"]["ufld_treino"] = (time.perf_counter() - t0) * 1000
            r["linhas"] = {m: [np.asarray(l, dtype=np.float32).round(1).tolist() for l in v]
                           for m, v in r["linhas"].items()}
            registos.append(r)
            print(f"\r  {n}/{len(usadas)}  {im['id']}  CLRNet {r['ms']['clrnet']:.0f} ms  "
                  f"UFLDv2 {r['ms']['ufld']:.0f} ms   ", end="", flush=True)
        print()
        res[nome] = registos
    return res, info


# --------------------------------------------------------------------------- métricas
def contar(registos):
    """{modelo: {câmara|"total": Counter(vp, fp, fn)}} e as linhas certas de cada imagem (para o desenho)."""
    c = {m: defaultdict(Counter) for m in MODELOS}
    for r in registos:
        w, h = r["largura"], r["altura"]
        mref = mr.mascaras_linhas([np.array(l, np.float32) for l in r["referencia"]], w, h)
        r["certas"] = {}
        for m in MODELOS:
            mdet = mr.mascaras_linhas([np.array(l, np.float32) for l in r["linhas"][m]], w, h)
            pares = mr.emparelhar(mref, mdet, mr.iou_mascaras, mr.IOU_LINHAS)
            r["certas"][m] = ([j for _, j in pares], [i for i, _ in pares])
            for chave in (str(r["camara"]), "total"):
                c[m][chave]["vp"] += len(pares)
                c[m][chave]["fn"] += len(mref) - len(pares)
                c[m][chave]["fp"] += len(mdet) - len(pares)
    return c


def tempos(registos):
    return {m: [r["ms"][m] for r in registos] for m in MODELOS}


def tabela_conjunto(c, cams):
    linhas_md = []
    for chave in cams + ["total"]:
        for m in MODELOS:
            s = c[m][chave]
            p, r, f = mr.prf(s["vp"], s["fp"], s["fn"])
            nome = "**total**" if chave == "total" else f"câmara {chave}"
            linhas_md.append([nome, NOMES[m], s["vp"] + s["fn"], s["vp"] + s["fp"], s["vp"], s["fp"], s["fn"],
                              mr.pct(p), mr.pct(r), mr.pct(f)])
    return mr.tabela_md(["", "Modelo", "Linhas marcadas", "Detetadas", "VP", "FP", "FN", "Precisão", "Recall",
                         "F1"], linhas_md)


def resultados(dados, info, geral):
    md = ["# CLRNet vs UFLDv2 nas imagens da referência\n",
          f"Gerado com `python comparacao_linhas/metricas_linhas.py {' '.join(dados)}"
          + (f" --geral {geral}" if geral else "") + "` (COMPARACAO_LINHAS.md, secção 12).\n",
          "Os dois modelos recebem a mesma imagem (corrigida da distorção). Critério igual ao das métricas da "
          "referência (`metricas_referencia.py`, README 4.11): como no CULane, cada linha desenhada com 30 px de "
          "largura numa imagem de 1640 px (~12 px a 640 px) e a mesma linha se o IoU das duas faixas for ≥ 0,5.\n",
          f"* **CLRNet:** {info['clrnet'].get('modelo')}, confiança mínima {info['clrnet'].get('confianca')}, "
          f"corte do topo de cada câmara como no processamento ("
          + ", ".join(f"câmara {c}: {v:.0%}" for c, v in sorted(info.get("cortes", {}).items())) + ").\n"
          f"* **UFLDv2:** {info['ufld'].get('modelo')}, com o mesmo corte do topo do CLRNet em cada câmara.\n"
          f"* **UFLDv2 (corte do treino):** o mesmo modelo com o corte com que foi treinado "
          f"({info['ufld_treino']['corte_topo']:.0%}), igual nas duas câmaras.\n"]
    res = {"info": info, "criterios": {"iou_linhas": mr.IOU_LINHAS,
                                       "largura_linha": "30 px a 1640 px (CULane), proporcional"},
           "conjuntos": {}}
    todos = []
    c_por = {}
    for nome, regs in dados.items():
        c_por[nome] = contar(regs)
        todos += regs
    nomes = list(dados) + ([geral] if geral and len(dados) > 1 else [])
    c_por_geral = {}
    if geral and len(dados) > 1:
        g = {m: defaultdict(Counter) for m in MODELOS}
        for nome in dados:
            for m in MODELOS:
                for chave, s in c_por[nome][m].items():
                    g[m][chave].update(s)
        c_por_geral[geral] = g

    # resumo
    linhas_md = []
    for nome in nomes:
        c = c_por.get(nome) or c_por_geral[nome]
        for m in MODELOS:
            s = c[m]["total"]
            p, r, f = mr.prf(s["vp"], s["fp"], s["fn"])
            linhas_md.append([f"**{nome}**" if nome == geral else nome, NOMES[m], s["vp"] + s["fn"],
                              mr.pct(p), mr.pct(r), mr.pct(f)])
    md.append("## Resumo\n")
    md.append(mr.tabela_md(["Conjunto", "Modelo", "Linhas marcadas", "Precisão", "Recall", "F1"], linhas_md))
    md.append("\nO geral soma as contagens (VP, FP, FN) dos conjuntos e recalcula as percentagens; não é a média "
              "das percentagens.\n")

    # tempos
    t = tempos(todos)
    md.append("\n## Tempo por imagem (só o modelo: pré-processamento, inferência e descodificação)\n")
    md.append(mr.tabela_md(["Modelo", "Dispositivo", "Imagens", "Média (ms)", "Mediana (ms)", "Máximo (ms)"],
                           [[NOMES[m], info["clrnet" if m == "clrnet" else "ufld"]["dispositivo"], len(t[m]),
                             f"{np.mean(t[m]):.0f}", f"{np.median(t[m]):.0f}", f"{np.max(t[m]):.0f}"]
                            for m in MODELOS if t[m]]))

    # por conjunto e câmara
    for nome in nomes:
        c = c_por.get(nome) or c_por_geral[nome]
        regs = dados.get(nome, todos)
        cams = sorted({str(r["camara"]) for r in regs})
        md.append(f"\n## {nome}: por câmara\n")
        md.append(tabela_conjunto(c, cams))
        res["conjuntos"][nome] = {
            m: {chave: {**dict(s), **dict(zip(("precisao", "recall", "f1"), mr.prf(s["vp"], s["fp"], s["fn"])))}
                for chave, s in c[m].items()} for m in MODELOS}
        res["conjuntos"][nome]["imagens"] = len(regs)
        if nome in dados:
            # imagens com mais / menos linhas
            n_lin = {m: Counter(min(len(r["linhas"][m]), 4) for r in regs) for m in MODELOS}
            res["conjuntos"][nome]["linhas_por_imagem"] = {m: dict(v) for m, v in n_lin.items()}
    res["tempo_ms"] = {m: {"media": float(np.mean(v)), "mediana": float(np.median(v)), "n": len(v)}
                       for m, v in t.items() if v}

    # linhas por imagem (geral)
    md.append("\n## Linhas detetadas por imagem (todas as imagens)\n")
    md.append(mr.tabela_md(["Modelo", "0", "1", "2", "3", "4 ou mais", "Média"],
                           [[NOMES[m]] + [sum(1 for r in todos if min(len(r["linhas"][m]), 4) == k) for k in range(5)]
                            + [f"{np.mean([len(r['linhas'][m]) for r in todos]):.2f}"] for m in MODELOS]
                           + [["Referência (marcadas)"]
                              + [sum(1 for r in todos if min(len(r["referencia"]), 4) == k) for k in range(5)]
                              + [f"{np.mean([len(r['referencia']) for r in todos]):.2f}"]]))
    return "\n".join(md), res


# --------------------------------------------------------------------------- imagens
def painel(img, lns, titulo, certas=None):
    out = img.copy()
    if certas is None:
        visual.desenhar_linhas(out, [np.array(l, np.float32) for l in lns])
    else:
        for j, l in enumerate(lns):
            p = np.round(np.array(l, np.float32)).astype(np.int32).reshape(-1, 1, 2)
            cor = (60, 200, 60) if j in certas else (40, 40, 230)          # certa: verde; errada: vermelho
            cv2.polylines(out, [p], False, (20, 20, 20), 5, cv2.LINE_AA)
            cv2.polylines(out, [p], False, cor, 3, cv2.LINE_AA)
    return visual.etiqueta_canto(out, titulo)


def gravar_imagens(dados, saida, escala=0.75):
    for nome, regs in dados.items():
        amostra = referencia.ler_amostra(nome)
        por_id = {im["id"]: im for im in amostra["imagens"]}
        destino = saida / "imagens" / nome
        destino.mkdir(parents=True, exist_ok=True)
        for n, r in enumerate(sorted(regs, key=lambda r: (str(r["camara"]), r["t_s"] or 0)), 1):
            img = referencia.imagem(amostra, por_id[r["id"]])
            if img is None:
                continue
            ref = r["referencia"]
            certas_c, achadas_c = r["certas"]["clrnet"]
            certas_u, achadas_u = r["certas"]["ufld"]
            p = [visual.etiqueta_canto(img.copy(), "original (corrigida)"),
                 painel(img, r["linhas"]["clrnet"], f"CLRNet: {len(certas_c)} certas de {len(r['linhas']['clrnet'])}",
                        set(certas_c)),
                 painel(img, r["linhas"]["ufld"], f"UFLDv2: {len(certas_u)} certas de {len(r['linhas']['ufld'])}",
                        set(certas_u)),
                 painel(img, ref, f"referência: {len(ref)} linhas")]
            folha = visual.lado_a_lado(p)
            folha = cv2.resize(folha, None, fx=escala, fy=escala, interpolation=cv2.INTER_AREA)
            t = r["t_s"] or 0
            cv2.imwrite(str(destino / f"{n:03d}_cam{r['camara']}_{t:07.1f}s.jpg"), folha,
                        [cv2.IMWRITE_JPEG_QUALITY, 88])
        print(f"Imagens: {destino}")


# --------------------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser(description="CLRNet vs UFLDv2 nas imagens da referência marcada (métricas CULane).")
    ap.add_argument("conjuntos", nargs="*", help="conjuntos de referência (docs/referencia/<nome>)")
    ap.add_argument("--geral", default=None, help="nome do total de todos os conjuntos (soma das contagens)")
    ap.add_argument("--saida", default=str(caminhos.DADOS / "comparacao" / "referencia"),
                    help="pasta dos resultados (por omissão data/comparacao/referencia)")
    ap.add_argument("--sem-imagens", action="store_true", help="só as tabelas")
    ap.add_argument("--de-deteccoes", default=None, metavar="PASTA",
                    help="não corre os modelos: usa o deteccoes.json desta pasta (refaz as tabelas e as imagens)")
    args = ap.parse_args()
    saida = Path(args.saida if not args.de_deteccoes else args.de_deteccoes)
    if args.de_deteccoes:
        d = json.loads((saida / "deteccoes.json").read_text(encoding="utf-8"))
        dados, info, geral = d["conjuntos"], d["info"], d.get("geral")
    else:
        if not args.conjuntos:
            ap.error("indique pelo menos um conjunto (ou --de-deteccoes)")
        dados, info = detetar_tudo(args.conjuntos)
        geral = args.geral
        saida.mkdir(parents=True, exist_ok=True)
        (saida / "deteccoes.json").write_text(json.dumps({"conjuntos": dados, "info": info, "geral": geral},
                                                         ensure_ascii=False), encoding="utf-8")
    texto, res = resultados(dados, info, geral)
    saida.mkdir(parents=True, exist_ok=True)
    (saida / "metricas_linhas.md").write_text(texto, encoding="utf-8")
    (saida / "metricas_linhas.json").write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    if not args.sem_imagens:
        gravar_imagens(dados, saida)
    print(texto)
    print(f"Guardado em: {saida}")


if __name__ == "__main__":
    main()
