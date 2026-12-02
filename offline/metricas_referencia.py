# -*- coding: utf-8 -*-
"""
metricas_referencia.py - Desempenho da deteção face à referência marcada à mão (anotar_referencia.py).
README, secção 4.11.

  python offline/metricas_referencia.py <nome>                      métricas + imagens de comparação
  python offline/metricas_referencia.py <nome> --figuras 3          e copia 3 comparações para docs/img
  python offline/metricas_referencia.py <nome> --sem-imagens        só as métricas
  python offline/metricas_referencia.py <nome> --contexto-s 0       avisos só com a imagem marcada
  python offline/metricas_referencia.py geral --juntar <a> <b>      o geral: soma as contagens já calculadas

Em cada imagem marcada (e não ignorada) corre o MESMO processamento do offline (processar_bag.py):
correção da distorção com a calibração da amostra, objetos (YOLO, classes e confiança por omissão),
linhas (CLRNet) e área circulável (YOLOP); e, para os avisos, a mesma decisão local (decisao.py). Os
avisos dependem do que veio antes (seguimento dos objetos, tempo até contacto, memória da faixa ocupada,
tipo da linha, aproximação à linha): a decisão corre primeiro nas imagens das DUAS câmaras dos
--contexto-s segundos antes (lidas do bag; 2 s por omissão) e depois na imagem marcada, como no vídeo.
Depois compara com a referência:

  Objetos     uma deteção certa (VP) é uma caixa com IoU >= 0,5 com uma caixa marcada da MESMA classe
              (cada caixa marcada só serve uma vez, pela ordem do IoU); as outras deteções são falsos
              positivos (FP) e as caixas marcadas que sobram são falsos negativos (FN).
              Precisão = VP/(VP+FP), recall = VP/(VP+FN), F1 = 2PR/(P+R); por classe e no total.
              Classificação: das caixas encontradas com IoU >= 0,5 (qualquer classe), a % com a classe certa.
  Linhas      como no CULane: cada linha desenhada com 30 px de largura numa imagem de 1640 px (aqui
              proporcional: ~12 px a 640 px) e a mesma linha se o IoU das duas faixas for >= 0,5;
              precisão, recall e F1.
  Estrada     área circulável: IoU, precisão e recall por píxel (soma de todas as imagens) e IoU médio.
  Avisos      cada aviso do lado da câmara contra o marcado no anotar_referencia.py (as imagens com esse
              aviso por marcar não contam): matriz de confusão, acerto, e precisão / recall do alerta:
                mudança de faixa  LIVRE / OCUPADA / SEM_FAIXA; alerta = OCUPADA
                tipo de linha     TRACEJADA (pode mudar) / CONTINUA / NAO_VISIVEL (o processamento: não se
                                  sabe); "alerta" = TRACEJADA: um "pode mudar" errado é o erro perigoso
                saída de faixa    OK / A_APROXIMAR / PERTO / A_PISAR / SEM_LINHA; alerta = os três do meio
                colisão           LIVRE / ATENCAO / AVISO / PERIGO, só com os objetos desta câmara;
                                  alerta = AVISO ou PERIGO

Resultados: docs/referencia/<nome>/metricas.md (tabelas para o README e o relatório) e metricas.json
(com as contagens em "brutos", para o --juntar);
imagens em data/referencia/<nome>/: <id>_original.png, <id>_referencia.png, <id>_processamento.png
e <id>_comparacao.png (as três lado a lado, com as mesmas cores).
"""
import argparse
import json
import shutil
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import referencia  # noqa: E402
from va_g05 import aviso_colisao, caminhos, decisao, estrada, geometria, leitura_bag, linhas, objetos, visual  # noqa: E402
from va_g05.seguimento import CATEGORIA  # noqa: E402

IOU_OBJETOS = 0.5
IOU_LINHAS = 0.5
# alerta de cada aviso (precisão / recall): os estados que contam como "alerta"
ALERTA = {"faixa_ao_lado": ("OCUPADA",), "tipo_linha": ("TRACEJADA",),
          "saida_faixa": ("A_APROXIMAR", "PERTO", "A_PISAR"), "colisao": ("AVISO", "PERIGO")}
NOME_ALERTA = {"faixa_ao_lado": "OCUPADA", "tipo_linha": "pode mudar (tracejada)",
               "saida_faixa": "a aproximar / perto / a pisar", "colisao": "AVISO ou PERIGO"}
LARGURA_LINHA_CULANE = 30 / 1640     # largura da linha (fração da largura da imagem), como no CULane


# --------------------------------------------------------------------------- correspondências
def iou_caixas(a, b):
    x1, y1, x2, y2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    uniao = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / uniao if uniao > 0 else 0.0


def emparelhar(ref, det, iou, limiar, mesma=None):
    """Pares (i_ref, i_det) com iou >= limiar, do maior para o menor, cada um usado uma só vez."""
    pares = sorted(((iou(r, d), i, j) for i, r in enumerate(ref) for j, d in enumerate(det)
                    if mesma is None or mesma(r, d)), reverse=True)
    usados_r, usados_d, res = set(), set(), []
    for v, i, j in pares:
        if v < limiar:
            break
        if i not in usados_r and j not in usados_d:
            usados_r.add(i)
            usados_d.add(j)
            res.append((i, j))
    return res


def mascaras_linhas(lns, w, h):
    larg = max(3, round(LARGURA_LINHA_CULANE * w))   # ~12 px a 640 px
    res = []
    for p in lns:
        m = np.zeros((h, w), np.uint8)
        cv2.polylines(m, [np.round(np.asarray(p)).astype(np.int32).reshape(-1, 1, 2)], False, 1, larg)
        res.append(m.astype(bool))
    return res


def iou_mascaras(a, b):
    uniao = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / uniao) if uniao else 0.0


def prf(vp, fp, fn):
    p = vp / (vp + fp) if vp + fp else None
    r = vp / (vp + fn) if vp + fn else None
    f = 2 * p * r / (p + r) if p and r else (0.0 if p is not None and r is not None else None)
    return p, r, f


# --------------------------------------------------------------------------- processamento
class Processamento:
    """Os três detetores e a decisão local, como no processar_bag.py (opções por omissão)."""

    def __init__(self, contexto_s=2.0):
        self.contexto_s = contexto_s
        self.objetos = objetos.DetetorObjetos(confianca=0.25, classes=referencia.CLASSES)
        self.linhas = linhas.DetetorLinhas()
        self.estrada = estrada.DetetorEstrada()
        self.montagem = geometria.carregar_montagem()
        print(f"Modelos: objetos {self.objetos.dispositivo}, linhas {self.linhas.dispositivo}, "
              f"estrada {self.estrada.dispositivo}")

    def detetar(self, img, cam, k):
        caixas = self.objetos.detetar(img)
        lns = self.linhas.detetar(img, geometria.corte_linhas(self.montagem, cam, k, img.shape[0]), cam)
        return caixas, lns, self.estrada.detetar(img)

    def contexto(self, amostra, im):
        """As imagens (câmara, imagem corrigida, instante) das câmaras da amostra nos contexto_s antes da
        imagem marcada (sem ela), lidas do bag; vazio se o bag não for encontrado."""
        info = next((b for b in amostra["bags"] if b["nome"] == im["bag"]), None)
        bag = referencia.encontrar_bag(info) if info else None
        if bag is None or self.contexto_s <= 0:
            return []
        res = []
        topicos = {t: c for c, t in info["camaras"].items()}
        inicio = im["stamp_ns"] - int(self.contexto_s * 1e9)
        for msg in leitura_bag.ler_mensagens(bag, list(topicos), leitura_bag.bag_tem_indice(bag), inicio,
                                             im["stamp_ns"] - 1):
            cam = topicos.get(msg.channel.topic)
            cal = (amostra.get("calibracao") or {}).get(cam)
            img = leitura_bag.imagem_bgr(msg.ros_msg)
            if img is None or cam not in self.montagem["camaras"]:
                continue
            if cal and amostra.get("corrigida"):
                img = referencia.corretor(cal)(img)
            res.append((cam, img, msg.log_time_ns))
        return res

    def correr(self, amostra, im, img, cal, corrigida):
        """Deteções da imagem marcada e os avisos do lado da sua câmara (depois do contexto)."""
        cam, stamp_ns = im["camara"], im["stamp_ns"]
        h, w = img.shape[:2]
        k = geometria.matriz_intrinseca(leitura_bag.calibracao_de_dict(cal), w, h, corrigida) if cal else None
        caixas, lns, m = self.detetar(img, cam, k)
        avisos = None
        if self.montagem and cal and cam in self.montagem["camaras"]:
            dec = decisao.DecisaoLocal(self.montagem)
            n_ctx = 0
            for cam2, img2, t2 in self.contexto(amostra, im):
                cal2 = (amostra.get("calibracao") or {}).get(cam2)
                if not cal2:
                    continue
                h2, w2 = img2.shape[:2]
                k2 = geometria.matriz_intrinseca(leitura_bag.calibracao_de_dict(cal2), w2, h2, corrigida)
                c2, l2, m2 = self.detetar(img2, cam2, k2)
                dec.atualizar(cam2, k2, w2, h2, t2, m2, c2, l2, img2)
                n_ctx += 1
            r = dec.atualizar(cam, k, w, h, stamp_ns, m, caixas, lns, img)
            lado = self.montagem["camaras"][cam].get("lado")
            f = r["faixa"].get(lado) or {}
            nivel = max((aviso_colisao.NIVEL[o["nivel"]] for o in r["colisao"]["objetos"]
                         if str(o.get("camara")) == str(cam)), default=0)
            avisos = {"faixa_ao_lado": f.get("estado"),
                      "tipo_linha": {"tracejada": "TRACEJADA", "continua": "CONTINUA"}.get(f.get("tipo_linha"),
                                                                                         "NAO_VISIVEL"),
                      "saida_faixa": (r["saida"].get(lado) or {}).get("estado"),
                      "colisao": {v: e for e, v in aviso_colisao.NIVEL.items()}[nivel],
                      "contexto": n_ctx}
        return caixas, lns, m, avisos


def desenho(img, caixas, lns, m, titulo):
    out = img.copy()
    visual.desenhar_estrada(out, m)
    visual.desenhar_linhas(out, lns)
    visual.desenhar_caixas(out, caixas)
    for x1, y1, _, _, nome, _ in caixas:
        cv2.putText(out, nome, (int(x1) + 2, int(y1) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    visual._bgr(visual.cor_classe(nome)), 1, cv2.LINE_AA)
    return visual.etiqueta_canto(out, titulo)


# --------------------------------------------------------------------------- tabelas
def pct(v):
    return "—" if v is None else f"{100 * v:.1f} %"


def tabela_md(cabecalho, linhas_):
    s = "| " + " | ".join(cabecalho) + " |\n|" + "---|" * len(cabecalho) + "\n"
    return s + "".join("| " + " | ".join(str(c) for c in ln) + " |\n" for ln in linhas_)


def _contagens(d):
    """{chave: Counter{(a, b): n}} -> {chave: {"a|b": n}} (para o JSON)."""
    return {str(k): {f"{a}|{b}": n for (a, b), n in c.items()} for k, c in d.items()}


def _de_contagens(d):
    return defaultdict(Counter, {k: Counter({tuple(ab.split("|", 1)): n for ab, n in c.items()})
                                 for k, c in d.items()})


def juntar_brutos(lista):
    """Soma as contagens de vários conjuntos (cada uma do "brutos" de um metricas.json)."""
    t = {"conjuntos": [], "imagens_usadas": 0, "imagens_ignoradas": 0, "contexto_s": None, "camaras": [],
         "bags": [], "objetos": {}, "categorias": {}, "classificacao": {}, "trocas": {}, "linhas": {},
         "estrada": {}, "ious_estrada": {}, "contexto": [], "avisos": {}}
    for b in lista:
        t["conjuntos"] += b["conjuntos"]
        t["imagens_usadas"] += b["imagens_usadas"]
        t["imagens_ignoradas"] += b["imagens_ignoradas"]
        t["contexto_s"] = b["contexto_s"] if t["contexto_s"] in (None, b["contexto_s"]) else "vários"
        t["camaras"] = sorted(set(t["camaras"]) | set(b["camaras"]))
        t["bags"] = sorted(set(t["bags"]) | set(b["bags"]))
        t["contexto"] += b["contexto"]
        for chave in ("objetos", "categorias", "linhas", "estrada", "avisos"):
            for k, c in b[chave].items():
                d = t[chave].setdefault(k, {})
                for x, n in c.items():
                    d[x] = d.get(x, 0) + n
        for chave in ("classificacao", "trocas"):
            for x, n in b[chave].items():
                t[chave][x] = t[chave].get(x, 0) + n
        for k, v in b["ious_estrada"].items():
            t["ious_estrada"].setdefault(k, []).extend(v)
    return t


def resultados(nome, b, origem):
    """As tabelas (markdown) e o resumo (JSON) a partir das contagens de um conjunto (ou de vários juntos)."""
    obj, cat = _de_contagens(b["objetos"]), _de_contagens(b["categorias"])
    classif = Counter(b["classificacao"])
    confusao_classes = Counter({tuple(k.split("|", 1)): v for k, v in b["trocas"].items()})
    lin = defaultdict(Counter, {k: Counter(v) for k, v in b["linhas"].items()})
    est = defaultdict(Counter, {k: Counter(v) for k, v in b["estrada"].items()})
    ious_est = defaultdict(list, b["ious_estrada"])
    conf_avisos = _de_contagens(b["avisos"])
    n_contexto = b["contexto"]
    usadas, ignoradas, cams = b["imagens_usadas"], b["imagens_ignoradas"], b["camaras"]
    contexto_s = b["contexto_s"]
    res = {"conjunto": nome, "conjuntos": b["conjuntos"], "imagens_usadas": usadas, "imagens_ignoradas": ignoradas,
           "criterios": {"iou_objetos": IOU_OBJETOS, "iou_linhas": IOU_LINHAS,
                         "largura_linha": "30 px a 1640 px (CULane), proporcional"},
           "contexto_s": contexto_s,
           "objetos": {}, "categorias": {}, "linhas": {}, "estrada": {}, "faixa_ao_lado": {}}
    md = [f"# Métricas de desempenho: {nome}\n",
          (f"Soma dos conjuntos {', '.join(b['conjuntos'])}: " if len(b["conjuntos"]) > 1 else "")
          + f"{usadas} imagens marcadas à mão (câmaras {', '.join(cams)}; {ignoradas} ignoradas), "
          f"bags: {', '.join(b['bags'])}. {origem}\n"]

    # objetos
    linhas_md = []
    classes = sorted({c for (c, _) in obj["total"]}, key=lambda c: referencia.CLASSES.index(c)
                     if c in referencia.CLASSES else 99)
    for c in classes + ["total"]:
        s = obj["total"]
        vp, fp, fn = ((sum(v for (k, t), v in s.items() if t == x) for x in ("vp", "fp", "fn")) if c == "total"
                      else (s[(c, "vp")], s[(c, "fp")], s[(c, "fn")]))
        p, r, f = prf(vp, fp, fn)
        res["objetos"][c] = {"vp": vp, "fp": fp, "fn": fn, "precisao": p, "recall": r, "f1": f}
        linhas_md.append([f"**{c}**" if c == "total" else c, vp + fn, vp, fp, fn, pct(p), pct(r), pct(f)])
    md.append("## Objetos (YOLO), por classe (IoU ≥ 0,5, mesma classe)\n")
    md.append(tabela_md(["Classe", "Marcados", "VP", "FP", "FN", "Precisão", "Recall", "F1"], linhas_md))
    linhas_md = []
    for c in sorted({c for (c, _) in cat["total"]}):
        s = cat["total"]
        p, r, f = prf(s[(c, "vp")], s[(c, "fp")], s[(c, "fn")])
        res["categorias"][c] = {"vp": s[(c, "vp")], "fp": s[(c, "fp")], "fn": s[(c, "fn")],
                                "precisao": p, "recall": r, "f1": f}
        linhas_md.append([c, s[(c, "vp")] + s[(c, "fn")], pct(p), pct(r), pct(f)])
    md.append("\nPor categoria (um carro detetado como camião conta como certo):\n")
    md.append(tabela_md(["Categoria", "Marcados", "Precisão", "Recall", "F1"], linhas_md))
    tot = classif["certas"] + classif["erradas"]
    res["classificacao"] = {"certas": classif["certas"], "erradas": classif["erradas"],
                            "acerto": classif["certas"] / tot if tot else None,
                            "trocas": {f"{a} -> {b}": v for (a, b), v in confusao_classes.most_common()}}
    md.append(f"\nClassificação: das {tot} caixas encontradas (IoU ≥ 0,5, qualquer classe), "
              f"{pct(res['classificacao']['acerto'])} com a classe certa"
              + (" (trocas: " + ", ".join(f"{a} → {b} ×{v}" for (a, b), v in confusao_classes.most_common(5)) + ")"
                 if confusao_classes else "") + ".\n")

    # linhas e estrada, total e por câmara
    linhas_md = []
    for chave in cams + ["total"]:
        s = lin[chave]
        p, r, f = prf(s["vp"], s["fp"], s["fn"])
        e = est[chave]
        pe, re_, _ = prf(e["vp"], e["fp"], e["fn"])
        iou = e["vp"] / (e["vp"] + e["fp"] + e["fn"]) if e["vp"] + e["fp"] + e["fn"] else None
        miou = float(np.mean(ious_est[chave])) if ious_est[chave] else None
        res["linhas"][chave] = {"vp": s["vp"], "fp": s["fp"], "fn": s["fn"], "precisao": p, "recall": r, "f1": f}
        res["estrada"][chave] = {"iou": iou, "iou_medio": miou, "precisao": pe, "recall": re_}
        nome = "**total**" if chave == "total" else f"câmara {chave}"
        linhas_md.append([nome, s["vp"] + s["fn"], pct(p), pct(r), pct(f), pct(iou), pct(miou), pct(pe), pct(re_)])
    md.append("\n## Linhas (CLRNet) e área circulável (YOLOP)\n")
    md.append(tabela_md(["", "Linhas marcadas", "Linhas: precisão", "recall", "F1",
                         "Estrada: IoU", "IoU médio", "precisão", "recall"], linhas_md))

    # avisos
    md.append("\n## Avisos (do lado da câmara)\n")
    if n_contexto:
        md.append(f"Decisão local com {contexto_s if isinstance(contexto_s, str) else f'{contexto_s:g}'} s de vídeo antes de cada imagem (as duas câmaras, em média "
                  f"{np.mean(n_contexto):.1f} imagens"
                  + (f"; {sum(1 for n in n_contexto if n == 0)} sem contexto: bag não encontrado ou início do bag"
                     if any(n == 0 for n in n_contexto) else "") + ").\n")
    res["avisos"] = {}
    for chave, nome, opcoes in referencia.AVISOS:
        conf = conf_avisos[chave]
        md.append(f"\n### {nome}\n")
        if not conf:
            md.append(f"Nenhuma imagem com este aviso marcado (anotar_referencia.py).\n")
            continue
        est_r = [e for e, _ in opcoes]
        est_p = est_r + sorted({p for (_, p) in conf} - set(est_r))
        md.append(tabela_md(["Marcado \\ Processamento"] + est_p,
                            [[f"**{r}**"] + [conf[(r, p)] for p in est_p] for r in est_r]))
        n_a = sum(conf.values())
        certos = sum(conf[(e, e)] for e in est_r)
        alerta = ALERTA[chave]
        vp = sum(v for (r, p), v in conf.items() if r in alerta and p in alerta)
        fp = sum(v for (r, p), v in conf.items() if r not in alerta and p in alerta)
        fn = sum(v for (r, p), v in conf.items() if r in alerta and p not in alerta)
        p, r, f = prf(vp, fp, fn)
        res["avisos"][chave] = {"n": n_a, "acerto": certos / n_a,
                                "alerta": {"estados": list(alerta), "vp": vp, "fp": fp, "fn": fn,
                                           "precisao": p, "recall": r, "f1": f},
                                "matriz": {f"{a_} -> {b_}": v for (a_, b_), v in conf.items()}}
        md.append(f"\nAcerto: {pct(certos / n_a)} ({certos} de {n_a}); alerta ({NOME_ALERTA[chave]}): precisão "
                  f"{pct(p)}, recall {pct(r)}, F1 {pct(f)}"
                  + (". SEM_INFORMACAO = o processamento não viu o suficiente da faixa ao lado"
                     if chave == "faixa_ao_lado" else "")
                  + (". NAO_VISIVEL no processamento = não se sabe o tipo" if chave == "tipo_linha" else "") + ".\n")
    if "faixa_ao_lado" in res["avisos"]:                     # o nome antigo (só a mudança de faixa)
        res["faixa_ao_lado"] = res["avisos"]["faixa_ao_lado"]

    return md, res


def _resumo(nomes_res):
    """Tabela com os números principais, uma coluna por conjunto (o último é a soma)."""
    def g(r, *ch):
        for c in ch:
            r = (r or {}).get(c)
        return r
    linhas_ = [
        ("Imagens", lambda r: r["imagens_usadas"]),
        ("Objetos: precisão", lambda r: pct(g(r, "objetos", "total", "precisao"))),
        ("Objetos: recall", lambda r: pct(g(r, "objetos", "total", "recall"))),
        ("Objetos: F1", lambda r: pct(g(r, "objetos", "total", "f1"))),
        ("Veículos: precisão / recall", lambda r: f"{pct(g(r, 'categorias', 'veiculo', 'precisao'))} / "
                                                   f"{pct(g(r, 'categorias', 'veiculo', 'recall'))}"),
        ("Linhas: precisão", lambda r: pct(g(r, "linhas", "total", "precisao"))),
        ("Linhas: recall", lambda r: pct(g(r, "linhas", "total", "recall"))),
        ("Estrada: IoU", lambda r: pct(g(r, "estrada", "total", "iou"))),
        ("Mudança de faixa: acerto", lambda r: pct(g(r, "avisos", "faixa_ao_lado", "acerto"))),
        ("Mudança de faixa: OCUPADA precisão / recall",
         lambda r: f"{pct(g(r, 'avisos', 'faixa_ao_lado', 'alerta', 'precisao'))} / "
                   f"{pct(g(r, 'avisos', 'faixa_ao_lado', 'alerta', 'recall'))}"),
        ("Tipo de linha: \"pode mudar\" errados (FP)", lambda r: g(r, "avisos", "tipo_linha", "alerta", "fp")),
        ("Tipo de linha: tracejadas reconhecidas (recall)",
         lambda r: pct(g(r, "avisos", "tipo_linha", "alerta", "recall"))),
        ("Saída de faixa: acerto", lambda r: pct(g(r, "avisos", "saida_faixa", "acerto"))),
        ("Colisão: acerto", lambda r: pct(g(r, "avisos", "colisao", "acerto"))),
        ("Colisão: alerta precisão / recall",
         lambda r: f"{pct(g(r, 'avisos', 'colisao', 'alerta', 'precisao'))} / "
                   f"{pct(g(r, 'avisos', 'colisao', 'alerta', 'recall'))}"),
    ]
    return tabela_md([""] + [f"**{n}**" for n, _ in nomes_res],
                     [[nome] + [f(r) if f(r) is not None else "—" for _, r in nomes_res] for nome, f in linhas_])


def juntar(nome, conjuntos):
    """O geral a partir dos conjuntos (p. ex. autoestrada e estrada): soma as contagens de cada metricas.json
    (VP, FP, FN, píxeis, matrizes dos avisos) e recalcula as percentagens, como se fosse um só conjunto."""
    lidos = []
    for c in conjuntos:
        f = referencia.pasta(c) / "metricas.json"
        if not f.exists():
            sys.exit(f"Erro: {f} não existe (python offline/metricas_referencia.py {c}).")
        r = json.loads(f.read_text(encoding="utf-8"))
        if "brutos" not in r:
            sys.exit(f"Erro: {f} é antigo (sem as contagens); volta a correr: python offline/metricas_referencia.py {c}")
        lidos.append((c, r))
    md, res = resultados(nome, juntar_brutos([r["brutos"] for _, r in lidos]),
                         f"Gerado com `python offline/metricas_referencia.py {nome} --juntar {' '.join(conjuntos)}` "
                         f"(soma das contagens de cada conjunto, README 4.11).")
    md.insert(2, "## Resumo por conjunto\n\n" + _resumo(lidos + [(nome, res)])
              + "\nAs percentagens do total vêm da soma das contagens (VP, FP, FN, píxeis) e não da média das "
                "percentagens.\n")
    res["brutos"] = juntar_brutos([r["brutos"] for _, r in lidos])
    pasta = referencia.pasta(nome)
    pasta.mkdir(parents=True, exist_ok=True)
    texto = "\n".join(md)
    (pasta / "metricas.md").write_text(texto, encoding="utf-8")
    (pasta / "metricas.json").write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    print(texto)
    print(f"Guardado em: {pasta / 'metricas.md'} (e metricas.json)")


def main():
    ap = argparse.ArgumentParser(description="Métricas de desempenho face à referência marcada (README 4.11).")
    ap.add_argument("nome", help="nome do conjunto (docs/referencia/<nome>)")
    ap.add_argument("--sem-imagens", action="store_true", help="não gravar as imagens de comparação")
    ap.add_argument("--contexto-s", type=float, default=2.0,
                    help="segundos de vídeo (das duas câmaras, do bag) antes de cada imagem marcada por onde a "
                         "decisão passa antes dela, para os avisos (2; 0 = só a imagem marcada)")
    ap.add_argument("--figuras", type=int, default=0,
                    help="copiar N imagens de comparação para docs/img (as de maior desacordo nos objetos)")
    ap.add_argument("--juntar", nargs="+", metavar="CONJUNTO",
                    help="não processa: junta as métricas já calculadas destes conjuntos (somando as contagens) "
                         "e grava-as em docs/referencia/<nome>/ (p. ex. o geral a partir de autoestrada e estrada)")
    args = ap.parse_args()
    if args.juntar:
        return juntar(args.nome, args.juntar)

    amostra = referencia.ler_amostra(args.nome)
    if amostra is None:
        sys.exit(f"Erro: o conjunto '{args.nome}' não existe ({referencia.pasta(args.nome)}).")
    marcadas = [im for im in amostra["imagens"] if referencia.ficheiro_anotacao(args.nome, im["id"]).exists()]
    anot = {im["id"]: referencia.ler_anotacao(args.nome, im) for im in marcadas}
    usadas = [im for im in marcadas if not anot[im["id"]].get("ignorar")]
    if not usadas:
        sys.exit("Erro: nenhuma imagem marcada (python offline/anotar_referencia.py " + args.nome + ").")
    print(f"Conjunto {args.nome}: {len(amostra['imagens'])} imagens, {len(marcadas)} marcadas, "
          f"{len(marcadas) - len(usadas)} ignoradas, {len(usadas)} usadas.")

    proc = Processamento(args.contexto_s)
    destino_img = referencia.pasta_imagens(args.nome)
    obj = defaultdict(Counter)                     # (câmara|"total") -> {classe: vp/fp/fn}
    cat = defaultdict(Counter)
    classif = Counter()
    confusao_classes = Counter()
    lin = defaultdict(Counter)
    est = defaultdict(Counter)
    ious_est = defaultdict(list)
    conf_avisos = defaultdict(Counter)             # aviso -> {(marcado, processamento): n}
    n_contexto = []
    desacordo = []
    for n, im in enumerate(usadas, 1):
        a = anot[im["id"]]
        cam = im["camara"]
        cal = (amostra.get("calibracao") or {}).get(cam)
        img = referencia.imagem(amostra, im)
        if img is None:
            print(f"Aviso: {im['id']}: imagem em falta; ignorada.")
            continue
        h, w = img.shape[:2]
        caixas_d, lns_d, m_d, avisos_d = proc.correr(amostra, im, img, cal, amostra.get("corrigida", False))
        caixas_r, lns_r, m_r = referencia.caixas(a), referencia.linhas(a), referencia.mascara(a, w, h)
        print(f"\r  {n}/{len(usadas)}  {im['id']}", end="", flush=True)

        # objetos, por classe (mesma classe) e por categoria (veículo / peão / bicicleta / outros)
        pares = emparelhar(caixas_r, caixas_d, iou_caixas, IOU_OBJETOS, lambda r, d: r[4] == d[4])
        ok_r, ok_d = {i for i, _ in pares}, {j for _, j in pares}
        for chave in (cam, "total"):
            for i, r in enumerate(caixas_r):
                obj[chave][(r[4], "vp" if i in ok_r else "fn")] += 1
            for j, d in enumerate(caixas_d):
                if j not in ok_d:
                    obj[chave][(d[4], "fp")] += 1
        catg = lambda c: CATEGORIA.get(c[4], "sinalização")  # noqa: E731
        pares_c = emparelhar(caixas_r, caixas_d, iou_caixas, IOU_OBJETOS, lambda r, d: catg(r) == catg(d))
        okc_r, okc_d = {i for i, _ in pares_c}, {j for _, j in pares_c}
        for i, r in enumerate(caixas_r):
            cat["total"][(catg(r), "vp" if i in okc_r else "fn")] += 1
        for j, d in enumerate(caixas_d):
            if j not in okc_d:
                cat["total"][(catg(d), "fp")] += 1
        for i, j in emparelhar(caixas_r, caixas_d, iou_caixas, IOU_OBJETOS):
            certo = caixas_r[i][4] == caixas_d[j][4]
            classif["certas" if certo else "erradas"] += 1
            if not certo:
                confusao_classes[(caixas_r[i][4], caixas_d[j][4])] += 1
        desacordo.append((len(caixas_r) - len(ok_r) + len(caixas_d) - len(ok_d), im["id"]))

        # linhas (CULane)
        mr, md = mascaras_linhas(lns_r, w, h), mascaras_linhas(lns_d, w, h)
        pl = emparelhar(mr, md, iou_mascaras, IOU_LINHAS)
        for chave in (cam, "total"):
            lin[chave]["vp"] += len(pl)
            lin[chave]["fn"] += len(mr) - len(pl)
            lin[chave]["fp"] += len(md) - len(pl)

        # estrada (por píxel)
        m_d = m_d if m_d is not None else np.zeros((h, w), bool)
        for chave in (cam, "total"):
            est[chave]["vp"] += int(np.logical_and(m_r, m_d).sum())
            est[chave]["fp"] += int(np.logical_and(~m_r, m_d).sum())
            est[chave]["fn"] += int(np.logical_and(m_r, ~m_d).sum())
            if m_r.any() or m_d.any():
                ious_est[chave].append(iou_mascaras(m_r, m_d))

        # avisos (os marcados)
        if avisos_d is not None:
            n_contexto.append(avisos_d["contexto"])
            for chave, _, _ in referencia.AVISOS:
                if a.get(chave):
                    conf_avisos[chave][(a[chave], avisos_d.get(chave) or "SEM_INFORMACAO")] += 1

        if not args.sem_imagens:
            destino_img.mkdir(parents=True, exist_ok=True)
            orig = referencia.imagem(amostra, im)
            ref = desenho(orig, caixas_r, lns_r, m_r, "referência (à mão)")
            det = desenho(orig, caixas_d, lns_d, m_d, "processamento")
            o = visual.etiqueta_canto(orig.copy(), "original" + (" (corrigida)" if amostra.get("corrigida") else ""))
            cv2.imwrite(str(destino_img / f"{im['id']}_referencia.png"), ref)
            cv2.imwrite(str(destino_img / f"{im['id']}_processamento.png"), det)
            cv2.imwrite(str(destino_img / f"{im['id']}_comparacao.png"), visual.lado_a_lado([o, ref, det]))
    print()

    # --------------------------------------------------------------- resultados
    brutos = {"conjuntos": [args.nome], "imagens_usadas": len(usadas),
              "imagens_ignoradas": len(marcadas) - len(usadas), "contexto_s": args.contexto_s,
              "camaras": sorted({im["camara"] for im in usadas}), "bags": [b["nome"] for b in amostra["bags"]],
              "objetos": _contagens(obj), "categorias": _contagens(cat), "classificacao": dict(classif),
              "trocas": {f"{x}|{y}": v for (x, y), v in confusao_classes.items()},
              "linhas": {k: dict(v) for k, v in lin.items()}, "estrada": {k: dict(v) for k, v in est.items()},
              "ious_estrada": {k: list(v) for k, v in ious_est.items()}, "contexto": n_contexto,
              "avisos": _contagens(conf_avisos)}
    md, res = resultados(args.nome, brutos,
                         f"Gerado com `python offline/metricas_referencia.py {args.nome}` (README 4.11).")
    res["brutos"] = brutos

    # figuras
    if args.figuras and not args.sem_imagens:
        destino = caminhos.RAIZ / "docs" / "img"
        destino.mkdir(parents=True, exist_ok=True)
        md.append("\n## Exemplos (original | referência | processamento)\n")
        for _, id_ in sorted(desacordo, reverse=True)[:args.figuras]:
            nome = f"referencia_{args.nome}_{id_}.png"
            shutil.copy(destino_img / f"{id_}_comparacao.png", destino / nome)
            md.append(f"![{id_}](../../img/{nome})\n")
            print(f"Figura: docs/img/{nome}")

    texto = "\n".join(md)
    (referencia.pasta(args.nome) / "metricas.md").write_text(texto, encoding="utf-8")
    (referencia.pasta(args.nome) / "metricas.json").write_text(json.dumps(res, indent=2, ensure_ascii=False),
                                                                encoding="utf-8")
    print(texto)
    print(f"Guardado em: {referencia.pasta(args.nome) / 'metricas.md'} (e metricas.json)"
          + ("" if args.sem_imagens else f"; imagens em {destino_img}"))


if __name__ == "__main__":
    main()
