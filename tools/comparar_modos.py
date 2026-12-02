# -*- coding: utf-8 -*-
"""
comparar_modos.py - Comparação do online com o offline no mesmo pedaço de vídeo: frequência, latência,
tempo de cada modelo, imagens processadas, concordância das deteções e dos avisos, e atraso dos alertas.

    python tools/comparar_modos.py <sessão do online> <ensaio do offline> [--saida relatorio/comparacao_modos]

  <sessão do online>   uma reprodução gravada no Docker (data/g05_reproducao_<bag>_<data_hora>/) ou uma
                       sessão ao vivo com processamento (data/g05_camaras_<data_hora>/): o bag e o
                       resumo_online.json
  <ensaio do offline>  o ensaio do processar_bag.py no mesmo bag e no mesmo pedaço (data/offline/<bag>/<ensaio>/)

Os dois modos correm o mesmo código de deteção e de decisão (decisao.py) sobre as mesmas imagens (os mesmos
stamp_ns). A diferença: o offline processa todas as imagens, uma a uma; o online processa as que consegue em
tempo real (a mais recente de cada câmara) e salta as outras. Por isso:
  * as deteções de uma imagem processada pelos dois devem ser iguais (o mesmo modelo na mesma imagem);
  * os avisos podem diferir, porque dependem das imagens anteriores (seguimento dos objetos, tempo até
    contacto, memória da faixa ocupada, tipo de linha): com menos imagens, o online vê menos.

Gera em --saida:
  comparacao_modos.md / .json   as tabelas
  comparacao_modos_avisos.png   o estado de cada aviso no online e no offline, lado a lado no tempo
"""
import argparse
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RAIZ / "tools"), str(RAIZ / "src" / "va_g05")]
import figura_bag  # noqa: E402
from va_g05 import aviso_colisao, aviso_faixa, aviso_saida_faixa, registo  # noqa: E402

AVISOS = [("faixa", "esquerda", "Mudança de faixa (esq.)"), ("faixa", "direita", "Mudança de faixa (dir.)"),
          ("saida", "esquerda", "Saída de faixa (esq.)"), ("saida", "direita", "Saída de faixa (dir.)"),
          ("colisao", None, "Colisão")]
TOPICO = {"faixa": "aviso_faixa", "saida": "aviso_saida_faixa", "colisao": "aviso_colisao"}
ALERTA = {"faixa": {"OCUPADA"}, "saida": {"A_APROXIMAR", "PERTO", "A_PISAR"}, "colisao": {"AVISO", "PERIGO"}}


def pct(v):
    return "—" if v is None else f"{100 * v:.1f} %"


def tabela(cab, linhas):
    return ("| " + " | ".join(cab) + " |\n|" + "---|" * len(cab) + "\n"
            + "".join("| " + " | ".join(str(c) for c in ln) + " |\n" for ln in linhas))


def estat(v):
    v = np.asarray([x for x in v if x is not None], dtype=float)
    if not len(v):
        return None
    return {"n": int(len(v)), "media": float(v.mean()), "mediana": float(np.median(v)),
            "p95": float(np.percentile(v, 95)), "maximo": float(v.max())}


def txt(e, k="mediana"):
    return "—" if not e else f"{e['media']:.0f} / {e['mediana']:.0f} / {e['p95']:.0f}"


# --------------------------------------------------------------------------- leitura
def ler_modo(fonte, grupo):
    """Deteções (por câmara e stamp) e avisos (por stamp) de uma fonte (figura_bag.Fonte)."""
    det = defaultdict(dict)
    av = defaultdict(dict)                  # aviso -> {stamp: dados}
    topicos = [registo.topico_deteccoes(c) for c in fonte.cams] + [f"/{grupo}/{t}" for t in TOPICO.values()]
    for m in fonte.mensagens(topicos):
        try:
            d = json.loads(m.ros_msg.data)
        except ValueError:
            continue
        if m.channel.topic.endswith("/processamento/dados_deteccoes"):
            det[registo.camara_do_topico(m.channel.topic)][d.get("stamp_ns", m.log_time_ns)] = d
        else:
            nome = next(k for k, t in TOPICO.items() if m.channel.topic.endswith("/" + t))
            av[nome][d.get("stamp_ns", m.log_time_ns)] = d
    return det, av


def estado(d, aviso, lado):
    if d is None:
        return None
    return (d.get(lado) or {}).get("estado") if lado else d.get("estado")


def episodios(av, aviso, lado, inicio):
    """Inícios (s) dos episódios de alerta (estado de alerta depois de um estado sem alerta)."""
    res, antes = [], False
    for t in sorted(av[aviso]):
        e = estado(av[aviso][t], aviso, lado) in ALERTA[aviso]
        if e and not antes:
            res.append((t - inicio) / 1e9)
        antes = e
    return res


# --------------------------------------------------------------------------- comparação
def comparar(on, off, resumo_on, ensaio_off, inicio, grupo):
    det_on, av_on = on
    det_off, av_off = off
    res = {"camaras": {}, "avisos": {}, "deteccoes": {}, "alertas": {}}
    md = []

    # 1. frequência e latência
    proc_off = (ensaio_off or {}).get("processamento") or {}
    desemp_on = (resumo_on or {}).get("desempenho") or {}
    linhas = []
    for c in sorted(set(det_on) | set(det_off)):
        don, doff = det_on.get(c, {}), det_off.get(c, {})
        stamps_off = sorted(doff)
        # tempo com vídeo: sem os intervalos entre trechos gravados (mais de 1 s sem imagens)
        saltos = [b - a for a, b in zip(stamps_off, stamps_off[1:])]
        dur = sum(x for x in saltos if x <= 10**9) / 1e9 if saltos else None
        d_on = desemp_on.get(c) or {}
        lat_on = estat([d.get("latencia_ms") for d in don.values()])
        tot_on = estat([(d.get("tempos_ms") or {}).get("total") for d in don.values()])
        tot_off = estat([(d.get("tempos_ms") or {}).get("total") for d in doff.values()])
        comuns = set(don) & set(doff)
        r = {"imagens_video": len(doff), "processadas_online": len(don),
             "fracao_online": len(comuns) / len(doff) if doff else None,
             "frequencia_video_hz": (len(doff) - 1) / dur if dur else None,
             "frequencia_online_hz": (len(don) - 1) / dur if dur and don else None,
             "processadas_por_segundo_online": d_on.get("processadas_por_segundo"),
             "latencia_online_ms": lat_on, "tempo_online_ms": tot_on, "tempo_offline_ms": tot_off}
        res["camaras"][c] = r
        linhas.append([c, len(doff), len(don), pct(r["fracao_online"]),
                       f"{r['frequencia_video_hz']:.1f}" if r["frequencia_video_hz"] else "—",
                       f"{r['frequencia_online_hz']:.1f}" if r["frequencia_online_hz"] else "—",
                       txt(tot_off), txt(tot_on), txt(lat_on)])
    md.append("## Frequência, tempo e latência por câmara\n")
    md.append(tabela(["Câmara", "Imagens do vídeo (offline: todas)", "Processadas no online", "Fração",
                      "Vídeo (img/s)", "Online (img/s)", "Offline: tempo por imagem, média / mediana / p95 (ms)",
                      "Online: tempo por imagem (ms)", "Online: latência (ms)"], linhas))
    md.append("\nTempo por imagem: da imagem recebida às deteções e aos avisos. Latência (só no online): da "
              "chegada da imagem até as deteções e os avisos serem publicados (o tempo por imagem mais a espera "
              "na fila).\n")

    t_on = (resumo_on or {}).get("tempo_medio_ms") or {}
    t_off = proc_off.get("tempo_medio_ms") or {}
    nomes = [("objetos", "Objetos (YOLO)"), ("linhas", "Linhas (CLRNet)"), ("estrada", "Estrada (YOLOP)"),
             ("decisao", "Decisão local (grelha e avisos)"), ("total", "Total por imagem")]
    md.append("\n## Tempo médio de cada passo (ms)\n")
    md.append(tabela(["Passo", "Offline", "Online"],
                     [[n, t_off.get(k, "—"), t_on.get("grelha" if k == "decisao" else k, "—")] for k, n in nomes]))
    res["tempos_ms"] = {"offline": t_off, "online": t_on}
    disp = {k: v.get("dispositivo") for k, v in ((resumo_on or {}).get("modelos") or {}).items()}
    md.append(f"\nOnline: {', '.join(f'{k} {v}' for k, v in disp.items()) or '—'}; com janela: "
              f"{(resumo_on or {}).get('com_interface')}. Offline: "
              + "".join(f"{k} {v}, " for k, v in (((ensaio_off or {}).get("modelos") or {}).get("dispositivo") or {}).items())
              + f"com janela: {proc_off.get('com_interface')}; "
              f"{proc_off.get('imagens_por_segundo_real', '—')} imagens/s reais (todas as imagens, as duas câmaras).\n")

    # 2. deteções nas mesmas imagens
    linhas = []
    for c in sorted(det_on):
        comuns = sorted(set(det_on[c]) & set(det_off.get(c, {})))
        iguais_obj = sum(len(det_on[c][t]["objetos"]) == len(det_off[c][t]["objetos"]) for t in comuns)
        iguais_lin = sum(len(det_on[c][t]["linhas"]) == len(det_off[c][t]["linhas"]) for t in comuns)
        dif_est = [abs(det_on[c][t].get("estrada_percentagem", 0) - det_off[c][t].get("estrada_percentagem", 0))
                   for t in comuns]
        r = {"imagens": len(comuns), "mesmo_n_objetos": iguais_obj / len(comuns) if comuns else None,
             "mesmo_n_linhas": iguais_lin / len(comuns) if comuns else None,
             "dif_estrada_media": float(np.mean(dif_est)) if dif_est else None}
        res["deteccoes"][c] = r
        linhas.append([c, len(comuns), pct(r["mesmo_n_objetos"]), pct(r["mesmo_n_linhas"]),
                       f"{100 * r['dif_estrada_media']:.2f} pp" if r["dif_estrada_media"] is not None else "—"])
    md.append("\n## Deteções nas imagens processadas pelos dois\n")
    md.append(tabela(["Câmara", "Imagens", "Mesmo nº de objetos", "Mesmo nº de linhas",
                      "Diferença média da área circulável"], linhas))

    # 3. avisos nas mesmas imagens
    linhas = []
    for aviso, lado, nome in AVISOS:
        comuns = sorted(set(av_on[aviso]) & set(av_off[aviso]))
        pares = [(estado(av_off[aviso][t], aviso, lado), estado(av_on[aviso][t], aviso, lado)) for t in comuns]
        iguais = sum(a == b for a, b in pares)
        al_off = sum(a in ALERTA[aviso] for a, _ in pares)
        al_on = sum(b in ALERTA[aviso] for _, b in pares)
        trocas = Counter(f"{a} → {b}" for a, b in pares if a != b).most_common(3)
        ep_off = episodios(av_off, aviso, lado, inicio)
        ep_on = episodios(av_on, aviso, lado, inicio)
        atrasos, falhados = [], 0
        for t in ep_off:                         # cada alerta do offline: o início no online (até 3 s depois)
            prox = [x - t for x in ep_on if -1.0 <= x - t <= 3.0]
            if prox:
                atrasos.append(min(prox, key=abs))
            else:
                falhados += 1
        r = {"imagens": len(comuns), "concordancia": iguais / len(comuns) if comuns else None,
             "imagens_em_alerta_offline": al_off, "imagens_em_alerta_online": al_on,
             "trocas": dict(trocas), "episodios_offline": len(ep_off), "episodios_online": len(ep_on),
             "atraso_s": estat(atrasos), "episodios_sem_par_online": falhados}
        res["avisos"][nome] = r
        linhas.append([nome, len(comuns), pct(r["concordancia"]), f"{al_off} / {al_on}",
                       f"{len(ep_off)} / {len(ep_on)}",
                       "—" if not atrasos else f"{np.mean(atrasos):+.2f} s (mediana {np.median(atrasos):+.2f} s)",
                       falhados, ", ".join(f"{k} ×{v}" for k, v in trocas) or "—"])
    md.append("\n## Avisos nas imagens processadas pelos dois\n")
    md.append(tabela(["Aviso", "Imagens", "Mesmo estado", "Imagens em alerta (offline / online)",
                      "Alertas (episódios, offline / online)", "Atraso do início do alerta no online",
                      "Alertas do offline sem par no online", "Diferenças mais comuns (offline → online)"], linhas))
    md.append("\nAlerta: OCUPADA (mudança de faixa), A APROXIMAR / PERTO / A PISAR (saída de faixa), AVISO / "
              "PERIGO (colisão). Atraso: para cada alerta do offline, o início do mesmo alerta no online (entre "
              "1 s antes e 3 s depois); positivo = o online avisa mais tarde.\n")
    return "\n".join(md), res


def figura(av_on, av_off, inicio, destino, titulo):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    filas = []
    for aviso, lado, nome in AVISOS:
        for modo, av in (("offline", av_off), ("online", av_on)):
            pts = [((t - inicio) / 1e9, estado(av[aviso][t], aviso, lado)) for t in sorted(av[aviso])]
            if pts:
                filas.append((f"{nome}: {modo}", pts))
    if not filas:
        print("Sem avisos para a figura.")
        return
    fig, ax = plt.subplots(figsize=(12, 0.42 * len(filas) + 1.6))
    vistos = set()
    for i, (nome, pts) in enumerate(filas):
        for (t0, e), (t1, _) in zip(pts, pts[1:] + [(pts[-1][0] + 0.05, None)]):
            t1 = t0 + 0.5 if t1 - t0 > 2.0 else t1
            ax.barh(i, t1 - t0, left=t0, height=0.7, color=figura_bag.COR_ESTADO.get(e, "#6B7280"), linewidth=0)
            vistos.add(e)
        if i % 2:
            ax.axhline(i + 0.5, color="#9CA3AF", lw=0.6)
    ax.set_yticks(range(len(filas)), [n for n, _ in filas], fontsize=8)
    ax.invert_yaxis()
    ax.set_xlabel("tempo desde o início da sessão (s)")
    ax.set_title(titulo)
    ax.legend(handles=[Patch(color=figura_bag.COR_ESTADO.get(e, "#6B7280"), label=str(e).replace("_", " "))
                       for e in sorted(vistos, key=str)], loc="upper center", bbox_to_anchor=(0.5, -0.12 if len(filas) > 6 else -0.3),
              ncol=7, fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(destino, dpi=130)
    plt.close(fig)
    print(f"Figura: {destino}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("online", help="sessão do online com processamento (pasta com o bag e o resumo_online.json)")
    ap.add_argument("offline", help="ensaio do offline (pasta com o ensaio.json e o deteccoes.mcap)")
    ap.add_argument("--grupo", default="g05")
    ap.add_argument("--saida", default="docs/img", help="pasta dos resultados (docs/img)")
    a = ap.parse_args()
    f_on = figura_bag.Fonte(a.online)
    f_off = figura_bag.Fonte(a.offline)
    if f_on.tipo != "online" or f_off.tipo != "offline":
        raise SystemExit("Erro: indique primeiro a sessão do online e depois o ensaio do offline.")
    pasta_on = Path(a.online) if Path(a.online).is_dir() else Path(a.online).parent
    resumo_on = (json.loads((pasta_on / "resumo_online.json").read_text(encoding="utf-8"))
                 if (pasta_on / "resumo_online.json").exists() else None)
    inicio = f_off.inicio_ns or f_on.inicio_ns
    on, off = ler_modo(f_on, a.grupo), ler_modo(f_off, a.grupo)
    # só o pedaço comum (o online pode ter mais ou menos do que o offline)
    t0 = max(min((t for d in on[0].values() for t in d), default=0), min((t for d in off[0].values() for t in d), default=0))
    t1 = min(max((t for d in on[0].values() for t in d), default=0), max((t for d in off[0].values() for t in d), default=0))
    for det, av in (on, off):
        for c in det:
            det[c] = {t: d for t, d in det[c].items() if t0 <= t <= t1}
        for k in av:
            av[k] = {t: d for t, d in av[k].items() if t0 <= t <= t1}
    md, res = comparar(on, off, resumo_on, f_off.ensaio, inicio, a.grupo)
    cab = (f"# Online vs offline: {f_on.nome} e {f_off.nome}\n\n"
           f"Pedaço comum: {(t0 - inicio) / 1e9:.1f} s a {(t1 - inicio) / 1e9:.1f} s desde o início da sessão. "
           f"Online: {(resumo_on or {}).get('modo', '?')}. Gerado com `python tools/comparar_modos.py`.\n")
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)
    (saida / "comparacao_modos.md").write_text(cab + "\n" + md, encoding="utf-8")
    (saida / "comparacao_modos.json").write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    figura(on[1], off[1], inicio, saida / "comparacao_modos_avisos.png", "Avisos: offline (todas as imagens) e online")
    print(cab + "\n" + md)
    print(f"Guardado em: {saida}")


if __name__ == "__main__":
    main()
