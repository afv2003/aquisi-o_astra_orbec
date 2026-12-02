# -*- coding: utf-8 -*-
"""
figura_bag.py - Figuras, GIF e métricas para o relatório e a apresentação, a partir de um bag do online
(sem ROS). Adaptado do tools/figura_bag.py do modelo da aula 10 (va-projeto-g00) para o G5: em vez da
grelha de um LiDAR, os avisos das câmaras laterais.

    (no venv do offline, com o requirements.txt; num venv que já existia: pip install matplotlib)
    python tools/figura_bag.py data/g05_camaras_<data_hora>
    python tools/figura_bag.py data/g05_camaras_<data_hora> --gif docs/img/demo.gif
    python tools/figura_bag.py data/g05_camaras_<data_hora> --mp4 docs/img/demo.mp4   (vídeo para a apresentação)
    python tools/figura_bag.py data/g05_camaras_<data_hora> --instantes 4 --saida docs/img
    python tools/figura_bag.py data/g05_reproducao_<bag>_<data_hora>            uma reprodução no Docker
    python tools/figura_bag.py data/offline/<bag>/<ensaio>                        um ensaio do offline

Lê uma sessão do online com processamento (ao vivo ou reprodução: o bag tem as imagens, as deteções e
os avisos) ou um ensaio do offline (processar_bag.py: as deteções, os avisos e a grelha estão no
registo, nos mesmos tópicos do online, e as imagens no bag original, procurado em data/ se o caminho
do ensaio.json não existir; --video para o indicar).

Gera, em --saida (por omissão docs/img/), com o nome do bag (ou do ensaio):
  <bag>_avisos.png      estado de cada aviso ao longo do tempo (mudança de faixa e saída de faixa por
                        lado, colisão e planeador A*), com os trechos gravados
  <bag>_frequencia.png  imagens processadas por segundo e tempo de cada imagem ao longo do tempo, por
                        câmara (e, no online, a latência: da chegada da imagem à publicação dos avisos)
  <bag>_instantes.png   o ecrã do online (câmaras com as deteções, vista de cima e coluna dos avisos) em
                        alguns instantes, escolhidos pelos avisos mais graves
  --gif <ficheiro>      o mesmo ecrã animado, ao longo dos trechos (leve, 4 imagens/s, 960 px)
  --mp4 <ficheiro>      o mesmo ecrã em vídeo H.264, fluido (30 imagens/s), ao ritmo real e em tamanho real
                        (até 1920 px); os intervalos entre trechos são saltados. Precisa do imageio-ffmpeg
                        (no requirements.txt); sem ele, grava em MPEG-4 pelo OpenCV (pode não abrir no PowerPoint)
e escreve no terminal tabelas (Markdown) de métricas para o README: frequência dos tópicos, imagens
processadas por segundo, tempo e latência de cada imagem e percentagem do tempo em cada estado de cada aviso.

O ecrã é refeito com o painel.py a partir do que ficou gravado (imagens em JPEG, deteções, grelha e
avisos), exatamente como o visualizador do online o mostrou (com o src/va_g05/config/, encontrado sozinho).
"""
import argparse
import heapq
import json
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "va_g05"))   # biblioteca comum (pacote va_g05)
from va_g05 import aviso_colisao      # noqa: E402
from va_g05 import caminhos           # noqa: E402
from va_g05 import aviso_faixa        # noqa: E402
from va_g05 import aviso_saida_faixa  # noqa: E402
from va_g05 import geometria          # noqa: E402
from va_g05 import grelha_local       # noqa: E402
from va_g05 import leitura_bag        # noqa: E402
from va_g05 import painel             # noqa: E402
from va_g05 import registo            # noqa: E402
from va_g05 import visual             # noqa: E402

ORDEM = {"colisao": ["LIVRE", "ATENCAO", "AVISO", "PERIGO"],
         "faixa": ["LIVRE", "SEM_FAIXA", "SEM_INFORMACAO", "OCUPADA"],
         "saida": ["SEM_LINHA", "OK", "A_APROXIMAR", "PERTO", "A_PISAR"]}
COR_ESTADO = {"LIVRE": "#22C55E", "OK": "#22C55E", "OCUPADA": "#EF4444", "PERIGO": "#EF4444",
              "A_PISAR": "#EF4444", "AVISO": "#F97316", "PERTO": "#F97316", "ATENCAO": "#FACC15",
              "A_APROXIMAR": "#FACC15", "SEM_FAIXA": "#FB923C", "SEM_INFORMACAO": "#9CA3AF",
              "SEM_LINHA": "#9CA3AF", "DESVIO": "#F97316", "BLOQUEADO": "#EF4444"}


class Fonte:
    """
    De onde vêm as mensagens: uma sessão do online (um bag com tudo) ou um ensaio do offline (deteções,
    avisos e grelha no deteccoes.mcap do registo; as imagens no bag original, só nos trechos do ensaio).
    """

    def __init__(self, caminho, video=None):
        p = Path(caminho)
        pasta = p if p.is_dir() else p.parent
        self.ensaio = registo.ler_ensaio(pasta) if (pasta / "ensaio.json").exists() else None
        if self.ensaio is None:                   # online (ao vivo ou reprodução)
            bag = next(iter(sorted(p.glob("*.mcap"))), None) if p.is_dir() else p
            if bag is None:
                raise SystemExit(f"Erro: '{caminho}' não tem nenhum .mcap.")
            erro = leitura_bag.verificar_mcap(bag)
            if erro:
                raise SystemExit(f"Erro: {erro}")
            self.tipo, self.nome, self.registo, self.video = "online", bag.stem, bag, bag
            self.inicio_ns = leitura_bag.intervalo_do_bag(bag)[0]
            self.cams = leitura_bag.camaras_no_bag(leitura_bag.topicos_do_bag(bag))
            self.trechos = None                   # lidos de /processamento/trechos
            self.intervalos = None
            return
        self.tipo = "offline"
        self.registo = pasta / self.ensaio.get("ficheiro_deteccoes", "deteccoes.mcap")
        info = self.ensaio.get("bag") or {}
        self.nome = f"{Path(info.get('nome') or 'bag').stem}_offline_{pasta.name}"
        self.video = Path(video) if video else encontrar_bag(info)
        if self.video is None:
            print(f"Aviso: o bag original ({info.get('nome')}) não foi encontrado (nem em data/); sem os ecrãs "
                  "(use --video <bag>).")
        self.inicio_ns = info.get("inicio_ns")
        self.cams = {str(c["camara"]): c.get("topico_imagem") for c in registo.camaras_do_ensaio(self.ensaio)
                     if c.get("topico_imagem")}
        ts = self.ensaio.get("trechos") or []
        self.inicio_ns = self.inicio_ns or min((t["inicio_ns"] for t in ts), default=0)
        # um trecho pedido (--trechos) pode atravessar um intervalo sem vídeo (entre dois trechos gravados no
        # online): divide-se onde as imagens param mais de 1 s, para a frequência e as figuras não o contarem
        partes = tempo_com_imagens(sorted({t for d in registo.ler_deteccoes(self.registo).values() for t in d}))
        self.intervalos, self.trechos = [], []
        for t in ts:
            for a, b in partes:
                a, b = max(a, t["inicio_ns"]), min(b, t["fim_ns"])
                if a < b:
                    self.intervalos.append((a, b))
                    self.trechos.append((t["n"], (a - self.inicio_ns) / 1e9, (b - self.inicio_ns) / 1e9))

    def mensagens(self, topicos):
        """As mensagens destes tópicos, por ordem do instante (as imagens antes das deteções da mesma)."""
        if self.tipo == "online":
            yield from leitura_bag.ler_mensagens(self.registo, topicos, leitura_bag.bag_tem_indice(self.registo))
            return
        imagens = [t for t in topicos if t in set(self.cams.values())]
        outros = [t for t in topicos if t not in imagens]
        fontes = []
        if imagens and self.video is not None:
            indice = leitura_bag.bag_tem_indice(self.video)
            fontes.append((m for a, b in self.intervalos
                           for m in leitura_bag.ler_mensagens(self.video, imagens, indice, a, b)))
        if outros:
            fontes.append(leitura_bag.ler_mensagens(self.registo, outros, leitura_bag.bag_tem_indice(self.registo)))
        yield from heapq.merge(*fontes, key=lambda m: m.log_time_ns)


def tempo_com_imagens(stamps, salto_ns=10**9):
    """Os intervalos [a, b] (ns) com imagens: corta onde passa mais de salto_ns sem nenhuma."""
    partes = []
    for t in stamps:
        if partes and t - partes[-1][1] <= salto_ns:
            partes[-1][1] = t
        else:
            partes.append([t, t])
    return [(a, b) for a, b in partes]


def encontrar_bag(info):
    """O bag original de um ensaio: o caminho do ensaio.json, ou um com o mesmo nome em data/."""
    f = info.get("ficheiro")
    if f and Path(f).exists():
        return Path(f)
    nome = info.get("nome") or (Path(f).name if f else None)
    if not nome:
        return None
    return next(iter(sorted(caminhos.DADOS.rglob(Path(nome.replace("\\", "/")).name))), None)


def ler(fonte, grupo):
    """Lê os avisos, o planeador e os trechos (do bag do online ou do registo do offline)."""
    t = {"faixa": f"/{grupo}/aviso_faixa", "saida": f"/{grupo}/aviso_saida_faixa",
         "colisao": f"/{grupo}/aviso_colisao", "planeador": f"/{grupo}/estado", "trechos": "/processamento/trechos"}
    inicio = fonte.inicio_ns
    series = defaultdict(list)      # nome -> [(t_s, estado)]
    trechos, abertos = list(fonte.trechos or []), {}
    for m in fonte.mensagens(list(t.values())):
        inicio = inicio or m.log_time_ns
        ts = (m.log_time_ns - inicio) / 1e9
        if m.channel.topic == t["planeador"]:
            series["Planeador A*"].append((ts, (m.ros_msg.data.split() or ["?"])[0]))
            continue
        try:
            d = json.loads(m.ros_msg.data)
        except ValueError:
            continue
        if m.channel.topic == t["trechos"]:
            if d.get("evento") == "inicio":
                abertos[d["trecho"]] = (d["stamp_ns"] - inicio) / 1e9
            elif d.get("evento") == "fim" and d.get("trecho") in abertos:
                trechos.append((d["trecho"], abertos.pop(d["trecho"]), (d["stamp_ns"] - inicio) / 1e9))
        elif m.channel.topic == t["colisao"]:
            series["Colisão"].append((ts, d.get("estado", "LIVRE")))
        else:
            nome = "Mudança" if m.channel.topic == t["faixa"] else "Saída"
            for lado in aviso_faixa.LADOS:
                if lado in d:
                    series[f"{nome} ({lado[:3]}.)"].append((ts, d[lado]["estado"]))
    return series, trechos, inicio or 0


def ler_tempos(fonte):
    """Por câmara: [(t_s, tempo total ms, latência ms ou None)] de cada imagem processada (deteções)."""
    res = defaultdict(list)
    topicos = [registo.topico_deteccoes(c) for c in fonte.cams]
    for m in fonte.mensagens(topicos):
        try:
            d = json.loads(m.ros_msg.data)
        except ValueError:
            continue
        tm = d.get("tempos_ms") or {}
        res[registo.camara_do_topico(m.channel.topic)].append(
            ((m.log_time_ns - fonte.inicio_ns) / 1e9, tm.get("total"), d.get("latencia_ms")))
    return res


def figura_tempos(tempos, trechos, destino, titulo, tipo):
    """Imagens processadas por segundo (janelas de 1 s) e tempo / latência de cada imagem, por câmara."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if not any(v for v in tempos.values()):
        print("Sem deteções com tempos (gravado antes desta versão?): sem a figura da frequência.")
        return
    cores = {"5": "#2563EB", "8": "#DC2626"}
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 5.6), sharex=True)
    for _, a, b in trechos:
        for ax in (a1, a2):
            ax.axvspan(a, b, color="#F3F4F6", zorder=0)
    for c, v in sorted(tempos.items()):
        t = np.array([x[0] for x in v])
        if not len(t):
            continue
        # janelas de 1 s inteiras dentro de cada trecho (as de fora ou a meio de um corte contariam menos);
        # a linha interrompe-se entre trechos
        xs, ys = [], []
        for _, ta, tb in (trechos or [(None, float(t.min()), float(t.max()))]):
            bordas = np.arange(ta, tb - 1 + 1e-9, 1.0)
            if len(bordas) < 2:
                continue
            n, _ = np.histogram(t, np.append(bordas, bordas[-1] + 1))
            xs += list(bordas + 0.5) + [np.nan]
            ys += list(n) + [np.nan]
        a1.plot(xs, ys, ".-", ms=3, lw=1, color=cores.get(c), label=f"câmara {c}")
        tot = np.array([x[1] if x[1] is not None else np.nan for x in v], dtype=float)
        a2.plot(t, tot, ".", ms=2, color=cores.get(c), alpha=0.6, label=f"câmara {c}: tempo de processamento")
        lat = np.array([x[2] if x[2] is not None else np.nan for x in v], dtype=float)
        if np.isfinite(lat).any():
            a2.plot(t, lat, "x", ms=2.5, color=cores.get(c), alpha=0.5, label=f"câmara {c}: latência")
    a1.set_ylabel("imagens processadas\npor segundo")
    a1.legend(fontsize=8, ncol=2, frameon=False)
    a1.set_title(titulo)
    a2.set_ylabel("ms por imagem")
    a2.set_xlabel("tempo desde o início da sessão (s)" + ("; o offline processa todas as imagens, por isso a "
                                                          "frequência é a da gravação" if tipo == "offline" else ""))
    a2.legend(fontsize=8, ncol=2, frameon=False)
    fig.tight_layout()
    fig.savefig(destino, dpi=130)
    plt.close(fig)
    print(f"Figura: {destino}")


def tabela_tempos(tempos, trechos):
    dur = sum(b - a for _, a, b in trechos) or None
    print("\n| Câmara | Imagens processadas | Por segundo (nos trechos) | Tempo por imagem: média / mediana / p95 (ms) "
          "| Latência: média / p95 (ms) |\n|---|---|---|---|---|")
    for c, v in sorted(tempos.items()):
        tot = np.array([x[1] for x in v if x[1] is not None], dtype=float)
        lat = np.array([x[2] for x in v if x[2] is not None], dtype=float)
        f = f"{len(v) / dur:.1f}" if dur else "—"
        tt = (f"{tot.mean():.0f} / {np.median(tot):.0f} / {np.percentile(tot, 95):.0f}" if len(tot) else "—")
        ll = f"{lat.mean():.0f} / {np.percentile(lat, 95):.0f}" if len(lat) else "—"
        print(f"| {c} | {len(v)} | {f} | {tt} | {ll} |")


def figura_avisos(series, trechos, destino, titulo):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    nomes = [n for n in ("Mudança (esq.)", "Mudança (dir.)", "Saída (esq.)", "Saída (dir.)", "Colisão",
                         "Planeador A*") if series.get(n)]
    if not nomes:
        print("O bag não tem avisos gravados (gravado antes dos avisos, ou sem processamento).")
        return
    fim = max(v[-1][0] for v in series.values()) + 0.5
    fig, ax = plt.subplots(figsize=(12, 0.55 * len(nomes) + 1.6))
    for _, a, b in trechos:
        ax.axvspan(a, b, color="#E5E7EB", zorder=0)
    vistos = set()
    for i, nome in enumerate(nomes):
        pts = series[nome]
        for (t0, e), (t1, _) in zip(pts, pts[1:] + [(min(pts[-1][0] + 0.5, fim), None)]):
            if t1 - t0 > 2.0:               # intervalo entre trechos (nada gravado)
                t1 = t0 + 0.5
            ax.barh(i, t1 - t0, left=t0, height=0.6, color=COR_ESTADO.get(e, "#6B7280"), linewidth=0)
            vistos.add(e)
    ax.set_yticks(range(len(nomes)), nomes)
    ax.invert_yaxis()
    ax.set_xlabel("tempo desde o início da sessão (s); a cinzento, os trechos gravados")
    ax.set_title(titulo)
    ax.legend(handles=[Patch(color=COR_ESTADO.get(e, "#6B7280"), label=e.replace("_", " ")) for e in sorted(vistos)],
              loc="upper center", bbox_to_anchor=(0.5, -0.32 if len(nomes) > 3 else -0.5), ncol=6, fontsize=8,
              frameon=False)
    fig.tight_layout()
    fig.savefig(destino, dpi=130)
    plt.close(fig)
    print(f"Figura: {destino}")


class Ecra:
    """Refaz o ecrã do visualizador do online a partir das mensagens gravadas."""

    def __init__(self, bag, grupo, camaras, origem="online (gravado)"):
        self.montagem = geometria.carregar_montagem()
        self.grelha = grelha_local.GrelhaLocal(self.montagem) if self.montagem else None
        self.p_faixa = aviso_faixa.parametros(self.montagem)
        self.camaras = camaras
        self.calib = {c: leitura_bag.carregar_calibracao_yaml(caminhos.calibracao(c))
                      for c in camaras if caminhos.calibracao(c).exists()}
        self.corretor = {c: leitura_bag.CorretorDistorcao(v) for c, v in self.calib.items()}
        self.imagens = {c: {} for c in camaras}
        self.ecra = {c: None for c in camaras}
        self.linhas_chao, self.geos = {}, {}
        self.g = self.faixa = self.saida = self.colisao = self.planeador = None
        self.objetos = {}
        self.t0 = None
        self.origem = origem

    def mensagem(self, m, topico_cam, grupo):
        """Junta uma mensagem; devolve True quando uma câmara foi redesenhada."""
        top = m.channel.topic
        self.t0 = self.t0 or m.log_time_ns
        if top in topico_cam:
            c = topico_cam[top]
            self.imagens[c][m.log_time_ns] = m.ros_msg
            for t in [t for t in self.imagens[c] if t < m.log_time_ns - 3e9]:
                del self.imagens[c][t]
            return False
        if top == f"/{grupo}/grelha_local":
            g = m.ros_msg
            self.g = np.asarray(g.data, dtype=np.int8).reshape(int(g.info.height), int(g.info.width))
            return False
        if top == f"/{grupo}/estado":
            self.planeador = m.ros_msg.data
            return False
        try:
            d = json.loads(m.ros_msg.data)
        except ValueError:
            return False
        if top == f"/{grupo}/aviso_faixa":
            self.faixa = {k: v for k, v in d.items() if k in aviso_faixa.LADOS}
        elif top == f"/{grupo}/aviso_saida_faixa":
            self.saida = d
        elif top == f"/{grupo}/aviso_colisao":
            self.colisao = d
            for o in d.get("objetos", []):
                self.objetos[(str(o.get("camara")), o.get("stamp_ns"))] = [
                    x for x in d["objetos"] if str(x.get("camara")) == str(o.get("camara"))]
        elif top.endswith("/processamento/dados_deteccoes"):
            c = registo.camara_do_topico(top)
            img = self.imagens.get(c, {}).get(d.get("stamp_ns"))
            if img is None:
                return False
            frame = leitura_bag.imagem_bgr(img)
            corrigida = bool(d.get("corrigida")) and c in self.corretor
            if corrigida:
                frame = self.corretor[c](frame)
            h, w = frame.shape[:2]
            caixas, linhas, mascara = painel.deteccoes_de_json(d, w, h)
            valores = painel.valores(caixas, linhas, d.get("estrada_percentagem", 0.0))
            info = {"tempo": (d["stamp_ns"] - self.t0) / 1e9, "total": 0,
                    "subtitulo": f"Câmara {c}  ·  {self.origem}  ·  " + ("corrigida" if corrigida else "original"),
                    "cor_subtitulo": "#9CA3AF",
                    "modelos": [(k, painel.NOME_MODELO[k], valores[k], None, True, True) for k in painel.MODELOS],
                    "rodape": "refeito do bag (tools/figura_bag.py)"}
            self.ecra[c] = painel.camara(frame, caixas, linhas, mascara, info)
            painel.desenhar_alertas(self.ecra[c], self.objetos.get((c, d["stamp_ns"]), []), c, d["stamp_ns"])
            if self.grelha is not None and c in self.calib and c in self.montagem["camaras"]:
                k = geometria.matriz_intrinseca(self.calib[c], w, h, corrigida)
                self.linhas_chao[c] = self.grelha.linhas_no_chao(c, k, linhas)
                self.geos[c] = self.grelha.geometria(c, k)[0]
            return True
        return False

    def imagem(self):
        juntas = painel.juntar(self.camaras, self.ecra)
        if juntas is None:
            return None
        partes = [juntas]
        if self.grelha is not None and self.g is not None and self.g.shape == (self.grelha.altura, self.grelha.largura):
            partes.append(painel.vista_de_cima(self.grelha, self.g, juntas.shape[0], self.linhas_chao, self.geos,
                                               self.faixa, self.p_faixa,
                                               f"A*: {self.planeador}" if self.planeador else None, self.colisao))
            partes.append(painel.quadro_avisos(juntas.shape[0], self.faixa, self.saida, self.colisao,
                                               self.planeador or ""))
        return visual.lado_a_lado(partes)


def gravidade(e):
    """Pontuação de um ecrã (para escolher os instantes mais interessantes)."""
    p = aviso_colisao.NIVEL.get((e.colisao or {}).get("estado", "LIVRE"), 0) * 10
    p += sum(4 for v in (e.faixa or {}).values() if v.get("estado") == "OCUPADA")
    p += sum(aviso_saida_faixa.ORDEM.get(v.get("estado"), 0) for k, v in (e.saida or {}).items()
             if k in aviso_saida_faixa.LADOS)
    return p


def ecras(fonte, grupo, instantes, gif, largura_gif, fps_gif, mp4=None):
    cams = fonte.cams
    camaras = visual.ordenar_camaras(cams)
    topico_cam = {t: c for c, t in cams.items()}
    e = Ecra(fonte.video, grupo, camaras, "online (gravado)" if fonte.tipo == "online" else "offline (registo)")
    e.t0 = fonte.inicio_ns
    lidos = list(topico_cam) + [registo.topico_deteccoes(c) for c in camaras] + [
        f"/{grupo}/{n}" for n in ("grelha_local", "aviso_faixa", "aviso_saida_faixa", "aviso_colisao", "estado")]
    candidatos, quadros, t_gif = [], [], None
    for m in fonte.mensagens(lidos):
        if not e.mensagem(m, topico_cam, grupo):
            continue
        img = e.imagem()
        if img is None:
            continue
        t_s = (m.log_time_ns - e.t0) / 1e9
        g = gravidade(e)
        if len(candidatos) < 40 or g > candidatos[-1][0]:
            candidatos = sorted(candidatos + [(g, t_s, img)], key=lambda c: -c[0])[:40]   # só os melhores
        if mp4 is not None:
            mp4.escrever(img, t_s)
        if gif and (t_gif is None or t_s - t_gif >= 1.0 / fps_gif or t_s < t_gif):
            t_gif = t_s
            esc = largura_gif / img.shape[1]
            q = cv2.resize(img, (largura_gif, int(img.shape[0] * esc)), interpolation=cv2.INTER_AREA)
            quadros.append(cv2.imencode(".jpg", q, [cv2.IMWRITE_JPEG_QUALITY, 85])[1])   # comprimido (memória)
    escolhidos = []
    for g, t_s, img in candidatos:                 # os mais graves, com pelo menos 2 s entre eles
        if all(abs(t_s - t) >= 2.0 for _, t, _ in escolhidos):
            escolhidos.append((g, t_s, img))
        if len(escolhidos) == instantes:
            break
    return sorted(escolhidos, key=lambda c: c[1]), quadros


class GravadorMP4:
    """Vídeo do ecrã ao ritmo real: em cada instante t (de 1/fps em 1/fps) fica o ecrã mais recente.
    Um salto de mais de 1 s (intervalo entre trechos) não é preenchido: o vídeo passa ao trecho seguinte.
    O tamanho do vídeo é o maior ecrã do primeiro segundo (antes de chegar a grelha, o ecrã pode ainda não
    ter a vista de cima); os ecrãs mais pequenos são completados com o fundo, sem os deformar."""
    FUNDO = (12, 12, 12)

    def __init__(self, destino, fps=30.0, largura_max=1920):
        self.destino, self.fps, self.largura_max = Path(destino), fps, largura_max
        self.t_prox = self.t_ult = None
        self.tamanho = self.escritor = self.cv_escritor = None
        self.n = 0
        self.espera = []                                     # o primeiro segundo, antes de abrir o vídeo

    def _abrir(self):
        h = max(i.shape[0] for i in self.espera)
        w = max(i.shape[1] for i in self.espera)
        self.base = (w, h)
        if self.largura_max and w > self.largura_max:
            h, w = int(round(h * self.largura_max / w)), self.largura_max
        self.tamanho = (w - w % 2, h - h % 2)               # H.264 (yuv420p) pede dimensões pares
        self.destino.parent.mkdir(parents=True, exist_ok=True)
        try:
            import imageio_ffmpeg
            self.escritor = imageio_ffmpeg.write_frames(
                str(self.destino), self.tamanho, fps=self.fps, codec="libx264", quality=None,
                macro_block_size=2, output_params=["-crf", "18", "-preset", "medium", "-movflags", "+faststart"])
            self.escritor.send(None)
            self.formato = "H.264"
        except ImportError:
            print("Aviso: sem o imageio-ffmpeg (pip install imageio-ffmpeg), o MP4 é gravado em MPEG-4 pelo "
                  "OpenCV: abre no VLC, mas pode não abrir no PowerPoint.")
            self.cv_escritor = cv2.VideoWriter(str(self.destino), cv2.VideoWriter_fourcc(*"mp4v"), self.fps,
                                               self.tamanho)
            self.formato = "MPEG-4"

    def _quadro(self, img):
        if self.tamanho is None:
            self.espera.append(img)
            if len(self.espera) < self.fps:
                return
            self._abrir()
            espera, self.espera = self.espera, []
            for i in espera:
                self._quadro(i)
            return
        h, w = img.shape[:2]
        if (w, h) != self.base:
            if w <= self.base[0] and h <= self.base[1]:      # mais pequeno: completa com o fundo
                img = cv2.copyMakeBorder(img, 0, self.base[1] - h, 0, self.base[0] - w, cv2.BORDER_CONSTANT,
                                         value=self.FUNDO)
            else:
                img = cv2.resize(img, self.base, interpolation=cv2.INTER_AREA)
        if (img.shape[1], img.shape[0]) != self.tamanho:
            img = cv2.resize(img, self.tamanho, interpolation=cv2.INTER_AREA)
        if self.escritor is not None:
            self.escritor.send(np.ascontiguousarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
        else:
            self.cv_escritor.write(img)
        self.n += 1

    def escrever(self, img, t_s):
        if self.t_prox is None or t_s - self.t_ult > 1.0 or t_s < self.t_ult:
            self.t_prox = t_s                                # início, ou trecho seguinte
        self.t_ult = t_s
        while self.t_prox <= t_s + 1e-6:
            self._quadro(img)
            self.t_prox += 1.0 / self.fps

    def fechar(self):
        if self.tamanho is None and self.espera:             # menos de um segundo de vídeo
            self._abrir()
            espera, self.espera = self.espera, []
            for i in espera:
                self._quadro(i)
        if self.escritor is not None:
            self.escritor.close()
        if self.cv_escritor is not None:
            self.cv_escritor.release()
        if self.n:
            print(f"MP4: {self.destino} ({self.formato}, {self.tamanho[0]}x{self.tamanho[1]}, "
                  f"{self.n / self.fps:.1f} s a {self.fps:g} imagens/s)")
        else:
            print("Sem ecrãs para o MP4.")


def guardar_instantes(escolhidos, destino):
    if not escolhidos:
        print("Sem ecrãs para mostrar (o bag não tem deteções gravadas?).")
        return
    linhas = []
    for _, t_s, img in escolhidos:
        img = img.copy()
        cv2.putText(img, f"t = {t_s:.1f} s", (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2,
                    cv2.LINE_AA)
        linhas.append(img)
    largura = max(i.shape[1] for i in linhas)
    linhas = [cv2.copyMakeBorder(i, 0, 6, 0, largura - i.shape[1], cv2.BORDER_CONSTANT, value=(12, 12, 12))
              for i in linhas]
    cv2.imwrite(str(destino), cv2.vconcat(linhas))
    print(f"Figura: {destino}")


def guardar_gif(quadros, destino, fps):
    from PIL import Image
    if not quadros:
        print("Sem ecrãs para o GIF.")
        return
    passo = max(1, len(quadros) // 300)                # no máximo ~300 imagens
    imgs = [Image.fromarray(cv2.cvtColor(cv2.imdecode(q, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)) for q in quadros[::passo]]
    imgs[0].save(destino, save_all=True, append_images=imgs[1:], duration=int(1000 / fps), loop=0, optimize=True)
    print(f"GIF: {destino} ({len(imgs)} imagens)")


def metricas(bag, series, trechos):
    """Tabela Markdown para o README: frequência dos tópicos (nos trechos) e % do tempo em cada estado."""
    from mcap.reader import make_reader
    try:
        with open(bag, "rb") as f:
            s = make_reader(f).get_summary()
    except Exception:
        s = None
    dur = sum(b - a for _, a, b in trechos) or None
    print("\n| Tópico | Mensagens | Por segundo (nos trechos) |\n|---|---|---|")
    if s:
        for i, c in sorted(s.channels.items(), key=lambda kv: kv[1].topic):
            n = s.statistics.channel_message_counts.get(i, 0)
            print(f"| `{c.topic}` | {n} | {n / dur:.1f} |" if dur else f"| `{c.topic}` | {n} | — |")
    print("\n| Aviso | " + " | ".join(["% do tempo em cada estado"]) + " |\n|---|---|")
    for nome, pts in series.items():
        cont = defaultdict(int)
        for _, e in pts:
            cont[e] += 1
        tot = sum(cont.values())
        print(f"| {nome} | " + ", ".join(f"{e.replace('_', ' ')} {n / tot:.0%}"
                                          for e, n in sorted(cont.items(), key=lambda kv: -kv[1])) + " |")
    print("\n(percentagens das imagens processadas em cada estado)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("bag", help="pasta da sessão do online (data/g05_camaras_<data_hora> ou "
                                "data/g05_reproducao_<bag>_<data_hora>), o .mcap, ou a pasta de um ensaio do offline")
    ap.add_argument("--video", default=None, help="ensaio do offline: o bag original (as imagens), se não for "
                                                  "encontrado sozinho")
    ap.add_argument("--grupo", default="g05")
    ap.add_argument("--saida", default="docs/img", help="pasta das figuras (docs/img)")
    ap.add_argument("--instantes", type=int, default=3, help="número de instantes na figura dos ecrãs (3)")
    ap.add_argument("--gif", default=None, help="ficheiro do GIF animado (ex.: docs/img/demo.gif)")
    ap.add_argument("--largura-gif", type=int, default=960, help="largura do GIF em píxeis (960)")
    ap.add_argument("--fps-gif", type=float, default=4.0, help="imagens por segundo no GIF (4)")
    ap.add_argument("--mp4", default=None, help="ficheiro do vídeo MP4 do ecrã, fluido e ao ritmo real "
                                                "(ex.: docs/img/demo.mp4)")
    ap.add_argument("--fps-mp4", type=float, default=30.0, help="imagens por segundo no MP4 (30)")
    ap.add_argument("--largura-mp4", type=int, default=1920, help="largura máxima do MP4 em píxeis (1920; "
                                                                   "0 = tamanho real)")
    a = ap.parse_args()
    fonte = Fonte(a.bag, a.video)
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)
    nome = fonte.nome
    series, trechos, _ = ler(fonte, a.grupo)
    figura_avisos(series, trechos, saida / f"{nome}_avisos.png", f"Avisos ao longo do tempo: {nome}")
    tempos = ler_tempos(fonte)
    figura_tempos(tempos, trechos, saida / f"{nome}_frequencia.png", f"Frequência e tempo de cada imagem: {nome}",
                  fonte.tipo)
    if fonte.video is None and a.mp4:
        print("Sem as imagens (bag original): não há MP4 (indique o bag com --video).")
    if fonte.video is not None:
        mp4 = GravadorMP4(a.mp4, a.fps_mp4, a.largura_mp4) if a.mp4 else None
        try:
            escolhidos, quadros = ecras(fonte, a.grupo, a.instantes, a.gif, a.largura_gif, a.fps_gif, mp4)
        finally:
            if mp4 is not None:
                mp4.fechar()
        guardar_instantes(escolhidos, saida / f"{nome}_instantes.png")
        if a.gif:
            Path(a.gif).parent.mkdir(parents=True, exist_ok=True)
            guardar_gif(quadros, a.gif, a.fps_gif)
    metricas(fonte.registo, series, trechos)
    tabela_tempos(tempos, trechos)


if __name__ == "__main__":
    main()
