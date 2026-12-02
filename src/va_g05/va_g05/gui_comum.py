# -*- coding: utf-8 -*-
"""
gui_comum.py - Partes comuns às janelas de resultados.

Usado pelo gui_resultados.py (offline: tab Resumo) e pelo resumo_online.py (resumo no fim do
processamento em tempo real), para os dois calcularem e mostrarem o resumo das deteções da mesma
forma: cores, gamas de veículos, cartões, os três cartões das deteções (linhas e área circulável,
deteções por categoria e veículos) e o cartão dos avisos (resumo_avisos.py: tempo em cada estado e os
alertas mais graves, com o instante).

Só precisa do customtkinter (o mapa, tkintermapview, é só do gui_resultados.py).
"""
import sys
from tkinter import ttk

from . import registo

try:
    import customtkinter as ctk
except ImportError as e:
    print(f"Erro: falta a biblioteca '{e.name}'. Instale com: pip install customtkinter")
    sys.exit(1)

# --- Gamas do número de veículos (YOLO) e respetivas cores ---
# As gamas (mínimo, máximo, rótulo) estão em registo.GAMAS_VEICULOS; aqui fica a cor de cada uma.
# Veículos = registo.VEICULOS (car, motorcycle, bicycle, bus, truck).
CORES_GAMAS = ["#22C55E", "#FACC15", "#F97316", "#EF4444"]          # verde, amarelo, laranja, vermelho
GAMAS_VEICULOS = [(a, b, r, cor) for (a, b, r), cor in zip(registo.GAMAS_VEICULOS, CORES_GAMAS)]
NOMES_CLASSES = {"car": "carro", "truck": "camião", "bus": "autocarro", "motorcycle": "mota",
                 "bicycle": "bicicleta", "person": "pessoa", "traffic light": "semáforo",
                 "stop sign": "sinal STOP", "train": "comboio"}

# Cores da janela
FUNDO, CARTAO, CARTAO_2 = "#14171C", "#1C2027", "#232832"
TEXTO, TEXTO_2, TEXTO_3 = "#E5E7EB", "#9CA3AF", "#6B7280"
ACENTO = "#3B82F6"


def cor_da_gama(n):
    for a, b, _, cor in GAMAS_VEICULOS:
        if a <= n <= b:
            return cor
    return GAMAS_VEICULOS[-1][3]


def misturar(cor, fundo, f):
    """Mistura cor e fundo ('#RRGGBB'); f = peso da cor (0 a 1)."""
    a = [int(cor[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(fundo[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{round(x * f + y * (1 - f)):02x}" for x, y in zip(a, b))


def tempo_txt(seg):
    if seg is None:
        return "—"
    m, s = divmod(max(0.0, seg), 60)
    return f"{int(m):02d}:{s:04.1f}"


def pct(x):
    return "—" if x is None else f"{x * 100:.0f}%"


def px(widget, valor):
    """Píxeis à escala do ecrã (o customtkinter já escala os seus elementos; os do tk/ttk não)."""
    try:
        esc = ctk.ScalingTracker.get_widget_scaling(widget)
    except Exception:
        esc = 1.0
    return int(round(valor * esc))


def estilo_tabelas(janela):
    estilo = ttk.Style(janela)
    estilo.theme_use("default")
    estilo.configure("Treeview", background=CARTAO_2, fieldbackground=CARTAO_2, foreground=TEXTO,
                     rowheight=px(janela, 26), borderwidth=0, font=("Segoe UI", 10))
    estilo.configure("Treeview.Heading", background=CARTAO, foreground=TEXTO_2, relief="flat",
                     font=("Segoe UI", 10, "bold"))
    estilo.map("Treeview", background=[("selected", "#2D3748")])
    estilo.map("Treeview.Heading", background=[("active", CARTAO)])


def cartao(pai, titulo):
    f = ctk.CTkFrame(pai, fg_color=CARTAO_2, corner_radius=10)
    ctk.CTkLabel(f, text=titulo, font=ctk.CTkFont(size=13, weight="bold"), text_color=TEXTO,
                 anchor="w").pack(fill="x", padx=14, pady=(10, 6))
    return f


def linhas_chave_valor(pai, pares):
    """Pares (chave, valor) em duas colunas; o valor quebra na largura que sobra no cartão (qualquer escala do
    ecrã e tamanho da janela: o wraplength acompanha a largura do cartão)."""
    corpo = ctk.CTkFrame(pai, fg_color="transparent")
    corpo.pack(fill="x", padx=14, pady=(0, 12))
    corpo.grid_columnconfigure(1, weight=1)
    chaves, valores = [], []
    for i, (k, v) in enumerate(pares):
        ck = ctk.CTkLabel(corpo, text=k, text_color=TEXTO_2, font=ctk.CTkFont(size=12), anchor="w")
        ck.grid(row=i, column=0, sticky="nw", pady=1)
        cv = ctk.CTkLabel(corpo, text=v, text_color=TEXTO, font=ctk.CTkFont(size=12), anchor="w",
                          justify="left", wraplength=330)
        cv.grid(row=i, column=1, sticky="w", padx=(12, 0), pady=1)
        chaves.append(ck)
        valores.append(cv)
    ultimo = [None]

    def ajustar(e):
        try:
            esc = ctk.ScalingTracker.get_widget_scaling(corpo)
        except Exception:
            esc = 1.0
        larg_chave = max((w.winfo_width() for w in chaves), default=0)
        livre = max(120, int((e.width - larg_chave) / esc) - 20)
        if livre != ultimo[0]:                     # só quando a largura muda (sem voltas de <Configure>)
            ultimo[0] = livre
            for w in valores:
                w.configure(wraplength=livre)
    corpo.bind("<Configure>", ajustar, add="+")
    return corpo


# --------------------------------------------------------------------------- #
# Resumo das deteções (o mesmo no offline e no online)
# --------------------------------------------------------------------------- #
# O cálculo está no registo.py (para o tempo real o poder fazer sem a janela)
calcular_resumo = registo.resumo_deteccoes


def desenhar_deteccoes(corpo, resumo, modelos):
    """
    Os três cartões das deteções, na grelha de 3 colunas de corpo: «Linhas e área circulável»
    (linha 0, coluna 2), deteções por categoria (linha 1, colunas 0 e 1) e veículos (linha 1, coluna 2).
    resumo: o de calcular_resumo (registo.resumo_deteccoes); modelos: {"objetos": {"nome": ...}, "linhas": ..., "estrada": ...}.
    """
    cams, duas = [str(c) for c in resumo["camaras"]], resumo["duas"]
    est, est_cam, veic = resumo["est"], resumo["est_cam"], resumo["veic"]

    def por_camara(f):
        """'5: x  ·  8: y' (um valor por câmara)."""
        return "  ·  ".join(f"{c}: {f(est_cam[c])}" for c in cams)

    # --- CLRNet e YOLOP (com duas câmaras: um valor por câmara) ---
    c = cartao(corpo, "Linhas e área circulável")
    c.grid(row=0, column=2, sticky="nsew", padx=6, pady=6)
    li, es = est["linhas"], est["estrada"]
    if duas:
        fmt_l = lambda x: "—" if x["linhas"]["media"] is None else f"{x['linhas']['media']:.2f}"
        linhas_chave_valor(c, [
            (modelos.get("linhas", {}).get("nome", "Linhas"), "por câmara"),
            ("  Linhas por imagem", por_camara(fmt_l)),
            ("  Imagens sem linhas", por_camara(lambda x: pct(x["linhas"]["pct_sem_linhas"]))),
            (modelos.get("estrada", {}).get("nome", "Estrada"), "por câmara"),
            ("  Área circulável média", por_camara(lambda x: pct(x["estrada"]["media"]))),
            ("  Mínima / máxima", por_camara(lambda x: f"{pct(x['estrada']['minimo'])} / {pct(x['estrada']['maximo'])}")),
        ])
    else:
        linhas_chave_valor(c, [
            (modelos.get("linhas", {}).get("nome", "Linhas"), ""),
            ("  Linhas por imagem", "—" if li["media"] is None else f"{li['media']:.2f}"),
            ("  Imagens sem linhas", pct(li["pct_sem_linhas"])),
            (modelos.get("estrada", {}).get("nome", "Estrada"), ""),
            ("  Área circulável média", pct(es["media"])),
            ("  Mínima / máxima", f"{pct(es['minimo'])} / {pct(es['maximo'])}"),
        ])
    # --- Objetos por categoria (com duas câmaras: também as deteções de cada uma) ---
    c = cartao(corpo, f"{modelos.get('objetos', {}).get('nome', 'YOLO')}  ·  deteções por categoria"
               + ("  ·  câmaras " + registo.texto_camaras(cams) if duas else ""))
    c.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=6, pady=6)
    colunas = ["classe", "det"] + [f"cam{c_}" for c_ in cams if duas] + ["media", "max", "img", "conf"]
    cab = {"classe": "Categoria", "det": "Deteções", "media": "Média por imagem",
           "max": "Máx. numa imagem", "img": "% imagens", "conf": "Confiança média"}
    cab.update({f"cam{c_}": f"Câmara {c_}" for c_ in cams})
    tabela = ttk.Treeview(c, columns=colunas, show="headings",
                          height=max(3, min(9, len(est["objetos"]["classes"]))))
    for col in colunas:
        tabela.heading(col, text=cab[col])
        tabela.column(col, width=px(corpo, 210 if col == "classe" else (80 if col.startswith("cam") else 100)),
                      anchor="w" if col == "classe" else "center")
    for nome, v in est["objetos"]["classes"].items():
        rotulo = f"{nome} ({NOMES_CLASSES[nome]})" if nome in NOMES_CLASSES else nome
        if nome in registo.VEICULOS:
            rotulo += "  · veículo"
        por_cam = [est_cam[c_]["objetos"]["classes"].get(nome, {}).get("deteccoes", 0) for c_ in cams] if duas else []
        tabela.insert("", "end", values=(rotulo, v["deteccoes"], *por_cam, f"{v['media_por_imagem']:.2f}",
                                         v["maximo"], pct(v["pct_imagens"]), f"{v['confianca_media']:.2f}"))
    tabela.pack(fill="x", padx=14, pady=(0, 6))
    nota = "As deteções são somadas imagem a imagem: o mesmo veículo visto em 30 imagens conta 30 vezes."
    if duas:
        nota += " Média, máximo e % de imagens contam as imagens das duas câmaras."
    r = ctk.CTkLabel(c, text=nota, text_color=TEXTO_3, font=ctk.CTkFont(size=11), anchor="w", justify="left")
    r.pack(fill="x", padx=14, pady=(0, 10))
    _quebrar_pela_largura(r, c, 30)          # (o wraplength do customtkinter já é escalado: não px())
    # --- Veículos por gama (as cores do mapa do offline) ---
    c = cartao(corpo, "Veículos por instante (soma das câmaras)" if duas else "Veículos por imagem")
    c.grid(row=1, column=2, sticky="nsew", padx=6, pady=6)
    pares = [("Média / máximo", "—" if veic["media"] is None else f"{veic['media']:.2f} / {veic['maximo']}")]
    if duas:
        pares.append(("Por câmara (média)", por_camara(
            lambda x: "—" if x["veiculos"]["media"] is None else f"{x['veiculos']['media']:.2f}")))
    linhas_chave_valor(c, pares)
    for (a, b, rotulo, cor), (_, fr) in zip(GAMAS_VEICULOS, veic["gamas"]):
        lin = ctk.CTkFrame(c, fg_color="transparent")
        lin.pack(fill="x", padx=14, pady=2)
        ctk.CTkFrame(lin, width=10, height=10, corner_radius=5, fg_color=cor).pack(side="left", padx=(0, 6))
        ctk.CTkLabel(lin, text=f"{rotulo} veículos", text_color=TEXTO,
                     width=110, anchor="w", font=ctk.CTkFont(size=12)).pack(side="left")
        barra = ctk.CTkProgressBar(lin, progress_color=cor, fg_color=CARTAO, height=10)
        barra.set(fr)
        barra.pack(side="left", fill="x", expand=True, padx=8)
        ctk.CTkLabel(lin, text=pct(fr), text_color=TEXTO_2, width=40, font=ctk.CTkFont(size=12)).pack(side="left")
    texto = ("% dos instantes em cada gama; em cada instante somam-se as duas câmaras ("
             if duas else "% das imagens em cada gama (") + ", ".join(registo.VEICULOS) + ")"
    r = ctk.CTkLabel(c, text=texto, text_color=TEXTO_3, font=ctk.CTkFont(size=11), anchor="w", justify="left")
    r.pack(fill="x", padx=14, pady=(4, 12))
    _quebrar_pela_largura(r, c, 30)


# --------------------------------------------------------------------------- #
# Resumo dos avisos (resumo_avisos.py; o mesmo no offline e no online)
# --------------------------------------------------------------------------- #
VERDE, AMARELO, LARANJA, VERMELHO, CINZA = "#22C55E", "#FACC15", "#F97316", "#EF4444", "#6B7280"
# estados de cada aviso, pela ordem em que aparecem na barra: (estado, rótulo, cor)
ESTADOS_AVISOS = {
    "faixa": [("LIVRE", "livre", VERDE), ("OCUPADA", "ocupada", VERMELHO), ("SEM_FAIXA", "sem faixa", LARANJA),
              ("SEM_INFORMACAO", "sem informação", CINZA)],
    "pode_mudar": [("PODE", "pode mudar", VERDE), ("NAO_PODE", "não pode", LARANJA),
                   ("NAO_SE_SABE", "não se sabe", CINZA)],
    "saida": [("OK", "ok", VERDE), ("A_APROXIMAR", "a aproximar", AMARELO), ("PERTO", "perto", LARANJA),
              ("A_PISAR", "a pisar", VERMELHO), ("SEM_LINHA", "sem linha", CINZA)],
    "colisao": [("LIVRE", "livre", VERDE), ("ATENCAO", "atenção", AMARELO), ("AVISO", "aviso", LARANJA),
                ("PERIGO", "perigo", VERMELHO)],
}
NOMES_AVISOS = {"faixa": "Mudança de faixa", "saida": "Saída de faixa", "colisao": "Colisão"}
CORES_NIVEL = {1: AMARELO, 2: LARANJA, 3: VERMELHO}


def _barra_estados(pai, contagem, estados):
    """Barra empilhada (fração de cada estado; estica com a coluna) e o texto com as percentagens."""
    tot = sum(contagem.values())
    barra = ctk.CTkFrame(pai, fg_color=CARTAO, height=12, width=60, corner_radius=3)
    barra.pack_propagate(False)
    x = 0.0
    conhecidos = {e for e, _, _ in estados}
    itens = list(estados) + [(e, e.lower().replace("_", " "), CINZA) for e in contagem if e not in conhecidos]
    partes = []
    for e, rotulo, cor in itens:
        n = contagem.get(e, 0)
        if not n or not tot:
            continue
        f = n / tot
        ctk.CTkFrame(barra, fg_color=cor, corner_radius=0).place(relx=x, rely=0, relwidth=f, relheight=1)
        x += f
        partes.append(f"{rotulo} {f:.0%}")
    return barra, ("  ·  ".join(partes) if partes else "—")


def _quebrar_pela_largura(rotulo, pai, margem=0, minimo=200):
    """O texto do rotulo (CTkLabel) quebra na largura do pai, quando ela muda. O customtkinter escala o
    wraplength (como o width e o height): passa-se a largura em unidades dele, não em píxeis do ecrã."""
    def ajustar(e):
        try:
            esc = ctk.ScalingTracker.get_widget_scaling(rotulo)
        except Exception:
            esc = 1.0
        rotulo.configure(wraplength=max(minimo, int((e.width - margem) / esc)))
    pai.bind("<Configure>", ajustar, add="+")


def desenhar_avisos(corpo, avisos, linha, origem_tempo="início", max_eventos=8):
    """
    Cartão dos avisos na linha `linha` da grelha de 3 colunas de corpo (a toda a largura): em cima, a parte
    do tempo (imagens processadas) em cada estado de cada aviso, e em LIVRE se a linha deixava mudar; por
    baixo, os alertas mais graves (nível 2 ou 3), com o instante (s desde origem_tempo) e a duração.
    avisos: resumo_avisos.ResumoAvisos.para_json (ou juntar_resumos); None: registo sem avisos.
    Os tamanhos dos elementos do customtkinter (width, wraplength) são em unidades dele, que ele escala
    para o ecrã; só os do ttk (Treeview) se escalam com px().
    """
    c = cartao(corpo, "Avisos  ·  mudança de faixa, saída de faixa e colisão")
    c.grid(row=linha, column=0, columnspan=3, sticky="nsew", padx=6, pady=6)
    if not avisos or not avisos.get("imagens"):
        r = ctk.CTkLabel(c, text="Sem resumo dos avisos neste registo (processado sem a grelha local, ou antes de "
                                 "os avisos serem registados).", text_color=TEXTO_3, font=ctk.CTkFont(size=12),
                         anchor="w", justify="left")
        r.pack(fill="x", padx=14, pady=(0, 12))
        _quebrar_pela_largura(r, c, 30)
        return c

    # --- estados: nome | barra (estica) | percentagens ---
    est_f = ctk.CTkFrame(c, fg_color="transparent")
    est_f.pack(fill="x", padx=14, pady=(0, 4))
    est_f.grid_columnconfigure(1, weight=1)
    est = avisos.get("estados") or {}
    linhas = []
    for lado in ("esquerda", "direita"):
        linhas.append((f"Mudança de faixa ({lado[:3]}.)", (est.get("faixa") or {}).get(lado), "faixa"))
    for lado in ("esquerda", "direita"):
        linhas.append((f"  livre: pode mudar? ({lado[:3]}.)", (est.get("pode_mudar") or {}).get(lado), "pode_mudar"))
    for lado in ("esquerda", "direita"):
        linhas.append((f"Saída de faixa ({lado[:3]}.)", (est.get("saida") or {}).get(lado), "saida"))
    linhas.append(("Colisão", est.get("colisao"), "colisao"))
    i = 0
    for rotulo, cont, tipo in linhas:
        if not cont:
            continue
        ctk.CTkLabel(est_f, text=rotulo, text_color=TEXTO_2 if not rotulo.startswith(" ") else TEXTO_3,
                     font=ctk.CTkFont(size=12), anchor="w").grid(row=i, column=0, sticky="w", pady=2)
        barra, txt = _barra_estados(est_f, cont, ESTADOS_AVISOS[tipo])
        barra.grid(row=i, column=1, sticky="ew", padx=12, pady=2)
        ctk.CTkLabel(est_f, text=txt, text_color=TEXTO, font=ctk.CTkFont(size=11), anchor="w", justify="left",
                     wraplength=380).grid(row=i, column=2, sticky="w", pady=2)
        i += 1
    ep = avisos.get("episodios") or {}
    partes = []
    for a in ("faixa", "saida", "colisao"):
        d = ep.get(a) or {}
        if d:
            partes.append(f"{NOMES_AVISOS[a].lower()}: " + " / ".join(str(d.get(str(n), 0)) for n in (1, 2, 3)))
    notas = [ctk.CTkLabel(c, text=("Alertas por nível (1 / 2 / 3):  " + "   ·   ".join(partes)) if partes else
                          "Nenhum alerta.", text_color=TEXTO_2, font=ctk.CTkFont(size=11), anchor="w", justify="left"),
             ctk.CTkLabel(c, text=f"% das {avisos['imagens']} imagens processadas em cada estado. Nível: mudança 1 "
                                  "ocupada, 2 no ângulo morto ou a aproximar-se; saída 1 a aproximar, 2 perto, 3 a pisar "
                                  "(+1 com a faixa ocupada); colisão 1 atenção, 2 aviso, 3 perigo.",
                          text_color=TEXTO_3, font=ctk.CTkFont(size=11), anchor="w", justify="left")]
    for j, r in enumerate(notas):
        r.pack(fill="x", padx=14, pady=(6 if j == 0 else 0, 0))
        _quebrar_pela_largura(r, c, 30)

    # --- os alertas mais graves (por baixo, a toda a largura) ---
    eventos = avisos.get("eventos") or []
    graves = sorted(eventos, key=lambda e: (-e["nivel"], -(e.get("duracao_s") or 0)))[:max_eventos]
    graves.sort(key=lambda e: e["inicio_ns"])
    ctk.CTkLabel(c, text=(f"Alertas mais graves ({len(graves)} de {len(eventos)} de nível 2 ou 3)" if eventos
                          else "Alertas mais graves: nenhum de nível 2 ou 3"),
                 text_color=TEXTO_2, font=ctk.CTkFont(size=12, weight="bold"), anchor="w").pack(
        fill="x", padx=14, pady=(10, 2))
    if graves:
        colunas = ("t", "aviso", "lado", "nivel", "dur", "texto")
        tabela = ttk.Treeview(c, columns=colunas, show="headings", height=len(graves))
        for col, cab, larg in (("t", "Instante", 80), ("aviso", "Aviso", 140), ("lado", "Lado", 80),
                               ("nivel", "Nível", 60), ("dur", "Duração", 80), ("texto", "Estado mais grave", 420)):
            tabela.heading(col, text=cab)
            tabela.column(col, width=px(corpo, larg), minwidth=px(corpo, 50),
                          anchor="w" if col in ("aviso", "texto") else "center", stretch=col == "texto")
        for n in CORES_NIVEL:
            tabela.tag_configure(f"n{n}", foreground=CORES_NIVEL[n])
        for e in graves:
            tabela.insert("", "end", tags=(f"n{e['nivel']}",), values=(
                tempo_txt(e.get("t_s")), NOMES_AVISOS.get(e["aviso"], e["aviso"]), e.get("lado") or "—",
                e["nivel"], f"{e.get('duracao_s') or 0:.1f} s", e.get("texto", "")))
        tabela.pack(fill="x", padx=14, pady=(2, 0))
    r = ctk.CTkLabel(c, text=f"Instante em mm:ss desde o {origem_tempo}. Um alerta junta as imagens seguidas do "
                             "mesmo aviso e lado (separadas por menos de 1 s).", text_color=TEXTO_3,
                     font=ctk.CTkFont(size=11), anchor="w", justify="left")
    r.pack(fill="x", padx=14, pady=(4, 12))
    _quebrar_pela_largura(r, c, 30)
    return c
