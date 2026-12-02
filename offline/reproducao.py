# -*- coding: utf-8 -*-
"""
reproducao.py - Junta as imagens do bag original com as deteções de um registo.

Usado pelo reproduzir_registo.py (vídeo no ecrã ou em .mp4) e pelo gui_resultados.py (vídeo na
GUI), para os dois mostrarem exatamente o mesmo: as imagens lidas e corrigidas como no
processar_bag.py (leitura_bag.py) e as deteções registadas desenhadas com o painel.py (o mesmo desenho
do processar_bag.py e do visualizador do online).
Os modelos não voltam a correr.

Com um registo de duas câmaras, as imagens são juntadas lado a lado (5 à esquerda, 8 à direita),
como no processar_bag.py; pode também escolher-se só uma das câmaras (camaras=["5"]).
Num registo juntado (juntar_registos.py), cada trecho diz em que intervalos cada câmara foi
registada ("intervalos_por_camara"); fora deles, o lado dessa câmara aparece escuro, com uma mensagem.
O mesmo acontece num registo feito a partir de um bag do online (gravado só nos trechos): os trechos
são os do online ("origem": "online") e, se uma câmara foi desligada no online (tecla D) durante parte
de um trecho, o vídeo dela só existe nos intervalos em que esteve ligada.

Com decisao=True (reproduzir_registo.py), o ecrã fica completo, como no processar_bag.py: à direita das
câmaras, a vista de cima (grelha local) e a coluna dos avisos, e nas câmaras os objetos com aviso de
colisão destacados. A grelha e os avisos são os registados (deteccoes.mcap, tópicos /<grupo>/grelha_local
e /<grupo>/aviso_*), lidos ao mesmo ritmo das imagens; um registo sem eles (--sem-grelha, ou anterior
à decisão local) mostra só as câmaras.
"""
from pathlib import Path

import numpy as np

from va_g05 import leitura_bag
from va_g05 import painel
from va_g05 import registo
from va_g05 import visual

MODELOS = ("objetos", "linhas", "estrada")


class ErroRegisto(Exception):
    """Registo ou bag original em falta ou inválido (a mensagem explica o que fazer)."""


class Reproducao:
    def __init__(self, pasta_ensaio, bag=None, camaras=None, decisao=False):
        self.pasta = registo.pasta_do_ensaio(pasta_ensaio)
        self.ensaio = registo.ler_ensaio(self.pasta)
        if self.ensaio is None:
            raise ErroRegisto(f"'{self.pasta}' não tem ensaio.json (não é uma pasta de registo do processar_bag.py).")
        self.trechos = self.ensaio.get("trechos", [])
        # registo feito a partir de um bag do online (gravado só nos trechos)
        self.online = (self.ensaio.get("origem") or {}).get("tipo") == "online"
        if not self.trechos:
            raise ErroRegisto("O registo não tem trechos.")

        # Câmaras do registo e as escolhidas (por omissão, todas), pela ordem do ecrã
        self.info_camaras = {c["camara"]: c for c in registo.camaras_do_ensaio(self.ensaio)}
        self.camaras_registo = list(self.info_camaras)
        if camaras:
            camaras = [str(c) for c in camaras]
            fora = [c for c in camaras if c not in self.info_camaras]
            if fora:
                raise ErroRegisto(f"O registo não tem a(s) câmara(s) {', '.join(fora)} "
                                  f"(tem: {registo.texto_camaras(self.camaras_registo)}).")
            self.camaras = visual.ordenar_camaras(camaras)
        else:
            self.camaras = list(self.camaras_registo)

        todas = registo.ler_deteccoes(self.pasta / self.ensaio.get("ficheiro_deteccoes", "deteccoes.mcap"))
        self.deteccoes = {c: todas.get(c, {}) for c in self.camaras}      # {câmara: {instante_ns: dados}}

        # Bag original: onde estava no processamento, ou em data/<viagem>/ (ou o indicado)
        info_bag = self.ensaio["bag"]
        candidatos = [Path(bag)] if bag else [
            Path(info_bag["ficheiro"]),
            Path("data") / Path(info_bag["ficheiro"]).parent.name / info_bag["nome"],
        ]
        self.bag = next((c for c in candidatos if c.exists()), None)
        if self.bag is None:
            raise ErroRegisto("Não encontrei o bag original. Procurei em:\n  "
                              + "\n  ".join(str(c) for c in candidatos)
                              + "\nIndique onde está (no reproduzir_registo.py, com --bag <caminho do .mcap>).")
        erro = leitura_bag.verificar_mcap(self.bag)
        if erro:
            raise ErroRegisto(erro)
        tamanho = info_bag.get("tamanho_bytes")
        self.aviso_tamanho = (tamanho is not None and self.bag.stat().st_size != tamanho)
        self.indice_ok = leitura_bag.bag_tem_indice(self.bag)
        self.topico = {}                                                   # câmara -> tópico da imagem
        for c in self.camaras:
            t = self.info_camaras[c].get("topico_imagem") or info_bag.get("topico_imagem")
            if not t:
                raise ErroRegisto(f"O registo não diz em que tópico do bag estão as imagens da câmara {c}.")
            self.topico[c] = t
        self.camara_do_topico = {t: c for c, t in self.topico.items()}
        self.inicio_bag_ns = info_bag.get("inicio_ns") or min(t["inicio_ns"] for t in self.trechos)
        self.duracao_bag = info_bag.get("duracao_s") or 0.0

        self.corretor = {}
        for c in self.camaras:
            calib = self.info_camaras[c].get("calibracao")
            if calib:
                self.corretor[c] = leitura_bag.CorretorDistorcao(leitura_bag.calibracao_de_dict(calib))
        modelos = self.ensaio.get("modelos", {})
        self.nome_modelo = {k: modelos.get(k, {}).get("nome", k) for k in MODELOS}
        self.carregado = {k: bool(modelos.get(k, {}).get("carregado", True)) for k in MODELOS}
        self.decisao = self._preparar_decisao() if decisao else None
        # ritmo do processamento: o tempo que cada imagem levou (tempos_ms do registo; sem ele, a média do
        # ensaio). "janela" junta o desenho e a espera da janela (ciclo - total, em média)
        tm = (self.ensaio.get("processamento") or {}).get("tempo_medio_ms") or {}
        self.total_medio_ms = tm.get("total")
        self.desenho_medio_ms = max(0.0, tm["ciclo"] - tm["total"]) if tm.get("ciclo") and tm.get("total") else 0.0
        self.t_processamento_s = 0.0
        self.n_processadas = 0

    # ------------------------------------------------------------------ decisão local (grelha e avisos)
    def _preparar_decisao(self):
        """A grelha e os avisos registados, se o registo os tiver (senão None: só as câmaras)."""
        from va_g05 import aviso_faixa, geometria, grelha_local
        montagem = geometria.carregar_montagem()
        if not montagem:
            return None
        grupo = montagem.get("grupo", "g05")
        ficheiro = self.pasta / self.ensaio.get("ficheiro_deteccoes", "deteccoes.mcap")
        topicos = [f"/{grupo}/{n}" for n in ("grelha_local", "aviso_faixa", "aviso_saida_faixa", "aviso_colisao")]
        try:
            from mcap.reader import make_reader
            with open(ficheiro, "rb") as f:
                canais = {c.topic for c in make_reader(f).get_summary().channels.values()}
        except Exception:
            canais = set()
        if not canais & set(topicos):
            return None
        calib = {c: leitura_bag.calibracao_de_dict(self.info_camaras[c]["calibracao"]) for c in self.camaras
                 if self.info_camaras[c].get("calibracao")}
        return {"grupo": grupo, "ficheiro": ficheiro, "topicos": topicos, "indice": leitura_bag.bag_tem_indice(ficheiro),
                "montagem": montagem, "grelha": grelha_local.GrelhaLocal(montagem), "lados": aviso_faixa.LADOS,
                "p_faixa": aviso_faixa.parametros(montagem), "calib": calib, "geometria": geometria}

    def _estado_decisao(self, trecho):
        """Estado da decisão ao longo do trecho: devolve (estado, avancar), em que avancar(t_ns) lê as
        mensagens registadas até t_ns (as do offline têm o instante da imagem)."""
        import json
        d = self.decisao
        g0 = d["grelha"]
        estado = {"grelha": np.full((g0.altura, g0.largura), -1, dtype=np.int8), "faixa": None, "saida": None,
                  "colisao": None, "linhas_chao": {}, "geos": {}}
        msgs = leitura_bag.ler_mensagens(d["ficheiro"], d["topicos"], d["indice"], trecho["inicio_ns"],
                                         trecho["fim_ns"])
        pendente = [next(msgs, None)]

        def avancar(t_ns):
            m = pendente[0]
            while m is not None and m.log_time_ns <= t_ns:
                top = m.channel.topic
                if top.endswith("/grelha_local"):
                    g = m.ros_msg
                    a = np.asarray(g.data, dtype=np.int8)
                    if a.size == g0.altura * g0.largura:
                        estado["grelha"] = a.reshape(g0.altura, g0.largura)
                else:
                    try:
                        j = json.loads(m.ros_msg.data)
                    except ValueError:
                        j = None
                    if j is not None:
                        if top.endswith("/aviso_faixa"):
                            estado["faixa"] = {k: v for k, v in j.items() if k in d["lados"]}
                        elif top.endswith("/aviso_saida_faixa"):
                            estado["saida"] = j
                        elif top.endswith("/aviso_colisao"):
                            estado["colisao"] = j
                m = next(msgs, None)
            pendente[0] = m
        return estado, avancar

    def _linhas_no_chao(self, estado, cam, dados, w, h):
        """Linhas desta câmara projetadas no chão (para a vista de cima), como no processar_bag.py."""
        d = self.decisao
        if cam not in d["calib"] or cam not in d["montagem"].get("camaras", {}):
            return
        _, linhas, _ = painel.deteccoes_de_json(dados, w, h)
        k = d["geometria"].matriz_intrinseca(d["calib"][cam], w, h, self._corrigida(dados, cam))
        estado["linhas_chao"][cam] = d["grelha"].linhas_no_chao(cam, k, linhas)
        estado["geos"][cam] = d["grelha"].geometria(cam, k)[0]

    def _com_decisao(self, ecra, estado):
        """Ecrã completo: câmaras | vista de cima | avisos (o planeador A* não corre no offline)."""
        d = self.decisao
        vista = painel.vista_de_cima(d["grelha"], estado["grelha"], ecra.shape[0], estado["linhas_chao"],
                                     estado["geos"], estado["faixa"], d["p_faixa"], "grelha local (vista de cima)",
                                     estado["colisao"])
        quadro = painel.quadro_avisos(ecra.shape[0], estado["faixa"], estado["saida"], estado["colisao"], None)
        return visual.lado_a_lado([ecra, vista, quadro])

    @property
    def duas(self):
        return len(self.camaras) > 1

    def trecho(self, n):
        return next(t for t in self.trechos if t["n"] == n)

    def imagens_por_camara(self, trecho):
        """{câmara: número de imagens no trecho} das câmaras escolhidas."""
        por_cam = trecho["imagens_por_camara"]
        return {c: por_cam.get(str(c), 0) for c in self.camaras}

    def camara_principal(self, trecho):
        """A câmara que marca o ritmo do vídeo (a que tem mais imagens no trecho)."""
        por_cam = self.imagens_por_camara(trecho)
        return max(self.camaras, key=lambda c: por_cam.get(c, 0))

    def intervalos(self, trecho, cam):
        """Intervalos [(início_ns, fim_ns), ...] em que a câmara foi registada no trecho (todo o trecho
        num registo normal; num registo juntado, os trechos originais dessa câmara)."""
        por_cam = trecho.get("intervalos_por_camara")
        if not por_cam:
            return [(trecho["inicio_ns"], trecho["fim_ns"])]
        return [tuple(i) for i in por_cam.get(str(cam), [])]

    def registada(self, trecho, cam, t_ns):
        return any(a <= t_ns <= b for a, b in self.intervalos(trecho, cam))

    def fps(self, trecho):
        """Ritmo da gravação no trecho (imagens por segundo da câmara principal)."""
        cam = self.camara_principal(trecho)
        n = self.imagens_por_camara(trecho).get(cam, 0) or trecho["imagens"]
        dur = sum(b - a for a, b in self.intervalos(trecho, cam)) / 1e9
        return (n - 1) / dur if dur > 0 and n > 1 else 30.0

    def n_imagens(self, trecho):
        """Número de imagens do vídeo do trecho (as da câmara principal; num registo juntado, uma
        estimativa: o vídeo cobre o trecho todo, incluindo onde essa câmara não foi registada)."""
        if not trecho.get("intervalos_por_camara") or self.online:
            # (num bag do online, a câmara principal é a que esteve sempre ligada: tem as imagens todas)
            return self.imagens_por_camara(trecho).get(self.camara_principal(trecho), 0) or trecho["imagens"]
        return int(round(self.fps(trecho) * (trecho["fim_ns"] - trecho["inicio_ns"]) / 1e9)) + 1

    def imagens(self, trecho, desenhar=True):
        """
        Imagens de um trecho, já com as deteções desenhadas e o painel, como no processar_bag.py
        (ou, com desenhar=False, só corrigidas da distorção, sem desenhos).
        Gera (instante_ns, imagem BGR, {câmara: dados das deteções ou None}); no dicionário só entram
        as câmaras que já têm imagem e que foram registadas nesse instante (num registo juntado, uma
        câmara fora dos seus intervalos aparece escura, com uma mensagem).
        Com duas câmaras, a imagem tem as câmaras lado a lado; sai uma imagem por cada imagem da
        câmara principal, com a imagem mais recente da outra câmara.
        """
        principal = self.camara_principal(trecho)
        ultima = {c: None for c in self.camaras}
        dados_cam = {}
        self.t_processamento_s = 0.0          # tempo de processamento acumulado no trecho (todas as imagens)
        self.n_processadas = 0
        dec = self._estado_decisao(trecho) if (self.decisao and desenhar) else None

        def ecra(t_ns):
            e = self.juntar(ultima, trecho, t_ns)
            return self._com_decisao(e, dec[0]) if dec else e
        for msg in leitura_bag.ler_mensagens(self.bag, list(self.topico.values()), self.indice_ok,
                                             trecho["inicio_ns"], trecho["fim_ns"]):
            cam = self.camara_do_topico.get(msg.channel.topic)
            if cam is None and msg.channel.topic not in self.camara_do_topico:
                continue
            frame = leitura_bag.imagem_bgr(msg.ros_msg)
            if frame is None:
                continue
            if not self.registada(trecho, cam, msg.log_time_ns):
                # câmara não registada neste intervalo (registo juntado): escuro, com uma mensagem
                h, w = frame.shape[:2]
                ultima[cam] = self._sem_registo(trecho, cam, msg.log_time_ns, w, h)
                dados_cam.pop(cam, None)
                if cam == principal:
                    if dec:
                        dec[1](msg.log_time_ns)
                    yield msg.log_time_ns, ecra(msg.log_time_ns), dict(dados_cam)
                continue
            dados = self.deteccoes[cam].get(msg.log_time_ns)
            dados_cam[cam] = dados
            ms = ((dados or {}).get("tempos_ms") or {}).get("total") or self.total_medio_ms
            if ms:
                self.t_processamento_s += ms / 1000.0
                self.n_processadas += 1
            if desenhar:
                ultima[cam] = self.desenhar(frame, dados, trecho, msg.log_time_ns, cam)
                if dec:
                    dec[1](msg.log_time_ns)                  # grelha e avisos até esta imagem
                    colisao = dec[0]["colisao"]
                    if colisao:
                        painel.desenhar_alertas(ultima[cam], colisao.get("objetos", []), cam, msg.log_time_ns)
                    if dados:
                        h, w = frame.shape[:2]
                        self._linhas_no_chao(dec[0], cam, dados, w, h)
            else:
                ultima[cam] = self.corrigir(frame, dados, cam)
            if cam != principal:
                continue
            yield msg.log_time_ns, ecra(msg.log_time_ns), dict(dados_cam)

    def _sem_registo(self, trecho, cam, t_ns, w, h):
        """Lado escuro de uma câmara que não foi registada neste instante (registo juntado, ou câmara
        desligada no online)."""
        if self.online:
            return visual.imagem_espera(w, h, f"Câmara {cam}: desligada no online",
                                        "tecla D no online: sem vídeo nem deteções desta câmara aqui")
        outras = [c for c in self.camaras if c != cam and self.registada(trecho, c, t_ns)]
        return visual.imagem_espera(w, h, f"Câmara {cam}: sem registo neste intervalo",
                                    (f"só a câmara {registo.texto_camaras(outras)} foi registada aqui" if outras
                                     else "nenhuma câmara foi registada aqui"))

    def juntar(self, ultima, trecho=None, t_ns=None):
        """Imagens das câmaras lado a lado (uma câmara ainda sem imagem aparece a escuro)."""
        ref = next(im for im in ultima.values() if im is not None)
        h, w = ref.shape[:2]
        partes = []
        for c in self.camaras:
            # fora dos intervalos registados, a câmara aparece escura (mesmo que não chegue nenhuma
            # imagem dela nesse intervalo, como no bag do online com a câmara desligada)
            if trecho is not None and t_ns is not None and not self.registada(trecho, c, t_ns):
                partes.append(self._sem_registo(trecho, c, t_ns, w, h))
            elif ultima[c] is not None:
                partes.append(ultima[c])
            else:
                partes.append(visual.imagem_espera(w, h, f"Câmara {c}: sem imagem ainda"))
        return visual.lado_a_lado(partes)

    def _corrigida(self, dados, cam):
        por_omissao = cam in self.corretor
        return (bool(dados.get("corrigida", por_omissao)) if dados else por_omissao) and cam in self.corretor

    def corrigir(self, frame, dados, cam=None):
        """Correção da distorção, como estava no processamento dessa imagem."""
        cam = self.camaras[0] if cam is None else cam
        return self.corretor[cam](frame) if self._corrigida(dados, cam) else frame

    def desenhar(self, frame, dados, trecho, t_ns, cam=None):
        cam = self.camaras[0] if cam is None else cam
        corrigida = self._corrigida(dados, cam)
        if corrigida:
            frame = self.corretor[cam](frame)
        h, w = frame.shape[:2]

        ativos = dict(self.carregado)
        if dados:
            ativos = {k: bool(v) for k, v in (dados.get("modelos_ativos") or self.carregado).items()}
        # deteções do registo -> caixas, linhas e estrada; desenho igual ao do processamento (painel.py)
        caixas, linhas_pts, mascara = painel.deteccoes_de_json(dados, w, h, ativos)
        valores = painel.valores(caixas, linhas_pts, dados.get("estrada_percentagem", 0.0) if dados else 0.0)
        texto_cam = f"câmara {cam}" if cam is not None else "câmara não indicada"
        info = {"tempo": (t_ns - self.inicio_bag_ns) / 1e9, "total": self.duracao_bag,
                "subtitulo": (f"Registo  ·  {texto_cam}  ·  trecho {trecho['n']}"
                              + ("" if dados else "  ·  sem deteções")),
                "cor_subtitulo": "#9CA3AF" if dados else "#F59E0B",
                "modelos": [(k, self.nome_modelo[k], valores[k], None, ativos.get(k, False), self.carregado[k])
                            for k in MODELOS],
                "rodape": f"{self.pasta.name}  ·  " + ("corrigida" if corrigida else "original")}
        return painel.camara(frame, caixas, linhas_pts, mascara, info)
