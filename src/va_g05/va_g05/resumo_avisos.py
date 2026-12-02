# -*- coding: utf-8 -*-
"""
resumo_avisos.py - Resumo dos três avisos para os registos e as janelas de resultados (G5).

Usado pelo processar_bag.py (offline: registo.Registador, no ensaio.json, por trecho) e pelo
processar_tempo_real.py (online: resumo_online.json, por trecho e na sessão), e mostrado pelo
gui_comum.desenhar_avisos (gui_resultados.py e resumo_online.py), para os dois terem o mesmo resumo.

Por imagem processada (decisao.DecisaoLocal.atualizar), conta:
  estados     quantas imagens em cada estado de cada aviso (mudança e saída de faixa por lado, colisão), e
              em LIVRE se podia mudar (tipo da linha);
  eventos     os alertas, juntando as imagens seguidas do mesmo aviso e lado num episódio (início, fim, o
              nível mais grave e o seu texto). Nível de cada aviso:
                mudança de faixa   1 OCUPADA; 2 OCUPADA no ângulo morto ou com um veículo a aproximar-se
                saída de faixa     1 A APROXIMAR; 2 PERTO; 3 A PISAR (+1, até 3, com a faixa desse lado ocupada)
                colisão            1 ATENÇÃO; 2 AVISO; 3 PERIGO
              Um episódio acaba quando o aviso fica abaixo do nível 1 mais de juntar_s. Guardam-se os de
              nível 2 ou mais (os de nível 1 só se contam), até MAX_EVENTOS.
"""
from . import aviso_colisao
from . import aviso_faixa
from . import aviso_saida_faixa

JUNTAR_S = 1.0
MAX_EVENTOS = 200
NOME = {"faixa": "mudança de faixa", "saida": "saída de faixa", "colisao": "colisão"}
NIVEL_SAIDA = {"A_APROXIMAR": 1, "PERTO": 2, "A_PISAR": 3}


def niveis(r):
    """[(aviso, lado, nível, texto)] de um resultado de decisao.atualizar (nível 0 = sem alerta)."""
    res = []
    for lado in aviso_faixa.LADOS:
        f = (r.get("faixa") or {}).get(lado) or {}
        n = 0
        if f.get("estado") == "OCUPADA":
            n = 2 if f.get("angulo_morto") or f.get("aproximacao_rapida") else 1
        res.append(("faixa", lado, n, aviso_faixa.texto(f) if f else ""))
        s = (r.get("saida") or {}).get(lado) or {}
        n = NIVEL_SAIDA.get(s.get("estado"), 0)
        if n and s.get("perigo"):
            n = min(3, n + 1)
        res.append(("saida", lado, n, aviso_saida_faixa.texto(s) if s else ""))
    c = r.get("colisao") or {}
    res.append(("colisao", c.get("zona") if c.get("estado") != "LIVRE" else None,
                aviso_colisao.NIVEL.get(c.get("estado"), 0), aviso_colisao.texto(c) if c else ""))
    return res


class ResumoAvisos:
    def __init__(self, juntar_s=JUNTAR_S):
        self.juntar_ns = int(juntar_s * 1e9)
        self.imagens = 0
        self.estados = {"faixa": {l: {} for l in aviso_faixa.LADOS}, "saida": {l: {} for l in aviso_faixa.LADOS},
                        "colisao": {}, "pode_mudar": {l: {} for l in aviso_faixa.LADOS}}
        self.abertos = {}           # (aviso, lado) -> episódio em curso
        self.eventos = []
        self.contagem = {}          # aviso -> {nível: episódios}

    def juntar(self, r, t_ns):
        """Uma imagem processada (r: o resultado de decisao.atualizar) no instante t_ns."""
        t_ns = int(t_ns)
        self.imagens += 1
        for lado in aviso_faixa.LADOS:
            for aviso in ("faixa", "saida"):
                e = ((r.get(aviso) or {}).get(lado) or {}).get("estado")
                if e:
                    d = self.estados[aviso][lado]
                    d[e] = d.get(e, 0) + 1
            f = (r.get("faixa") or {}).get(lado) or {}
            if f.get("estado") == "LIVRE" and "pode_mudar" in f:
                k = {True: "PODE", False: "NAO_PODE"}.get(f["pode_mudar"], "NAO_SE_SABE")
                d = self.estados["pode_mudar"][lado]
                d[k] = d.get(k, 0) + 1
        e = (r.get("colisao") or {}).get("estado")
        if e:
            self.estados["colisao"][e] = self.estados["colisao"].get(e, 0) + 1
        # episódios: na colisão, um por aviso (a zona pode mudar durante o episódio)
        for aviso, lado, n, texto in niveis(r):
            chave = (aviso, lado if aviso != "colisao" else None)
            ep = self.abertos.get(chave)
            if n >= 1:
                if ep is not None and t_ns - ep["fim_ns"] <= self.juntar_ns:
                    ep["fim_ns"] = t_ns
                    if n > ep["nivel"]:
                        ep.update(nivel=n, texto=texto, lado=lado)
                else:
                    if ep is not None:
                        self._fechar(chave)
                    self.abertos[chave] = {"aviso": aviso, "lado": lado, "inicio_ns": t_ns, "fim_ns": t_ns,
                                           "nivel": n, "texto": texto}
            elif ep is not None and t_ns - ep["fim_ns"] > self.juntar_ns:
                self._fechar(chave)

    def _fechar(self, chave):
        ep = self.abertos.pop(chave)
        c = self.contagem.setdefault(ep["aviso"], {})
        c[ep["nivel"]] = c.get(ep["nivel"], 0) + 1
        if ep["nivel"] >= 2 and len(self.eventos) < MAX_EVENTOS:
            self.eventos.append(ep)

    def para_json(self, inicio_ns=None):
        """O resumo (dicionário para JSON). inicio_ns: instante de referência dos tempos dos eventos
        ("t_s": segundos desde ele; por omissão, o início da sessão ou do bag, conforme quem chama)."""
        for chave in list(self.abertos):
            self._fechar(chave)
        eventos = sorted(self.eventos, key=lambda e: e["inicio_ns"])
        return {"imagens": self.imagens, "estados": self.estados,
                "episodios": {a: {str(n): v for n, v in sorted(c.items())} for a, c in self.contagem.items()},
                "eventos": [{**e, "t_s": None if inicio_ns is None else round((e["inicio_ns"] - inicio_ns) / 1e9, 1),
                             "duracao_s": round((e["fim_ns"] - e["inicio_ns"]) / 1e9, 1)} for e in eventos]}


def juntar_resumos(resumos):
    """Soma vários resumos (para_json) num só (ex. todos os trechos)."""
    res = {"imagens": 0, "estados": {"faixa": {l: {} for l in aviso_faixa.LADOS},
                                     "saida": {l: {} for l in aviso_faixa.LADOS}, "colisao": {},
                                     "pode_mudar": {l: {} for l in aviso_faixa.LADOS}},
           "episodios": {}, "eventos": []}
    for r in resumos:
        if not r:
            continue
        res["imagens"] += r.get("imagens", 0)
        for aviso, v in (r.get("estados") or {}).items():
            alvo = res["estados"].setdefault(aviso, {})
            if aviso == "colisao":
                for e, n in v.items():
                    alvo[e] = alvo.get(e, 0) + n
            else:
                for lado, d in v.items():
                    a = alvo.setdefault(lado, {})
                    for e, n in d.items():
                        a[e] = a.get(e, 0) + n
        for aviso, d in (r.get("episodios") or {}).items():
            a = res["episodios"].setdefault(aviso, {})
            for n, v in d.items():
                a[n] = a.get(n, 0) + v
        res["eventos"] += r.get("eventos") or []
    res["eventos"].sort(key=lambda e: e["inicio_ns"])
    return res
