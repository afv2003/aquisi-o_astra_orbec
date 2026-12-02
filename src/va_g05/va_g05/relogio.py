# -*- coding: utf-8 -*-
"""
relogio.py - Verificação (e acerto) da hora do PC face ao NTP, no arranque do online.

O enunciado: "A gravação é feita com o relógio do portátil (...) o portátil deve ter a hora certa
(NTP) para os bags serem comparáveis mais tarde." Os instantes das imagens (header.stamp) são postos
pelo driver da câmara com o relógio do PC; se o relógio estiver adiantado ou atrasado, os bags deste
PC não coincidem com os de outros grupos (parte 2).

MEDIÇÃO (só a biblioteca padrão do Python: corre dentro do contentor e no Ubuntu do PC)
Pergunta-se a hora a vários servidores NTP (SNTP, UDP porta 123; SERVIDOR_NTP, nomes separados por
vírgulas, cada um com todos os seus endereços: por omissão pt.pool.ntp.org e pool.ntp.org). A cada
servidor fazem-se AMOSTRAS pedidos e fica o de menor atraso (o filtro do NTP). Cada pedido dá:
  desvio     theta  = ((t1 - t0) + (t2 - t3)) / 2     (hora do servidor - hora do PC)
  atraso     delta  = (t3 - t0) - (t2 - t1)
  incerteza  lambda = delta / 2 + atraso_raiz / 2 + dispersao_raiz   (a "distância de sincronização"
             do NTP, RFC 5905: com o servidor certo, a hora certa está em theta ± lambda; o atraso e a
             dispersão "raiz" vêm na resposta do servidor), no mínimo INCERTEZA_MINIMA_MS
Os servidores juntam-se pelo algoritmo de Marzullo (o do NTP): o intervalo comum à maioria; um
servidor errado fica de fora. O desvio do PC é o meio desse intervalo e a incerteza metade da largura.
Respostas inválidas (servidor não sincronizado, estrato 0, resposta a outro pedido) não contam.

DECISÃO (LIMITE_MS = 100 ms: as câmaras dão uma imagem a cada ~33 ms)
  sincronizado        |desvio| + incerteza <= limite   (certo, mesmo no pior caso da medição)
  NÃO sincronizado    |desvio| - incerteza >  limite   (errado, mesmo no melhor caso)
  não verificado      a incerteza não deixa decidir (rede lenta), os servidores não concordam, ou
                      nenhum respondeu (sem rede: fica só a resposta do sistema).
A resposta do sistema (timedatectl, passada pelo scripts/online.sh em RELOGIO_NTP) só diz que o
serviço NTP sincronizou alguma vez: na sessão de 27/11/2026 dizia "sincronizado" com o relógio 1,2 s
atrasado. Por isso, havendo medição, é a medição que decide.

ACERTO (no Ubuntu do PC, fora do Docker; o scripts/online.sh propõe-no quando o relógio está errado):
  python3 src/va_g05/va_g05/relogio.py -v                mede (código de saída 0 sim, 1 não, 2 ?)
  sudo python3 src/va_g05/va_g05/relogio.py --acertar    acerta o relógio pelo desvio medido

O resultado é mostrado no terminal, gravado no bag (evento "sessao_inicio" de /processamento/trechos)
e no resumo_online.json, e o offline copia-o para o registo (ensaio.json).
"""
import os
import socket
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor

SERVIDORES = "pt.pool.ntp.org,pool.ntp.org"
LIMITE_MS = 100.0          # desvio aceitável (as câmaras dão uma imagem a cada ~33 ms)
AMOSTRAS = 4               # pedidos por servidor (fica o de menor atraso)
MAX_SERVIDORES = 8
INCERTEZA_MINIMA_MS = 2.0  # por servidor: tremor do próprio PC a ler o relógio e a tratar os pacotes
_EPOCA_NTP = 2208988800    # segundos de 1900-01-01 (NTP) a 1970-01-01 (Unix)


def _ntp_para_ns(seg, frac):
    return (seg - _EPOCA_NTP) * 1_000_000_000 + (frac * 1_000_000_000 >> 32)


def _ns_para_ntp(ns):
    seg, resto = divmod(ns, 1_000_000_000)
    return seg + _EPOCA_NTP, (resto << 32) // 1_000_000_000


def servidores(texto=None):
    """Lista de (nome, endereço, porta), sem repetidos. texto: nomes separados por vírgulas, cada um
    "nome" ou "nome:porta" (por omissão, SERVIDOR_NTP ou SERVIDORES)."""
    texto = texto or os.environ.get("SERVIDOR_NTP") or SERVIDORES
    res, vistos = [], set()
    for item in (x.strip() for x in texto.split(",")):
        nome, _, porta = item.partition(":")
        if not nome:
            continue
        try:
            enderecos = socket.getaddrinfo(nome, int(porta or 123), socket.AF_INET, socket.SOCK_DGRAM)
        except (OSError, ValueError):
            continue
        for *_, (ip, p) in enderecos:
            if (ip, p) not in vistos:
                vistos.add((ip, p))
                res.append((nome, ip, p))
    return res[:MAX_SERVIDORES]


def _pedido(ip, porta, timeout):
    """Um pedido SNTP. Devolve (desvio_ns, atraso_ns, incerteza_ns, estrato) ou None (sem resposta
    ou resposta inválida)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.settimeout(timeout)
            pedido = bytearray(48)
            pedido[0] = 0x23                                       # LI 0, versão 4, modo 3 (cliente)
            t0 = time.time_ns()
            pedido[40:48] = struct.pack("!II", *_ns_para_ntp(t0))  # o servidor devolve-o (origem)
            s.sendto(bytes(pedido), (ip, porta))
            resposta, _ = s.recvfrom(48)
            t3 = time.time_ns()
    except OSError:
        return None
    if len(resposta) < 48:
        return None
    li, modo, estrato = resposta[0] >> 6, resposta[0] & 0x07, resposta[1]
    if modo != 4 or li == 3 or not 1 <= estrato <= 15 or resposta[24:32] != bytes(pedido[40:48]):
        return None                          # não responde a este pedido, ou o servidor não está certo
    atraso_raiz, dispersao_raiz = (v / 65536.0 for v in struct.unpack("!II", resposta[4:12]))   # s
    t1 = _ntp_para_ns(*struct.unpack("!II", resposta[32:40]))   # receção no servidor
    t2 = _ntp_para_ns(*struct.unpack("!II", resposta[40:48]))   # envio do servidor
    if t2 < t1:
        return None
    desvio = ((t1 - t0) + (t2 - t3)) / 2                        # servidor - este PC
    atraso = max((t3 - t0) - (t2 - t1), 0)
    incerteza = max(atraso / 2 + (atraso_raiz / 2 + dispersao_raiz) * 1e9, INCERTEZA_MINIMA_MS * 1e6)
    return desvio, atraso, incerteza, estrato


def _medir_servidor(nome, ip, porta, amostras, timeout):
    melhor = None
    for _ in range(amostras):
        r = _pedido(ip, porta, timeout)
        if r is None:
            break                            # sem resposta: não insistir (fica o melhor até aqui)
        if melhor is None or r[1] < melhor[1]:
            melhor = r
    if melhor is None:
        return None
    d, a, u, e = melhor
    return {"servidor": nome, "endereco": ip if porta == 123 else f"{ip}:{porta}", "estrato": e,
            "desvio_ms": round(d / 1e6, 1), "atraso_ms": round(a / 1e6, 1), "incerteza_ms": round(u / 1e6, 1)}


def juntar(medicoes):
    """Algoritmo de Marzullo: o intervalo [desvio - incerteza, desvio + incerteza] comum ao maior
    número de servidores. Devolve (desvio_ms, incerteza_ms, n_concordantes) ou None se não houver
    maioria (mais de metade dos servidores que responderam)."""
    if not medicoes:
        return None
    pontas = []
    for m in medicoes:
        pontas += [(m["desvio_ms"] - m["incerteza_ms"], -1), (m["desvio_ms"] + m["incerteza_ms"], +1)]
    pontas.sort()                                # no mesmo valor, os inícios (-1) antes dos fins
    melhor, n, lo, hi = 0, 0, None, None
    for i, (v, tipo) in enumerate(pontas):
        n -= tipo
        if n > melhor:
            melhor, lo, hi = n, v, pontas[i + 1][0]
    if melhor * 2 <= len(medicoes):
        return None
    return round((lo + hi) / 2, 1), round(max((hi - lo) / 2, 0.5), 1), melhor


def medir(texto_servidores=None, amostras=AMOSTRAS, timeout=1.0):
    """Desvio do relógio deste PC face ao NTP (vários servidores). Devolve um dicionário com o desvio,
    a incerteza e cada servidor, ou None se nenhum respondeu."""
    lista = servidores(texto_servidores)
    if not lista:
        return None
    with ThreadPoolExecutor(max_workers=len(lista)) as ex:
        medicoes = [m for m in ex.map(lambda s: _medir_servidor(*s, amostras, timeout), lista) if m]
    if not medicoes:
        return None
    junto = juntar(medicoes)
    res = {"servidores": medicoes, "n_servidores": len(medicoes), "consistente": junto is not None,
           "desvio_ms": None, "incerteza_ms": None, "n_concordantes": 0}
    if junto is not None:
        res["desvio_ms"], res["incerteza_ms"], res["n_concordantes"] = junto
    return res


def _tempo(ms):
    return f"{abs(ms):.0f} ms" if abs(ms) < 1000 else f"{abs(ms) / 1000:.2f} s"


def estado(ntp_sistema=None, medicao=None, limite_ms=LIMITE_MS):
    """
    Junta a resposta do sistema (RELOGIO_NTP: "yes"/"no"/vazio) e a medição. Devolve um dicionário
    com "ok" (True / False / None = não se sabe), "texto" (para o terminal) e os dados.
    """
    if ntp_sistema is None:
        ntp_sistema = os.environ.get("RELOGIO_NTP", "")
    sistema = {"yes": True, "no": False}.get(ntp_sistema.strip().lower())
    res = {"sincronizado_sistema": sistema, "medicao": medicao, "limite_ms": limite_ms,
           "verificado_em_ns": time.time_ns()}
    if medicao is not None and medicao.get("consistente"):
        d, u = medicao["desvio_ms"], medicao["incerteza_ms"]
        fonte = f"{medicao['n_concordantes']} de {medicao['n_servidores']} servidores NTP"
        if abs(d) + u <= limite_ms:
            res["ok"] = True
            res["texto"] = f"desvio de {d:+.0f} ± {u:.0f} ms ({fonte}); limite {limite_ms:.0f} ms"
        elif abs(d) - u > limite_ms:
            res["ok"] = False
            res["texto"] = (f"o relógio do PC está {_tempo(d)} {'atrasado' if d > 0 else 'adiantado'} "
                            f"(± {u:.0f} ms, {fonte}); limite {limite_ms:.0f} ms")
            if sistema:
                res["texto"] += "; o timedatectl diz 'sincronizado', mas a medição mostra que não está"
        else:
            res["ok"] = None
            res["texto"] = (f"desvio de {d:+.0f} ± {u:.0f} ms ({fonte}): com esta incerteza (rede lenta) não "
                            f"se pode confirmar o limite de {limite_ms:.0f} ms")
    elif medicao is not None:
        res["ok"] = None
        res["texto"] = "os servidores NTP não concordam entre si (" + ", ".join(
            f"{m['servidor']} {m['desvio_ms']:+.0f} ± {m['incerteza_ms']:.0f} ms" for m in medicao["servidores"]) + ")"
    elif sistema is not None:
        res["ok"] = None
        res["texto"] = ("sem resposta dos servidores NTP para medir o desvio; o timedatectl diz "
                        + ("'sincronizado' (só quer dizer que sincronizou alguma vez)" if sistema
                           else "'não sincronizado'"))
    else:
        res["ok"] = None
        res["texto"] = "sem resposta dos servidores NTP e sem a resposta do sistema"
    return res


def verificar(timeout=1.0):
    """Mede e devolve o estado (chamado no arranque do online)."""
    return estado(medicao=medir(timeout=timeout))


def texto_completo(est):
    """Linha(s) para o terminal, com o que fazer quando o relógio não está certo."""
    if est.get("ok"):
        return f"Relógio do PC: sincronizado ({est['texto']})"
    if est.get("ok") is None:
        return (f"Relógio do PC: não verificado ({est['texto']}). Com internet, confirme antes de gravar: "
                "python3 src/va_g05/va_g05/relogio.py -v (README, secção 3.12).")
    return (f"ATENÇÃO - relógio do PC NÃO sincronizado ({est['texto']}). Os instantes das imagens vêm deste "
            "relógio: os bags não ficam comparáveis com os de outros PCs. Para acertar: "
            "sudo python3 src/va_g05/va_g05/relogio.py --acertar (README, secção 3.12).")


def _nome_servidores(med):
    """Servidor(es) NTP da medição: "pool.ntp.org" quando são todos do pool (pt.pool.ntp.org, ...)."""
    nomes = [m.get("servidor", "") for m in med.get("servidores", [])] or [med.get("servidor", "")]
    nomes = [n for n in dict.fromkeys(nomes) if n]
    if nomes and all(n.endswith("pool.ntp.org") for n in nomes):
        return "pool.ntp.org"
    return ", ".join(nomes) or "NTP"


def resumo_curto(est):
    """Texto curto (resumo e GUI): o estado e o desvio face ao NTP, ex. "Não sincronizado (desvio de
    +1.2 s face a pool.ntp.org)". Lê também o formato dos bags antigos (um só servidor)."""
    if not est:
        return "Não verificado"
    txt = {True: "Sincronizado", False: "Não sincronizado", None: "Não verificado"}[est.get("ok")]
    med = est.get("medicao") or {}
    d = med.get("desvio_ms")
    if d is None:
        return txt
    desvio = f"{d:+.0f} ms" if abs(d) < 1000 else f"{d / 1000:+.1f} s"
    return f"{txt} (desvio de {desvio} face a {_nome_servidores(med)})"


def acertar(medicao):
    """Acerta o relógio do sistema pelo desvio medido (precisa de root). Devolve o passo aplicado (ms),
    ou None se a medição não tem consenso ou o desvio já está dentro da incerteza."""
    if not medicao or not medicao.get("consistente") or abs(medicao["desvio_ms"]) <= medicao["incerteza_ms"]:
        return None
    time.clock_settime_ns(time.CLOCK_REALTIME, time.time_ns() + int(medicao["desvio_ms"] * 1e6))
    return medicao["desvio_ms"]


def main(argv=None):
    """Linha de comandos (no Ubuntu do PC, fora do Docker): mede e, com --acertar, acerta o relógio.
    Código de saída: 0 sincronizado, 1 NÃO sincronizado, 2 não verificado."""
    argv = sys.argv[1:] if argv is None else argv
    est = verificar()
    if "--acertar" in argv and est.get("ok") is False:
        try:
            passo = acertar(est["medicao"])
        except PermissionError:
            print("Erro: acertar o relógio precisa de sudo: sudo python3 src/va_g05/va_g05/relogio.py --acertar")
            return 1
        if passo is not None:
            print(f"Relógio do PC acertado em {passo:+.0f} ms; a medir de novo...")
            time.sleep(0.5)
            est = verificar()
    print(texto_completo(est))
    if "-v" in argv and est.get("medicao"):
        for m in est["medicao"]["servidores"]:
            print(f"  {m['servidor']} ({m['endereco']}, estrato {m['estrato']}): desvio {m['desvio_ms']:+.1f} ms, "
                  f"atraso {m['atraso_ms']:.1f} ms, incerteza ± {m['incerteza_ms']:.1f} ms")
    return {True: 0, False: 1, None: 2}[est.get("ok")]


if __name__ == "__main__":
    sys.exit(main())
