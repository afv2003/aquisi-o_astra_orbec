# -*- coding: utf-8 -*-
"""
Testes da verificação da hora do PC (relogio.py) com servidores NTP falsos, locais (UDP em 127.0.0.1),
com o desvio, o atraso de rede e as respostas escolhidos. Não precisam de internet.

    python3 -m pytest -q src/va_g05/test/test_relogio.py
"""
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import pytest

try:
    import va_g05  # noqa: F401  (no Docker: instalado pelo colcon)
except ImportError:                                   # fora do Docker: a partir do código-fonte
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from va_g05 import relogio


class ServidorFalso:
    """Servidor SNTP local: responde com a hora deste PC + desvio_ms, depois de atraso_ms (metade
    na ida, metade na volta). li=3: servidor não sincronizado; responder=False: não responde."""

    def __init__(self, desvio_ms=0.0, atraso_ms=0.0, li=0, responder=True):
        self.desvio_ns, self.atraso_s, self.li, self.responder = int(desvio_ms * 1e6), atraso_ms / 1e3, li, responder
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 0))
        self.s.settimeout(0.2)
        self.porta = self.s.getsockname()[1]
        self.parar = False
        self.fio = threading.Thread(target=self._correr, daemon=True)
        self.fio.start()

    def _correr(self):
        while not self.parar:
            try:
                pedido, origem = self.s.recvfrom(48)
            except OSError:
                continue
            if not self.responder:
                continue
            time.sleep(self.atraso_s / 2)
            t1 = time.time_ns() + self.desvio_ns
            t2 = t1 + 100_000
            resposta = bytearray(48)
            resposta[0] = (self.li << 6) | (4 << 3) | 4                  # versão 4, modo 4 (servidor)
            resposta[1] = 2                                              # estrato
            resposta[24:32] = pedido[40:48]                              # origem = envio do cliente
            resposta[32:40] = struct.pack("!II", *relogio._ns_para_ntp(t1))
            resposta[40:48] = struct.pack("!II", *relogio._ns_para_ntp(t2))
            time.sleep(self.atraso_s / 2)
            self.s.sendto(bytes(resposta), origem)

    def fechar(self):
        self.parar = True
        self.fio.join()
        self.s.close()


@pytest.fixture
def servidores():
    criados = []

    def criar(*specs):
        criados.extend(ServidorFalso(**s) for s in specs)
        return ",".join(f"127.0.0.1:{s.porta}" for s in criados[-len(specs):])
    yield criar
    for s in criados:
        s.fechar()


def _estado(texto, sistema=""):
    return relogio.estado(sistema, relogio.medir(texto, amostras=3, timeout=0.5))


def test_relogio_atrasado(servidores):
    """O caso da sessão de 27/11: o sistema diz sincronizado e o relógio está 1,2 s atrasado."""
    est = _estado(servidores(*[dict(desvio_ms=1210)] * 3), sistema="yes")
    assert est["ok"] is False
    assert abs(est["medicao"]["desvio_ms"] - 1210) < 5 and est["medicao"]["n_concordantes"] == 3
    assert "1.21 s atrasado" in est["texto"] and "timedatectl" in est["texto"]
    assert "NÃO sincronizado" in relogio.texto_completo(est)


def test_relogio_certo(servidores):
    est = _estado(servidores(dict(desvio_ms=1), dict(desvio_ms=-1)), sistema="no")
    assert est["ok"] is True
    assert est["medicao"]["incerteza_ms"] < 10


def test_relogio_incerteza_nao_deixa_decidir(servidores):
    """80 ms de desvio com 120 ms de atraso (± 60 ms): pode estar dentro ou fora dos 100 ms."""
    est = _estado(servidores(dict(desvio_ms=80, atraso_ms=120)))
    assert est["ok"] is None and "incerteza" in est["texto"]


def test_relogio_servidor_errado_fica_de_fora(servidores):
    est = _estado(servidores(dict(desvio_ms=0), dict(desvio_ms=1), dict(desvio_ms=5000)))
    assert est["ok"] is True and est["medicao"]["n_concordantes"] == 2


def test_relogio_servidores_nao_concordam(servidores):
    est = _estado(servidores(dict(desvio_ms=0), dict(desvio_ms=5000)))
    assert est["ok"] is None and "não concordam" in est["texto"]


def test_relogio_respostas_invalidas_e_sem_resposta(servidores):
    assert relogio.medir(servidores(dict(li=3), dict(responder=False)), amostras=2, timeout=0.3) is None
    est = relogio.estado("yes", None)
    assert est["ok"] is None and "sincronizou alguma vez" in est["texto"]


def test_juntar_marzullo():
    m = [{"desvio_ms": 1000, "incerteza_ms": 50}, {"desvio_ms": 1060, "incerteza_ms": 50},
         {"desvio_ms": -300, "incerteza_ms": 20}]
    assert relogio.juntar(m) == (1030.0, 20.0, 2)


def test_acertar(monkeypatch):
    """--acertar: passo igual ao desvio medido; nada se o desvio está dentro da incerteza ou sem consenso."""
    agora_ns = 1_700_000_000_000_000_000
    passos = []
    monkeypatch.setattr(relogio.time, "time_ns", lambda: agora_ns)
    monkeypatch.setattr(relogio.time, "CLOCK_REALTIME", 0, raising=False)
    monkeypatch.setattr(relogio.time, "clock_settime_ns",
                        lambda relogio_id, ns: passos.append((relogio_id, ns - agora_ns)), raising=False)
    assert relogio.acertar({"consistente": True, "desvio_ms": 1210.0, "incerteza_ms": 56.0}) == 1210.0
    assert relogio.acertar({"consistente": True, "desvio_ms": 3.0, "incerteza_ms": 20.0}) is None
    assert relogio.acertar({"consistente": False, "desvio_ms": None, "incerteza_ms": None}) is None
    assert passos == [(0, 1_210_000_000)]
