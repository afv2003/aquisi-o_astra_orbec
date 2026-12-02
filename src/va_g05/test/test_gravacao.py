# -*- coding: utf-8 -*-
"""
Testes da gravação (gravacao_online.py) e do registo do offline (registo.py), sem ROS nem câmaras:
  * em reprodução, os trechos gravados têm os números e os instantes da sessão original (tempo do bag);
  * a grelha (nav_msgs/OccupancyGrid) é serializada como o ROS a serializa;
  * o registo do offline guarda os avisos e a grelha de cada imagem nos tópicos do online, e as
    deteções continuam a ler-se como antes.

    python3 -m pytest -q src/va_g05/test/test_gravacao.py
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

try:
    import va_g05  # noqa: F401  (no Docker: instalado pelo colcon)
except ImportError:                                   # fora do Docker: a partir do código-fonte
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from va_g05 import gravacao_online as go
from va_g05 import registo

mcap_ros2 = pytest.importorskip("mcap_ros2")


def _ler(caminho):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    with open(caminho, "rb") as f:
        return [(c.topic, m.log_time, d) for _, c, m, d in
                make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages()]


def test_grelha_cdr():
    from mcap_ros2._dynamic import generate_dynamic
    dec = generate_dynamic("nav_msgs/msg/OccupancyGrid", go.DEFINICAO_GRELHA)["nav_msgs/msg/OccupancyGrid"]
    g = (np.arange(12, dtype=np.int8).reshape(3, 4) - 5)
    m = dec(go.cdr_grelha(1_795_783_000_123_456_789, "base_link", 0.2, 4, 3, -30.0, -10.0, g.tobytes()))
    assert (m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id) == (1_795_783_000, 123_456_789, "base_link")
    assert (m.info.width, m.info.height) == (4, 3)
    assert m.info.resolution == pytest.approx(0.2)
    assert (m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w) == (-30.0, -10.0, 1.0)
    assert list(m.data) == g.ravel().tolist()


def test_reproducao_grava_trechos_da_sessao_original(tmp_path):
    inicio = 500 * 10**9
    agora = [inicio]
    gr = go.GravadorTrechos(tmp_path / "r.mcap", ["5"], relogio_ns=lambda: agora[0], inicio_ns=inicio)
    a, b = inicio + 900 * 10**9, inicio + 940 * 10**9
    assert gr.iniciar_trecho(n=13, t_ns=a) == 13
    for k in range(3):
        t = a + k * 33_000_000
        agora[0] = t
        gr.imagem("5", go.cdr_imagem_comprimida(t // 10**9, t % 10**9, "camara5", "jpeg", b"\xff\xd8.."))
        assert gr.n_trecho_da_imagem("5", t) == 13
        assert gr.deteccoes("5", json.dumps({"stamp_ns": t}), t) == 13
    trechos = gr.fechar(b)
    assert [t["n"] for t in trechos] == [13]
    assert trechos[0]["inicio_s"] == pytest.approx(900.0) and trechos[0]["imagens"] == 3
    msgs = _ler(tmp_path / "r.mcap")
    eventos = [json.loads(d.data) for top, _, d in msgs if top == go.TOPICO_TRECHOS]
    assert eventos[0] == {"evento": "sessao_inicio", "stamp_ns": inicio}
    assert [(e["evento"], e.get("trecho"), e["stamp_ns"]) for e in eventos[1:3]] == [("inicio", 13, a), ("fim", 13, b + 1)]
    assert sum(top == "/camara5/image_raw/compressed" for top, _, _ in msgs) == 3


def test_registo_offline_com_avisos_e_grelha(tmp_path):
    class Grelha:
        res, largura, altura, x_min, y_min = 0.2, 4, 3, -30.0, -10.0
    reg = registo.Registador(tmp_path / "ensaio", ["5", "8"], {"bag": {"inicio_ns": 0}})
    reg.iniciar_trecho()
    r = {"faixa": {"esquerda": {"estado": "OCUPADA"}, "direita": {"estado": "LIVRE"}},
         "saida": {"esquerda": {"estado": "OK", "distancia_m": 1.2}, "direita": {"estado": "SEM_LINHA"}},
         "colisao": {"estado": "AVISO", "objetos": []}, "grelha": np.zeros((3, 4), np.int8)}
    for k, cam in enumerate(["5", "8"]):
        t = 10**9 + k
        reg.registar_decisao(r, t, "g05", Grelha(), "base_link")
        reg.escrever(t, {"objetos": [], "linhas": [], "estrada_percentagem": 0.1, "stamp_ns": t,
                         "tempos_ms": {"total": 50.0}}, camara=cam)
    reg.fechar()
    pasta = reg.pasta
    topicos = [top for top, _, _ in _ler(pasta / "deteccoes.mcap")]
    for nome in ("aviso_faixa", "aviso_saida_faixa", "aviso_colisao", "grelha_local"):
        assert topicos.count(f"/g05/{nome}") == 2
    det = registo.ler_deteccoes(pasta / "deteccoes.mcap")
    assert set(det) == {"5", "8"} and det["5"][10**9]["tempos_ms"]["total"] == 50.0
    ensaio = json.loads((pasta / "ensaio.json").read_text(encoding="utf-8"))
    assert ensaio["trechos"][0]["avisos"]                    # o resumo dos avisos do trecho continua lá
