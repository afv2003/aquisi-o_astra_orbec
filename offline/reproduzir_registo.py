# -*- coding: utf-8 -*-
"""
reproduzir_registo.py - Refaz o vídeo de um registo de deteções (feito pelo processar_bag.py).

Junta as imagens do bag original (data/...) com as deteções guardadas no registo
(data/offline/<viagem>/<ensaio>/), imagem a imagem, pelo instante de cada imagem. Não volta a
correr os modelos: desenha o que foi registado. Serve para rever um trecho em particular, ou para
o exportar para um vídeo .mp4.

  python offline/reproduzir_registo.py                              # lista os registos existentes
  python offline/reproduzir_registo.py <pasta_do_ensaio>            # mostra todos os trechos, por ordem
  python offline/reproduzir_registo.py <pasta_do_ensaio> --trecho 2 # só o trecho 2
  python offline/reproduzir_registo.py <pasta_do_ensaio> --exportar # grava trecho_<N>.mp4 na pasta do ensaio
  python offline/reproduzir_registo.py <pasta_do_ensaio> --camara 8 # registo de duas câmaras: só a câmara 8
  python offline/reproduzir_registo.py <pasta_do_ensaio> --ritmo processamento --exportar
                                                                    # ao ritmo a que o processamento correu

O ecrã é o do processar_bag.py: as câmaras lado a lado (5 à esquerda, 8 à direita), a vista de cima
(grelha local) e a coluna dos avisos registados (--sem-grelha: só as câmaras). O vídeo exportado é o
mesmo ecrã, em H.264 (video.py; precisa do imageio-ffmpeg, no requirements.txt).

Ritmo (--ritmo), na janela e no vídeo exportado:
  gravacao       (omissão) o tempo real: o ritmo a que as imagens foram gravadas
  processamento  cada imagem dura o tempo que o processamento levou com ela (tempos_ms do registo), ou
                 seja, a frequência de análise (ex.: ~9 imagens/s com GPU, ~2 em CPU, nas duas câmaras)
  janela         o mesmo, mais o desenho e a espera da janela (como se viu no processar_bag.py com janela)
"""
import argparse
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "va_g05"))   # biblioteca comum (pacote va_g05)
from va_g05 import caminhos
from va_g05 import registo
from va_g05 import video
from va_g05 import visual
from reproducao import Reproducao, ErroRegisto

parser = argparse.ArgumentParser(description="Refaz o vídeo de um registo de deteções do processar_bag.py.")
parser.add_argument("ensaio", nargs="?", default=None,
                    help="Pasta do ensaio (ou o seu ensaio.json / deteccoes.mcap). Sem nada: lista os registos")
parser.add_argument("--trecho", type=int, action="append", default=None,
                    help="Número do trecho a mostrar (pode repetir-se: --trecho 1 --trecho 3). Por omissão: todos")
parser.add_argument("--exportar", action="store_true",
                    help="Grava cada trecho num vídeo .mp4 (trecho_<N>.mp4, na pasta do ensaio)")
parser.add_argument("--sem-interface", action="store_true",
                    help="Não mostrar o vídeo (só com --exportar; é mais rápido)")
parser.add_argument("--camara", type=str, default=None,
                    help="Num registo de duas câmaras, mostrar só esta (5 ou 8). Por omissão: todas, lado a lado")
parser.add_argument("--ritmo", choices=("gravacao", "processamento", "janela"), default="gravacao",
                    help="gravacao: tempo real (omissão); processamento: o tempo que cada imagem levou a processar "
                         "(a frequência de análise); janela: o mesmo, com o desenho da janela")
parser.add_argument("--sem-grelha", action="store_true",
                    help="Só as câmaras, sem a vista de cima nem a coluna dos avisos")
parser.add_argument("--bag", type=str, default=None,
                    help="Caminho do bag original, se tiver mudado de sítio desde o processamento")
parser.add_argument("--pasta-registo", type=str, default=None,
                    help="Pasta dos registos, para a listagem (por omissão: data/offline)")
args = parser.parse_args()
if args.sem_interface and not args.exportar:
    parser.error("--sem-interface só faz sentido com --exportar")


def tempo_txt(seg):
    m, s = divmod(max(0.0, seg), 60)
    return f"{int(m):02d}:{s:04.1f}"


def descrever_trechos(ensaio):
    for t in ensaio.get("trechos", []):
        ini, fim = t.get("inicio_s"), t.get("fim_s")
        intervalo = f"{ini:7.1f} s a {fim:7.1f} s" if ini is not None else ""
        por_cam = t.get("imagens_por_camara") or {}
        extra = (" - " + ", ".join(f"câmara {c}: {n}" for c, n in por_cam.items())) if len(por_cam) > 1 else ""
        do_online = f" (trecho {t['trecho_online']} do online)" if t.get("trecho_online") else ""
        print(f"    trecho {t['n']}{do_online}: {intervalo}  ({t['imagens']} imagens{extra})")
        inicio = ensaio.get("bag", {}).get("inicio_ns") or 0
        for c, ints in (t.get("intervalos_por_camara") or {}).items():
            # registo juntado, ou câmara desligada no online (tecla D): onde cada câmara foi registada
            # (fora disso, aparece escura)
            txt = ", ".join(f"{(a - inicio) / 1e9:.1f}–{(b - inicio) / 1e9:.1f} s" for a, b in ints)
            onde = "ligada no online" if (ensaio.get("origem") or {}).get("tipo") == "online" else "registada"
            print(f"        câmara {c}: " + (f"{onde} em {txt}" if txt else "não registada (aparece escura)"))


# --- Sem ensaio indicado (ou uma pasta com vários): listar os registos existentes ---
if args.ensaio is not None and registo.ler_ensaio(args.ensaio) is None and Path(args.ensaio).is_dir():
    args.pasta_registo, args.ensaio = args.ensaio, None
if args.pasta_registo is None:
    args.pasta_registo = str(caminhos.OFFLINE)
if args.ensaio is None:
    pastas = registo.listar_ensaios(args.pasta_registo)
    if not pastas:
        print(f"Não há registos em '{args.pasta_registo}'. Faça um com o processar_bag.py "
              "(tecla R, --trechos ou --registar-tudo).")
        sys.exit(0)
    print(f"Registos em '{args.pasta_registo}':")
    for p in pastas:
        e = registo.ler_ensaio(p)
        print(f"\n  {p}")
        cams = [c["camara"] for c in registo.camaras_do_ensaio(e)]
        print(f"    bag: {e['bag']['nome']} | câmara{'s' if len(cams) > 1 else ''} {registo.texto_camaras(cams)}"
              f" | criado em {e.get('criado_em')}")
        descrever_trechos(e)
    print("\nPara ver um registo: python offline/reproduzir_registo.py <pasta> [--trecho N] [--camara 5|8] [--exportar]")
    sys.exit(0)

# --- Ler o ensaio, as deteções e encontrar o bag original (reproducao.py) ---
try:
    rep = Reproducao(args.ensaio, bag=args.bag, camaras=[args.camara] if args.camara else None,
                     decisao=not args.sem_grelha)
except ErroRegisto as e:
    print(f"Erro: {e}")
    sys.exit(1)
pasta, ensaio, trechos = rep.pasta, rep.ensaio, rep.trechos
if args.trecho:
    pedidos = set(args.trecho)
    desconhecidos = pedidos - {t["n"] for t in trechos}
    if desconhecidos:
        print(f"Erro: trecho(s) {sorted(desconhecidos)} não existe(m). Trechos do registo:")
        descrever_trechos(ensaio)
        sys.exit(1)
    trechos = [t for t in trechos if t["n"] in pedidos]
print(f"Registo: {pasta}")
print(f"  câmara{'s' if rep.duas else ''}: {registo.texto_camaras(rep.camaras)}"
      + ("  (lado a lado: " + " | ".join(rep.camaras) + ")" if rep.duas else "")
      + (f"  -  o registo tem as câmaras {registo.texto_camaras(rep.camaras_registo)}"
         if len(rep.camaras_registo) > len(rep.camaras) else ""))
print(f"  {sum(len(d) for d in rep.deteccoes.values())} imagens com deteções; "
      f"trechos a mostrar: {', '.join(str(t['n']) for t in trechos)}")
if rep.aviso_tamanho:
    print(f"Aviso: o bag '{rep.bag}' não tem o mesmo tamanho que o processado; pode não ser o mesmo ficheiro.")
print(f"  bag original: {rep.bag}")
if not args.sem_grelha and rep.decisao is None:
    print("  (o registo não tem a grelha nem os avisos: feito com --sem-grelha ou antes da decisão local; "
          "só as câmaras)")

janela = "Reproducao do registo"
if not args.sem_interface:
    # com duas câmaras a janela é larga: pode ser redimensionada (mantendo a proporção)
    cv2.namedWindow(janela, (cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO) if rep.duas else cv2.WINDOW_AUTOSIZE)
    print("\n--- CONTROLOS ---\n[Espaço] : Pausar / Retomar\n"
          "[1] [2] [3] : Velocidade: tempo real / 2x mais lento / 3x mais lento\n"
          "[-] [+]  : Mais lento / mais rápido (passos de 0.5x, entre 1x e 3x)\n"
          "[N]      : Passar ao trecho seguinte\n[Q]      : Sair\n"
          "(a velocidade só afeta a visualização; o vídeo exportado fica ao ritmo escolhido: "
          + {"gravacao": "o tempo real", "processamento": "o do processamento",
             "janela": "o do processamento com a janela"}[args.ritmo] + ")")
if args.ritmo != "gravacao" and not rep.total_medio_ms:
    print("Aviso: o registo não tem os tempos do processamento; o ritmo fica o da gravação.")
    args.ritmo = "gravacao"

# Abrandamento da visualização: 1 = tempo real, 3 = três vezes mais lento
abrandar = 1.0


def tecla_velocidade(tecla):
    """Muda o abrandamento conforme a tecla; devolve True se a tecla era de velocidade."""
    global abrandar
    if tecla in (ord('1'), ord('2'), ord('3')):
        abrandar = float(chr(tecla))
    elif tecla in (ord('-'), ord('_')):
        abrandar = min(3.0, abrandar + 0.5)
    elif tecla in (ord('+'), ord('=')):
        abrandar = max(1.0, abrandar - 0.5)
    else:
        return False
    return True

sair = False
janela_ajustada = False
for t in trechos:
    n_video = rep.n_imagens(t)            # imagens do vídeo (com duas câmaras: as da câmara principal)
    print(f"\nTrecho {t['n']}: {t.get('inicio_s', 0):.1f} s a {t.get('fim_s', 0):.1f} s ({n_video} imagens"
          + (f" de cada câmara, lado a lado" if rep.duas else "") + ")")
    escritor = None
    # só uma câmara de um registo com duas: o nome do vídeo diz qual
    sufixo = f"_camara{rep.camaras[0]}" if len(rep.camaras_registo) > len(rep.camaras) else ""
    sufixo += "" if args.ritmo == "gravacao" else f"_ritmo_{args.ritmo}"
    caminho_video = pasta / f"trecho_{t['n']}{sufixo}.mp4"
    if args.exportar:
        dur = (t["fim_ns"] - t["inicio_ns"]) / 1e9
        fps = rep.fps(t)
    t_anterior = None
    n_img, sem_det = 0, 0
    for t_ns, frame, dados in rep.imagens(t):
        # instante deste ecrã no vídeo: o da gravação, ou o tempo de processamento acumulado
        if args.ritmo == "gravacao":
            t_video = (t_ns - t["inicio_ns"]) / 1e9
        else:
            t_video = rep.t_processamento_s
            if args.ritmo == "janela":                   # + o desenho e a espera da janela, por imagem
                t_video += rep.n_processadas * rep.desenho_medio_ms / 1000.0
        t0 = time.perf_counter()
        if any(d is None for d in dados.values()):
            sem_det += 1
        h, w = frame.shape[:2]
        n_img += 1

        if args.exportar:
            if escritor is None:
                escritor = (video.EscritorMP4(caminho_video, fps) if args.ritmo == "gravacao"
                            else video.VideoAoRitmo(caminho_video, 30.0))
            if args.ritmo == "gravacao":
                escritor.escrever(frame)
            else:
                escritor.escrever(frame, t_video)

        if args.sem_interface:
            if n_img % 15 == 0:
                print(f"\r  {n_img}/{n_video} imagens", end="", flush=True)
            continue
        # indicador da velocidade (só na janela; o vídeo exportado já foi escrito sem ele)
        base = {"gravacao": "tempo real", "processamento": "ritmo do processamento",
                "janela": "ritmo do processamento com a janela"}[args.ritmo]
        visual.etiqueta_canto(frame, base if abrandar == 1 else f"{base}, {abrandar:g}x mais lento")
        if rep.duas and not janela_ajustada:
            cv2.resizeWindow(janela, w, h)
            janela_ajustada = True
        cv2.imshow(janela, frame)
        intervalo_ms = (t_video - t_anterior) * 1000 if t_anterior is not None else 33.0
        intervalo_ms = intervalo_ms if 0 < intervalo_ms < 5000 else 33.0
        t_anterior = t_video
        espera = max(1, int(intervalo_ms * abrandar - (time.perf_counter() - t0) * 1000))
        tecla = cv2.waitKey(espera) & 0xFF
        tecla_velocidade(tecla)
        if tecla == ord(' '):
            while True:
                tecla = cv2.waitKey(0) & 0xFF
                tecla_velocidade(tecla)
                if tecla in (ord(' '), ord('q'), 27, ord('n')):
                    break
        if tecla in (ord('q'), 27):
            sair = True
            break
        if tecla == ord('n'):
            break

    if escritor is not None:
        print(f"\r  vídeo gravado: {caminho_video} ({escritor.fechar()})".ljust(60))
    if sem_det:
        print(f"  Aviso: {sem_det} imagem(ns) do bag neste trecho não têm deteções no registo"
              + (" (numa das câmaras) " if rep.duas else " ") +
              "(por exemplo, blocos do bag que estavam estragados no processamento).")
    if sair:
        break

if not args.sem_interface:
    cv2.destroyAllWindows()
print("Terminado.")
