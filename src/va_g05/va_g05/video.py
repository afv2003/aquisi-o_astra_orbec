# -*- coding: utf-8 -*-
"""
video.py - Escrita de vídeos MP4 (tools/figura_bag.py e offline/reproduzir_registo.py).

H.264 (yuv420p, o formato que o PowerPoint e os browsers abrem) pelo imageio-ffmpeg, que traz o ffmpeg
(requirements.txt; fora da imagem Docker). Sem ele, MPEG-4 pelo OpenCV (abre no VLC, mas pode não
abrir no PowerPoint).

O tamanho do vídeo é o maior ecrã do primeiro segundo (o primeiro ecrã pode ainda não ter tudo, por
exemplo a vista de cima antes da primeira grelha); os ecrãs mais pequenos são completados com o fundo,
sem os deformar. Com largura_max, um ecrã mais largo é reduzido (mantendo a proporção).
"""
from pathlib import Path

import cv2
import numpy as np

FUNDO = (12, 12, 12)


class EscritorMP4:
    def __init__(self, destino, fps=30.0, largura_max=None):
        self.destino, self.fps, self.largura_max = Path(destino), float(fps), largura_max
        self.base = self.tamanho = self.ff = self.cv = None
        self.formato = None
        self.espera = []                                     # o primeiro segundo, antes de abrir o vídeo
        self.n = 0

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
            self.ff = imageio_ffmpeg.write_frames(
                str(self.destino), self.tamanho, fps=self.fps, codec="libx264", quality=None,
                macro_block_size=2, output_params=["-crf", "18", "-preset", "medium", "-movflags", "+faststart"])
            self.ff.send(None)
            self.formato = "H.264"
        except ImportError:
            print("Aviso: sem o imageio-ffmpeg (pip install imageio-ffmpeg), o MP4 é gravado em MPEG-4 pelo "
                  "OpenCV: abre no VLC, mas pode não abrir no PowerPoint.")
            self.cv = cv2.VideoWriter(str(self.destino), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, self.tamanho)
            self.formato = "MPEG-4"
        espera, self.espera = self.espera, []
        for img in espera:
            self._escrever(img)

    def _escrever(self, img):
        h, w = img.shape[:2]
        if (w, h) != self.base:
            if w <= self.base[0] and h <= self.base[1]:      # mais pequeno: completa com o fundo
                img = cv2.copyMakeBorder(img, 0, self.base[1] - h, 0, self.base[0] - w, cv2.BORDER_CONSTANT,
                                         value=FUNDO)
            else:
                img = cv2.resize(img, self.base, interpolation=cv2.INTER_AREA)
        if (img.shape[1], img.shape[0]) != self.tamanho:
            img = cv2.resize(img, self.tamanho, interpolation=cv2.INTER_AREA)
        if self.ff is not None:
            self.ff.send(np.ascontiguousarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
        else:
            self.cv.write(img)
        self.n += 1

    def escrever(self, img):
        """Uma imagem (BGR) do vídeo."""
        if self.tamanho is None:
            self.espera.append(img.copy())
            if len(self.espera) >= max(1, int(self.fps)):
                self._abrir()
            return
        self._escrever(img)

    def fechar(self):
        """Fecha o ficheiro; devolve a descrição do vídeo (ou None se não tinha imagens)."""
        if self.tamanho is None and self.espera:             # menos de um segundo de vídeo
            self._abrir()
        if self.ff is not None:
            self.ff.close()
        if self.cv is not None:
            self.cv.release()
        if not self.n:
            return None
        return (f"{self.formato}, {self.tamanho[0]}x{self.tamanho[1]}, {self.n / self.fps:.1f} s a "
                f"{self.fps:g} imagens/s")


class VideoAoRitmo:
    """Vídeo com o seu próprio relógio (t_s, em segundos): em cada instante, de 1/fps em 1/fps, fica a
    imagem mais recente. Serve para o ritmo real (o instante de cada imagem na gravação) ou para o ritmo
    do processamento (o tempo acumulado que o processamento levou). Com saltar_s, um salto maior do que
    esse (o intervalo entre dois trechos) não é preenchido: o vídeo passa logo ao seguinte."""

    def __init__(self, destino, fps=30.0, largura_max=None, saltar_s=None):
        self.fps, self.saltar_s = float(fps), saltar_s
        self.escritor = EscritorMP4(destino, fps, largura_max)
        self.t_prox = self.t_ult = None

    def escrever(self, img, t_s):
        if self.t_prox is None or t_s < self.t_ult or (self.saltar_s is not None and t_s - self.t_ult > self.saltar_s):
            self.t_prox = t_s
        self.t_ult = t_s
        while self.t_prox <= t_s + 1e-6:
            self.escritor.escrever(img)
            self.t_prox += 1.0 / self.fps

    def fechar(self):
        return self.escritor.fechar()
