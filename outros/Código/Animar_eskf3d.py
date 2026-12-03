"""Gera um GIF animado da trajetória do ESKF 3D sobre imagem de satélite (para o README).
pip install mcap mcap-ros2-support numpy pillow

Uso:  python Animar_eskf3d.py [ficheiro_eskf3d.mcap]
      (sem argumento usa o *_eskf3d.mcap mais recente de data/Dados_recolhidos)

Lê o /localizacao/eskf3d (NavSatFix) gerado pelo Interpretação_dados.py, descarrega os mosaicos de satélite
(Esri World Imagery, precisa de internet) e desenha o percurso a crescer no tempo. Os troços em que o σ
horizontal do filtro sobe acima de SIGMA_SEM_GNSS (sem GNSS, parque subterrâneo) ficam a laranja.
Saída: outros/media/eskf3d_animado.gif
"""
import io
import math
import sys
import urllib.request
from pathlib import Path

import numpy as np
from mcap_ros2.reader import read_ros2_messages
from PIL import Image, ImageDraw, ImageFont

TOPICO = '/localizacao/eskf3d'
ZOOM = 17                      # nível de zoom dos mosaicos (17 ≈ 0,9 m/píxel em Aveiro)
LARGURA = 480                  # largura final do GIF (píxeis)
MARGEM_M = 60                  # margem à volta do percurso (m)
SEG_POR_FRAME = 10.0           # tempo do percurso por frame (s)
MS_POR_FRAME = 80              # duração de cada frame no GIF (ms)
SIGMA_SEM_GNSS = 0.25          # σ horizontal (m) acima do qual se considera "sem GNSS"
URL_TILE = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}'
COR_OK = (0, 229, 255)
COR_SEM_GNSS = (255, 150, 0)

RAIZ = Path(__file__).resolve().parents[2]                # raiz do repositório (este script está em outros/Código/)
SAIDA = RAIZ / 'outros' / 'media' / 'eskf3d_animado.gif'


def escolher_ficheiro():
    if len(sys.argv) > 1:
        return Path(sys.argv[1])
    mcaps = sorted((RAIZ / 'data' / 'Dados_recolhidos').glob('*_eskf3d.mcap'), key=lambda p: p.stat().st_mtime)
    if not mcaps:
        sys.exit('Não há *_eskf3d.mcap em data/Dados_recolhidos (correr primeiro o Interpretação_dados.py)')
    return mcaps[-1]


def ler(f):
    t, lat, lon, sig = [], [], [], []
    for m in read_ros2_messages(str(f), topics=[TOPICO]):
        r = m.ros_msg
        if r.status.status < 0 or not math.isfinite(r.latitude):
            continue
        t.append(r.header.stamp.sec + r.header.stamp.nanosec * 1e-9)
        lat.append(r.latitude)
        lon.append(r.longitude)
        sig.append(math.sqrt(max(r.position_covariance[0], 0) + max(r.position_covariance[4], 0)))
    t = np.array(t)
    return t - t[0], np.array(lat), np.array(lon), np.array(sig)


def px_global(lat, lon, z):
    """Lat/lon -> píxel global Web Mercator no zoom z."""
    n = 256 * 2 ** z
    x = (np.asarray(lon) + 180) / 360 * n
    s = np.sin(np.radians(lat))
    y = (0.5 - np.log((1 + s) / (1 - s)) / (4 * np.pi)) * n
    return x, y


def mapa_base(lat, lon):
    """Descarrega e cola os mosaicos que cobrem o percurso (+ margem). Devolve a imagem e a origem em píxeis."""
    m_por_px = 156543.03 * math.cos(math.radians(np.mean(lat))) / 2 ** ZOOM
    x, y = px_global(lat, lon, ZOOM)
    mg = MARGEM_M / m_por_px
    x0, x1, y0, y1 = x.min() - mg, x.max() + mg, y.min() - mg, y.max() + mg
    tx0, tx1, ty0, ty1 = int(x0 // 256), int(x1 // 256), int(y0 // 256), int(y1 // 256)
    img = Image.new('RGB', ((tx1 - tx0 + 1) * 256, (ty1 - ty0 + 1) * 256))
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            req = urllib.request.Request(URL_TILE.format(z=ZOOM, x=tx, y=ty), headers={'User-Agent': 'va-eskf3d-gif'})
            with urllib.request.urlopen(req, timeout=20) as resp:
                img.paste(Image.open(io.BytesIO(resp.read())).convert('RGB'), ((tx - tx0) * 256, (ty - ty0) * 256))
    ox, oy = tx0 * 256, ty0 * 256
    img = img.crop((int(x0 - ox), int(y0 - oy), int(x1 - ox), int(y1 - oy)))
    return img, (x0, y0), m_por_px


def main():
    f = escolher_ficheiro()
    print(f'A ler {f}')
    t, lat, lon, sig = ler(f)
    base, (x0, y0), m_por_px = mapa_base(lat, lon)
    esc = LARGURA / base.width
    base = base.resize((LARGURA, round(base.height * esc)), Image.LANCZOS)
    # escurece ligeiramente o satélite para o percurso sobressair
    base = Image.blend(base, Image.new('RGB', base.size, (0, 0, 0)), 0.25)
    xg, yg = px_global(lat, lon, ZOOM)
    px, py = (xg - x0) * esc, (yg - y0) * esc
    sem = sig > SIGMA_SEM_GNSS

    # velocidade (km/h) a partir das posições, suavizada a 2 s
    dist = np.hypot(np.diff(px), np.diff(py)) / esc * m_por_px
    v = np.concatenate([[0], dist / np.maximum(np.diff(t), 1e-3)]) * 3.6
    k = max(1, int(2.0 / np.median(np.diff(t))))
    v = np.convolve(v, np.ones(k) / k, mode='same')

    try:
        fonte = ImageFont.truetype('arialbd.ttf', 15)
        fonte_p = ImageFont.truetype('arial.ttf', 11)
    except OSError:
        fonte = fonte_p = ImageFont.load_default()

    paleta = base.quantize(colors=240, method=Image.MEDIANCUT)
    # junta as cores do percurso/legenda à paleta (para não serem aproximadas por cores do satélite)
    pal = paleta.getpalette()[:240 * 3] + list(COR_OK) + list(COR_SEM_GNSS) + [255, 255, 255, 0, 0, 0, 20, 20, 20]
    pal += [0] * (768 - len(pal))
    paleta.putpalette(pal)

    camada = base.copy()          # percurso acumulado (vai-se desenhando por cima)
    d = ImageDraw.Draw(camada)
    frames, i_ant = [], 0
    tempos = list(np.arange(0, t[-1], SEG_POR_FRAME)) + [t[-1]]
    for tf in tempos:
        i = int(np.searchsorted(t, tf, side='right')) - 1
        for j in range(max(i_ant, 1), i + 1, 2):
            a = max(j - 2, 0)
            d.line([(px[a], py[a]), (px[j], py[j])], fill=COR_SEM_GNSS if sem[j] else COR_OK, width=3)
        i_ant = i
        fr = camada.copy()
        df = ImageDraw.Draw(fr)
        cor = COR_SEM_GNSS if sem[i] else COR_OK
        df.ellipse([px[i] - 7, py[i] - 7, px[i] + 7, py[i] + 7], fill=(255, 255, 255), outline=(0, 0, 0))
        df.ellipse([px[i] - 4, py[i] - 4, px[i] + 4, py[i] + 4], fill=cor)
        mm, ss = divmod(int(tf), 60)
        estado = f'sem GNSS  (σ = {sig[i]:.1f} m)' if sem[i] else 'GNSS OK'
        df.rectangle([0, 0, fr.width, 44], fill=(20, 20, 20))
        df.text((10, 5), f'ESKF 3D   {mm:02d}:{ss:02d}   {v[i]:4.0f} km/h', font=fonte, fill=(255, 255, 255))
        df.text((10, 25), estado, font=fonte_p, fill=cor)
        atrib = 'Imagem: Esri World Imagery'
        df.text((fr.width - df.textlength(atrib, font=fonte_p) - 6, fr.height - 16), atrib, font=fonte_p, fill=(255, 255, 255))
        frames.append(fr.quantize(palette=paleta, dither=Image.Dither.NONE))

    frames += [frames[-1]] * int(2500 / MS_POR_FRAME)     # pausa no fim
    SAIDA.parent.mkdir(exist_ok=True)
    frames[0].save(SAIDA, save_all=True, append_images=frames[1:], duration=MS_POR_FRAME, loop=0, optimize=False)
    print(f'GIF gravado: {SAIDA} ({len(frames)} frames, {SAIDA.stat().st_size / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
