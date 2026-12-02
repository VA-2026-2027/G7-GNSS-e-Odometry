"""Gera GIFs animados das 6 trajetórias (ESKF 3D, INSPVA, EKF ×2, odometria ×2) sobre imagem de satélite.
pip install mcap mcap-ros2-support numpy pillow

Uso:  python Animar_trajetorias.py [pasta]
      (sem argumento procura os MCAP exportados na pasta data/ do repositório)

Lê os MCAP gerados pelo Interpretação_dados.py (_eskf3d, _kalman_can, _kalman_giro, _odometro, _odometro_giro) e
pelo Exportar_inspva.py (_inspva), descarrega os mosaicos de satélite (Esri World Imagery, precisa de internet) e
desenha cada percurso a crescer no tempo. Todos os GIFs usam a mesma linha de tempo (a da gravação). Nas soluções
que usam GNSS, o troço sem GNSS (σ do ESKF 3D acima de SIGMA_SEM_GNSS: parque subterrâneo) fica a laranja.
Com REFERENCIA = 'inspva', a trajetória da NovAtel aparece também a branco por trás das outras soluções.
Saída: docs/img/trajetoria_<solução>.gif
"""
import io
import math
import sys
import urllib.request
from pathlib import Path

import numpy as np
from mcap_ros2.reader import read_ros2_messages
from PIL import Image, ImageDraw, ImageFont

# (sufixo do ficheiro, título, usa GNSS, largura do GIF em píxeis)
SOLUCOES = [
    ('eskf3d', 'ESKF 3D', True, 480),
    ('inspva', 'INSPVA (NovAtel)', True, 360),
    ('kalman_can', 'EKF odómetro + CAN', True, 360),
    ('kalman_giro', 'EKF odómetro + giroscópio', True, 360),
    ('odometro', 'Odómetro + CAN', False, 360),
    ('odometro_giro', 'Odómetro + giroscópio', False, 360),
]
REFERENCIA = None              # 'inspva' para desenhar a referência a branco por trás das outras soluções
ZOOM_MAX = 17                  # zoom máximo dos mosaicos (17 ≈ 0,9 m/píxel em Aveiro)
MARGEM_M = 60                  # margem à volta do percurso (m)
ASPETO_MAX = 1.4               # altura/largura máxima do GIF (alarga o mapa se o percurso for muito alto)
BARRA_PX = 64                  # altura reservada no topo para a barra do título (píxeis do GIF)
SEG_POR_FRAME = 10.0          # tempo do percurso por frame (s)
MS_POR_FRAME = 80              # duração de cada frame no GIF (ms)
SIGMA_SEM_GNSS = 0.25          # σ horizontal do ESKF 3D (m) acima do qual se considera "sem GNSS"
URL_TILE = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}'
COR_OK = (0, 229, 255)
COR_SEM_GNSS = (255, 150, 0)
COR_REF = (255, 255, 255)

RAIZ = Path(__file__).resolve().parents[2]
PASTA_SAIDA = RAIZ / 'docs' / 'img'


def encontrar(pasta, sufixo):
    fs = sorted(pasta.rglob(f'*_{sufixo}.mcap'), key=lambda p: p.stat().st_mtime)
    return fs[-1] if fs else None


def ler(f):
    """Instantes absolutos (s), lat, lon e σ horizontal (m) das posições válidas do ficheiro."""
    t, lat, lon, sig = [], [], [], []
    for m in read_ros2_messages(str(f)):
        r = m.ros_msg
        if r.status.status < 0 or not math.isfinite(r.latitude) or r.latitude == 0:
            continue
        t.append(r.header.stamp.sec + r.header.stamp.nanosec * 1e-9)
        lat.append(r.latitude)
        lon.append(r.longitude)
        c = r.position_covariance
        sig.append(math.sqrt(max(c[0], 0) + max(c[4], 0)) if r.position_covariance_type > 0 else float('nan'))
    o = np.argsort(t)
    return np.array(t)[o], np.array(lat)[o], np.array(lon)[o], np.array(sig)[o]


def px_global(lat, lon, z):
    """Lat/lon -> píxel global Web Mercator no zoom z."""
    n = 256 * 2 ** z
    x = (np.asarray(lon) + 180) / 360 * n
    s = np.sin(np.radians(lat))
    y = (0.5 - np.log((1 + s) / (1 - s)) / (4 * np.pi)) * n
    return x, y


def mapa_base(lat, lon, largura):
    """Escolhe o zoom, descarrega e cola os mosaicos que cobrem lat/lon (+ margem). Devolve a imagem já à escala
    final, a função lat/lon -> píxel da imagem e os metros por píxel."""
    lat0 = float(np.mean(lat))
    z = ZOOM_MAX
    while True:
        m_px = 156543.03 * math.cos(math.radians(lat0)) / 2 ** z
        x, y = px_global(lat, lon, z)
        mg = MARGEM_M / m_px
        x0, x1, y0, y1 = x.min() - mg, x.max() + mg, y.min() - mg, y.max() + mg
        if (x1 - x0) <= 2.5 * largura or z <= 12:
            break
        z -= 1
    if (y1 - y0) > ASPETO_MAX * (x1 - x0):          # percurso muito alto: alarga o mapa para os lados
        extra = ((y1 - y0) / ASPETO_MAX - (x1 - x0)) / 2
        x0, x1 = x0 - extra, x1 + extra
    y0 -= BARRA_PX * (x1 - x0) / largura             # espaço para a barra do título, no topo
    tx0, tx1, ty0, ty1 = int(x0 // 256), int(x1 // 256), int(y0 // 256), int(y1 // 256)
    img = Image.new('RGB', ((tx1 - tx0 + 1) * 256, (ty1 - ty0 + 1) * 256))
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            req = urllib.request.Request(URL_TILE.format(z=z, x=tx, y=ty), headers={'User-Agent': 'va-trajetorias-gif'})
            with urllib.request.urlopen(req, timeout=20) as resp:
                img.paste(Image.open(io.BytesIO(resp.read())).convert('RGB'), ((tx - tx0) * 256, (ty - ty0) * 256))
    img = img.crop((int(x0 - tx0 * 256), int(y0 - ty0 * 256), int(x1 - tx0 * 256), int(y1 - ty0 * 256)))
    esc = largura / img.width
    img = img.resize((largura, round(img.height * esc)), Image.LANCZOS)
    img = Image.blend(img, Image.new('RGB', img.size, (0, 0, 0)), 0.25)   # escurece para o percurso sobressair

    def para_px(la, lo):
        gx, gy = px_global(la, lo, z)
        return (gx - x0) * esc, (gy - y0) * esc
    return img, para_px, m_px / esc


def intervalos_sem_gnss(t, sig):
    """Intervalos [t_ini, t_fim] em que o σ do ESKF 3D está acima de SIGMA_SEM_GNSS."""
    sem = sig > SIGMA_SEM_GNSS
    sem[:int(np.searchsorted(t, t[0] + 5))] = False   # ignora a convergência inicial
    out, ini = [], None
    for ti, s in zip(t, sem):
        if s and ini is None:
            ini = ti
        elif not s and ini is not None:
            out.append((ini, ti))
            ini = None
    if ini is not None:
        out.append((ini, t[-1]))
    return out


def animar(titulo, usa_gnss, largura, dados, ref, t0, t_fim, gaps, fontes, saida):
    t, lat, lon, sig = dados
    todos_lat = np.concatenate([lat, ref[1]]) if ref is not None else lat
    todos_lon = np.concatenate([lon, ref[2]]) if ref is not None else lon
    base, para_px, m_por_px = mapa_base(todos_lat, todos_lon, largura)
    if ref is not None:                               # referência INSPVA, a branco e fina
        camada_ref = Image.new('RGBA', base.size, (0, 0, 0, 0))
        rx, ry = para_px(ref[1], ref[2])
        ImageDraw.Draw(camada_ref).line(list(zip(rx[::5], ry[::5])), fill=COR_REF + (150,), width=2)
        base = Image.alpha_composite(base.convert('RGBA'), camada_ref).convert('RGB')
    px, py = para_px(lat, lon)
    sem = np.zeros(len(t), bool)
    if usa_gnss:
        for a, b in gaps:
            sem |= (t >= a) & (t <= b)

    dist = np.hypot(np.diff(px), np.diff(py)) * m_por_px
    v = np.concatenate([[0], dist / np.maximum(np.diff(t), 1e-3)]) * 3.6
    k = max(1, int(2.0 / np.median(np.diff(t))))
    v = np.convolve(v, np.ones(k) / k, mode='same')

    fonte, fonte_p = fontes
    paleta = base.quantize(colors=240, method=Image.MEDIANCUT)
    pal = paleta.getpalette()[:240 * 3] + list(COR_OK) + list(COR_SEM_GNSS) + [255, 255, 255, 0, 0, 0, 20, 20, 20,
                                                                              170, 170, 170]
    paleta.putpalette(pal + [0] * (768 - len(pal)))

    camada = base.copy()
    d = ImageDraw.Draw(camada)
    frames, i_ant = [], 0
    atrib = 'Imagem: Esri World Imagery'
    for tf in list(np.arange(t0, t_fim, SEG_POR_FRAME)) + [t_fim]:
        i = int(np.searchsorted(t, tf, side='right')) - 1
        for j in range(max(i_ant, 1), i + 1, 2):
            a = max(j - 2, 0)
            d.line([(px[a], py[a]), (px[j], py[j])], fill=COR_SEM_GNSS if sem[j] else COR_OK, width=3)
        i_ant = max(i, 0)
        fr = camada.copy()
        df = ImageDraw.Draw(fr)
        mm, ss = divmod(int(tf - t0), 60)
        df.rectangle([0, 0, fr.width, 44], fill=(20, 20, 20))
        if i < 0:
            df.text((10, 5), f'{titulo}   {mm:02d}:{ss:02d}', font=fonte, fill=(255, 255, 255))
            df.text((10, 25), 'ainda sem solução (INS a alinhar)', font=fonte_p, fill=(170, 170, 170))
        else:
            cor = COR_SEM_GNSS if sem[i] else COR_OK
            df.ellipse([px[i] - 7, py[i] - 7, px[i] + 7, py[i] + 7], fill=(255, 255, 255), outline=(0, 0, 0))
            df.ellipse([px[i] - 4, py[i] - 4, px[i] + 4, py[i] + 4], fill=cor)
            df.text((10, 5), f'{titulo}   {mm:02d}:{ss:02d}   {v[i]:3.0f} km/h', font=fonte, fill=(255, 255, 255))
            if not usa_gnss:
                estado, cor_txt = 'não usa GNSS', (170, 170, 170)
            elif sem[i]:
                estado = f'sem GNSS  (σ = {sig[i]:.1f} m)' if math.isfinite(sig[i]) else 'sem GNSS'
                cor_txt = COR_SEM_GNSS
            else:
                estado, cor_txt = 'GNSS OK', COR_OK
            df.text((10, 25), estado, font=fonte_p, fill=cor_txt)
        if ref is not None:
            df.text((fr.width - df.textlength('— INSPVA', font=fonte_p) - 6, 50), '— INSPVA', font=fonte_p,
                    fill=(255, 255, 255))
        df.text((fr.width - df.textlength(atrib, font=fonte_p) - 6, fr.height - 16), atrib, font=fonte_p,
                fill=(255, 255, 255))
        frames.append(fr.quantize(palette=paleta, dither=Image.Dither.NONE))

    frames += [frames[-1]] * int(2500 / MS_POR_FRAME)     # pausa no fim
    frames[0].save(saida, save_all=True, append_images=frames[1:], duration=MS_POR_FRAME, loop=0, optimize=False)
    print(f'  {saida.name}: {len(frames)} frames, {saida.stat().st_size / 1e6:.1f} MB')


def main():
    pasta = Path(sys.argv[1]) if len(sys.argv) > 1 else RAIZ / 'data'
    ficheiros = {s: encontrar(pasta, s) for s, *_ in SOLUCOES}
    if ficheiros['eskf3d'] is None:
        sys.exit(f'Não há *_eskf3d.mcap em {pasta} (correr primeiro o Interpretação_dados.py)')
    dados = {s: ler(f) for s, f in ficheiros.items() if f is not None}
    for s, f in ficheiros.items():
        print(f'{s:14s} {f.name if f else "(não encontrado, salta)"}')
    t_eskf, _, _, sig_eskf = dados['eskf3d']
    t0, t_fim = t_eskf[0], t_eskf[-1]                 # linha de tempo comum: a do ESKF 3D (= a da gravação)
    gaps = intervalos_sem_gnss(t_eskf, sig_eskf)
    print('Sem GNSS:', ', '.join(f'{a - t0:.0f}-{b - t0:.0f} s' for a, b in gaps))
    try:
        fontes = (ImageFont.truetype('arialbd.ttf', 15), ImageFont.truetype('arial.ttf', 11))
    except OSError:
        fontes = (ImageFont.load_default(),) * 2
    PASTA_SAIDA.mkdir(parents=True, exist_ok=True)
    ref = dados.get(REFERENCIA)
    for s, titulo, usa_gnss, largura in SOLUCOES:
        if s in dados:
            animar(titulo, usa_gnss, largura, dados[s], ref if s != REFERENCIA else None, t0, t_fim, gaps, fontes,
                   PASTA_SAIDA / f'trajetoria_{s}.gif')


if __name__ == '__main__':
    main()
