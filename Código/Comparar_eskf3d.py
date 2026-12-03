"""Compara duas trajetórias NavSatFix gravadas em MCAP (por omissão o tópico /localizacao/eskf3d).
pip install mcap mcap-ros2-support numpy

Exemplos:
  offline vs tempo real simulado:   python Comparar_eskf3d.py X_eskf3d.mcap X_eskf3d_tempo_real.mcap
  offline vs gravado no carro (nó ROS 2, no mesmo bag dos sensores):
                                    python Comparar_eskf3d.py X_eskf3d.mcap <bag do carro>.mcap

A 2.ª trajetória é interpolada nos instantes da 1.ª (só onde se sobrepõem) e mede-se a distância horizontal.
Uso: python Comparar_eskf3d.py A.mcap B.mcap [tópico]
"""
import math
import sys

import numpy as np
from mcap_ros2.reader import read_ros2_messages

R_TERRA = 6378137.0


def ler(caminho, topico):
    t, lat, lon = [], [], []
    for m in read_ros2_messages(str(caminho), topics=[topico]):
        s = m.ros_msg.header.stamp
        t.append(s.sec + s.nanosec * 1e-9)
        lat.append(m.ros_msg.latitude)
        lon.append(m.ros_msg.longitude)
    if not t:
        sys.exit(f'{caminho}: sem mensagens em {topico}')
    k = np.argsort(t, kind='stable')
    return np.asarray(t)[k], np.asarray(lat)[k], np.asarray(lon)[k]


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    topico = sys.argv[3] if len(sys.argv) > 3 else '/localizacao/eskf3d'
    ta, lata, lona = ler(sys.argv[1], topico)
    tb, latb, lonb = ler(sys.argv[2], topico)
    print(f'A: {len(ta)} posições, {ta[-1] - ta[0]:.0f} s')
    print(f'B: {len(tb)} posições, {tb[-1] - tb[0]:.0f} s (começa {tb[0] - ta[0]:+.1f} s depois de A)')
    dentro = (ta >= tb[0]) & (ta <= tb[-1])
    if not dentro.any():
        sys.exit('As duas trajetórias não se sobrepõem no tempo')
    t = ta[dentro]
    lat0 = math.radians(lata[0])
    de = np.radians(np.interp(t, tb, lonb) - lona[dentro]) * R_TERRA * math.cos(lat0)
    dn = np.radians(np.interp(t, tb, latb) - lata[dentro]) * R_TERRA
    d = np.hypot(de, dn)
    print(f'Distância B-A em {len(t)} instantes comuns ({t[-1] - t[0]:.0f} s): '
          f'mediana {np.median(d) * 100:.2f} cm, p95 {np.percentile(d, 95) * 100:.2f} cm, '
          f'máx. {d.max() * 100:.2f} cm (aos {t[np.argmax(d)] - ta[0]:.0f} s de A)')
    for seg in (10, 60, 300):                      # quanto tempo B demora a convergir para A
        sel = t > tb[0] + seg
        if sel.any():
            print(f'   a partir de {seg:3d} s depois do início de B: mediana {np.median(d[sel]) * 100:.2f} cm, '
                  f'máx. {d[sel].max() * 100:.2f} cm')


if __name__ == '__main__':
    main()
