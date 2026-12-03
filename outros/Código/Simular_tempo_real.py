"""Simula o modo de TEMPO REAL a partir de um MCAP gravado, sem ROS nem Docker.
pip install mcap mcap-ros2-support numpy

Entrega as mensagens dos sensores ao LocalizadorTempoReal (o mesmo código que o nó ROS 2 eskf3d_no corre no carro)
uma a uma, pela ordem e com a hora a que chegaram na gravação. Serve para testar o tempo real em casa:
  - grava <nome>_eskf3d_tempo_real.mcap (/localizacao/eskf3d, sensor_msgs/NavSatFix), para o Foxglove;
  - diz se o Python é rápido o suficiente (tempo de cálculo vs duração da gravação) e o atraso das estimativas.
Para comparar com o ESKF 3D offline: python Comparar_eskf3d.py <nome>_eskf3d.mcap <nome>_eskf3d_tempo_real.mcap

Uso: python Simular_tempo_real.py [ficheiro.mcap | pasta]   (por omissão: o .mcap mais recente de data/Dados_recolhidos)
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
from mcap_ros2.reader import read_ros2_messages
from mcap_ros2.writer import Writer

RAIZ = Path(__file__).resolve().parents[2]                # raiz do repositório (este script está em outros/Código/)
sys.path.insert(0, str(RAIZ / 'src' / 'va_g07'))
from va_g07.eskf3d import LocalizadorTempoReal  # noqa: E402

TOPICOS = {                                   # tópico -> tipo de mensagem do LocalizadorTempoReal
    '/novatel/oem7/rawimusx': 'imu',
    '/novatel/oem7/fix': 'fix',
    '/novatel/oem7/bestvel': 'vel',
    '/novatel/oem7/inspva': 'ins',
    '/novatel/oem7/inspvax': 'insx',
    '/encoder/posicao': 'odo',
    '/can/steering_angle': 'can',
    '/tf_static': 'tf',
}
ATRASO = 0.1                                  # s de espera pelas mensagens atrasadas (igual ao params.yaml)
TOPICO_SAIDA = '/localizacao/eskf3d'
SUFIXOS_EXPORTADOS = ('_odometro', '_odometro_giro', '_kalman_can', '_kalman_giro', '_eskf3d', '_eskf_can',
                      '_eskf_giro', '_inspva', '_eskf3d_tempo_real')

_SEP = "=" * 80 + "\n"
MSGDEF_NAVSATFIX = (
    "std_msgs/Header header\nsensor_msgs/NavSatStatus status\n"
    "float64 latitude\nfloat64 longitude\nfloat64 altitude\n"
    "float64[9] position_covariance\nuint8 position_covariance_type\n"
    + _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
    + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
    + _SEP + "MSG: sensor_msgs/NavSatStatus\nint8 status\nuint16 service\n")


def escolher_ficheiro():
    caminho = Path(sys.argv[1]) if len(sys.argv) > 1 else RAIZ / 'data' / 'Dados_recolhidos'
    if caminho.is_dir():
        mcaps = sorted((p for p in caminho.glob('*.mcap') if not p.stem.endswith(SUFIXOS_EXPORTADOS)),
                       key=lambda p: p.stat().st_mtime)
        if not mcaps:
            sys.exit(f'Não há ficheiros .mcap em {caminho}')
        return mcaps[-1]
    return caminho


def main():
    entrada = escolher_ficheiro()
    saida = entrada.with_name(entrada.stem + '_eskf3d_tempo_real.mcap')
    print(f'A ler {entrada}')
    loc = LocalizadorTempoReal(atraso=ATRASO)
    n_msgs, t_calc, t_ini, t_fim = 0, 0.0, None, None
    atrasos, estado_ant = [], None
    with open(saida, 'wb') as f:
        wr = Writer(f)
        esquema = wr.register_msgdef('sensor_msgs/msg/NavSatFix', MSGDEF_NAVSATFIX)

        def gravar(saidas, t_chegada):
            for s in saidas:
                ns = int(round(s.t * 1e9))
                cov = [0.0] * 9
                cov[0], cov[4], cov[8] = float(s.sig_e) ** 2, float(s.sig_n) ** 2, 1e6
                wr.write_message(TOPICO_SAIDA, esquema, {
                    'header': {'stamp': {'sec': ns // 10 ** 9, 'nanosec': ns % 10 ** 9}, 'frame_id': 'base_link'},
                    'status': {'status': 0, 'service': 0},
                    'latitude': float(s.lat), 'longitude': float(s.lon),
                    'altitude': 0.0,                             # só 2D, como o offline
                    'position_covariance': cov, 'position_covariance_type': 2}, log_time=ns, publish_time=ns)
                atrasos.append(t_chegada - s.t)

        for m in read_ros2_messages(str(entrada), topics=list(TOPICOS)):
            t_chegada = m.log_time_ns * 1e-9            # a hora a que a mensagem chegou ao portátil
            t_ini = t_chegada if t_ini is None else t_ini
            t_fim = t_chegada
            c0 = time.perf_counter()
            saidas = loc.mensagem(TOPICOS[m.channel.topic], m.ros_msg, t_chegada)
            t_calc += time.perf_counter() - c0
            n_msgs += 1
            gravar(saidas, t_chegada)
            if loc.estado != estado_ant:
                print(f'  t = {t_chegada - t_ini:7.1f} s: {loc.estado}')
                estado_ant = loc.estado
        gravar(loc.terminar(), t_fim)
        wr.finish()

    dur = t_fim - t_ini
    print(f'\n{n_msgs} mensagens, {dur:.0f} s de gravação; cálculo: {t_calc:.1f} s '
          f'-> {dur / t_calc:.1f}x mais rápido que o tempo real ({t_calc / dur * 100:.0f} % de um núcleo)')
    if atrasos:
        a = np.asarray(atrasos) * 1e3
        print(f'Atraso das estimativas (chegada da medição -> estimativa pronta, sem o tempo de cálculo): '
              f'mediana {np.median(a):.0f} ms, p99 {np.percentile(a, 99):.0f} ms, máx. {a.max():.0f} ms')
    if loc.filtro is not None:
        print(f'Filtro iniciado {loc.t_inicio - t_ini:.1f} s após o início da gravação; '
              f'escala do odómetro final {loc.filtro.k:.4f}')
    print(f'Contagens: {loc.contagens}')
    print(f'Gravado: {saida} ({TOPICO_SAIDA}, {loc.contagens["saidas"]} posições)')
    if loc.filtro is None:
        print(f'AVISO: o filtro não chegou a iniciar ({loc.estado})')


if __name__ == '__main__':
    main()
