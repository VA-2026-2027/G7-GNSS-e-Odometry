"""Exporta a rota do INS da NovAtel (nó /novatel/oem7/inspva) para ser vista no Foxglove (painel Map).
pip install mcap mcap-ros2-support numpy

Uso:  python Exportar_inspva.py [ficheiro.mcap | pasta]
      (sem argumento usa o .mcap mais recente de data/Dados_interpretados_6_soluções)

O /novatel/oem7/inspva é uma mensagem própria da NovAtel (novatel_oem7_msgs/INSPVA): latitude, longitude, altura,
velocidades, roll/pitch/azimute e o estado do INS. O Foxglove não a desenha no mapa, por isso converte-se cada
mensagem num sensor_msgs/NavSatFix (o tipo que o painel Map entende), com o mesmo instante (header.stamp), para
ficar sincronizada com o MCAP original quando se abrem os dois juntos.

Particularidades da configuração NovAtel (SPAN-IGM-A1, firmware OEM6) tratadas aqui:
  - Exportam-se TODAS as mensagens do /inspva (nenhuma é eliminada, ex.: 60992 pontos).
  - Antes de o INS alinhar, o INSPVA vem com latitude = longitude = 0. Esses pontos saem como "sem fix"
    (status NO_FIX, lat/lon NaN) em vez de aparecerem num falso (0, 0) no mapa.
  - Estado do INS (InertialSolutionStatus) -> status do NavSatFix:
        3 INS_SOLUTION_GOOD, 7 INS_ALIGNMENT_COMPLETE  -> STATUS_FIX (0)
        6 INS_SOLUTION_FREE (sem GNSS, ex. na cave: o INS segue só com a IMU) -> STATUS_FIX (0), a rota continua
        restantes (a alinhar, alta variância, ...)     -> STATUS_FIX (0) se tiver posição, NO_FIX (-1) se não
  - A altura do INSPVA é elipsoidal (WGS84), o mesmo referencial do campo altitude do NavSatFix.
  - Incerteza: o INSPVA não traz desvios-padrão; vêm do /novatel/oem7/inspvax (1 Hz). Cada INSPVA usa o σ do
    último INSPVAX (σ lat/lon/altura -> position_covariance diagonal, tipo DIAGONAL_KNOWN). Sem INSPVAX ->
    covariância desconhecida.
  - A posição é a do ponto de saída configurado no SPAN (por omissão o centro do IMU), sem braço de antena.
"""
import math
import sys
from pathlib import Path

import numpy as np
from mcap.exceptions import RecordLengthLimitExceeded
from mcap_ros2.reader import read_ros2_messages
from mcap_ros2.writer import Writer

TOPICO_INS = '/novatel/oem7/inspva'             # NovAtel SPAN: INSPVA (posição, velocidade e atitude do INS)
TOPICO_INS_DESVIO = '/novatel/oem7/inspvax'     # NovAtel SPAN: INSPVAX (posição + desvios-padrão, 1 Hz)
TOPICO_SAIDA = '/localizacao/inspva'            # tópico no MCAP gerado (NavSatFix, para o painel Map)
SUFIXO_SAIDA = '_inspva'                        # <nome>_inspva.mcap, ao lado do original
FRAME_ID = 'gps_link'
# ficheiros gerados pelos scripts de interpretação: nunca são lidos como entrada
SUFIXOS_GERADOS = ('_odometro', '_odometro_giro', '_kalman', '_kalman_can', '_kalman_giro', '_eskf', '_eskf_can',
                   '_eskf_giro', '_eskf3d', '_inspva')

NOMES_ESTADO_INS = {0: 'INS_INACTIVE', 1: 'INS_ALIGNING', 2: 'INS_HIGH_VARIANCE', 3: 'INS_SOLUTION_GOOD',
                    6: 'INS_SOLUTION_FREE', 7: 'INS_ALIGNMENT_COMPLETE', 8: 'DETERMINING_ORIENTATION',
                    9: 'WAITING_INITIALPOS', 10: 'WAITING_AZIMUTH', 11: 'INITIALIZING_BIASES',
                    12: 'MOTION_DETECT'}

STATUS_NO_FIX, STATUS_FIX = -1, 0
COV_DESCONHECIDA, COV_DIAGONAL = 0, 2

_SEP = "=" * 80 + "\n"
MSGDEF_NAVSATFIX = (
    "std_msgs/Header header\nsensor_msgs/NavSatStatus status\n"
    "float64 latitude\nfloat64 longitude\nfloat64 altitude\n"
    "float64[9] position_covariance\nuint8 position_covariance_type\n"
    + _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
    + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
    + _SEP + "MSG: sensor_msgs/NavSatStatus\nint8 status\nuint16 service\n")


def escolher_ficheiro():
    if len(sys.argv) > 1:
        caminho = Path(sys.argv[1])
    else:
        caminho = Path(__file__).resolve().parents[2] / 'data' / 'Dados_interpretados_6_soluções'
        print(f'Nenhum caminho indicado. A utilizar: {caminho}')
    if caminho.is_dir():
        mcaps = sorted((p for p in caminho.glob('*.mcap') if not p.stem.endswith(SUFIXOS_GERADOS)),
                       key=lambda p: p.stat().st_mtime)
        if not mcaps:
            sys.exit(f'Não há ficheiros .mcap em {caminho}')
        return mcaps[-1]
    return caminho


def tempo_ns(m, msg):
    """Instante da medição (ns): header.stamp do driver ou, se não houver, o instante de gravação."""
    if hasattr(msg, 'header'):
        s = msg.header.stamp
        ns = int(s.sec) * 10 ** 9 + int(s.nanosec)
        if ns > 0:
            return ns
    return int(m.log_time_ns)


def ler(mcap_file):
    ins = []                    # (t_ns, lat, lon, altura, estado do INS)
    desvios_t, desvios = [], [] # INSPVAX: t_ns, (σ lat, σ lon, σ altura) em m
    try:
        for m in read_ros2_messages(str(mcap_file), topics=[TOPICO_INS, TOPICO_INS_DESVIO]):
            msg = m.ros_msg
            t = tempo_ns(m, msg)
            if m.channel.topic == TOPICO_INS:
                ins.append((t, float(msg.latitude), float(msg.longitude), float(getattr(msg, 'height', 0.0)),
                            int(msg.status.status)))
            else:
                desvios_t.append(t)
                desvios.append((float(msg.latitude_stdev), float(msg.longitude_stdev), float(msg.height_stdev)))
    except RecordLengthLimitExceeded:
        print('AVISO: o ficheiro termina a meio de um registo (gravação interrompida); usa-se o que foi lido.')
    ins.sort(key=lambda r: r[0])
    ordem = np.argsort(desvios_t, kind='stable')
    return ins, np.asarray(desvios_t, dtype=np.int64)[ordem], np.asarray(desvios, float).reshape(-1, 3)[ordem]


def exportar(caminho, ins, desvios_t, desvios):
    n_sem_pos = n_com_sigma = 0
    contagem = {}
    with open(caminho, 'wb') as f:
        wr = Writer(f)
        esquema = wr.register_msgdef('sensor_msgs/msg/NavSatFix', MSGDEF_NAVSATFIX)
        for t, lat, lon, alt, estado in ins:
            contagem[estado] = contagem.get(estado, 0) + 1
            sem_pos = (lat == 0.0 and lon == 0.0) or not (math.isfinite(lat) and math.isfinite(lon))
            cov, tipo = [0.0] * 9, COV_DESCONHECIDA
            if sem_pos:
                n_sem_pos += 1
                lat = lon = alt = float('nan')
                status = STATUS_NO_FIX
            else:
                status = STATUS_FIX
                k = int(np.searchsorted(desvios_t, t, side='right')) - 1   # último INSPVAX até este instante
                if k >= 0:
                    s_lat, s_lon, s_alt = desvios[k]
                    if s_lat > 0 and s_lon > 0:
                        # position_covariance em ENU (linha-a-linha): [E, N, U] = [σ lon², σ lat², σ alt²]
                        cov[0], cov[4], cov[8] = s_lon ** 2, s_lat ** 2, s_alt ** 2
                        tipo = COV_DIAGONAL
                        n_com_sigma += 1
            wr.write_message(TOPICO_SAIDA, esquema, {
                'header': {'stamp': {'sec': t // 10 ** 9, 'nanosec': t % 10 ** 9}, 'frame_id': FRAME_ID},
                'status': {'status': status, 'service': 1},          # service 1 = GPS
                'latitude': lat, 'longitude': lon, 'altitude': alt,
                'position_covariance': cov, 'position_covariance_type': tipo}, log_time=t, publish_time=t)
        wr.finish()
    print(f'Exportado: {caminho} ({TOPICO_SAIDA}, sensor_msgs/NavSatFix)')
    print(f'   {len(ins)} mensagens do {TOPICO_INS} -> {len(ins)} pontos (nenhum eliminado)')
    print(f'   {n_sem_pos} sem posição (INS a alinhar, lat=lon=0) -> exportados como NO_FIX')
    print(f'   {n_com_sigma} com incerteza do {TOPICO_INS_DESVIO}')
    print('   estado do INS:')
    for estado, n in sorted(contagem.items()):
        print(f'      {estado:2d} {NOMES_ESTADO_INS.get(estado, "?"):24s} {n}')


if __name__ == '__main__':
    mcap_file = escolher_ficheiro()
    print(f'A ler: {mcap_file}')
    ins, desvios_t, desvios = ler(mcap_file)
    if not ins:
        sys.exit(f'O ficheiro não tem mensagens em {TOPICO_INS}')
    exportar(mcap_file.with_name(mcap_file.stem + SUFIXO_SAIDA + '.mcap'), ins, desvios_t, desvios)
    print('No Foxglove: abrir este ficheiro juntamente com o MCAP original e, no painel Map, ativar '
          f'o tópico {TOPICO_SAIDA}.')
