"""Simulador do carro real (ROS 2 / MCAP): grava SÓ o que o carro grava de verdade.

Define-se a TRAJETÓRIA na secção de configuração abaixo. O simulador:
  1. constrói o percurso (por estrada via OSRM/OpenStreetMap, em linha reta entre pontos, ou a partir de um GPX)
  2. simula o carro a conduzir pela faixa da direita (abranda nas curvas, acelera/trava de forma suave)
  3. simula os sensores do carro com erros realistas e grava-os num ficheiro .mcap:

  Fonte                         Tópico (TOPICO_*)            Tipo                                     Freq.
  CAN bus - velocidade rodas    /can/wheel_speeds            sensor_msgs/msg/JointState               50 Hz
      velocity = [fl, fr, rl, rr] em km/h (sensores ABS: sem sentido de marcha, 0 abaixo de ~1 km/h)
  CAN bus - ângulo da roda      /can/steering_angle          ackermann_msgs/msg/AckermannDriveStamped 100 Hz
      drive.steering_angle = ângulo de viragem das rodas da frente (rad)
  NovAtel GNSS (OEM615)         /novatel/oem7/fix            sensor_msgs/msg/NavSatFix                20 Hz
      posição da ANTENA (lat, lon, alt) + covariância; sem solução: status -1 e NaN
                                /novatel/oem7/fix_velocity   geometry_msgs/msg/TwistWithCovarianceStamped 20 Hz
      velocidade da antena (Este, Norte, Cima)
  NovAtel SPAN (IMU + INS)      /novatel/oem7/imu/data       sensor_msgs/msg/Imu                      200 Hz
      acelerómetro + giroscópio (x frente, y esquerda, z cima) + orientação do INS (rumo ENU: 0 = Este);
      antes do alinhamento do INS a orientação vem marcada como desconhecida (orientation_covariance[0] = -1)

  Realismo: carimbos de tempo (header.stamp) da medição e log_time com o atraso de cada driver; tópicos
  não sincronizados entre si; braço da antena GNSS; falhas de GNSS em parques/túneis com reconvergência
  do RTK; alinhamento cinemático do INS; raio real das rodas diferente do nominal; offset na direção.
  Os nomes dos tópicos têm de ser os mesmos do Interpretação_dados.py (e do carro: confirmar no 1.º MCAP real).

  NÃO vai para o MCAP (o carro real não tem): a pose real do carro. Com GUARDAR_REFERENCIA = True é guardada
  à parte em <SAIDA>_referencia.csv, só para validar o processamento.

Uso:
  python gerar_dados.py              -> usa a trajetória definida em PONTOS / MODO_ROTA
  python gerar_dados.py rota.gpx     -> usa um percurso GPX (ex.: gpx.studio), ignorando PONTOS

pip install mcap mcap-ros2-support
"""
import json
import math
import os
import random
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET

from mcap_ros2.writer import Writer

# ##########################################################################################
#                                    CONFIGURAÇÃO
# ##########################################################################################

# ------------------------------------- TRAJETÓRIA -----------------------------------------
# Pontos (lat, lon) por onde o carro tem de passar, por ordem (o primeiro é o início, o último o fim).
PONTOS = [
    (40.63129, -8.65765),     # Universidade de Aveiro - Reitoria (início)
    (40.626344, -8.644974),   # Parque de Estacionamento (subterrâneo) do Glicínias Plaza (OpenStreetMap)
    (40.64110, -8.65120),     # Fórum Aveiro (fim)
]
# Como ligar os PONTOS:
#   "estrada" -> rota real por estrada (OSRM/OpenStreetMap) a passar por todos os PONTOS (precisa de internet;
#                se falhar usa a última rota guardada em ROTA_GPX_CACHE, e se não houver liga em linha reta)
#   "linha"   -> liga os PONTOS em linha reta (útil para percursos simples, ex.: dentro do campus)
MODO_ROTA = "estrada"

# Paragens intermédias: {índice do ponto em PONTOS: segundos parado}
PARAGENS = {1:60.0}            # fica 60 s estacionado no parque do Glicínias

# Zonas sem sinal GNSS (parques subterrâneos, túneis...): (lat, lon, raio em m).
# Dentro da zona o recetor não tem solução (/fix com status -1 = NO_FIX, sem /fix_velocity).
ZONAS_SEM_GNSS = [
    (40.626344, -8.644974, 35.0),   # parque subterrâneo do Glicínias Plaza (rampa + interior)
]
GNSS_REAQUISICAO_S = 5.0        # depois de sair da zona, o recetor demora a voltar a ter solução (s)
GNSS_CONVERGENCIA_S = 30.0      # RTK: depois de voltar a solução, tempo até voltar a "RTK fixed" (solução float)
SIGMA_FLOAT_H = 0.30            # erro extra (m, por eixo) da solução float logo após a reaquisição
ROTA_GPX_CACHE = "rota_osrm.gpx"   # a rota por estrada obtida é guardada aqui
SAIDA = "dados_simulados.mcap"     # ficheiro gerado
GUARDAR_REFERENCIA = True          # guarda a pose real num CSV à parte (nunca dentro do MCAP)

# ------------------------------- TÓPICOS (iguais aos do carro) -------------------------------
TOPICO_RODAS = "/can/wheel_speeds"           # CAN: velocidade das 4 rodas (km/h)
TOPICO_DIRECAO = "/can/steering_angle"       # CAN: ângulo da roda
TOPICO_GNSS = "/novatel/oem7/fix"            # NovAtel: posição GNSS
TOPICO_GNSS_VEL = "/novatel/oem7/fix_velocity"   # NovAtel: velocidade GNSS
TOPICO_INS = "/novatel/oem7/imu/data"        # NovAtel SPAN: IMU + orientação do INS

# --------------------------------------- CONDUÇÃO -----------------------------------------
V_MAX = 30 / 3.6        # velocidade máxima (m/s): 30 km/h em cidade
A_LAT_MAX = 2.0         # aceleração lateral máxima nas curvas (m/s²)
A_LONG = 1.5            # aceleração / travagem (m/s²)
PARADO_FIM = 3.0        # segundos parado no fim do percurso
LARGURA_FAIXA = 3.5     # largura da faixa (m): o carro anda a meio da faixa da direita
FREQ = 200              # frequência da simulação = frequência do IMU do SPAN-IGM-A1 (200 Hz)
DT = 1 / FREQ
FREQ_RODAS = 50         # frequência da trama CAN com a velocidade das rodas (Hz)
FREQ_DIRECAO = 100      # frequência da trama CAN com o ângulo da roda (Hz)

# --------------------------------------- VEÍCULO ------------------------------------------
TRACK_WIDTH = 1.6       # distância entre rodas do mesmo eixo (m)
WHEEL_BASE = 2.7        # distância entre eixos (m)
ANTENA_XY = (1.2, 0.0)  # posição da antena GNSS em relação ao centro do eixo traseiro (m: x frente, y esquerda)

# --------------------------------------- SENSORES -----------------------------------------
# GNSS: recetor OEM615 do SPAN-IGM-A1 + antena GPS-702-GG (L1/L2, GPS+GLONASS)
# Modo de posicionamento (datasheet SPAN-IGM-A1, "Horizontal Position Accuracy (RMS)"):
#   "SP"   single point L1/L2   1.2 m        (sem correções)
#   "SBAS"                      60 cm        (correções por satélite, ex.: EGNOS)
#   "DGPS"                      40 cm        (correções de uma estação de referência)
#   "RTK"                       1 cm + 1 ppm (correções RTK de uma estação base, ex.: NTRIP)
MODO_GNSS = "RTK"
PRECISAO_GNSS = {               # (horizontal RMS, vertical RMS) em metros
    "SP":   (1.2, 0.6),         # vertical: tabela SPAN (SP, 0 s de falha)
    "SBAS": (0.6, 0.9),         # vertical não indicado no datasheet: estimativa 1,5 × horizontal
    "DGPS": (0.4, 0.6),         # vertical não indicado no datasheet: estimativa 1,5 × horizontal
    "RTK":  (0.01, 0.03),       # vertical: tabela SPAN (RTK, 0 s de falha)
}
BASELINE_KM = 5.0               # RTK: distância à estação base (km); soma 1 ppm = 1 mm por km
FREQ_GPS = 20                   # Hz (GNSS position: 20 Hz)
FRACAO_DERIVA = 0.8             # fração da variância do erro que varia lentamente (multipath, atmosfera)...
TAU_GPS = 30.0                  # ... com tempo de correlação de 30 s (processo de Gauss-Markov); o resto é branco
SIGMA_GPS_VEL_H = 0.020         # velocidade horizontal RMS (m/s) - tabela SPAN
SIGMA_GPS_VEL_V = 0.010         # velocidade vertical RMS (m/s) - tabela SPAN
ALT0 = 10.0                     # altitude do terreno (Aveiro é praticamente ao nível do mar)

# CAN bus do carro: velocidade das rodas (sensores ABS) -> odómetro
ERRO_ESCALA = 0.003             # rodas reais 0,3 % maiores que o nominal -> erro de distância
ERRO_RAIO_DIF = 2e-5            # diferença relativa entre raio esquerdo/direito
SIGMA_ESCORREGA = 0.002         # escorregamento aleatório (fração da velocidade em cada amostra)
RODAS_SIGMA_KMH = 0.03          # ruído da velocidade de cada roda (km/h)
RODAS_RESOLUCAO_KMH = 0.01      # resolução do sinal no CAN (km/h)
RODAS_V_MIN_KMH = 1.0           # abaixo disto os sensores ABS não medem (dão 0)

# CAN bus do carro: ângulo de viragem das rodas da frente (dá a rotação à odometria)
CAN_OFFSET_DEG = 0.02           # desalinhamento/calibração do sensor de direção (º na roda) -> deriva de rumo
CAN_SIGMA_DEG = 0.02            # ruído do ângulo (º na roda)
CAN_RESOLUCAO_DEG = 0.01        # resolução do sinal no CAN (º na roda)

# IMU do SPAN-IGM-A1 (datasheet, "IMU Performance") - a 200 Hz (= FREQ)
GYR_BIAS_DEG_H = 6.0            # gyro rate bias stability: 6 º/h
GYR_ARW_DEG_SQRTH = 0.30        # gyro angular random walk: 0.30 º/√h
ACC_BIAS_MG = 0.1               # accelerometer bias stability: 0.1 mg
ACC_VRW_MS_SQRTH = 0.029        # accelerometer velocity random walk: 0.029 m/s/√h
YAW_RMS_DEG = 0.150             # heading da solução SPAN (RTK/SP, sem falhas): 0.150º RMS
INS_V_ALINHAMENTO = 5.0         # velocidade (m/s) para o alinhamento cinemático do INS (SETALIGNMENTVEL)
G = 9.80665                     # parado, o acelerómetro mede +g em z

# conversão para unidades SI e para ruído por amostra (ruído branco: σ = random walk × √freq)
SIGMA_GYR = math.radians(GYR_ARW_DEG_SQRTH) / 60 * math.sqrt(FREQ)     # rad/s por amostra
SIGMA_ACC = ACC_VRW_MS_SQRTH / 60 * math.sqrt(FREQ)                    # m/s² por amostra
BIAS_GYR_SIGMA = math.radians(GYR_BIAS_DEG_H) / 3600                   # rad/s
BIAS_ACC_SIGMA = ACC_BIAS_MG * 1e-3 * G                                # m/s²
SIGMA_YAW = math.radians(YAW_RMS_DEG)

SEMENTE = 7             # semente aleatória (mesma semente -> mesmos dados)

# ##########################################################################################

R_TERRA = 6378137.0
OSRM_URL = "https://router.project-osrm.org/route/v1/driving/{coords}?overview=full&geometries=geojson"


# ------------------------------- definições das mensagens ROS 2 -------------------------------
SEP = "=" * 80 + "\n"
_HEADER = (SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
           + SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n")
_QUAT = SEP + "MSG: geometry_msgs/Quaternion\nfloat64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
_VEC3 = SEP + "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n"
_TWIST = SEP + "MSG: geometry_msgs/Twist\ngeometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n"
_TWIST_COV = SEP + "MSG: geometry_msgs/TwistWithCovariance\ngeometry_msgs/Twist twist\nfloat64[36] covariance\n"

MSGDEFS = {
    "sensor_msgs/msg/NavSatFix": (
        "std_msgs/Header header\nsensor_msgs/NavSatStatus status\n"
        "float64 latitude\nfloat64 longitude\nfloat64 altitude\n"
        "float64[9] position_covariance\nuint8 position_covariance_type\n" + _HEADER
        + SEP + "MSG: sensor_msgs/NavSatStatus\nint8 status\nuint16 service\n"),
    "geometry_msgs/msg/TwistWithCovarianceStamped": (
        "std_msgs/Header header\ngeometry_msgs/TwistWithCovariance twist\n" + _HEADER + _TWIST_COV + _TWIST + _VEC3),
    "sensor_msgs/msg/JointState": (
        "std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\n"
        + _HEADER),
    "sensor_msgs/msg/Imu": (
        "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\n"
        "geometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\n"
        "geometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance\n"
        + _HEADER + _QUAT + _VEC3),
    "ackermann_msgs/msg/AckermannDriveStamped": (
        "std_msgs/Header header\nackermann_msgs/AckermannDrive drive\n" + _HEADER
        + SEP + "MSG: ackermann_msgs/AckermannDrive\nfloat32 steering_angle\nfloat32 steering_angle_velocity\n"
                "float32 speed\nfloat32 acceleration\nfloat32 jerk\n"),
}


def header(ns, frame):
    return {"stamp": {"sec": ns // 10**9, "nanosec": ns % 10**9}, "frame_id": frame}


def quat_z(th):
    return {"x": 0.0, "y": 0.0, "z": math.sin(th / 2), "w": math.cos(th / 2)}


def vec3(v):
    return {"x": v[0], "y": v[1], "z": v[2]}


def diag(valores, n):
    """Matriz de covariância n×n (em lista) com os valores na diagonal."""
    c = [0.0] * (n * n)
    for i, val in enumerate(valores):
        c[i * (n + 1)] = val
    return c


# ############################################################################################
#                                       1. PERCURSO
# ############################################################################################
def ler_gpx(caminho):
    """Lê pontos de trilho (trkpt), rota (rtept) ou waypoints (wpt) de um GPX."""
    raiz = ET.parse(caminho).getroot()
    for tag in ("trkpt", "rtept", "wpt"):
        pts = [(float(e.get("lat")), float(e.get("lon"))) for e in raiz.iter() if e.tag.endswith(tag)]
        if len(pts) >= 2:
            return pts
    raise ValueError("O GPX não tem pontos suficientes")


def guardar_gpx(pontos, caminho):
    with open(caminho, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<gpx version="1.1" creator="gerar_dados">'
                '<trk><trkseg>\n')
        for la, lo in pontos:
            f.write(f'<trkpt lat="{la:.7f}" lon="{lo:.7f}"/>\n')
        f.write('</trkseg></trk></gpx>\n')


def rota_osrm(pontos):
    """Pede ao OSRM (dados OpenStreetMap) a rota de carro pelas estradas. Devolve [(lat, lon), ...]."""
    coords = ";".join(f"{lo:.6f},{la:.6f}" for la, lo in pontos)
    req = urllib.request.Request(OSRM_URL.format(coords=coords), headers={"User-Agent": "gerar_dados"})
    with urllib.request.urlopen(req, timeout=20) as r:
        dados = json.load(r)
    if dados.get("code") != "Ok":
        raise RuntimeError(f"OSRM: {dados.get('code')}")
    return [(la, lo) for lo, la in dados["routes"][0]["geometry"]["coordinates"]]


def obter_percurso():
    """Devolve a lista de pontos (lat, lon) do percurso, conforme a configuração."""
    if len(sys.argv) > 1:
        print(f"Percurso: GPX {sys.argv[1]}")
        return ler_gpx(sys.argv[1])
    if MODO_ROTA == "linha":
        print("Percurso: PONTOS ligados em linha reta")
        return list(PONTOS)
    if MODO_ROTA != "estrada":
        raise ValueError(f'MODO_ROTA inválido: "{MODO_ROTA}" (usa "estrada" ou "linha")')
    try:
        pts = rota_osrm(PONTOS)
        guardar_gpx(pts, ROTA_GPX_CACHE)
        print(f"Percurso: rota por estrada do OSRM ({len(pts)} pontos) -> guardada em {ROTA_GPX_CACHE}")
        return pts
    except Exception as e:
        if os.path.exists(ROTA_GPX_CACHE):
            print(f"AVISO: OSRM falhou ({e}); a usar a rota guardada em {ROTA_GPX_CACHE}")
            return ler_gpx(ROTA_GPX_CACHE)
        print(f"AVISO: OSRM falhou ({e}) e não há rota guardada; a ligar os PONTOS em linha reta.")
        return list(PONTOS)


class Projecao:
    """lat/lon <-> metros (x = Este, y = Norte) à volta de uma origem (como o latlon2local do MATLAB)."""
    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.k = math.cos(math.radians(lat0))

    def para_xy(self, lat, lon):
        return (math.radians(lon - self.lon0) * R_TERRA * self.k,
                math.radians(lat - self.lat0) * R_TERRA)

    def para_latlon(self, x, y):
        return (self.lat0 + math.degrees(y / R_TERRA),
                self.lon0 + math.degrees(x / (R_TERRA * self.k)))


def densificar(pts, passo=1.0):
    """Pontos a cada ~1 m ao longo da polilinha."""
    out = [pts[0]]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / passo))
        for i in range(1, n + 1):
            out.append((x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n))
    return out


def deslocar_direita(caminho, d):
    """Desloca o caminho d metros para a direita do sentido de marcha (faixa da direita)."""
    n = len(caminho)
    out = []
    for i, (x, y) in enumerate(caminho):
        a, b = caminho[max(0, i - 4)], caminho[min(n - 1, i + 4)]   # rumo suavizado (~8 m)
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        out.append((x + d * math.sin(h), y - d * math.cos(h)))
    return densificar(out)       # volta a ~1 m entre pontos (a simulação conta com isso)


# ############################################################################################
#                                 2. MOVIMENTO DO CARRO
# ############################################################################################
def simular_movimento(caminho, paragens=()):
    """Carro (modelo unicycle) a seguir o caminho com pure pursuit.
    paragens: lista de (índice do caminho, segundos parado) - o carro trava, fica parado e volta a arrancar.
    Devolve a ground truth: lista de (t, x, y, rumo, v, w, a_long) a FREQ Hz."""
    x, y = caminho[0]
    th = math.atan2(caminho[5][1] - y, caminho[5][0] - x)
    v, idx, t = 0.0, 0, 0.0
    total = len(caminho) - 1
    estados = []
    t_parado = None
    paragens = sorted(paragens)
    t_inicio_paragem = None
    while True:
        # ponto do caminho mais próximo (só avança)
        while idx < total and math.hypot(caminho[idx + 1][0] - x, caminho[idx + 1][1] - y) <= \
                math.hypot(caminho[idx][0] - x, caminho[idx][1] - y):
            idx += 1
        restante = total - idx           # ~metros até ao fim
        # próxima paragem intermédia: trava para parar lá e fica o tempo pedido
        if paragens:
            idx_p, dur_p = paragens[0]
            falta_p = idx_p - idx
            if falta_p <= 1 and v < 0.05:
                t_inicio_paragem = t if t_inicio_paragem is None else t_inicio_paragem
                if t - t_inicio_paragem >= dur_p:
                    paragens.pop(0)
                    t_inicio_paragem = None
                else:
                    restante = 0         # mantém-se parado
            else:
                restante = min(restante, max(falta_p, 0))
        Ld = max(4.0, 1.2 * v)           # distância de lookahead
        tx, ty = caminho[min(total, idx + int(Ld))]
        alpha = math.atan2(ty - y, tx - x) - th
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        curv = 2 * math.sin(alpha) / max(Ld, 1e-3)

        # curvatura máxima nos próximos ~25 m -> abrandar antes das curvas
        k_frente = abs(curv)
        for a in range(idx, min(total - 2, idx + 25), 2):
            (x0, y0), (x1, y1), (x2, y2) = caminho[a], caminho[a + 1], caminho[a + 2]
            h1, h2 = math.atan2(y1 - y0, x1 - x0), math.atan2(y2 - y1, x2 - x1)
            k_frente = max(k_frente, 0.5 * abs(math.atan2(math.sin(h2 - h1), math.cos(h2 - h1))))
        v_alvo = min(V_MAX, math.sqrt(A_LAT_MAX / max(k_frente, 1e-4)),
                     math.sqrt(2 * A_LONG * max(restante - 0.5, 0.0)))
        v = min(v + A_LONG * DT, v_alvo) if v_alvo > v else max(v - 2 * A_LONG * DT, v_alvo)
        if restante <= 1 and v < 0.05:
            v = 0.0
            if idx >= total - 1:         # parado no FIM do percurso
                t_parado = t if t_parado is None else t_parado
        w = v * curv
        estados.append([t, x, y, th, v, w])
        if t_parado is not None and t - t_parado >= PARADO_FIM:
            break
        th += w * DT
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        t += DT
        if t > 7200:
            raise RuntimeError("Simulação não convergiu - verifica a trajetória")

    # aceleração longitudinal: derivada da velocidade, suavizada (0,5 s) porque o controlador de velocidade
    # acima oscila à volta da velocidade-alvo e um carro real tem inércia
    n = len(estados)
    a_bruta = [(estados[min(i + 1, n - 1)][4] - estados[max(i - 1, 0)][4])
               / ((min(i + 1, n - 1) - max(i - 1, 0)) * DT) for i in range(n)]
    J = int(0.25 * FREQ)
    for i in range(n):
        janela = a_bruta[max(0, i - J):i + J + 1]
        estados[i].append(sum(janela) / len(janela))
    return estados


# ############################################################################################
#                                       3. SENSORES
# ############################################################################################
def precisao_gnss():
    """(σ por eixo horizontal, σ vertical) em metros para o MODO_GNSS escolhido.
    O datasheet dá o erro horizontal RMS (2D); por eixo (Este ou Norte) é RMS/√2."""
    if MODO_GNSS not in PRECISAO_GNSS:
        raise ValueError(f'MODO_GNSS inválido: "{MODO_GNSS}" (usa {", ".join(PRECISAO_GNSS)})')
    h, vert = PRECISAO_GNSS[MODO_GNSS]
    if MODO_GNSS == "RTK":
        h += 1e-6 * BASELINE_KM * 1000          # + 1 ppm da distância à estação base
        vert += 1e-6 * BASELINE_KM * 1000
    return h / math.sqrt(2), vert


def ponto_antena(x, y, th):
    """Posição da antena GNSS a partir da pose do centro do eixo traseiro."""
    a, b = ANTENA_XY
    return x + a * math.cos(th) - b * math.sin(th), y + a * math.sin(th) + b * math.cos(th)


class GNSS:
    """Recetor GNSS NovAtel (OEM615): posição da ANTENA com erro Gauss-Markov (deriva lenta) + ruído branco,
    e velocidade com ruído. Depois de uma falha, o RTK não volta logo: durante GNSS_CONVERGENCIA_S a solução
    é "float" (erro e covariância maiores, que vão diminuindo) até voltar a "RTK fixed"."""
    STATUS = {"SP": 0, "SBAS": 1, "DGPS": 2, "RTK": 2}   # NavSatStatus: 0 FIX, 1 SBAS_FIX, 2 GBAS_FIX

    def __init__(self, proj):
        self.proj = proj
        self.sigma_h, self.sigma_v = precisao_gnss()
        self.sigma_deriva = self.sigma_h * math.sqrt(FRACAO_DERIVA)
        self.sigma_branco = self.sigma_h * math.sqrt(1 - FRACAO_DERIVA)
        self.alfa = math.exp(-1 / (FREQ_GPS * TAU_GPS))
        self.q = self.sigma_deriva * math.sqrt(1 - self.alfa ** 2)
        self.err_e = random.gauss(0, self.sigma_deriva)
        self.err_n = random.gauss(0, self.sigma_deriva)
        self.alfa_f = math.exp(-1 / (FREQ_GPS * 10.0))      # erro da solução float (correlação 10 s)
        self.q_f = math.sqrt(1 - self.alfa_f ** 2)
        self.float_e = random.gauss(0, 1)
        self.float_n = random.gauss(0, 1)
        self.sigma_vel = SIGMA_GPS_VEL_H / math.sqrt(2)

    def ler(self, x, y, th, v, w, fator_float):
        """fator_float: 1 logo após recuperar o sinal, 0 quando o RTK já está fixo.
        Devolve lat, lon, alt, velocidade (E, N, U), σ horizontal por eixo reportado e status."""
        self.err_e = self.alfa * self.err_e + random.gauss(0, self.q)
        self.err_n = self.alfa * self.err_n + random.gauss(0, self.q)
        self.float_e = self.alfa_f * self.float_e + random.gauss(0, self.q_f)
        self.float_n = self.alfa_f * self.float_n + random.gauss(0, self.q_f)
        s_float = SIGMA_FLOAT_H * fator_float
        xa, ya = ponto_antena(x, y, th)
        lat, lon = self.proj.para_latlon(xa + self.err_e + random.gauss(0, self.sigma_branco) + s_float * self.float_e,
                                         ya + self.err_n + random.gauss(0, self.sigma_branco) + s_float * self.float_n)
        alt = ALT0 + random.gauss(0, self.sigma_v + s_float)
        a, b = ANTENA_XY                                      # velocidade da antena = v + ω × braço
        vel = (v * math.cos(th) - w * (a * math.sin(th) + b * math.cos(th)) + random.gauss(0, self.sigma_vel),
               v * math.sin(th) + w * (a * math.cos(th) - b * math.sin(th)) + random.gauss(0, self.sigma_vel),
               random.gauss(0, SIGMA_GPS_VEL_V))
        sigma_rep = math.hypot(self.sigma_h, s_float)
        status = self.STATUS[MODO_GNSS] if fator_float == 0 else 0
        return lat, lon, alt, vel, sigma_rep, status


class RodasCAN:
    """Velocidade de cada roda lida do CAN bus (sensores ABS) [fl, fr, rl, rr], em km/h.
    O carro converte a rotação da roda em velocidade com o raio NOMINAL; os raios reais são diferentes
    (ERRO_ESCALA, ERRO_RAIO_DIF). Há escorregamento, ruído, resolução do sinal e, abaixo de RODAS_V_MIN_KMH,
    os sensores ABS não medem (dão 0). Não indicam o sentido de marcha (valor sempre positivo)."""
    NOMES = ["fl", "fr", "rl", "rr"]

    def __init__(self):
        e = 1 + ERRO_ESCALA
        self.escala = [e - ERRO_RAIO_DIF, e + ERRO_RAIO_DIF, e - ERRO_RAIO_DIF, e + ERRO_RAIO_DIF]

    @staticmethod
    def velocidades_rodas(v, w):
        """Velocidade linear de cada roda [fl, fr, rl, rr]: as traseiras rodam à volta do centro instantâneo de
        rotação ao nível do eixo traseiro; as dianteiras estão WHEEL_BASE metros mais à frente."""
        h = TRACK_WIDTH / 2
        vrl, vrr = v - w * h, v + w * h
        return [math.hypot(vrl, w * WHEEL_BASE), math.hypot(vrr, w * WHEEL_BASE), abs(vrl), abs(vrr)]

    def ler(self, v, w):
        out = []
        for vk, e in zip(self.velocidades_rodas(v, w), self.escala):
            kmh = vk * 3.6
            if kmh < RODAS_V_MIN_KMH:
                out.append(0.0)
                continue
            med = kmh * e * (1 + random.gauss(0, SIGMA_ESCORREGA)) + random.gauss(0, RODAS_SIGMA_KMH)
            out.append(max(0.0, round(med / RODAS_RESOLUCAO_KMH) * RODAS_RESOLUCAO_KMH))
        return out


class DirecaoCAN:
    """CAN bus do carro: ângulo de viragem das rodas da frente δ (rad), com offset, ruído e resolução.
    Para o modelo bicicleta (referência no eixo traseiro): w = v·tan(δ)/L  ->  δ = atan(L·w/v)."""
    def __init__(self):
        self.delta = 0.0                 # ângulo real (mantém-se quando o carro está parado)
        self.offset = math.radians(CAN_OFFSET_DEG)
        self.sigma = math.radians(CAN_SIGMA_DEG)
        self.res = math.radians(CAN_RESOLUCAO_DEG)

    def ler(self, v, w):
        if abs(v) > 0.1:
            self.delta = math.atan(WHEEL_BASE * w / v)
        medido = self.delta + self.offset + random.gauss(0, self.sigma)
        return round(medido / self.res) * self.res


class SPAN:
    """IMU + INS do SPAN-IGM-A1: acelerómetro e giroscópio no frame do carro (x frente, y esquerda, z cima),
    com bias e ruído, e orientação (rumo) calculada pelo INS.
    Carro em plano horizontal: ax = aceleração longitudinal, ay = centrípeta (v·w), az = +g, wz = w.
    Alinhamento: um IMU MEMS não consegue encontrar o Norte parado; o INS só tem rumo depois do alinhamento
    cinemático (velocidade > INS_V_ALINHAMENTO com GNSS). Antes disso a orientação é publicada como
    desconhecida (orientation_covariance[0] = -1, convenção do sensor_msgs/Imu).
    Durante uma falha de GNSS o rumo do INS deriva com o bias do giroscópio."""
    def __init__(self):
        self.bias_acc = [random.gauss(0, BIAS_ACC_SIGMA) for _ in range(3)]
        self.bias_gyr = [random.gauss(0, BIAS_GYR_SIGMA) for _ in range(3)]
        self.alinhado = False
        self.deriva_yaw = 0.0

    def ler(self, a_long, v, w, th, com_gnss):
        acc = [a_long, v * w, G]
        gyr = [0.0, 0.0, w]
        acc = [acc[j] + self.bias_acc[j] + random.gauss(0, SIGMA_ACC) for j in range(3)]
        gyr = [gyr[j] + self.bias_gyr[j] + random.gauss(0, SIGMA_GYR) for j in range(3)]
        if not self.alinhado and com_gnss and v > INS_V_ALINHAMENTO:
            self.alinhado = True
        if com_gnss:
            self.deriva_yaw *= math.exp(-DT / 10.0)          # o GNSS volta a corrigir o rumo do INS
        else:
            self.deriva_yaw += self.bias_gyr[2] * DT
        rumo = th + self.deriva_yaw + random.gauss(0, SIGMA_YAW) if self.alinhado else None
        return acc, gyr, rumo


# ############################################################################################
#                                         4. MAIN
# ############################################################################################
def main():
    random.seed(SEMENTE)

    # ---- percurso e movimento ----
    pontos_ll = obter_percurso()
    proj = Projecao(*pontos_ll[0])
    caminho = deslocar_direita(densificar([proj.para_xy(la, lo) for la, lo in pontos_ll]), LARGURA_FAIXA / 2)

    # paragens intermédias: ponto do caminho mais próximo de cada PONTO com paragem
    paragens = []
    for k, dur in PARAGENS.items():
        if len(sys.argv) > 1 or not 0 <= k < len(PONTOS):
            continue
        px, py = proj.para_xy(*PONTOS[k])
        dist, idx_p = min((math.hypot(cx - px, cy - py), j) for j, (cx, cy) in enumerate(caminho))
        if dist > 30:
            print(f"AVISO: o percurso passa a {dist:.0f} m do ponto {k}; paragem ignorada")
            continue
        paragens.append((idx_p, dur))
        print(f"Paragem de {dur:.0f} s no ponto {k} ({PONTOS[k][0]:.6f}, {PONTOS[k][1]:.6f})")
    estados = simular_movimento(caminho, paragens)

    # zonas sem GNSS, em metros
    zonas_xy = [(*proj.para_xy(la, lo), r) for la, lo, r in ZONAS_SEM_GNSS]

    def sem_gnss(x, y):
        return any(math.hypot(x - zx, y - zy) <= r for zx, zy, r in zonas_xy)
    t_saida_zona = -1e9          # instante em que o carro saiu da última zona sem GNSS
    t_volta_gnss = None          # instante em que o recetor voltou a ter solução (início da convergência RTK)
    dentro_ant = False
    falhas = []                  # [(início, fim)] dos períodos sem solução GNSS

    # ---- sensores ----
    gnss, rodas, direcao, span = GNSS(proj), RodasCAN(), DirecaoCAN(), SPAN()
    div_gps = round(FREQ / FREQ_GPS)
    div_rodas = round(FREQ / FREQ_RODAS)
    div_dir = round(FREQ / FREQ_DIRECAO)
    print(f"GNSS em modo {MODO_GNSS}: σ por eixo horizontal = {gnss.sigma_h * 100:.1f} cm "
          f"(RMS horizontal {gnss.sigma_h * math.sqrt(2) * 100:.1f} cm), vertical = {gnss.sigma_v * 100:.1f} cm")

    def atraso(media_ms):
        """Atraso (ns) entre a medição e a gravação no MCAP (transporte, drivers, ROS)."""
        return int(max(0.0, random.gauss(media_ms, media_ms / 3)) * 1e6)

    t0 = int(time.time() * 1e9)
    cont = {}
    ref = []
    t_alinhamento = None
    with open(SAIDA, "wb") as f:
        wr = Writer(f)
        esquemas = {nome: wr.register_msgdef(nome, d) for nome, d in MSGDEFS.items()}

        def publicar(topico, tipo, msg, ns_medida, atraso_ms):
            log = ns_medida + atraso(atraso_ms)
            wr.write_message(topico, esquemas[tipo], msg, log_time=log, publish_time=log)
            cont[topico] = cont.get(topico, 0) + 1

        for i, (t, x, y, th, v, w, a_long) in enumerate(estados):
            ns = t0 + int(round(t * 1e9))

            # estado do GNSS: sem solução dentro das zonas sem GNSS e durante a reaquisição
            dentro = sem_gnss(x, y)
            if dentro_ant and not dentro:
                t_saida_zona = t
            dentro_ant = dentro
            sem_solucao = dentro or (t - t_saida_zona < GNSS_REAQUISICAO_S)
            if sem_solucao and (not falhas or falhas[-1][1] is not None):
                falhas.append([t, None])
            elif not sem_solucao and falhas and falhas[-1][1] is None:
                falhas[-1][1] = t
                t_volta_gnss = t

            # referência da simulação (NÃO vai para o MCAP: o carro real não a tem)
            if GUARDAR_REFERENCIA and i % div_rodas == 0:
                ref.append((ns, x, y, th, v))

            # CAN bus: velocidade das rodas (odómetro) e ângulo da roda (rotação)
            if i % div_rodas == 0:
                ns_can = ns + int(abs(random.gauss(0, 0.5)) * 1e6)       # carimbo = receção da trama CAN
                publicar(TOPICO_RODAS, "sensor_msgs/msg/JointState", {
                    "header": header(ns_can, "base_link"), "name": RodasCAN.NOMES,
                    "position": [], "velocity": rodas.ler(v, w), "effort": []}, ns_can, 1.0)
            if i % div_dir == 0:
                ns_can = ns + int(abs(random.gauss(0, 0.5)) * 1e6)
                publicar(TOPICO_DIRECAO, "ackermann_msgs/msg/AckermannDriveStamped", {
                    "header": header(ns_can, "base_link"),
                    "drive": {"steering_angle": direcao.ler(v, w), "steering_angle_velocity": 0.0, "speed": 0.0,
                              "acceleration": 0.0, "jerk": 0.0}}, ns_can, 1.0)

            # SPAN: IMU (200 Hz) + orientação do INS
            acc, gyr, rumo = span.ler(a_long, v, w, th, not sem_solucao)
            if rumo is not None and t_alinhamento is None:
                t_alinhamento = t
            publicar(TOPICO_INS, "sensor_msgs/msg/Imu", {
                "header": header(ns, "imu_link"),
                "orientation": quat_z(rumo if rumo is not None else 0.0),
                "orientation_covariance": (diag([1e-4, 1e-4, SIGMA_YAW ** 2], 3) if rumo is not None
                                           else [-1.0] + [0.0] * 8),
                "angular_velocity": vec3(gyr), "angular_velocity_covariance": diag([SIGMA_GYR ** 2] * 3, 3),
                "linear_acceleration": vec3(acc),
                "linear_acceleration_covariance": diag([SIGMA_ACC ** 2] * 3, 3)}, ns, 3.0)

            # GNSS (20 Hz)
            if i % div_gps == 0 and sem_solucao:
                publicar(TOPICO_GNSS, "sensor_msgs/msg/NavSatFix", {
                    "header": header(ns, "gps_link"),
                    "status": {"status": -1, "service": 3},                    # -1 = NO_FIX
                    "latitude": float("nan"), "longitude": float("nan"), "altitude": float("nan"),
                    "position_covariance": [0.0] * 9, "position_covariance_type": 0}, ns, 30.0)
            elif i % div_gps == 0:
                fator = 0.0
                if MODO_GNSS == "RTK" and t_volta_gnss is not None:
                    fator = max(0.0, 1 - (t - t_volta_gnss) / GNSS_CONVERGENCIA_S)
                lat, lon, alt, vel, sig, status = gnss.ler(x, y, th, v, w, fator)
                publicar(TOPICO_GNSS, "sensor_msgs/msg/NavSatFix", {
                    "header": header(ns, "gps_link"),
                    "status": {"status": status, "service": 3},                 # 3 = GPS + GLONASS
                    "latitude": lat, "longitude": lon, "altitude": alt,
                    "position_covariance": diag([sig ** 2] * 2 + [(gnss.sigma_v + SIGMA_FLOAT_H * fator) ** 2], 3),
                    "position_covariance_type": 2}, ns, 30.0)
                publicar(TOPICO_GNSS_VEL, "geometry_msgs/msg/TwistWithCovarianceStamped", {
                    "header": header(ns, "gps_link"),
                    "twist": {"twist": {"linear": vec3(vel), "angular": vec3((0.0, 0.0, 0.0))},
                              "covariance": diag([gnss.sigma_vel ** 2] * 2 + [SIGMA_GPS_VEL_V ** 2]
                                                 + [1e6] * 3, 6)}}, ns, 30.0)
        wr.finish()

    comp = sum(e[4] * DT for e in estados)
    print(f"Percurso simulado: {comp:.0f} m em {estados[-1][0]:.0f} s  ->  {SAIDA}")
    for topico, n in cont.items():
        print(f"  {topico:28s} {n}")
    if t_alinhamento is None:
        print("AVISO: o INS nunca alinhou (o carro não passou de INS_V_ALINHAMENTO com GNSS)")
    else:
        print(f"INS alinhado (rumo disponível) a partir de t={t_alinhamento:.1f} s")
    for ini, fim in falhas:
        fim = estados[-1][0] if fim is None else fim
        print(f"Sem GNSS de t={ini:.1f} s a t={fim:.1f} s ({fim - ini:.1f} s)")

    if GUARDAR_REFERENCIA:
        nome = os.path.splitext(SAIDA)[0] + "_referencia.csv"
        with open(nome, "w", encoding="utf-8") as f:
            f.write("t_ns,lat,lon,x_m,y_m,rumo_rad,v_ms\n")
            for ns, x, y, th, v in ref:
                la, lo = proj.para_latlon(x, y)
                f.write(f"{ns},{la:.9f},{lo:.9f},{x:.4f},{y:.4f},{th:.6f},{v:.4f}\n")
        print(f"Referência da simulação (pose real do eixo traseiro, fora do MCAP) -> {nome}")


if __name__ == "__main__":
    main()
