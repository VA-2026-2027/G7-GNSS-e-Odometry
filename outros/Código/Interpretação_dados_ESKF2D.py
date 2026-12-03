"""=====================================  ESKF 2D  =====================================
Versão com o ESKF 2D (planar). O script principal, Interpretação_dados.py, usa o ESKF 3D (a nossa solução);
este ficheiro fica à parte para comparar o ESKF 2D com o EKF e com a referência NovAtel.

ESKF 2D (filtro_eskf): estado [x, y, vx, vy, ψ, b_ω, b_a, k] - só rumo (yaw), SEM roll/pitch, por isso NÃO
compensa a gravidade: nas rampas (cave) a gravidade g·sin(pitch) vaza para a aceleração "da frente" e a
estimativa deriva. Duas variantes da orientação do odómetro, exportadas para o Foxglove:
  /localizacao/eskf_can  = (odómetro+CAN)+GNSS+IMU   -> <nome>_eskf_can.mcap
  /localizacao/eskf_giro = odómetro+GNSS+IMU (giro)  -> <nome>_eskf_giro.mcap
Só estes dois MCAP são gerados aqui; os outros (_odometro, _kalman_*, _eskf3d, _inspva) vêm do script principal.
=======================================================================================

Interpretação off-line do MCAP gravado no carro (sem ROS): localização por odómetro + CAN, GNSS e Kalman.
pip install mcap mcap-ros2-support matplotlib numpy

Usa SÓ o que o carro grava (o mesmo que o gerar_dados.py simula):
  - CAN bus: velocidade das rodas (odómetro) e ângulo de viragem das rodas da frente (rotação)
  - NovAtel /fix: posição do SPAN no base_link (centro do veículo; com o INS alinhado é a posição do INSPVA)
  - NovAtel SPAN-IGM-A1 (firmware OEM6, IMU ADIS16488): IMU em bruto (RAWIMUSX) e orientação do INS (INSPVA)
    Com firmware OEM6 o driver ROS 2 não publica sensor_msgs/Imu: o IMU vem em contagens no
    /novatel/oem7/rawimusx e é convertido aqui (IMU_ESCALA_*, EIXOS_IMU).
Não há ground truth: a qualidade avalia-se pela incerteza do Kalman e pelas inovações (GNSS - previsão).

ANTES DO 1.º MCAP REAL: o programa começa por listar os tópicos e tipos do ficheiro. Confirma os nomes em
TOPICO_*, as unidades / campos nas funções ler_* (secção "ADAPTAÇÃO AO CARRO") e as medidas do carro
(WHEEL_BASE, RELACAO_DIRECAO).

PONTO DE REFERÊNCIA: base_link = centro do veículo (centro do retângulo das 4 rodas, 10 cm acima dos eixos).
O SPAN está configurado (SETINSOFFSET, tese de P. Bouça Nova, Tabela 3.3; igual ao /tf_static) para dar a
posição do INS nesse ponto: o INSPVA/INSPVAX e o /fix referem-se ao base_link (e não à antena). Todas as
trajetórias são calculadas, desenhadas e comparadas no base_link.

Cada gráfico abre numa janela própria (roda do rato = zoom):
Janela 1: trajetória GNSS em lat/lon (interrompida nas falhas de GNSS).
Janela 2: sobreposição em metros (x = Este, y = Norte): integração da velocidade GNSS, odómetro + CAN,
          navegação inercial (IMU) e filtro de Kalman.
Janelas 3 e 4: acelerómetro e giroscópio do SPAN.
Janela 5: inovações do Kalman (GNSS - previsão) com o intervalo ±3σ esperado -> verifica se o filtro está
          bem afinado (sem ground truth, é a forma de validar com dados reais).
Janela 6: incerteza do Kalman, offset do ângulo da roda e escala do odómetro estimados.
Janela 7: localização final - odómetro + CAN, filtro de Kalman e ESKF 2D.
Janela 8: comparação das soluções com a referência NovAtel (INSPVAX): erro horizontal PESSIMISTA ao longo do
          tempo (desvio ao INSPVAX + σ do INSPVAX nesse instante, o pior caso) e RMS/mediana/máx por solução;
          a zona cinzenta é o σ da própria referência.
Janela 9: as duas variantes do EKF - rotação pelo CAN (volante) vs pelo giroscópio (IMU). Cada uma é
          exportada para o Foxglove: /localizacao/kalman_can (<nome>_kalman_can.mcap) e
          /localizacao/kalman_giro (<nome>_kalman_giro.mcap).
Janela 10: as duas variantes do ESKF 2D - orientação do odómetro pelo CAN vs pelo giroscópio.
Nas janelas 2 e 7 a 10 o /fix não é desenhado nem comparado: com o INS alinhado o driver publica nele a posição
do INSPVA (GNSS+INS), ou seja, seria a própria referência. Continua a ser a medição de posição dos filtros.

O ESKF 2D (filtro_eskf) funde a IMU em bruto (200 Hz, previsão) com a posição GNSS (/fix), a velocidade+rumo
GNSS (/bestvel) e o odómetro (restrição longitudinal + não-holonómica). A solução INS/SPAN da NovAtel
(/novatel/oem7/odom em UTM e /novatel/oem7/inspvax com σ) serve de referência - é o melhor do ficheiro.

Orientação: a ROTAÇÃO do trajeto vem do ângulo da roda (CAN bus, modelo bicicleta dθ = ds·tan(δ)/L).
O CAN só dá variações de rumo; o rumo ABSOLUTO vem do INS (SPAN), a partir do momento em que este alinha.
O GNSS não orienta a odometria (só em último recurso, se o ficheiro não tiver orientação do INS).
Todas as trajetórias em metros são desenhadas no base_link (centro do veículo), o ponto do /fix e do INSPVA.
"""
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from mcap.exceptions import RecordLengthLimitExceeded
from mcap.reader import make_reader
from mcap_ros2.reader import read_ros2_messages
from mcap_ros2.writer import Writer

# ##########################################################################################
#                                 ADAPTAÇÃO AO CARRO
# ##########################################################################################
# ------------------------------------- tópicos --------------------------------------------
TOPICO_RODAS = '/encoder/posicao'               # Encoder do odómetro: contagem acumulada (std_msgs/Int64)
TOPICO_DIRECAO = '/can/steering_angle'          # CAN: ângulo da roda
TOPICO_GNSS = '/novatel/oem7/fix'               # NovAtel: sensor_msgs/NavSatFix
TOPICO_GNSS_VEL = '/novatel/oem7/bestvel'       # NovAtel: BESTVEL (velocidade horizontal + rumo), opcional
TOPICO_IMU = '/novatel/oem7/rawimusx'           # NovAtel SPAN: RAWIMUSX (IMU em bruto, contagens, 200 Hz)
TOPICO_INS = '/novatel/oem7/inspva'             # NovAtel SPAN: INSPVA (posição, velocidade e atitude do INS)
TOPICO_INS_DESVIO = '/novatel/oem7/inspvax'     # NovAtel SPAN: INSPVAX (posição + desvios-padrão do INS, 1 Hz)
TOPICO_ODOM = '/novatel/oem7/odom'              # NovAtel SPAN: nav_msgs/Odometry (solução INS em UTM), referência

# --------------------------------- IMU (SPAN-IGM-A1) --------------------------------------
# ADIS16488: o RAWIMUSX dá incrementos por amostra (acel 200/2^31 m/s, giro 720/2^31 graus) a 200 Hz.
IMU_TAXA = 200.0                                           # Hz
IMU_ESCALA_ACEL = 200 / 2 ** 31 * IMU_TAXA                 # contagem -> m/s²
IMU_ESCALA_GIRO = math.radians(720 / 2 ** 31) * IMU_TAXA   # contagem -> rad/s
# Eixos do VEÍCULO (x frente, y esquerda, z cima) a partir dos eixos do IMU: {eixo do veículo: (eixo do IMU, sinal)}
#  - cima = -x do IMU: medido com o carro parado (gravidade em -x; SETIMUORIENTATION 2 = X do IMU para baixo)
#  - frente/esquerda: POR CONFIRMAR na 1.ª volta. O programa compara com o GNSS e o INS e avisa se estiver errado.
# Validado com os dados (correlação com o GNSS): frente = -y bruto (vs dv/dt), esquerda = +z bruto (vs v·ω,
# aceleração centrípeta), cima = -x bruto (giro vs rumo). O mapeamento anterior ('y',+1)/('z',-1) tinha x e y
# com o sinal trocado (IMU rodado 180º em z), o que estragava o roll/pitch do ESKF 3D e o ESKF 2D.
EIXOS_IMU = {'x': ('y', -1), 'y': ('z', +1), 'z': ('x', -1)}
# InertialSolutionStatus aceites: 3 = INS_SOLUTION_GOOD, 7 = INS_ALIGNMENT_COMPLETE (já alinhado, ainda a
# convergir; o SPAN pode ficar aqui bastante tempo). Em ambos o rumo só é usado se o σ do INSPVAX for
# menor que SIGMA_RUMO_INS_MAX.
INS_ESTADOS_VALIDOS = (3, 7)

# ------------------------------------- veículo --------------------------------------------
WHEEL_BASE = 2.7              # distância entre eixos (m)
# base_link (centro do veículo, ponto do /fix e do INSPVA) em relação ao centro do eixo traseiro (ponto do modelo
# bicicleta e do estado dos filtros): meia distância entre eixos à frente, ao meio (m: x frente, y esquerda)
BRACO_BASE = (WHEEL_BASE / 2, 0.0)
# --- Odómetro por encoder (RI32-0/1000ER.14KB: 1000 PPR, 3 canais, ~0,0017 m/pulso) -------
# O /encoder/posicao dá uma CONTAGEM ACUMULADA (Int64); a velocidade obtém-se por Δcontagem/Δt.
# ENC_M_POR_CONTAGEM: metros percorridos por cada unidade da contagem publicada.
#   - Folha do encoder (1 pulso): 0,0017 m. Mas a contagem publicada parece estar em quadratura (×4),
#     e a calibração contra o GNSS desta volta (12,1 M contagens / 5896 m) dá ≈ 0,000486 m/contagem.
#   - Usa-se o valor calibrado; o fator de escala do EKF (k, raio real das rodas) afina o resto.
#   - CONFIRMAR NO CARRO (ver outros/Valores_a_confirmar_no_carro.pdf).
ENC_M_POR_CONTAGEM = 0.000486
ENC_VEL_MAX = 30.0            # m/s: saltos que dão velocidade acima disto são glitches e rejeitam-se
ENC_DT_MIN = 1e-3            # s: Δt mínimo entre amostras do encoder para calcular velocidade
# O encoder está numa só roda (traseira ESQUERDA). Numa curva essa roda anda mais/menos que o centro do eixo
# traseiro (o ponto do modelo bicicleta): v_roda = v_centro·(1 - Y_ENCODER·κ), κ = tan(δ)/L.
# 0.72 m = meia bitola; estimado com o giroscópio (sem esta correção as curvas à esquerda apertadas, p.ex. na
# cave, tinham ~1.4x mais rotação do que o modelo previa). CONFIRMAR a bitola no carro.
Y_ENCODER = 0.72              # posição lateral da roda do encoder em relação ao centro do eixo traseiro (m, + = esq.)
RELACAO_DIRECAO = 1.0         # 1: o can_direcao.py já aplica CAN_RELACAO_DIRECAO (.env) e publica o ângulo das RODAS
USAR_TEMPO_HEADER = True      # tempo de cada medição = header.stamp (senão o log_time da gravação)


def ler_angulo_roda(msg):
    """Mensagem do TOPICO_DIRECAO -> ângulo de viragem das rodas da frente (rad, positivo = esquerda)."""
    return msg.drive.steering_angle / RELACAO_DIRECAO


# ##########################################################################################
#                                     PROCESSAMENTO
# ##########################################################################################
R_TERRA = 6378137.0
DIST_RUMO_INICIAL = 15.0      # (só sem INS) metros iniciais do GNSS usados para estimar o rumo inicial
T_RUMO_INS = 1.0              # segundos de orientação do INS (depois de alinhado) usados para o rumo inicial
SIGMA_RUMO_INS_MAX = math.radians(2.0)   # orientação do INS só é usada se σ do rumo for menor que isto
FALHA_GNSS_MIN_S = 1.0        # intervalo sem /fix válido a partir do qual se considera falha de GNSS
# Sem satélites (cave, túnel) o SPAN continua a publicar o /fix a 50 Hz, mas com a posição do INS em modo livre e
# um σ que cresce (até centenas de m). Isso não é GNSS: /fix com σ acima disto são descartados e o período conta
# como falha de GNSS (o EKF segue só odómetro + CAN e reporta o erro quando o GNSS volta).
SIGMA_MAX_FIX = 5.0           # (m)
# O mesmo acontece ao /bestvel: na cave vem com vel_type 19 = PROPAGATED (velocidade extrapolada pelo INS livre,
# chegou a 8 m/s num parque). Tipos de velocidade NovAtel descartados: 0 = NONE, 19 = PROPAGATED.
BESTVEL_TIPOS_REJEITADOS = (0, 19)

# ----------------------------- parâmetros do filtro de Kalman (EKF) -----------------------------
# Ruído de processo (quanto se confia no modelo de movimento / nos sensores de previsão)
EKF_SIGMA_V = 0.2           # erro aleatório da velocidade medida pelo odómetro (m/s); o encoder tem glitches,
                            # com 0.02 o P colapsava para ~cm e o filtro deixava de aceitar o GNSS
EKF_SIGMA_DELTA = math.radians(1.0)    # erro do ângulo da roda lido do CAN (rad). Inclui o erro do modelo
                                       # bicicleta (escorregamento, folgas): com 0.05º o filtro confiava demais
                                       # no modelo e nas curvas afastava-se ~5 m para fora (faixa contrária)
EKF_SIGMA_OFFSET = 1e-7     # variação do offset do ângulo da roda (rad por √s)
EKF_SIGMA_ESCALA = 1e-5     # variação do fator de escala do odómetro (por √s)
# (só sem ângulo da roda no CAN: rotação pelo giroscópio)
EKF_SIGMA_W = 0.001         # erro da velocidade angular do giroscópio (rad/s)
EKF_SIGMA_BIAS = 1e-6       # variação do bias do giroscópio (rad/s por √s)
# Ruído de medida: usa-se a covariância que o recetor NovAtel põe no /fix; se não houver, este valor
EKF_SIGMA_GPS = 1.0         # (m)
# Incerteza inicial: σ de x (m), y (m), rumo (rad), offset do ângulo da roda (rad), fator de escala
EKF_P0 = (0.05, 0.05, math.radians(1), math.radians(0.5), 0.01)
# Rejeição de outliers do GNSS (multipath): NIS = inovaçãoᵀ·S⁻¹·inovação > limiar (χ² com 2 g.l.: 13.8 = 0.1 %)
EKF_LIMIAR_NIS = 13.8
EKF_REJEICAO_MAX_S = 0.5    # se o GNSS for rejeitado seguido durante mais do que isto, volta a ser aceite
                            # (com 3 s o filtro ignorava GNSS bom nas curvas e seguia só o odómetro)
SIGMA_GNSS_RMS = 1.0        # (m) só os fixes com σ do recetor abaixo disto entram no RMS das inovações impresso
EKF_REABRIR_P_M = 5.0      # ao voltar a aceitar o GNSS depois dessa rejeição (o filtro divergiu), a incerteza da
                            # posição sobe para pelo menos isto (m) e a do rumo para 10º: sem isto o ganho de
                            # Kalman fica ~0 (P colapsado) e o filtro não consegue voltar para o GNSS

# ------------------------- ESKF (error-state EKF, GNSS/INS + odómetro) -------------------------
# ESKF 2D: filtro de erro-estado que funde TODAS as fontes - IMU (200 Hz) na previsão, e nas
# correções a posição GNSS (/fix), a velocidade+rumo GNSS (/bestvel) e o odómetro (restrição longitudinal +
# não-holonómica). Estado nominal: [x, y, vx, vy, ψ, b_ω, b_a, k] (posição e velocidade em metros no
# referencial local, rumo ENU, bias do giroscópio z, bias do acelerómetro longitudinal, escala do odómetro).
# ESKF com acelerómetro: ligado para aparecer na comparação (Janela 8) e mostrar a sua deriva na cave. A
# localização "só IMU + GNSS" já é dada pelo INS (/inspva), mas o nosso ESKF é 2D e NÃO compensa a gravidade,
# por isso nas rampas da cave a gravidade vaza para a aceleração "da frente" e a estimativa dispara (ao
# contrário do SPAN, que é 3D). Mete False para não o gerar nem desenhar.
USAR_ESKF = True
ESKF_SIGMA_ACEL = 0.3       # ruído do acelerómetro na previsão da velocidade (m/s² por amostra, VRW do ADIS16488)
ESKF_SIGMA_GIRO = 0.002     # ruído do giroscópio na previsão do rumo (rad/s, ARW)
ESKF_SIGMA_BIAS_A = 1e-3    # variação do bias do acelerómetro (m/s² por √s)
ESKF_SIGMA_BIAS_W = 1e-5    # variação do bias do giroscópio (rad/s por √s)
ESKF_SIGMA_ESCALA = 1e-5    # variação do fator de escala do odómetro (por √s)
ESKF_SIGMA_VEL_GNSS = 0.1   # erro da velocidade GNSS (/bestvel) usada na correção (m/s)
ESKF_SIGMA_ODO = 0.15       # erro da velocidade longitudinal do odómetro (m/s)
ESKF_SIGMA_NOHOLO = 0.2     # restrição não-holonómica: velocidade lateral do corpo ≈ 0 (m/s; carros derrapam um pouco)
# Incerteza inicial: σ de x,y (m, do GNSS), vx,vy (m/s), rumo (rad), b_ω (rad/s), b_a (m/s²), escala
ESKF_P0 = (0.3, 0.3, 1.0, 1.0, math.radians(2), 0.001, 0.1, 0.05)
ESKF_LIMIAR_NIS = 13.8      # portão de outliers do GNSS (posição), igual ao EKF

# --------------------- comparação com a solução da NovAtel (odom / INSPVAX) ---------------------
# A solução INS/SPAN da NovAtel (tightly-coupled) é o melhor disponível no ficheiro e serve de referência:
#   - /novatel/oem7/odom     (nav_msgs/Odometry, UTM, 50 Hz) -> trajetória contínua, alinhada ao referencial local
#   - /novatel/oem7/inspvax  (posição + σ por eixo, 1 Hz)    -> referência do gráfico de erro, com a sua incerteza
# A posição do INS já vem no base_link (SETINSOFFSET), o mesmo ponto das nossas trajetórias: compara-se sem mexer.
COMPARAR_COM_NOVATEL = True

# ------------------------- exportação dos resultados para o Foxglove -------------------------
# Grava 3 MCAP ao lado do ficheiro lido: <nome>_odometro.mcap, <nome>_kalman.mcap e <nome>_eskf.mcap, com a trajetória
# (no base_link) como sensor_msgs/NavSatFix -> aparecem no painel Map do Foxglove.
# Abre-os juntamente com o MCAP original (arrastar os ficheiros juntos): os tempos são os mesmos.
EXPORTAR_MCAP = True
SUFIXOS_EXPORTADOS = ('_odometro', '_odometro_giro', '_kalman', '_kalman_can', '_kalman_giro', '_eskf', '_eskf_can',
                      '_eskf_giro', '_eskf3d', '_inspva', '_eskf3d_tempo_real')   # ficheiros gerados: nunca lidos como entrada
TOPICO_SAIDA_ODO = '/localizacao/odometro_can'
TOPICO_SAIDA_EKF = '/localizacao/kalman'
TOPICO_SAIDA_EKF_CAN = '/localizacao/kalman_can'    # EKF com rotação pelo ângulo do volante (CAN)
TOPICO_SAIDA_EKF_GIRO = '/localizacao/kalman_giro'  # EKF com rotação pelo giroscópio (IMU)
TOPICO_SAIDA_ESKF = '/localizacao/eskf'           # (legado) ESKF único
TOPICO_SAIDA_ESKF_CAN = '/localizacao/eskf_can'   # ESKF com orientação do odómetro pelo CAN (volante)
TOPICO_SAIDA_ESKF_GIRO = '/localizacao/eskf_giro' # ESKF com orientação do odómetro pelo giroscópio (IMU)
TOPICO_SAIDA_INS = '/localizacao/inspva'          # rota do INSPVA (filtro de Kalman do INS/SPAN) p/ o Map do Foxglove

# ------------------------------------- ficheiro -------------------------------------------
if len(sys.argv) > 1:
    bag_path = Path(sys.argv[1])
else:
    bag_path = Path(__file__).resolve().parents[2] / 'data' / 'Dados_recolhidos'
    print(f"Nenhum caminho indicado na linha de comandos. A utilizar o caminho predefinido: {bag_path}")
if bag_path.is_dir():
    mcaps = sorted((p for p in bag_path.glob('*.mcap') if not p.stem.endswith(SUFIXOS_EXPORTADOS)),
                   key=lambda p: p.stat().st_mtime)
    if not mcaps:
        sys.exit(f"Não há ficheiros .mcap em {bag_path}")
    mcap_file = mcaps[-1]
else:
    mcap_file = bag_path
print(f"A ler o ficheiro: {mcap_file}")

# ------------------------------ tópicos que o ficheiro tem --------------------------------
ESPERADOS = {TOPICO_RODAS: 'odómetro (encoder, contagem)', TOPICO_DIRECAO: 'ângulo da roda (CAN)',
             TOPICO_GNSS: 'GNSS NovAtel', TOPICO_GNSS_VEL: 'velocidade GNSS (opcional)',
             TOPICO_IMU: 'SPAN: IMU em bruto', TOPICO_INS: 'SPAN: atitude do INS',
             TOPICO_INS_DESVIO: 'SPAN: posição + desvios-padrão do INS (opcional)',
             TOPICO_ODOM: 'SPAN: odometria INS em UTM (referência, opcional)'}
try:
    with open(mcap_file, 'rb') as f:
        resumo = make_reader(f).get_summary()
    if resumo is not None:
        contagens = resumo.statistics.channel_message_counts if resumo.statistics else {}
        print('Tópicos no ficheiro:')
        presentes = set()
        for cid, ch in sorted(resumo.channels.items(), key=lambda c: c[1].topic):
            tipo = resumo.schemas[ch.schema_id].name if ch.schema_id in resumo.schemas else '?'
            marca = f'  <- {ESPERADOS[ch.topic]}' if ch.topic in ESPERADOS else ''
            print(f'   {ch.topic:40s} {tipo:45s} {contagens.get(cid, 0):8d}{marca}')
            presentes.add(ch.topic)
        for topico, desc in ESPERADOS.items():
            if topico not in presentes:
                print(f'AVISO: falta o tópico {topico} ({desc}); corrige TOPICO_* se tiver outro nome')
except Exception as e:                       # o resumo é só informativo
    print(f'(não foi possível ler o resumo do ficheiro: {e})')

# ----------------------------------------- leitura ----------------------------------------
tempos_fix, latitudes, longitudes, altitudes, var_fix, status_fix = [], [], [], [], [], []
tempos_vel, vel_e, vel_n, vel_u = [], [], [], []   # velocidade GNSS E/N/Cima
tempos_rodas, cont_odo = [], []         # contagem acumulada do encoder (calcula-se vel_odo depois)
vel_odo = []                            # velocidade do odómetro (m/s), derivada da contagem do encoder
tempos_dir, can_delta = [], []          # ângulo da roda (rad)
tempos_imu, acel, gyro = [], [], []     # acel = [ax, ay, az] (m/s²), gyro = [wx, wy, wz] (rad/s)
tempos_yaw, ins_yaw = [], []            # rumo do INS (rad, ENU: 0 = Este), só quando é válido
tempos_att, ins_roll, ins_pitch = [], [], []   # atitude do INSPVA (roll/pitch, rad) (só leitura; usada no script principal)
tempos_ins_pos, ins_lat, ins_lon = [], [], []   # posição do INSPVA (rota do filtro de Kalman do INS/SPAN)
tempos_sig_rumo, sig_rumo = [], []      # σ do rumo do INS (rad), do INSPVAX
# referência NovAtel: posição do INSPVAX (lat/lon + σ + rumo) quando o INS está alinhado, e odometria /odom (UTM)
tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y = [], [], [], [], []
tempos_odom, odom_e, odom_n = [], [], []
n_sem_fix = 0


def tempo(m, msg):
    """Instante da medição (s): header.stamp do driver ou, se não houver, o instante de gravação."""
    if USAR_TEMPO_HEADER and hasattr(msg, 'header'):
        s = msg.header.stamp
        t = s.sec + s.nanosec * 1e-9
        if t > 0:
            return t
    return m.log_time_ns * 1e-9


try:
    for m in read_ros2_messages(str(mcap_file), topics=list(ESPERADOS)):
        topico, msg = m.channel.topic, m.ros_msg
        t = tempo(m, msg)
        if topico == TOPICO_GNSS:
            # sem solução (parque subterrâneo, túnel): status -1 (NO_FIX) ou coordenadas inválidas
            if msg.status.status < 0 or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
                n_sem_fix += 1
                continue
            tempos_fix.append(t)
            latitudes.append(msg.latitude)
            longitudes.append(msg.longitude)
            altitudes.append(msg.altitude)            # altura (m) (só usada no script principal, ESKF 3D)
            status_fix.append(msg.status.status)
            cov = msg.position_covariance
            var_fix.append(max(cov[0], cov[4]) if msg.position_covariance_type > 0 and cov[0] > 0
                           else EKF_SIGMA_GPS ** 2)
        elif topico == TOPICO_GNSS_VEL:
            if msg.sol_status.status != 0:          # 0 = SOL_COMPUTED
                continue
            # Sem satélites (cave) o SPAN continua a publicar o BESTVEL com sol_status 0, mas do tipo PROPAGATED:
            # é a velocidade extrapolada pelo INS em modo livre (deriva), não uma medição GNSS -> descarta-se.
            if getattr(msg.vel_type, 'type', msg.vel_type) in BESTVEL_TIPOS_REJEITADOS:
                continue
            trk = math.radians(msg.trk_gnd)          # rumo sobre o solo, graus a partir do Norte (sentido horário)
            tempos_vel.append(t)
            vel_e.append(msg.hor_speed * math.sin(trk))
            vel_n.append(msg.hor_speed * math.cos(trk))
            vel_u.append(msg.ver_speed)              # velocidade vertical (m/s, + cima) (só usada no ESKF 3D)
        elif topico == TOPICO_RODAS:
            # Encoder: guarda-se a contagem acumulada; a velocidade calcula-se depois (já ordenada no tempo)
            tempos_rodas.append(t)
            cont_odo.append(int(msg.data))
        elif topico == TOPICO_DIRECAO:
            tempos_dir.append(t)
            can_delta.append(ler_angulo_roda(msg))
        elif topico == TOPICO_IMU:
            # RAWIMUSX traz -Y (y_acc, y_gyro com sinal trocado), por isso troca-se o sinal aqui
            bruto_a = {'x': msg.x_acc, 'y': -msg.y_acc, 'z': msg.z_acc}
            bruto_g = {'x': msg.x_gyro, 'y': -msg.y_gyro, 'z': msg.z_gyro}
            tempos_imu.append(t)
            acel.append(tuple(sn * bruto_a[e] * IMU_ESCALA_ACEL for e, sn in (EIXOS_IMU[k] for k in 'xyz')))
            gyro.append(tuple(sn * bruto_g[e] * IMU_ESCALA_GIRO for e, sn in (EIXOS_IMU[k] for k in 'xyz')))
        elif topico == TOPICO_INS:
            # Rota do INS para o Foxglove: guardam-se TODAS as mensagens do /inspva (sem filtrar por status),
            # para o export ter os mesmos pontos do nó original. Os que ainda não têm posição (INS a alinhar,
            # lat=lon=0) ficam marcados aqui e são exportados como "sem fix" (NaN), não como (0,0) falso.
            tempos_ins_pos.append(t)
            ins_lat.append(msg.latitude)
            ins_lon.append(msg.longitude)
            # Rumo do INS: só quando está GOOD/ALIGNMENT_COMPLETE (3/7); antes de alinhar não é válido
            if msg.status.status in INS_ESTADOS_VALIDOS:
                tempos_yaw.append(t)
                # azimute NovAtel: graus a partir do Norte, sentido horário -> rumo ENU (0 = Este, anti-horário)
                ins_yaw.append(math.atan2(math.cos(math.radians(msg.azimuth)), math.sin(math.radians(msg.azimuth))))
                tempos_att.append(t)                   # atitude do INS
                ins_roll.append(math.radians(msg.roll))
                ins_pitch.append(math.radians(msg.pitch))
        elif topico == TOPICO_INS_DESVIO:
            tempos_sig_rumo.append(t)
            sig_rumo.append(math.radians(msg.azimuth_stdev))
            # posição do INS (referência) só quando está alinhado e com solução válida (lat != 0)
            if msg.ins_status.status in INS_ESTADOS_VALIDOS and msg.latitude != 0.0:
                tempos_ref.append(t)
                ref_lat.append(msg.latitude)
                ref_lon.append(msg.longitude)
                ref_sig_x.append(msg.longitude_stdev)     # σ em Este (m)
                ref_sig_y.append(msg.latitude_stdev)       # σ em Norte (m)
        elif topico == TOPICO_ODOM:
            # nav_msgs/Odometry da NovAtel: posição em UTM (m); alinha-se ao referencial local mais à frente
            tempos_odom.append(t)
            odom_e.append(msg.pose.pose.position.x)
            odom_n.append(msg.pose.pose.position.y)
except RecordLengthLimitExceeded as e:
    print(f"\n[ERRO] O leitor detetou um registo inválido ou corrompido no ficheiro MCAP: {e}")
    print("Sugestão: o ficheiro pode estar incompleto (gravação interrompida). Tenta 'mcap recover'.")
    sys.exit(1)


def ordenar(t, *series):
    """Ordena pelo tempo da medição (a gravação vem por ordem de chegada, que pode diferir do header.stamp)."""
    if not t:
        return [np.asarray(t, dtype=float)] + [np.asarray(s) for s in series]
    k = np.argsort(t, kind='stable')
    return [np.asarray(t, dtype=float)[k]] + [np.asarray(s)[k] for s in series]


tempos_fix, latitudes, longitudes, altitudes, var_fix, status_fix = ordenar(
    tempos_fix, latitudes, longitudes, altitudes, var_fix, status_fix)
n_fix_ins = 0
if len(tempos_fix):
    so_gnss = np.sqrt(var_fix) <= SIGMA_MAX_FIX
    n_fix_ins = int(np.sum(~so_gnss))
    tempos_fix, latitudes, longitudes, altitudes, var_fix, status_fix = (a[so_gnss] for a in (
        tempos_fix, latitudes, longitudes, altitudes, var_fix, status_fix))
tempos_vel, vel_e, vel_n, vel_u = ordenar(tempos_vel, vel_e, vel_n, vel_u)
tempos_rodas, cont_odo = ordenar(tempos_rodas, cont_odo)
# Velocidade do odómetro (m/s) a partir da contagem acumulada do encoder: v = Δcontagem * m/contagem / Δt.
# Rejeitam-se amostras com Δt muito pequeno e os glitches do encoder (saltos que dariam v > ENC_VEL_MAX).
if len(tempos_rodas) > 1:
    dt = np.diff(tempos_rodas)
    dc = np.diff(cont_odo.astype(np.float64))
    valido = dt >= ENC_DT_MIN
    v = np.zeros_like(dt)
    v[valido] = np.abs(dc[valido]) * ENC_M_POR_CONTAGEM / dt[valido]
    valido &= v <= ENC_VEL_MAX
    # a velocidade de cada intervalo atribui-se ao instante final da amostra
    tempos_rodas, vel_odo = tempos_rodas[1:][valido], v[valido]
    n_glitch = int((~valido).sum())
    if n_glitch:
        print(f'AVISO: {n_glitch} amostras do encoder rejeitadas (glitch ou dt pequeno) em {len(dt)}')
else:
    tempos_rodas, vel_odo = np.asarray([], dtype=float), np.asarray([], dtype=float)
tempos_dir, can_delta = ordenar(tempos_dir, can_delta)
tempos_imu, acel, gyro = ordenar(tempos_imu, acel, gyro)
tempos_yaw, ins_yaw = ordenar(tempos_yaw, ins_yaw)
tempos_att, ins_roll, ins_pitch = ordenar(tempos_att, ins_roll, ins_pitch)
tempos_ins_pos, ins_lat, ins_lon = ordenar(tempos_ins_pos, ins_lat, ins_lon)
tempos_sig_rumo, sig_rumo = ordenar(tempos_sig_rumo, sig_rumo)
tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y = ordenar(tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y)
tempos_odom, odom_e, odom_n = ordenar(tempos_odom, odom_e, odom_n)
if len(tempos_yaw) and len(tempos_sig_rumo):
    # rumo do INS só é usado se o último σ do rumo (INSPVAX, 1 Hz) for pequeno; antes do 1.º σ não é usado
    k = np.searchsorted(tempos_sig_rumo, tempos_yaw, side='right') - 1
    fiavel = (k >= 0) & (sig_rumo[np.clip(k, 0, None)] <= SIGMA_RUMO_INS_MAX)
    tempos_yaw, ins_yaw = tempos_yaw[fiavel], ins_yaw[fiavel]

print('Leitura concluída:')
print(f' - GNSS ({TOPICO_GNSS}): {len(latitudes)} posições válidas, {n_sem_fix} sem solução (NO_FIX), '
      f'{n_fix_ins} descartadas por σ > {SIGMA_MAX_FIX:g} m (só INS, sem satélites)')
if len(status_fix):
    sig = np.sqrt(var_fix)
    print(f'      precisão reportada pelo recetor (σ por eixo): mediana {np.median(sig) * 100:.1f} cm, '
          f'máx. {np.max(sig) * 100:.1f} cm; status: '
          + ', '.join(f'{s}: {np.sum(status_fix == s)}' for s in np.unique(status_fix)))
print(f' - Velocidade GNSS ({TOPICO_GNSS_VEL}): {len(vel_e)}')
print(f' - Velocidade das rodas ({TOPICO_RODAS}): {len(vel_odo)}')
print(f' - Ângulo da roda ({TOPICO_DIRECAO}): {len(can_delta)}')
print(f' - IMU ({TOPICO_IMU}): {len(acel)}')
print(f' - Orientação válida do INS ({TOPICO_INS}): {len(ins_yaw)}')
print(f' - Referência INS NovAtel ({TOPICO_INS_DESVIO}): {len(tempos_ref)} posições válidas; '
      f'odometria ({TOPICO_ODOM}): {len(tempos_odom)}')
if len(acel):
    print(f'      IMU médio (eixos do veículo): acel {np.round(acel.mean(0), 2)} m/s² '
          f'(parado: ~[0, 0, 9.8]), giro {np.round(np.degrees(gyro.mean(0)), 3)} °/s')


def verificar_eixos_imu():
    """Confirma EIXOS_IMU com dados em movimento: aceleração para a frente vs derivada da velocidade GNSS
    e giroscópio z vs derivada do rumo do INS (correlação deve ser claramente positiva)."""
    if len(acel) < 100:
        return
    if len(tempos_vel) > 50:
        vel = np.hypot(vel_e, vel_n)
        if np.ptp(vel) > 2.0:                        # houve acelerações a sério (> 2 m/s de variação)
            dv = np.gradient(vel, tempos_vel)
            n = max(1, int(IMU_TAXA / 5))            # média móvel de 0.2 s para tirar ruído
            a_frente = np.convolve(acel[:, 0], np.ones(n) / n, mode='same')
            r = np.corrcoef(dv, np.interp(tempos_vel, tempos_imu, a_frente))[0, 1]
            estado = 'OK' if r > 0.5 else 'AVISO: verificar o eixo/sinal "x" em EIXOS_IMU'
            print(f'   eixo da frente do IMU vs GNSS: correlação {r:+.2f} -> {estado}')
    if len(tempos_yaw) > 50:
        rumo = np.unwrap(ins_yaw)
        if np.ptp(rumo) > math.radians(30):         # houve curvas
            w_ins = np.gradient(rumo, tempos_yaw)
            r = np.corrcoef(w_ins, np.interp(tempos_yaw, tempos_imu, gyro[:, 2]))[0, 1]
            estado = 'OK' if r > 0.5 else 'AVISO: verificar o eixo/sinal "z" em EIXOS_IMU'
            print(f'   giroscópio z vs rumo do INS: correlação {r:+.2f} -> {estado}')


verificar_eixos_imu()


# ----------------------------------- funções auxiliares -----------------------------------
def latlon_para_local(lat, lon, lat0, lon0):
    """Equivalente ao latlon2local do MATLAB (aproximação local plana): x = Este, y = Norte (m)."""
    lat, lon = np.asarray(lat), np.asarray(lon)
    x = np.radians(lon - lon0) * R_TERRA * math.cos(math.radians(lat0))
    y = np.radians(lat - lat0) * R_TERRA
    return x, y


def na_base(x, y, th):
    """Posição do base_link (centro do veículo, ponto do /fix e do INSPVA) a partir da pose do eixo traseiro."""
    a, b = BRACO_BASE
    return x + a * np.cos(th) - b * np.sin(th), y + a * np.sin(th) + b * np.cos(th)


def media_angular(a):
    a = np.asarray(a)
    return math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a)))


def alinhar_rigido(origem, destino):
    """Transformação rígida 2D (rotação + translação, escala ≈ 1) que leva os pontos `origem` (N×2) para
    `destino` (N×2), por mínimos quadrados (Procrustes). Usada para pôr a odometria /odom (em UTM) no
    referencial local do GNSS: a diferença é apenas a convergência de meridiano (rotação) e a origem."""
    origem, destino = np.asarray(origem, float), np.asarray(destino, float)
    mu_o, mu_d = origem.mean(0), destino.mean(0)
    H = (origem - mu_o).T @ (destino - mu_d)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, d]) @ U.T
    return lambda p: (np.asarray(p, float) - mu_o) @ R.T + mu_d


def rumo_inicial(x, y, dist=DIST_RUMO_INICIAL):
    """(Só usado se o ficheiro não tiver orientação do INS.) Rumo (rad) a partir dos primeiros pontos GNSS
    (Ex. 4 b/c do enunciado): reta por polyfit nos primeiros `dist` metros percorridos, arco-tangente do
    declive e quadrante pelo sinal do deslocamento médio."""
    x, y = np.asarray(x) - x[0], np.asarray(y) - y[0]
    d = np.hypot(x, y)
    n = int(np.argmax(d > dist)) + 1 if np.any(d > dist) else len(x)
    n = max(n, 3)
    xs, ys = x[:n], y[:n]
    if np.ptp(xs) >= np.ptp(ys):            # reta y = a·x + b
        a, _ = np.polyfit(xs, ys, 1)
        ang = math.atan(a)
        if np.mean(xs) < 0:
            ang += math.pi
    else:                                   # reta quase vertical: ajusta x = a·y + b
        a, _ = np.polyfit(ys, xs, 1)
        ang = math.pi / 2 - math.atan(a)
        if np.mean(ys) < 0:
            ang += math.pi
    return math.atan2(math.sin(ang), math.cos(ang))


def filtro_kalman(t, v, u, t_gps, gx, gy, var_gps, th0, modo='can'):
    """Filtro de Kalman estendido (EKF) para localização 2D do centro do eixo traseiro.

    Estado:   X = [x, y, θ, b, k]
              posição (m), rumo (rad), b = offset do ângulo da roda do CAN (rad) [modo 'can'] ou bias do
              giroscópio (rad/s) [modo 'giro'], k = fator de escala do odómetro (raio real das rodas)
    Previsão (a cada amostra do odómetro, modelo bicicleta):
        x' = x + k·v·cos(θ)·dt      v = velocidade do odómetro (CAN)
        y' = y + k·v·sin(θ)·dt      u = ângulo da roda δ (CAN)          ω = k·v·tan(δ - b)/L   [modo 'can']
        θ' = θ + ω·dt               u = velocidade angular do giroscópio ω = u - b             [modo 'giro']
        b' = b,  k' = k             P' = F·P·Fᵀ + Q
    Correção (cada posição z do /fix, que é a do base_link, a BRACO_BASE = (a, c) do eixo traseiro):
        h(X) = [x + a·cosθ - c·sinθ,  y + a·sinθ + c·cosθ]
        inovação = z - h(X)         S = H·P·Hᵀ + R  (R = covariância do /fix)      K = P·Hᵀ·S⁻¹
        X = X + K·inovação          P = (I - K·H)·P
        NIS = inovaçãoᵀ·S⁻¹·inovação; se > EKF_LIMIAR_NIS a posição é rejeitada (outlier / multipath)
    Começa no 1.º GNSS (posição) com o rumo th0. Devolve tempos, estados, desvios-padrão e as inovações."""
    a, c = BRACO_BASE
    X = np.array([gx[0] - a * math.cos(th0) + c * math.sin(th0),
                  gy[0] - a * math.sin(th0) - c * math.cos(th0), th0, 0.0, 1.0])
    P = np.diag(np.square(EKF_P0))
    P[0, 0] = P[1, 1] = var_gps[0] + EKF_P0[0] ** 2
    if modo != 'can':
        P[3, 3] = 0.001 ** 2                              # incerteza inicial do bias do giroscópio (rad/s)
    I5 = np.eye(5)
    i0 = int(np.searchsorted(t, t_gps[0]))
    k_gps = 1
    t_rejeicao = None                                    # início da sequência atual de rejeições

    def prever(X, P, vi, ui, dt):
        th, b, k = X[2], X[3], X[4]
        if modo == 'can':                                # rotação pelo ângulo da roda (CAN)
            tg = math.tan(ui - b)
            sec2 = 1 + tg ** 2
            dth = k * vi * tg / WHEEL_BASE * dt
            d_dth_db = -k * vi * sec2 / WHEEL_BASE * dt
            d_dth_dk = vi * tg / WHEEL_BASE * dt
            q_th = (k * vi * sec2 / WHEEL_BASE * EKF_SIGMA_DELTA * dt) ** 2
            q_b = EKF_SIGMA_OFFSET ** 2 * dt
        else:                                            # rotação pelo giroscópio
            dth = (ui - b) * dt
            d_dth_db, d_dth_dk = -dt, 0.0
            q_th = (EKF_SIGMA_W * dt) ** 2
            q_b = EKF_SIGMA_BIAS ** 2 * dt
        thm = th + dth / 2                               # rumo a meio do intervalo
        cs, sn = math.cos(thm), math.sin(thm)
        X = X + np.array([k * vi * cs * dt, k * vi * sn * dt, dth, 0.0, 0.0])
        F = np.array([[1, 0, -k * vi * sn * dt, 0, vi * cs * dt],
                      [0, 1, k * vi * cs * dt, 0, vi * sn * dt],
                      [0, 0, 1, d_dth_db, d_dth_dk],
                      [0, 0, 0, 1, 0],
                      [0, 0, 0, 0, 1]])
        Q = np.diag([(EKF_SIGMA_V * dt) ** 2, (EKF_SIGMA_V * dt) ** 2, q_th, q_b, EKF_SIGMA_ESCALA ** 2 * dt])
        return X, F @ P @ F.T + Q

    tempos, estados, sigmas = [], [], []
    inov_t, inov_v, inov_s, inov_ok = [], [], [], []
    t_atual = t_gps[0]
    for i in range(max(i0, 1), len(t)):
        # a velocidade v[i] e o ângulo u[i] valem para o intervalo ]t[i-1], t[i]]
        t_atual = max(t_atual, t[i - 1])
        while k_gps < len(t_gps) and t_gps[k_gps] <= t[i]:
            # ---------- previsão até ao instante EXATO do GNSS ----------
            if t_gps[k_gps] > t_atual:
                X, P = prever(X, P, v[i], u[i], t_gps[k_gps] - t_atual)
                t_atual = t_gps[k_gps]
            # ---------- correção com a posição do /fix (no base_link) ----------
            cs, sn = math.cos(X[2]), math.sin(X[2])
            hx = np.array([X[0] + a * cs - c * sn, X[1] + a * sn + c * cs])
            H = np.array([[1.0, 0, -a * sn - c * cs, 0, 0], [0, 1.0, a * cs - c * sn, 0, 0]])
            R = np.eye(2) * var_gps[k_gps]
            inov = np.array([gx[k_gps], gy[k_gps]]) - hx
            S = H @ P @ H.T + R
            S_inv = np.linalg.inv(S)
            nis = float(inov @ S_inv @ inov)
            aceite = nis <= EKF_LIMIAR_NIS
            forcado = False
            if not aceite:
                t_rejeicao = t_gps[k_gps] if t_rejeicao is None else t_rejeicao
                aceite = forcado = t_gps[k_gps] - t_rejeicao > EKF_REJEICAO_MAX_S
            if aceite:
                t_rejeicao = None
                if forcado:                              # o filtro divergiu: reabre P para poder voltar ao GNSS
                    P[0, 0] = max(P[0, 0], EKF_REABRIR_P_M ** 2)
                    P[1, 1] = max(P[1, 1], EKF_REABRIR_P_M ** 2)
                    P[2, 2] = max(P[2, 2], math.radians(10) ** 2)
                    S = H @ P @ H.T + R
                    S_inv = np.linalg.inv(S)
                K = P @ H.T @ S_inv
                X = X + K @ inov
                P = (I5 - K @ H) @ P
            inov_t.append(t_gps[k_gps]); inov_v.append(inov); inov_s.append(np.sqrt(np.diag(S)))
            inov_ok.append(aceite)
            k_gps += 1
        # ---------- previsão do resto do intervalo ----------
        if t[i] > t_atual:
            X, P = prever(X, P, v[i], u[i], t[i] - t_atual)
            t_atual = t[i]
        tempos.append(t[i])
        estados.append(X.copy())
        sigmas.append(np.sqrt(np.diag(P)))
    inovacoes = (np.asarray(inov_t), np.asarray(inov_v).reshape(-1, 2), np.asarray(inov_s).reshape(-1, 2),
                 np.asarray(inov_ok, dtype=bool))
    return np.asarray(tempos), np.asarray(estados), np.asarray(sigmas), inovacoes


def filtro_eskf(t_imu, a_imu, g_imu, t_fix, gx, gy, var_fix, t_vel, ve, vn,
                t_odo, v_odo, th0, v0=0.0, fonte_rumo='giro', delta_imu=None):
    """ESKF (error-state EKF) planar que funde IMU + GNSS (posição e velocidade) + odómetro.

    A ORIENTAÇÃO (taxa de rotação da previsão) vem de uma de duas fontes, escolhida por `fonte_rumo`:
      'giro': ω = giroscópio z do IMU (menos b_ω).         -> ESKF com odómetro + GNSS + IMU
      'can' : ω = v·tan(δ)/L (modelo bicicleta, δ do CAN). -> ESKF com (odómetro+CAN) + GNSS + IMU
            (nesta variante `delta_imu` traz o ângulo do volante nos instantes do IMU; b_ω é o offset do volante.)

    Estado nominal X = [x, y, vx, vy, θ, b_ω, b_a, k] (posição e velocidade em metros no referencial local,
    rumo ENU, b_ω = bias do giroscópio / offset do volante, b_a = bias do acelerómetro, k = escala do odómetro).
    Previsão (a cada amostra do IMU, 200 Hz), com a = [ax, ay] (corpo):
        â = [ax - b_a, ay]            a_nav = C(θ)·â            C(θ) = [[c,-s],[s,c]]
        p' = p + v·dt + ½·a_nav·dt²   v' = v + a_nav·dt         θ' = θ + (ω - b_ω)·dt
        erro-estado: δṗ=δv, δv̇ = s·δθ - C[:,0]·δb_a, δθ̇ = -δb_ω   (s = C·J·â, J=[[0,-1],[1,0]])
    Correções:
        Posição do /fix (no base_link):  h = p + C(θ)·l ,  R = σ_fix²I ,  portão NIS (outliers)
        GNSS velocidade (/bestvel):      h = v ,           R = σ_vel²I
        Odómetro longitudinal:           h = (Cᵀv)_x - k·v_odo = 0 ,  R = σ_odo²
        Restrição não-holonómica:        h = (Cᵀv)_y = 0 ,            R = σ_noholo²
    Devolve tempos (nos instantes do odómetro), estados, desvios-padrão e as inovações do GNSS."""
    a_arm, c_arm = BRACO_BASE
    cs0, sn0 = math.cos(th0), math.sin(th0)
    X = np.array([gx[0] - (a_arm * cs0 - c_arm * sn0), gy[0] - (a_arm * sn0 + c_arm * cs0),
                  v0 * cs0, v0 * sn0, th0, 0.0, 0.0, 1.0])
    P = np.diag(np.square(ESKF_P0))
    P[0, 0] = P[1, 1] = var_fix[0] + ESKF_P0[0] ** 2
    I8 = np.eye(8)
    J = np.array([[0.0, -1.0], [1.0, 0.0]])
    sa2, sw2 = ESKF_SIGMA_ACEL ** 2, ESKF_SIGMA_GIRO ** 2
    sba2, sbw2, sk2 = ESKF_SIGMA_BIAS_A ** 2, ESKF_SIGMA_BIAS_W ** 2, ESKF_SIGMA_ESCALA ** 2

    def prever(X, P, a_b, w, dt, d=0.0):
        if dt <= 0:
            return X, P
        th, bw, ba = X[4], X[5], X[6]
        c, s = math.cos(th), math.sin(th)
        C = np.array([[c, -s], [s, c]])
        ac = np.array([a_b[0] - ba, a_b[1]])
        a_nav = C @ ac
        if fonte_rumo == 'can':                  # orientação pelo volante (modelo bicicleta): ω = v·tan(δ)/L
            v_fwd = c * X[2] + s * X[3]
            w = v_fwd * math.tan(d) / WHEEL_BASE
        # (fonte_rumo == 'giro': ω = w, o giroscópio passado como entrada)
        Xn = X.copy()
        Xn[0] += X[2] * dt + 0.5 * a_nav[0] * dt * dt
        Xn[1] += X[3] * dt + 0.5 * a_nav[1] * dt * dt
        Xn[2] += a_nav[0] * dt
        Xn[3] += a_nav[1] * dt
        Xn[4] += (w - bw) * dt
        s_vec = C @ (J @ ac)                     # ∂a_nav/∂θ
        A = np.zeros((8, 8))
        A[0, 2] = A[1, 3] = 1.0
        A[2, 4], A[3, 4] = s_vec[0], s_vec[1]
        A[2, 6], A[3, 6] = -C[0, 0], -C[1, 0]    # ∂a_nav/∂b_a = -C[:,0]
        A[4, 5] = -1.0
        Phi = I8 + A * dt
        Q = np.zeros((8, 8))
        Q[2, 2] = Q[3, 3] = (ESKF_SIGMA_ACEL * dt) ** 2
        Q[4, 4] = (ESKF_SIGMA_GIRO * dt) ** 2
        Q[5, 5], Q[6, 6], Q[7, 7] = sbw2 * dt, sba2 * dt, sk2 * dt
        return Xn, Phi @ P @ Phi.T + Q

    def corrigir(X, P, H, z, hx, R):
        S = H @ P @ H.T + R
        S_inv = np.linalg.inv(S)
        K = P @ H.T @ S_inv
        X = X + K @ (np.atleast_1d(z) - np.atleast_1d(hx))
        P = (I8 - K @ H) @ P
        return X, P, S

    # linha temporal única (0=IMU, 1=GNSS pos, 2=GNSS vel, 3=odómetro), ordenada no tempo
    blocos = []
    for arr, cod in ((t_imu, 0), (t_fix, 1), (t_vel, 2), (t_odo, 3)):
        if len(arr):
            blocos.append(np.stack([np.asarray(arr, float), np.full(len(arr), cod, float),
                                    np.arange(len(arr), dtype=float)], axis=1))
    ev = np.concatenate(blocos, axis=0)
    ev = ev[np.argsort(ev[:, 0], kind='stable')]

    tempos, estados, sigmas = [], [], []
    inov_t, inov_v, inov_s, inov_ok = [], [], [], []
    cur_a, cur_w, cur_delta = np.zeros(2), 0.0, 0.0
    t_prev = t_fix[0]
    t_rejeicao = None
    for t_ev, cod, idx in ev:
        if t_ev < t_fix[0]:
            continue
        idx = int(idx)
        X, P = prever(X, P, cur_a, cur_w, t_ev - t_prev, cur_delta)
        t_prev = t_ev
        if cod == 0:                                        # IMU: atualiza a entrada da previsão
            cur_a, cur_w = a_imu[idx, :2], g_imu[idx, 2]
            if delta_imu is not None:                       # ângulo do volante (para a variante 'can')
                cur_delta = delta_imu[idx]
        elif cod == 1:                                      # correção com a posição do /fix (no base_link)
            th = X[4]
            c, s = math.cos(th), math.sin(th)
            hx = np.array([X[0] + a_arm * c - c_arm * s, X[1] + a_arm * s + c_arm * c])
            H = np.zeros((2, 8))
            H[0, 0] = H[1, 1] = 1.0
            H[0, 4], H[1, 4] = -a_arm * s - c_arm * c, a_arm * c - c_arm * s
            R = np.eye(2) * var_fix[idx]
            inov = np.array([gx[idx], gy[idx]]) - hx
            S = H @ P @ H.T + R
            nis = float(inov @ np.linalg.inv(S) @ inov)
            aceite = nis <= ESKF_LIMIAR_NIS
            if not aceite:
                t_rejeicao = t_ev if t_rejeicao is None else t_rejeicao
                aceite = t_ev - t_rejeicao > EKF_REJEICAO_MAX_S
                if aceite:                                  # divergiu: reabre P para voltar ao GNSS
                    P[0, 0] = max(P[0, 0], EKF_REABRIR_P_M ** 2)
                    P[1, 1] = max(P[1, 1], EKF_REABRIR_P_M ** 2)
                    P[4, 4] = max(P[4, 4], math.radians(10) ** 2)
            if aceite:
                t_rejeicao = None
                X, P, S = corrigir(X, P, H, np.array([gx[idx], gy[idx]]), hx, R)
            inov_t.append(t_ev); inov_v.append(inov); inov_s.append(np.sqrt(np.diag(S))); inov_ok.append(aceite)
        elif cod == 2:                                      # correção com a velocidade GNSS (/bestvel)
            H = np.zeros((2, 8))
            H[0, 2] = H[1, 3] = 1.0
            X, P, _ = corrigir(X, P, H, np.array([ve[idx], vn[idx]]), X[2:4], np.eye(2) * ESKF_SIGMA_VEL_GNSS ** 2)
        elif cod == 3:                                      # odómetro: longitudinal (escala) + não-holonómica
            th, k = X[4], X[7]
            c, s = math.cos(th), math.sin(th)
            v_fwd = c * X[2] + s * X[3]
            v_lat = -s * X[2] + c * X[3]
            H = np.array([[0, 0, c, s, v_lat, 0, 0, -v_odo[idx]]])
            X, P, _ = corrigir(X, P, H, 0.0, v_fwd - k * v_odo[idx], np.array([[ESKF_SIGMA_ODO ** 2]]))
            th = X[4]; c, s = math.cos(th), math.sin(th)
            v_fwd = c * X[2] + s * X[3]; v_lat = -s * X[2] + c * X[3]
            H = np.array([[0, 0, -s, c, -v_fwd, 0, 0, 0]])
            X, P, _ = corrigir(X, P, H, 0.0, v_lat, np.array([[ESKF_SIGMA_NOHOLO ** 2]]))
            tempos.append(t_ev); estados.append(X.copy()); sigmas.append(np.sqrt(np.clip(np.diag(P), 0, None)))
    inovacoes = (np.asarray(inov_t), np.asarray(inov_v).reshape(-1, 2), np.asarray(inov_s).reshape(-1, 2),
                 np.asarray(inov_ok, dtype=bool))
    return np.asarray(tempos), np.asarray(estados), np.asarray(sigmas), inovacoes


# --------------------------- conversões para o referencial local ---------------------------
tem_gps = len(latitudes) > 0
if tem_gps:
    lat0, lon0 = latitudes[0], longitudes[0]          # origem do referencial local = 1.º fix GNSS
    gps_x, gps_y = latlon_para_local(latitudes, longitudes, lat0, lon0)
    alt0 = float(altitudes[0])                        # origem da altura (m); z local = altitude - alt0 (Cima)
    gps_z = np.asarray(altitudes, float) - alt0

# Períodos sem solução GNSS: intervalos entre posições válidas maiores que FALHA_GNSS_MIN_S
falhas_gnss = []
if tem_gps:
    for k in np.nonzero(np.diff(tempos_fix) > FALHA_GNSS_MIN_S)[0]:
        falhas_gnss.append((tempos_fix[k], tempos_fix[k + 1]))
    for ini, fim in falhas_gnss:
        print(f"Falha de GNSS: {fim - ini:.1f} s sem solução "
              f"(t = {ini - tempos_fix[0]:.1f} s a {fim - tempos_fix[0]:.1f} s desde o 1.º fix)")

# Integração da velocidade GNSS (Ex. 3): posição = soma de v·dt, a partir do 1.º ponto GNSS
int_x = int_y = None
if tem_gps and len(vel_e) > 1:
    dt = np.diff(tempos_vel, prepend=tempos_vel[0])
    dt[dt > FALHA_GNSS_MIN_S] = 0.0                   # durante uma falha não há velocidade
    int_x = gps_x[0] + np.cumsum(vel_e * dt)
    int_y = gps_y[0] + np.cumsum(vel_n * dt)

# ---------------------- referência NovAtel (odom em UTM + INSPVAX) no referencial local ----------------------
# INSPVAX: posição do INS -> referencial local (mesma projeção do GNSS). Já está no base_link (SETINSOFFSET), o
# ponto em que estão as nossas trajetórias, por isso não se desloca.
ins_ref_x = ins_ref_y = None
if COMPARAR_COM_NOVATEL and tem_gps and len(tempos_ref):
    ins_ref_x, ins_ref_y = latlon_para_local(ref_lat, ref_lon, lat0, lon0)
# /odom (UTM, 50 Hz): alinhado ao referencial local por Procrustes contra as posições do /fix (base_link).
odom_x = odom_y = None
if COMPARAR_COM_NOVATEL and tem_gps and len(tempos_odom) > 10:
    dentro = (tempos_odom >= tempos_fix[0]) & (tempos_odom <= tempos_fix[-1])
    gx_o = np.interp(tempos_odom[dentro], tempos_fix, gps_x)
    gy_o = np.interp(tempos_odom[dentro], tempos_fix, gps_y)
    transf = alinhar_rigido(np.column_stack([odom_e[dentro], odom_n[dentro]]), np.column_stack([gx_o, gy_o]))
    odom_local = transf(np.column_stack([odom_e, odom_n]))
    odom_x, odom_y = odom_local[:, 0], odom_local[:, 1]

# ------------------- odómetro (distância) + rotação relativa (CAN ou giroscópio) -------------------
tem_odo = len(tempos_rodas) > 1
tem_can = tem_odo and len(can_delta) > 1
fonte_rot = None
if tem_odo:
    t_od = tempos_rodas
    vel_odo_raw = np.asarray(vel_odo, float).copy()   # velocidade bruta da roda (antes da correção Y_ENCODER)
    dt_od = np.diff(t_od, prepend=t_od[0])
    ds = vel_odo * dt_od                              # distância em cada intervalo (odómetro)
    if tem_can:
        # ângulo da roda nos instantes do odómetro e média em cada intervalo
        delta_od = np.interp(t_od, tempos_dir, can_delta)
        u_pred = np.concatenate(([delta_od[0]], (delta_od[1:] + delta_od[:-1]) / 2))
        # velocidade da roda do encoder -> velocidade do centro do eixo traseiro (ver Y_ENCODER)
        vel_odo = vel_odo / (1 - Y_ENCODER * np.tan(u_pred) / WHEEL_BASE)
        ds = vel_odo * dt_od
        dth = ds * np.tan(u_pred) / WHEEL_BASE        # modelo bicicleta
        modo_rot, fonte_rot = 'can', f'ângulo da roda do CAN ({TOPICO_DIRECAO})'
    elif len(acel) > 1:
        # sem ângulo da roda: velocidade angular média do giroscópio em cada intervalo do odómetro
        ang_acum = np.concatenate(([0.0], np.cumsum(np.diff(tempos_imu) * gyro[:-1, 2])))
        ang_od = np.interp(t_od, tempos_imu, ang_acum)
        dth = np.diff(ang_od, prepend=ang_od[0])
        u_pred = dth / np.where(dt_od > 0, dt_od, 1.0)
        modo_rot, fonte_rot = 'giro', f'giroscópio ({TOPICO_IMU}) - AVISO: ficheiro sem ângulo da roda'
    else:
        tem_odo = False
        print('AVISO: sem ângulo da roda nem giroscópio: não é possível calcular a odometria')
if tem_odo:
    th_rel = np.cumsum(dth)                          # rumo relativo ao início da gravação

    # Rumo ABSOLUTO: o rumo do INS quando fica válido (alinhado), comparado com o rumo relativo do CAN
    # nesse mesmo intervalo, dá o desvio constante a somar ao rumo relativo (vale para trás e para a frente).
    desvio_rumo = fonte_rumo = None
    if len(ins_yaw):
        janela = tempos_yaw <= tempos_yaw[0] + T_RUMO_INS
        desvio_rumo = media_angular(ins_yaw[janela] - np.interp(tempos_yaw[janela], t_od, th_rel))
        fonte_rumo = f'INS ({TOPICO_INS}), alinhado {tempos_yaw[0] - t_od[0]:.1f} s após o início'
    elif tem_gps:
        k_ini = int(np.searchsorted(t_od, tempos_fix[0]))
        desvio_rumo = rumo_inicial(gps_x, gps_y) - th_rel[min(k_ini, len(th_rel) - 1)]
        fonte_rumo = 'GNSS - AVISO: ficheiro sem orientação válida do INS'
    if desvio_rumo is None:
        desvio_rumo, fonte_rumo = 0.0, 'nenhuma fonte (rumo inicial = 0, Este)'
    th_odo = th_rel + desvio_rumo
    print(f"Rumo no início da gravação: {math.degrees(math.atan2(math.sin(th_odo[0]), math.cos(th_odo[0]))):.2f}º "
          f"(ENU, 0 = Este), dado pelo {fonte_rumo}")
    print(f"Odómetro: {np.sum(np.abs(ds)):.0f} m percorridos em {t_od[-1] - t_od[0]:.0f} s; "
          f"rotação por {fonte_rot}")

    # Trajeto por ODÓMETRO + CAN (dead reckoning) do eixo traseiro, ancorado no 1.º fix GNSS
    thm = th_odo - dth / 2
    rx, ry = np.cumsum(ds * np.cos(thm)), np.cumsum(ds * np.sin(thm))
    odo_x = odo_y = None
    if tem_gps:
        th_f = np.interp(tempos_fix[0], t_od, th_odo)
        ax0, ay0 = na_base(np.interp(tempos_fix[0], t_od, rx), np.interp(tempos_fix[0], t_od, ry), th_f)
        rx, ry = rx + gps_x[0] - ax0, ry + gps_y[0] - ay0
    odo_x, odo_y = na_base(rx, ry, th_odo)            # desenhado no base_link

# Navegação inercial (só IMU): rumo = rumo do INS no início + integral de wz; velocidade = integral de ax
# (assume-se que o carro começa parado). Sem correções, o erro cresce muito depressa (bias integrado 2×).
ine_x = ine_y = None
if len(acel) > 1 and tem_odo:
    dt = np.diff(tempos_imu, prepend=tempos_imu[0])
    rumo = np.interp(tempos_imu[0], t_od, th_odo) + np.cumsum(gyro[:, 2] * dt)
    vel = np.cumsum(acel[:, 0] * dt)
    ine_x = odo_x[0] + np.cumsum(vel * np.cos(rumo) * dt)
    ine_y = odo_y[0] + np.cumsum(vel * np.sin(rumo) * dt)

# Filtro de Kalman (EKF): previsão com o odómetro + CAN, correção com as posições GNSS
t_ekf = ekf = sig_ekf = inovacoes = None
if tem_odo and len(tempos_fix) > 1 and tempos_fix[0] < t_od[-1]:
    th0 = float(np.interp(tempos_fix[0], t_od, th_odo))
    t_ekf, ekf, sig_ekf, inovacoes = filtro_kalman(t_od, vel_odo, u_pred, tempos_fix, gps_x, gps_y, var_fix,
                                                   th0, modo_rot)
    ekf_ax, ekf_ay = na_base(ekf[:, 0], ekf[:, 1], ekf[:, 2])
    print(f"EKF: previsão com odómetro (distância) + {fonte_rot} (rotação), "
          f"correção com {len(tempos_fix)} posições GNSS")
    txt_b = (f"offset do ângulo da roda: {math.degrees(ekf[-1, 3]):.4f}º" if modo_rot == 'can'
             else f"bias do giroscópio: {ekf[-1, 3]:.6f} rad/s")
    print(f"     estimado: {txt_b} | escala do odómetro: {ekf[-1, 4]:.5f} | "
          f"incerteza final: σx={sig_ekf[-1, 0] * 100:.1f} cm, σy={sig_ekf[-1, 1] * 100:.1f} cm, "
          f"σθ={math.degrees(sig_ekf[-1, 2]):.3f}º")
    ti, vi, si, oki = inovacoes
    nis = np.sum((vi / si) ** 2, axis=1)              # aproximação (ignora a correlação entre E e N)
    # RMS só com GNSS bom (σ do recetor < SIGMA_GNSS_RMS): os fixes com σ enorme entram no filtro com peso
    # quase nulo, mas as suas inovações (até centenas de m) dominariam a média
    sig_rec = np.sqrt(var_fix[np.searchsorted(tempos_fix, ti)])
    boas = oki & (sig_rec < SIGMA_GNSS_RMS)
    rms = np.sqrt(np.mean(np.sum(vi[boas] ** 2, axis=1))) * 100 if boas.any() else float('nan')
    print(f"     inovações: RMS {rms:.1f} cm (GNSS com σ < {SIGMA_GNSS_RMS:g} m: {boas.sum()} de {oki.sum()} "
          f"aceites); "
          f"{np.mean(nis <= 5.99) * 100:.0f} % com NIS ≤ 5.99 (ideal ≈ 95 %; muito menos -> Q/R pequenos demais; "
          f"perto de 100 % -> filtro pessimista ou erro GNSS correlacionado no tempo); "
          f"{np.sum(~oki)} posições GNSS rejeitadas")
    for ini, fim in falhas_gnss:
        k = int(np.searchsorted(ti, fim))
        if k < len(ti):
            print(f"     falha de {fim - ini:.0f} s: ao voltar o GNSS, a previsão (só odómetro + CAN) estava a "
                  f"{np.hypot(*vi[k]) * 100:.1f} cm do GNSS (σ da previsão {np.hypot(*si[k]) * 100:.1f} cm)")
elif tem_odo:
    print('AVISO: sem posições GNSS durante a odometria: o filtro de Kalman não corre')

# ESKF 2D: funde IMU + GNSS posição + GNSS velocidade + odómetro. A ORIENTAÇÃO do odómetro vem do
# giroscópio ('giro') ou do ângulo do volante/CAN ('can') - correm-se as DUAS variantes e exporta-se cada uma.
def correr_eskf_variante(fonte):
    """Corre o ESKF com a orientação dada pelo giroscópio ('giro') ou pelo volante/CAN ('can'). Devolve um dict
    com tempos, estados, σ, inovações e a trajetória no base_link, ou None se faltarem dados."""
    if not (USAR_ESKF and tem_odo and len(acel) > 1 and len(tempos_fix) > 1 and tempos_fix[0] < t_od[-1]):
        return None
    if fonte == 'can' and not tem_can:
        return None
    th0 = float(np.interp(tempos_fix[0], t_od, th_odo))
    v0 = float(np.interp(tempos_fix[0], t_od, vel_odo))
    d_imu = np.interp(tempos_imu, tempos_dir, can_delta) if fonte == 'can' else None
    t_k, X, sig, inov = filtro_eskf(tempos_imu, acel, gyro, tempos_fix, gps_x, gps_y, var_fix,
                                    tempos_vel, vel_e, vel_n, t_od, vel_odo, th0, v0,
                                    fonte_rumo=fonte, delta_imu=d_imu)
    if not len(t_k):
        return None
    ax, ay = na_base(X[:, 0], X[:, 1], X[:, 4])
    nome = 'volante/CAN' if fonte == 'can' else 'giroscópio'
    print(f"ESKF (orientação pelo {nome}): IMU + GNSS pos/vel + odómetro, {len(tempos_fix)} fixes GNSS | "
          f"escala do odómetro {X[-1, 7]:.4f} | σ final {math.hypot(sig[-1, 0], sig[-1, 1]) * 100:.1f} cm")
    ti, vi, si, oki = inov
    if len(ti):
        sig_rec = np.sqrt(var_fix[np.searchsorted(tempos_fix, ti)])
        boas = oki & (sig_rec < SIGMA_GNSS_RMS)
        rms = np.sqrt(np.mean(np.sum(vi[boas] ** 2, axis=1))) * 100 if boas.any() else float('nan')
        print(f"     inovações GNSS: RMS {rms:.1f} cm ({boas.sum()} de {oki.sum()} aceites); {np.sum(~oki)} rejeitadas")
    return {'t': t_k, 'X': X, 'sig': sig, 'inov': inov, 'ax': ax, 'ay': ay}


eskf_giro = correr_eskf_variante('giro')
eskf_can = correr_eskf_variante('can')
# O primário usado nos gráficos existentes (Janela 2, 7, 8) é a variante do giroscópio.
t_eskf = eskf = sig_eskf = inov_eskf = None
eskf_ax = eskf_ay = None
if eskf_giro is not None:
    t_eskf, eskf, sig_eskf, inov_eskf = eskf_giro['t'], eskf_giro['X'], eskf_giro['sig'], eskf_giro['inov']
    eskf_ax, eskf_ay = eskf_giro['ax'], eskf_giro['ay']



# Duas variantes do EKF - a rotação do CAN (ângulo do volante) vs a do giroscópio (IMU) - para comparar as
# fontes de rumo e exportar cada uma para o Foxglove. Cada variante constrói os seus próprios u, velocidade do
# eixo (correção Y_ENCODER com a curvatura dessa fonte), rumo absoluto (ancorado no INS) e rumo inicial.
def correr_ekf_variante(modo):
    """Corre o EKF com a rotação dada por 'can' (ângulo do volante) ou 'giro' (giroscópio). Devolve um dict
    com tempos, estados, σ e a trajetória no base_link, ou None se faltarem dados."""
    if modo == 'can':
        if not tem_can:
            return None
        delta_od = np.interp(t_od, tempos_dir, can_delta)
        u = np.concatenate(([delta_od[0]], (delta_od[1:] + delta_od[:-1]) / 2))
        kappa = np.tan(u) / WHEEL_BASE                        # curvatura do modelo bicicleta
        v = vel_odo_raw / (1 - Y_ENCODER * kappa)             # roda do encoder -> centro do eixo traseiro
        dth = v * dt_od * kappa
    else:                                                      # giroscópio
        if len(acel) <= 1:
            return None
        ang_acum = np.concatenate(([0.0], np.cumsum(np.diff(tempos_imu) * gyro[:-1, 2])))
        ang_od = np.interp(t_od, tempos_imu, ang_acum)
        u = np.diff(ang_od, prepend=ang_od[0]) / np.where(dt_od > 0, dt_od, 1.0)   # ω (rad/s) por intervalo
        v = vel_odo_raw + Y_ENCODER * u                       # correção roda->centro com a curvatura do giro
        dth = u * dt_od
    th_rel = np.cumsum(dth)
    if len(ins_yaw):                                           # rumo absoluto ancorado no INS alinhado
        jan = tempos_yaw <= tempos_yaw[0] + T_RUMO_INS
        desv = media_angular(ins_yaw[jan] - np.interp(tempos_yaw[jan], t_od, th_rel))
    elif tem_gps:
        kini = int(np.searchsorted(t_od, tempos_fix[0]))
        desv = rumo_inicial(gps_x, gps_y) - th_rel[min(kini, len(th_rel) - 1)]
    else:
        desv = 0.0
    th0v = float(np.interp(tempos_fix[0], t_od, th_rel + desv))
    t_k, X, sig, inov = filtro_kalman(t_od, v, u, tempos_fix, gps_x, gps_y, var_fix, th0v, modo)
    ax, ay = na_base(X[:, 0], X[:, 1], X[:, 2])
    print(f"EKF ({'CAN/volante' if modo == 'can' else 'giroscópio'}): "
          f"{'offset do volante' if modo == 'can' else 'bias do giroscópio'} "
          f"{(math.degrees(X[-1, 3]) if modo == 'can' else X[-1, 3]):.4f}"
          f"{'º' if modo == 'can' else ' rad/s'} | escala {X[-1, 4]:.4f} | "
          f"σ final {math.hypot(sig[-1, 0], sig[-1, 1]) * 100:.1f} cm")
    return {'t': t_k, 'X': X, 'sig': sig, 'ax': ax, 'ay': ay, 'inov': inov}


ekf_can = ekf_giro = None
if ekf is not None and tem_odo and len(tempos_fix) > 1:
    primario = {'t': t_ekf, 'X': ekf, 'sig': sig_ekf, 'ax': ekf_ax, 'ay': ekf_ay, 'inov': inovacoes}
    if modo_rot == 'can':
        ekf_can, ekf_giro = primario, correr_ekf_variante('giro')
    else:
        ekf_giro, ekf_can = primario, correr_ekf_variante('can')

# ------------------------- exportação para o Foxglove (ficheiros MCAP) -------------------------
_SEP = "=" * 80 + "\n"
MSGDEF_NAVSATFIX = (
    "std_msgs/Header header\nsensor_msgs/NavSatStatus status\n"
    "float64 latitude\nfloat64 longitude\nfloat64 altitude\n"
    "float64[9] position_covariance\nuint8 position_covariance_type\n"
    + _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
    + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
    + _SEP + "MSG: sensor_msgs/NavSatStatus\nint8 status\nuint16 service\n")


def exportar_trajetoria(caminho, topico, t, x, y, sig_x=None, sig_y=None):
    """Grava uma trajetória (m, referencial local com origem no 1.º fix GNSS) num MCAP como NavSatFix,
    com os mesmos instantes das medições (fica sincronizada com o MCAP original no Foxglove).
    sig_x, sig_y: desvio-padrão (m) de cada posição -> position_covariance (o Foxglove pode desenhá-la)."""
    lat = lat0 + np.degrees(np.asarray(y) / R_TERRA)
    lon = lon0 + np.degrees(np.asarray(x) / (R_TERRA * math.cos(math.radians(lat0))))
    with open(caminho, 'wb') as f:
        wr = Writer(f)
        esquema = wr.register_msgdef('sensor_msgs/msg/NavSatFix', MSGDEF_NAVSATFIX)
        for i in range(len(t)):
            ns = int(round(t[i] * 1e9))
            cov, tipo = [0.0] * 9, 0                     # 0 = covariância desconhecida
            if sig_x is not None:
                cov[0], cov[4], cov[8], tipo = float(sig_x[i]) ** 2, float(sig_y[i]) ** 2, 1e6, 2
            wr.write_message(topico, esquema, {
                'header': {'stamp': {'sec': ns // 10 ** 9, 'nanosec': ns % 10 ** 9}, 'frame_id': 'base_link'},
                'status': {'status': 0, 'service': 0},
                'latitude': float(lat[i]), 'longitude': float(lon[i]),
                'altitude': 0.0,                             # só 2D: a altitude não é estimada
                'position_covariance': cov, 'position_covariance_type': tipo}, log_time=ns, publish_time=ns)
        wr.finish()
    print(f"Exportado: {caminho} ({topico}, {len(t)} posições)")


# Este script só exporta os ficheiros do ESKF 2D (_eskf_can, _eskf_giro). Os restantes (_odometro, _kalman_*,
# _eskf3d, _inspva) são gerados pelo script principal Interpretação_dados.py.
if EXPORTAR_MCAP and tem_gps:
    if eskf_can is not None:              # ESKF com orientação do odómetro pelo CAN (volante): (odom+CAN)+GNSS+IMU
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_eskf_can.mcap'), TOPICO_SAIDA_ESKF_CAN,
                            eskf_can['t'], eskf_can['ax'], eskf_can['ay'], eskf_can['sig'][:, 0], eskf_can['sig'][:, 1])
    if eskf_giro is not None:             # ESKF com orientação do odómetro pelo giroscópio: odom+GNSS+IMU
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_eskf_giro.mcap'), TOPICO_SAIDA_ESKF_GIRO,
                            eskf_giro['t'], eskf_giro['ax'], eskf_giro['ay'], eskf_giro['sig'][:, 0], eskf_giro['sig'][:, 1])

NOME_ODO = 'Odómetro + CAN' if tem_can else 'Odómetro + giroscópio'
NOME_EKF = 'Filtro de Kalman (odómetro + CAN + GNSS)' if tem_can else 'Filtro de Kalman (EKF)'
NOME_ESKF = 'ESKF 2D (IMU + GNSS pos/vel + odómetro)'
t_base = min((s[0] for s in (tempos_fix, tempos_rodas, tempos_imu) if len(s)), default=0.0)

# ------------------------------------------ gráficos ------------------------------------------
# Cada gráfico abre na sua própria janela. Em todas: roda do rato = zoom à volta do cursor
# (botão "casa" da barra de ferramentas volta à vista inicial; o botão das setas cruzadas arrasta o gráfico).
FATOR_ZOOM = 1.25            # quanto cada clique da roda aproxima/afasta


def zoom_com_scroll(event):
    """Zoom com a roda do rato, centrado no ponto onde está o cursor (funciona em escalas lineares e log)."""
    if event.inaxes is None:
        return
    fator = 1 / FATOR_ZOOM if event.button == 'up' else FATOR_ZOOM
    feitos_x = []                                    # eixos com x partilhado (twinx) só fazem zoom em x uma vez
    for ax in event.canvas.figure.axes:
        if not ax.bbox.contains(event.x, event.y):
            continue
        xc, yc = ax.transData.inverted().transform((event.x, event.y))
        eixos = [('y', ax.get_ylim, ax.set_ylim, ax.get_yscale(), yc)]
        if not any(ax.get_shared_x_axes().joined(ax, outro) for outro in feitos_x):
            eixos.append(('x', ax.get_xlim, ax.set_xlim, ax.get_xscale(), xc))
            feitos_x.append(ax)
        for _, obter, definir, escala, c in eixos:
            a, b = obter()
            if escala == 'log':
                la, lb, lc = np.log10(a), np.log10(b), np.log10(c)
                definir(10 ** (lc + (la - lc) * fator), 10 ** (lc + (lb - lc) * fator))
            else:
                definir(c + (a - c) * fator, c + (b - c) * fator)
    event.canvas.draw_idle()


def nova_janela(titulo, tamanho=(9, 7)):
    """Cria uma figura (janela) com um único gráfico, dá-lhe o título indicado e ativa o zoom com a roda."""
    fig, ax = plt.subplots(figsize=tamanho)
    try:
        fig.canvas.manager.set_window_title(titulo)
    except AttributeError:          # backends sem janela (ex.: guardar em ficheiro)
        pass
    fig.canvas.mpl_connect('scroll_event', zoom_com_scroll)
    return fig, ax


def sem_dados(ax, texto):
    ax.text(0.5, 0.5, texto, ha='center', va='center', transform=ax.transAxes)


def com_quebras(t, *series):
    """Insere NaN onde há intervalos sem dados (> FALHA_GNSS_MIN_S), para a linha não ligar os dois lados."""
    t = np.asarray(t, dtype=float)
    q = np.nonzero(np.diff(t) > FALHA_GNSS_MIN_S)[0] + 1
    return [np.insert(t, q, np.nan)] + [np.insert(np.asarray(s, dtype=float), q, np.nan) for s in series]


def sombrear_falhas(ax, texto='Sem GNSS'):
    for j, (ini, fim) in enumerate(falhas_gnss):
        ax.axvspan(ini - t_base, fim - t_base, color='gray', alpha=0.25, label=texto if j == 0 else None)


def marcar_falhas(ax, xs, ys):
    """Marca onde o GNSS se perdeu (x) e voltou (+)."""
    for j, (ini, fim) in enumerate(falhas_gnss):
        k = int(np.searchsorted(tempos_fix, ini))
        ax.plot(xs[k], ys[k], 'x', color='black', markersize=10, mew=2,
                label='GNSS perdido' if j == 0 else None, zorder=4)
        ax.plot(xs[k + 1], ys[k + 1], '+', color='black', markersize=12, mew=2,
                label='GNSS recuperado' if j == 0 else None, zorder=4)


# Janela 1: Trajetória GNSS (Longitude vs Latitude)
fig1, ax1 = nova_janela('Trajetória GNSS')
if tem_gps:
    _, lon_p, lat_p = com_quebras(tempos_fix, longitudes, latitudes)
    ax1.plot(lon_p, lat_p, color='red', linewidth=1, label=f'GNSS ({TOPICO_GNSS})')
    marcar_falhas(ax1, longitudes, latitudes)
    ax1.legend(loc='best', fontsize=8)
    ax1.set_xlabel('Longitude')
    ax1.set_ylabel('Latitude')
    ax1.grid(True)
else:
    sem_dados(ax1, f'Sem dados para {TOPICO_GNSS} (GNSS)')
ax1.set_title('Trajetória GNSS')
fig1.tight_layout()

# Janela 2: Sobreposição de curvas (referencial local em metros, no base_link)
fig2, ax2 = nova_janela('Sobreposição das técnicas de localização', (10, 9))
curvas = 0
if int_x is not None:
    ax2.plot(*com_quebras(tempos_vel, int_x, int_y)[1:], color='tab:orange', linewidth=1,
             label='Integração da velocidade GNSS'); curvas += 1
if tem_odo:
    ax2.plot(odo_x, odo_y, color='tab:blue', linewidth=1, label=NOME_ODO); curvas += 1
if ine_x is not None:
    ax2.plot(ine_x, ine_y, color='tab:green', linewidth=1, label='Navegação inercial (IMU)'); curvas += 1
if ekf is not None:
    ax2.plot(ekf_ax, ekf_ay, color='magenta', linewidth=1, label=NOME_EKF); curvas += 1
if eskf_ax is not None:
    ax2.plot(eskf_ax, eskf_ay, color='black', linewidth=1.3, label=NOME_ESKF); curvas += 1
if odom_x is not None:
    ax2.plot(odom_x, odom_y, color='tab:brown', linewidth=1, linestyle='--',
             label=f'NovAtel INS ({TOPICO_ODOM})'); curvas += 1
if curvas:
    ax2.set_xlabel('x - Este (m)')
    ax2.set_ylabel('y - Norte (m)')
    ax2.set_aspect('equal', adjustable='datalim')
    # enquadra o percurso medido (a navegação inercial pode fugir para muito longe)
    ref_x, ref_y = (gps_x, gps_y) if tem_gps else ((odo_x, odo_y) if tem_odo else (None, None))
    if ref_x is not None:
        mx = 0.15 * np.ptp(ref_x) + 20
        my = 0.15 * np.ptp(ref_y) + 20
        ax2.set_xlim(np.min(ref_x) - mx, np.max(ref_x) + mx)
        ax2.set_ylim(np.min(ref_y) - my, np.max(ref_y) + my)
    ax2.grid(True)
    ax2.legend(loc='best', fontsize=8)
else:
    sem_dados(ax2, 'Sem dados para sobrepor')
ax2.set_title('Sobreposição das técnicas de localização (base_link = centro do veículo)')
fig2.tight_layout()

# Janelas 3 e 4: dados do IMU ao longo do tempo
fig3, ax3 = nova_janela('Acelerómetro', (10, 5))
fig4, ax4 = nova_janela('Giroscópio', (10, 5))
if len(acel):
    t_rel = tempos_imu - t_base
    for j, (eixo, cor) in enumerate(zip('xyz', ('tab:red', 'tab:green', 'tab:blue'))):
        ax3.plot(t_rel, acel[:, j], color=cor, linewidth=0.8, label=f'a{eixo}')
        ax4.plot(t_rel, gyro[:, j], color=cor, linewidth=0.8, label=f'ω{eixo}')
    ax3.set_ylabel('Aceleração (m/s²)')
    ax4.set_ylabel('Velocidade angular (rad/s)')
    for ax in (ax3, ax4):
        ax.set_xlabel('Tempo (s)')
        ax.grid(True)
        ax.legend(loc='upper right', fontsize=8)
else:
    for ax in (ax3, ax4):
        sem_dados(ax, f'Sem dados para {TOPICO_IMU}')
ax3.set_title(f'Acelerómetro ({TOPICO_IMU}, eixos do veículo)')
ax4.set_title(f'Giroscópio ({TOPICO_IMU}, eixos do veículo)')
fig3.tight_layout()
fig4.tight_layout()

# Janela 5: inovações do Kalman - diferença entre o GNSS e a previsão (odómetro + CAN), com ±3σ esperado.
# Bem afinado: as inovações ficam quase sempre dentro de ±3σ e sem tendência.
fig5, bx1 = nova_janela('Inovações do filtro de Kalman', (11, 6))
if inovacoes is not None and len(inovacoes[0]):
    ti, vi, si, oki = inovacoes
    tt = ti - t_base
    for j, (eixo, cor) in enumerate((('Este', 'tab:blue'), ('Norte', 'tab:green'))):
        t_q, v_q, s_q = com_quebras(tt, vi[:, j], si[:, j])
        bx1.plot(t_q, v_q, color=cor, linewidth=0.8, label=f'Inovação {eixo} (GNSS - previsão)')
        bx1.plot(t_q, 3 * s_q, color=cor, linewidth=0.8, linestyle='--', alpha=0.7, label=f'±3σ {eixo}')
        bx1.plot(t_q, -3 * s_q, color=cor, linewidth=0.8, linestyle='--', alpha=0.7)
    if np.any(~oki):
        bx1.plot(tt[~oki], np.hypot(vi[~oki, 0], vi[~oki, 1]), 'x', color='red', markersize=6,
                 label='GNSS rejeitado (outlier)')
    sombrear_falhas(bx1)
    bx1.set_yscale('symlog', linthresh=0.01)
    bx1.set_xlabel('Tempo (s)')
    bx1.set_ylabel('Inovação (m)')
    bx1.grid(True, which='both', alpha=0.4)
    bx1.legend(loc='upper left', fontsize=8, ncol=2)
else:
    sem_dados(bx1, 'O filtro de Kalman precisa do odómetro e do GNSS')
bx1.set_title('Inovações do filtro de Kalman (GNSS - previsão por odómetro + CAN)')
fig5.tight_layout()

# Janela 6: incerteza do EKF e offset do ângulo da roda (CAN) / bias do giroscópio estimado
fig6, bx2 = nova_janela('Filtro de Kalman (EKF)', (11, 6))
if tem_can:
    nome_b, conv_b = 'offset do ângulo da roda - CAN (º)', math.degrees(1)
else:
    nome_b, conv_b = 'bias do giroscópio (rad/s)', 1.0
if ekf is not None:
    tt = t_ekf - t_base
    bx2.plot(tt, sig_ekf[:, 0], label='σ x (m)', color='tab:blue')
    bx2.plot(tt, sig_ekf[:, 1], label='σ y (m)', color='tab:cyan')
    bx2.plot(tt, np.degrees(sig_ekf[:, 2]), label='σ rumo (º)', color='tab:purple')
    sombrear_falhas(bx2)
    bx2.set_yscale('log')
    bx2.set_ylabel('Desvio-padrão')
    bx2.set_xlabel('Tempo (s)')
    bx2.grid(True, which='both', alpha=0.4)
    bx2b = bx2.twinx()
    bx2b.plot(tt, ekf[:, 3] * conv_b, color='tab:red', linewidth=1, label=nome_b)
    bx2b.plot(tt, (ekf[:, 4] - 1) * 100, color='tab:orange', linewidth=1,
              label='erro de escala do odómetro (%)')
    bx2b.set_ylabel(f'{nome_b[0].upper() + nome_b[1:]} | escala (%)')
    l1, n1 = bx2.get_legend_handles_labels()
    l2, n2 = bx2b.get_legend_handles_labels()
    bx2.legend(l1 + l2, n1 + n2, loc='upper right', fontsize=8)
else:
    sem_dados(bx2, 'O filtro de Kalman precisa do odómetro e do GNSS')
bx2.set_title(f'Incerteza do EKF, {nome_b.split(" (")[0]} e escala do odómetro estimados')
fig6.tight_layout()

# Janela 7: localização final - odómetro + CAN, filtro de Kalman e ESKF 2D
fig7, cx = nova_janela('Localização final (odómetro + CAN, Kalman)', (10, 9))
if tem_odo or tem_gps:
    if tem_odo:
        cx.plot(odo_x, odo_y, color='tab:blue', linewidth=1.5, label=NOME_ODO)
    if tem_gps:
        marcar_falhas(cx, gps_x, gps_y)
    if odom_x is not None:
        cx.plot(odom_x, odom_y, color='tab:brown', linewidth=1, linestyle='--',
                label=f'NovAtel INS ({TOPICO_ODOM})', zorder=2)
    if ekf is not None:
        cx.plot(ekf_ax, ekf_ay, color='magenta', linewidth=2, label=f'{NOME_EKF} - localização final')
    if eskf_ax is not None:
        cx.plot(eskf_ax, eskf_ay, color='black', linewidth=2, label='ESKF 2D')
    marcos = (eskf_ax, eskf_ay) if eskf_ax is not None else ((ekf_ax, ekf_ay) if ekf is not None else (None, None))
    if marcos[0] is not None:
        cx.plot(marcos[0][0], marcos[1][0], 'o', color='green', markersize=8, label='Início')
        cx.plot(marcos[0][-1], marcos[1][-1], 's', color='black', markersize=8, label='Fim')
    cx.set_xlabel('x - Este (m)')
    cx.set_ylabel('y - Norte (m)')
    cx.set_aspect('equal', adjustable='datalim')
    cx.grid(True)
    cx.legend(loc='upper center', bbox_to_anchor=(0.5, -0.07), ncol=3, fontsize=9)   # por baixo do mapa
else:
    sem_dados(cx, 'Sem odómetro nem GNSS')
cx.set_title(f'Trajeto: {NOME_ODO} e filtro de Kalman (base_link)')
fig7.tight_layout()

# Janela 8: comparação das soluções com a referência NovAtel (INSPVAX) - erro horizontal ao longo do tempo.
# Erro PESSIMISTA = desvio ao INSPVAX + σ horizontal do INSPVAX nesse instante: a referência também erra, por isso
# o erro verdadeiro está entre (desvio − σ) e (desvio + σ); usa-se o limite superior (pior caso).
# A referência é a solução INS/SPAN (tightly-coupled) nos instantes em que está alinhada e com σ reportado.
fig8, dx = nova_janela('Comparação com a NovAtel (INSPVAX)', (11, 6))
if ins_ref_x is not None and len(tempos_ref) > 2:
    tr = tempos_ref
    sig_ref = np.hypot(ref_sig_x, ref_sig_y)                   # σ horizontal da própria referência (1σ)
    # cada entrada: (nome, dados usados, tempos, x, y, cor, largura, estilo)
    solucoes = []
    if ekf_giro is not None:
        solucoes.append(('EKF - odómetro + giroscópio', 'odómetro (distância) + giroscópio + GNSS pos',
                         ekf_giro['t'], ekf_giro['ax'], ekf_giro['ay'], 'tab:green', 1.8, '-'))
    if ekf_can is not None:
        solucoes.append(('EKF - odómetro + CAN', 'odómetro (distância) + CAN/volante + GNSS pos',
                         ekf_can['t'], ekf_can['ax'], ekf_can['ay'], 'magenta', 1.8, '-'))
    if eskf_ax is not None:                      # (opcional) ESKF 2D com acelerómetro, se USAR_ESKF estiver ligado
        solucoes.append(('ESKF 2D (com acelerómetro)', 'IMU accel + GNSS pos/vel + odómetro',
                         t_eskf, eskf_ax, eskf_ay, 'black', 1.2, '-'))
    # o /fix não entra: com o INS alinhado é a posição do INSPVA, ou seja, a própria referência (erro ~0)
    if tem_odo:
        solucoes.append((NOME_ODO, 'odómetro + CAN, dead reckoning (SEM GNSS)',
                         t_od, odo_x, odo_y, 'tab:blue', 1.3, '-'))
    if odom_x is not None:
        solucoes.append(('NovAtel odom', f'{TOPICO_ODOM} (UTM->local)',
                         tempos_odom, odom_x, odom_y, 'tab:brown', 1.3, '--'))
    print('\nErro pessimista (desvio ao INSPVAX + σ do INSPVAX), na janela em que o INS está alinhado:')
    for nome, dados, ts, xs, ys, cor, lw, ls in solucoes:
        m = (tr >= ts[0]) & (tr <= ts[-1])                     # só onde a solução cobre o instante da referência
        if m.sum() < 2:
            continue
        err = np.hypot(np.interp(tr[m], ts, xs) - ins_ref_x[m], np.interp(tr[m], ts, ys) - ins_ref_y[m]) \
            + sig_ref[m]                                       # desvio + σ da referência (pessimista)
        rms = math.sqrt(np.mean(err ** 2))
        dx.plot(tr[m] - t_base, err, color=cor, linewidth=lw, linestyle=ls,
                label=f'{nome}  [{dados}]\n     RMS {rms:.2f} m · mediana {np.median(err):.2f} m · máx {err.max():.1f} m')
        print(f'   {nome:24s} RMS {rms:5.2f} m | média {err.mean():5.2f} m | máx {err.max():6.2f} m | '
              f'mediana {np.median(err):5.2f} m ({m.sum()} pontos)')
    dx.fill_between(tr - t_base, 1e-3, sig_ref, color='gray', alpha=0.3,
                    label='Incerteza da referência INSPVAX (±1σ)')
    sombrear_falhas(dx, texto='Sem GNSS (filtro e INS derivam juntos)')
    dx.set_xlabel('Tempo desde o início da gravação (s)')
    dx.set_ylabel('Erro horizontal pessimista (m)')
    # escala log: o odómetro em malha aberta deriva para centenas de metros e esmagaria as soluções fundidas
    dx.set_yscale('log')
    dx.set_ylim(0.05, None)
    dx.grid(True, which='both', alpha=0.4)
    # legenda completa por baixo do gráfico: cada entrada diz a solução, os dados usados e o erro (RMS/mediana/máx)
    dx.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=2, fontsize=7.5,
              title='Solução  [dados fundidos]  —  erro pessimista = desvio ao INSPVAX + σ do INSPVAX. A '
                    'referência (INS/SPAN tightly-coupled) está no base_link (centro do veículo).', title_fontsize=8)
else:
    sem_dados(dx, f'Sem referência INSPVAX válida ({TOPICO_INS_DESVIO}): o INS não alinhou neste ficheiro')
dx.set_title('Erro pessimista de cada solução: desvio ao INSPVAX + σ do INSPVAX (INS alinhado)')
fig8.tight_layout()

# Janela 9: as duas variantes do EKF - rotação pelo CAN (volante) vs pelo giroscópio (IMU)
fig9, ex = nova_janela('EKF: CAN vs giroscópio', (10, 9))
if ekf_can is not None or ekf_giro is not None:
    if tem_gps:
        marcar_falhas(ex, gps_x, gps_y)
    if ekf_can is not None:
        ex.plot(ekf_can['ax'], ekf_can['ay'], color='magenta', linewidth=1.8,
                label=f'EKF - rotação CAN/volante ({TOPICO_SAIDA_EKF_CAN})')
        ex.plot(ekf_can['ax'][-1], ekf_can['ay'][-1], 's', color='magenta', markersize=8)
    if ekf_giro is not None:
        ex.plot(ekf_giro['ax'], ekf_giro['ay'], color='tab:green', linewidth=1.8,
                label=f'EKF - rotação giroscópio ({TOPICO_SAIDA_EKF_GIRO})')
        ex.plot(ekf_giro['ax'][-1], ekf_giro['ay'][-1], 's', color='tab:green', markersize=8)
    ex.set_xlabel('x - Este (m)')
    ex.set_ylabel('y - Norte (m)')
    ex.set_aspect('equal', adjustable='datalim')
    ex.grid(True)
    ex.legend(loc='upper center', bbox_to_anchor=(0.5, -0.07), ncol=2, fontsize=9)
else:
    sem_dados(ex, 'Sem EKF para comparar (é preciso odómetro + GNSS, e CAN e/ou giroscópio)')
ex.set_title('Filtro de Kalman: rotação pelo CAN (volante) vs pelo giroscópio (base_link)')
fig9.tight_layout()

# Janela 10 (só se o ESKF com acelerómetro estiver ligado): as duas variantes do ESKF, CAN vs giroscópio
if eskf_can is not None or eskf_giro is not None:
    fig10, sx = nova_janela('ESKF 2D: CAN vs giroscópio', (10, 9))
    if tem_gps:
        marcar_falhas(sx, gps_x, gps_y)
    if eskf_can is not None:
        sx.plot(eskf_can['ax'], eskf_can['ay'], color='tab:orange', linewidth=1.8,
                label=f'ESKF 2D - orientação CAN/volante ({TOPICO_SAIDA_ESKF_CAN})')
        sx.plot(eskf_can['ax'][-1], eskf_can['ay'][-1], 's', color='tab:orange', markersize=8)
    if eskf_giro is not None:
        sx.plot(eskf_giro['ax'], eskf_giro['ay'], color='black', linewidth=1.8,
                label=f'ESKF 2D - orientação giroscópio ({TOPICO_SAIDA_ESKF_GIRO})')
        sx.plot(eskf_giro['ax'][-1], eskf_giro['ay'][-1], 's', color='black', markersize=8)
    sx.set_xlabel('x - Este (m)')
    sx.set_ylabel('y - Norte (m)')
    sx.set_aspect('equal', adjustable='datalim')
    sx.grid(True)
    sx.legend(loc='upper center', bbox_to_anchor=(0.5, -0.07), ncol=2, fontsize=9)
    sx.set_title('ESKF 2D (com acelerómetro): orientação do odómetro pelo CAN vs pelo giroscópio')
    fig10.tight_layout()

plt.show()
