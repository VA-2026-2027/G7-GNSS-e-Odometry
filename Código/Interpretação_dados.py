"""Interpretação off-line do MCAP gravado no carro (sem ROS): localização por odómetro + CAN, GNSS e Kalman.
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
(WHEEL_BASE, POS_IMU, POS_ANTENA, RELACAO_DIRECAO; as posições lêem-se do /tf_static quando existe).

PONTO DE REFERÊNCIA: base_link = centro do veículo (centro do retângulo das 4 rodas, 10 cm acima dos eixos).
O SPAN está configurado (SETINSOFFSET) para dar a posição do INS nesse ponto: o INSPVA e o /fix referem-se ao
base_link (e não à antena). Todas as trajetórias são calculadas, desenhadas e comparadas no base_link.

Cada gráfico abre numa janela própria (roda do rato = zoom):
Janela 1: comparação das 6 trajetórias no mapa (x = Este, y = Norte, no base_link): EKF odómetro +
          giroscópio, EKF odómetro + CAN, ESKF 3D, odómetro + CAN, odómetro + giroscópio e INSPVA. O /fix não
          entra: com o INS alinhado é a própria posição do INSPVA (o driver copia-a), seria a referência repetida.
Janelas 2 e 3: acelerómetro e giroscópio do SPAN.
Janela 4: ESKF 3D (a nossa solução) vs INSPVA (NovAtel) no mapa.
Janela 5: atitude do ESKF 3D (roll/pitch/yaw) vs INSPVA.
Janela 6: erro das 6 soluções (EKF giroscópio, EKF CAN, ESKF 3D, odómetro + CAN, odómetro + giroscópio e
          INSPVA) ao longo do tempo. Referência = INSPVA; o erro do próprio INSPVA é o σ do INSPVAX e o das
          outras 5 é o PESSIMISTA: distância ao INSPVA + σ do INSPVAX nesse instante (pior caso, o erro do
          INSPVA a apontar para o lado contrário ao da solução).
Janela 7: tabela com o RMS, a mediana e o máximo do erro de cada uma das 6 soluções (os da janela 6).
Janela 8: tabela com o erro de cada uma das 6 soluções no ponto final do percurso.
Na consola: inovações do EKF e erro (RMS/mediana/máx) de cada solução face ao INSPVAX com o INS alinhado.

Ficheiros MCAP gerados ao lado do original (todos para arrastar para o Foxglove com o ficheiro de leitura):
  _odometro (dead reckoning odómetro + CAN), _odometro_giro (dead reckoning odómetro + giroscópio), _kalman_can / _kalman_giro (EKF), _eskf3d (ESKF 3D).
  A rota do INS da NovAtel (_inspva.mcap, todas as mensagens do /novatel/oem7/inspva) gera-se com o script
  à parte Exportar_inspva.py.

A NOSSA SOLUÇÃO é o ESKF 3D (filtro de erro-estado GNSS/INS, filtro_eskf_3d), ao estilo do INSPVA: previsão
strapdown com a IMU em bruto (200 Hz, atitude 3D roll/pitch/yaw do giroscópio, gravidade compensada) e correções
com a posição GNSS 3D (/fix), a velocidade GNSS 3D (/bestvel), o odómetro (longitudinal + não-holonómica), o CAN
(taxa de guinada) e o nivelamento pelo acelerómetro. Exporta-se em /localizacao/eskf3d (<nome>_eskf3d.mcap).
O ESKF 2D (planar, sem compensação da gravidade) está num script à parte: Interpretação_dados_ESKF2D.py.
A solução INS/SPAN da NovAtel (/novatel/oem7/inspva e /novatel/oem7/inspvax com σ) serve de referência.

Orientação: a ROTAÇÃO do trajeto vem do ângulo da roda (CAN bus, modelo bicicleta dθ = ds·tan(δ)/L).
O CAN só dá variações de rumo; o rumo ABSOLUTO vem do INS (SPAN), a partir do momento em que este alinha.
O GNSS não orienta a odometria (só em último recurso, se o ficheiro não tiver orientação do INS).
Todas as trajetórias em metros são desenhadas no ponto da ANTENA GNSS, para serem comparáveis com o GNSS.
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
TOPICO_TF = '/tf_static'                        # posições fixas dos sensores no carro (base_link -> imu_link / gps)

# --------------------------------- IMU (SPAN-IGM-A1) --------------------------------------
# ADIS16488: o RAWIMUSX dá incrementos por amostra (acel 200/2^31 m/s, giro 720/2^31 graus) a 200 Hz.
IMU_TAXA = 200.0                                           # Hz
IMU_ESCALA_ACEL = 200 / 2 ** 31 * IMU_TAXA                 # contagem -> m/s²
IMU_ESCALA_GIRO = math.radians(720 / 2 ** 31) * IMU_TAXA   # contagem -> rad/s
# Eixos do VEÍCULO (x frente, y esquerda, z cima) a partir dos eixos do IMU: {eixo do veículo: (eixo do IMU, sinal)}
#  - cima = -x do IMU: gravidade em -x com o carro parado (SETIMUORIENTATION 2 = X do IMU para baixo)
#  - frente = -y do IMU (correlação com dv/dt do GNSS), esquerda = +z do IMU (correlação com v·ω, centrípeta)
# verificar_eixos_imu() confirma-o em cada ficheiro e avisa se a correlação não for claramente positiva.
EIXOS_IMU = {'x': ('y', -1), 'y': ('z', +1), 'z': ('x', -1)}
# InertialSolutionStatus aceites: 3 = INS_SOLUTION_GOOD, 7 = INS_ALIGNMENT_COMPLETE (já alinhado, ainda a
# convergir; o SPAN pode ficar aqui bastante tempo). Em ambos o rumo só é usado se o σ do INSPVAX for
# menor que SIGMA_RUMO_INS_MAX.
INS_ESTADOS_VALIDOS = (3, 7)
# Estados do INS cuja POSIÇÃO serve de referência na comparação das 6 soluções (janelas 6 e 7): inclui o 6
# (INS_SOLUTION_FREE, sem GNSS, ex. na cave) - aí o INSPVA deriva, mas o σ do INSPVAX cresce e mostra-o.
INS_ESTADOS_POSICAO = (3, 6, 7)

# ------------------------------------- veículo --------------------------------------------
WHEEL_BASE = 2.7              # distância entre eixos (m)
# Posições dos sensores em relação ao base_link (m: x frente, y esquerda, z cima). O base_link é o centro do veículo
# (centro do retângulo das 4 rodas, 10 cm acima da altura dos eixos). Valores da configuração do SPAN (tese de
# P. Bouça Nova, Tabela 3.3: SETIMUTOANTOFFSET -0.80 -0.30 0.50 e SETINSOFFSET 0.5 -1.3 0.5, nos eixos do IMU) e
# iguais aos do /tf_static gravado; se o ficheiro tiver /tf_static, usam-se os valores lidos dele.
FRAME_BASE, FRAME_IMU, FRAME_ANTENA = 'base_link', 'imu_link', 'gps'
POS_IMU = (-1.3, -0.5, 0.5)       # IMU do SPAN: 1,3 m atrás do centro, 0,5 m à direita, 0,5 m acima
POS_ANTENA = (-1.0, 0.0, 1.3)     # antena GNSS: 1,0 m atrás do centro, ao meio, 1,3 m acima (só informativo:
                                  # o SPAN já dá a posição no base_link, SETINSOFFSET)
# --- Odómetro por encoder (RI32-0/1000ER.14KB: 1000 PPR, 3 canais, ~0,0017 m/pulso) -------
# O /encoder/posicao dá uma CONTAGEM ACUMULADA (Int64); a velocidade obtém-se por Δcontagem/Δt.
# ENC_M_POR_CONTAGEM: metros percorridos por cada unidade da contagem publicada.
#   - Folha do encoder (1 pulso): 0,0017 m. Mas a contagem publicada parece estar em quadratura (×4),
#     e a calibração contra o GNSS desta volta (12,1 M contagens / 5896 m) dá ≈ 0,000486 m/contagem.
#   - Usa-se o valor calibrado; o fator de escala do EKF (k, raio real das rodas) afina o resto.
#   - CONFIRMAR NO CARRO (ver Valores_a_confirmar_no_carro.pdf).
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

# ----------------------- ESKF 3D (GNSS/INS loosely-coupled, estilo INSPVA) -----------------------
# A "nossa solução". Filtro de erro-estado 3D: atitude completa (roll/pitch/yaw) do giroscópio, COM compensação
# da gravidade (o ESKF 2D, no script Interpretação_dados_ESKF2D.py, não a tem).
# Estado nominal [p(3), v(3), quaternião, b_a(3), b_g(3), k]; erro-estado de 16 (δθ pequeno). k = fator de escala
# do odómetro (como no EKF): sem ele o odómetro, que mede ~9 % a mais, fazia o filtro "andar" demais na cave.
# Funde GNSS (posição+velocidade 3D) + IMU (acel+giro) + odómetro (long.+não-holonómica) + CAN (auxílio de yaw).
USAR_ESKF3D = True
GRAVIDADE = 9.80665         # m/s² (referencial de navegação ENU: g = [0, 0, -GRAVIDADE])
E3D_SIGMA_ACEL = 0.05       # ruído do acelerómetro (m/s²/√Hz -> m/s² por amostra) na previsão da velocidade
E3D_SIGMA_GIRO = 0.002      # ruído do giroscópio (rad/s) na previsão da atitude
E3D_SIGMA_BIAS_A = 1e-3     # random-walk do bias do acelerómetro (m/s² por √s)
E3D_SIGMA_BIAS_G = 1e-6     # random-walk do bias do giroscópio (rad/s por √s), igual ao EKF (EKF_SIGMA_BIAS). Com
                            # 1e-5 o bias z "derivava" no minuto antes da cave (0,147 º/s vs 0,106 real a céu aberto)
                            # e, sem GNSS, esse erro tirava ~5º de rotação: −5 m de erro lateral à saída do túnel.
E3D_SIGMA_ESCALA = 1e-5     # random-walk do fator de escala do odómetro (por √s), igual ao EKF
E3D_SIGMA_POS_V = 2.0       # erro da posição vertical GNSS (m; a altura GNSS é pior que a horizontal)
E3D_SIGMA_VEL = 0.1         # erro da velocidade GNSS /bestvel (m/s)
E3D_SIGMA_ODO = 0.5         # erro da velocidade longitudinal do odómetro (m/s) por amostra. O odómetro entra a
                            # ~70 Hz e os seus erros (escala, glitches do encoder, modelo da roda) não são
                            # independentes de amostra para amostra: com 0.15 o filtro ficava confiante demais
                            # (σ ≈ 0.1 m), ignorava o GNSS no arranque e afastava-se ~10 m. 0.5-1.0 dá o mesmo.
E3D_SIGMA_NOHOLO = 0.2      # restrição não-holonómica: velocidade lateral/vertical do corpo ≈ 0 (m/s)
E3D_SIGMA_CAN = 0.05        # auxílio do CAN: ruído da taxa de guinada do modelo bicicleta (rad/s)
E3D_SIGMA_NIVEL = 3.0       # nivelamento pelo acelerómetro: fixa roll/pitch à gravidade. σ grande (m/s²) para
                            # tolerar a aceleração real do movimento e só corrigir a inclinação a longo prazo
# σ inicial: pos E,N (m, do GNSS), pos U (m), vel (m/s, ×3), atitude roll/pitch/yaw (rad), b_a (m/s², ×3),
# b_g (rad/s, ×3), escala do odómetro
E3D_P0 = (0.3, 0.3, 3.0, 1.0, 1.0, 1.0, math.radians(2), math.radians(2), math.radians(3),
          0.1, 0.1, 0.1, 0.01, 0.01, 0.01, 0.05)
E3D_LIMIAR_NIS = 16.3       # portão de outliers do GNSS (posição 3D, χ² 3 g.l. a 0,1 %)
E3D_SIGMA_POS_DIST = 0.02   # sem GNSS, o σ horizontal da posição cresce esta fração da distância percorrida desde o
                            # último fix aceite (~2 %: erro de escala do odómetro + rumo). O modelo do filtro só vê o
                            # ruído branco das medições e fica otimista (σ ~0,7 m à saída da cave, erro real ~5 m);
                            # com isto o σ acompanha o erro e, quando o GNSS volta, o filtro aceita a correção logo

# --------------------- comparação com a solução da NovAtel (INSPVA / INSPVAX) ---------------------
# A solução INS/SPAN da NovAtel (tightly-coupled) é o melhor disponível no ficheiro e serve de referência:
#   - /novatel/oem7/inspva   (posição do INS, 50 Hz)            -> trajetória de referência (janelas 1, 4, 6 e 7)
#   - /novatel/oem7/inspvax  (posição + σ por eixo, 1 Hz)       -> erro do próprio INSPVA (σ) e erro na consola
# A posição do INS já vem no base_link (SETINSOFFSET), o mesmo ponto das nossas trajetórias: compara-se sem mexer.
COMPARAR_COM_NOVATEL = True

# ------------------------- exportação dos resultados para o Foxglove -------------------------
# Grava MCAP ao lado do ficheiro lido (_odometro, _kalman_can, _kalman_giro, _eskf3d), com a trajetória
# (no base_link) como sensor_msgs/NavSatFix -> aparecem no painel Map do Foxglove.
# Abre-os juntamente com o MCAP original (arrastar os ficheiros juntos): os tempos são os mesmos.
EXPORTAR_MCAP = True
# ficheiros gerados (por este script, pelo Interpretação_dados_ESKF2D.py e pelo Exportar_inspva.py):
# nunca são lidos como entrada quando se indica uma pasta
SUFIXOS_EXPORTADOS = ('_odometro', '_odometro_giro', '_kalman_can', '_kalman_giro', '_eskf3d', '_eskf_can',
                      '_eskf_giro', '_inspva')
TOPICO_SAIDA_ODO = '/localizacao/odometro_can'      # dead reckoning: odómetro + ângulo da roda (CAN)
TOPICO_SAIDA_ODO_GIRO = '/localizacao/odometro_giro'  # dead reckoning: odómetro + giroscópio (IMU)
TOPICO_SAIDA_EKF_CAN = '/localizacao/kalman_can'    # EKF com rotação pelo ângulo do volante (CAN)
TOPICO_SAIDA_EKF_GIRO = '/localizacao/kalman_giro'  # EKF com rotação pelo giroscópio (IMU)
TOPICO_SAIDA_ESKF3D = '/localizacao/eskf3d'       # ESKF 3D (GNSS/INS completo, estilo INSPVA)

# ------------------------------------- ficheiro -------------------------------------------
if len(sys.argv) > 1:
    bag_path = Path(sys.argv[1])
else:
    bag_path = Path(__file__).resolve().parent.parent / "Dados_recolhidos"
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
             TOPICO_TF: 'posições dos sensores no carro (opcional)'}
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
tempos_vel, vel_e, vel_n, vel_u = [], [], [], []   # velocidade GNSS E/N/Cima (vel_u do /bestvel, para o ESKF 3D)
tempos_rodas, cont_odo = [], []         # contagem acumulada do encoder (calcula-se vel_odo depois)
tempos_dir, can_delta = [], []          # ângulo da roda (rad)
tempos_imu, acel, gyro = [], [], []     # acel = [ax, ay, az] (m/s²), gyro = [wx, wy, wz] (rad/s)
tempos_yaw, ins_yaw = [], []            # rumo do INS (rad, ENU: 0 = Este), só quando é válido
tempos_att, ins_roll, ins_pitch = [], [], []   # atitude do INSPVA (roll/pitch, rad) para validar o ESKF 3D
tempos_sig_rumo, sig_rumo = [], []      # σ do rumo do INS (rad), do INSPVAX
# referência NovAtel: posição do INSPVAX (lat/lon + σ + rumo) quando o INS está alinhado
tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y = [], [], [], [], []
# referência das janelas 6 e 7: posição do INSPVA (50 Hz) e o seu erro, o σ do INSPVAX (1 Hz)
tempos_pva, pva_lat, pva_lon = [], [], []
tempos_pvx, pvx_sig_e, pvx_sig_n = [], [], []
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
            altitudes.append(msg.altitude)            # altura (m) para a componente vertical do ESKF 3D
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
            vel_u.append(msg.ver_speed)              # velocidade vertical (m/s, + cima) para o ESKF 3D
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
            # Rumo do INS: só quando está GOOD/ALIGNMENT_COMPLETE (3/7); antes de alinhar não é válido
            if msg.status.status in INS_ESTADOS_VALIDOS:
                tempos_yaw.append(t)
                # azimute NovAtel: graus a partir do Norte, sentido horário -> rumo ENU (0 = Este, anti-horário)
                ins_yaw.append(math.atan2(math.cos(math.radians(msg.azimuth)), math.sin(math.radians(msg.azimuth))))
                tempos_att.append(t)                   # atitude do INS (para validar o ESKF 3D)
                ins_roll.append(math.radians(msg.roll))
                ins_pitch.append(math.radians(msg.pitch))
            if msg.status.status in INS_ESTADOS_POSICAO and msg.latitude != 0.0:
                tempos_pva.append(t)                   # posição do INS (referência das janelas 6 e 7)
                pva_lat.append(msg.latitude)
                pva_lon.append(msg.longitude)
        elif topico == TOPICO_INS_DESVIO:
            tempos_sig_rumo.append(t)
            sig_rumo.append(math.radians(msg.azimuth_stdev))
            if msg.ins_status.status in INS_ESTADOS_POSICAO and msg.latitude != 0.0:
                tempos_pvx.append(t)                   # erro do INSPVA = σ reportado pelo INSPVAX
                pvx_sig_e.append(msg.longitude_stdev)
                pvx_sig_n.append(msg.latitude_stdev)
            # posição do INS (referência) só quando está alinhado e com solução válida (lat != 0)
            if msg.ins_status.status in INS_ESTADOS_VALIDOS and msg.latitude != 0.0:
                tempos_ref.append(t)
                ref_lat.append(msg.latitude)
                ref_lon.append(msg.longitude)
                ref_sig_x.append(msg.longitude_stdev)     # σ em Este (m)
                ref_sig_y.append(msg.latitude_stdev)       # σ em Norte (m)
        elif topico == TOPICO_TF:
            # posições fixas dos sensores (base_link -> imu_link / gps): substituem os valores por omissão
            for tr in msg.transforms:
                if tr.header.frame_id == FRAME_BASE and tr.child_frame_id in (FRAME_IMU, FRAME_ANTENA):
                    pos = (tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z)
                    if tr.child_frame_id == FRAME_IMU:
                        POS_IMU = pos
                    else:
                        POS_ANTENA = pos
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
tempos_sig_rumo, sig_rumo = ordenar(tempos_sig_rumo, sig_rumo)
tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y = ordenar(tempos_ref, ref_lat, ref_lon, ref_sig_x, ref_sig_y)
tempos_pva, pva_lat, pva_lon = ordenar(tempos_pva, pva_lat, pva_lon)
tempos_pvx, pvx_sig_e, pvx_sig_n = ordenar(tempos_pvx, pvx_sig_e, pvx_sig_n)
if len(tempos_yaw) and len(tempos_sig_rumo):
    # rumo do INS só é usado se o último σ do rumo (INSPVAX, 1 Hz) for pequeno; antes do 1.º σ não é usado
    k = np.searchsorted(tempos_sig_rumo, tempos_yaw, side='right') - 1
    fiavel = (k >= 0) & (sig_rumo[np.clip(k, 0, None)] <= SIGMA_RUMO_INS_MAX)
    tempos_yaw, ins_yaw = tempos_yaw[fiavel], ins_yaw[fiavel]

print('Leitura concluída:')
print(f' - Posições no carro (em relação ao {FRAME_BASE}, x frente, y esquerda, z cima): IMU {POS_IMU} m, '
      f'antena {POS_ANTENA} m; o /fix e o INSPVA referem-se ao {FRAME_BASE}')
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
      f'INSPVA com posição: {len(tempos_pva)}')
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


def braco_base():
    """base_link em relação ao centro do eixo traseiro (ponto do modelo bicicleta dos EKF): o base_link é o centro
    do retângulo das 4 rodas, portanto meia distância entre eixos à frente do eixo traseiro, ao meio."""
    return WHEEL_BASE / 2, 0.0


def na_base(x, y, th):
    """Posição do base_link (centro do veículo, ponto do /fix e do INSPVA) a partir da pose do eixo traseiro."""
    a, b = braco_base()
    return x + a * np.cos(th) - b * np.sin(th), y + a * np.sin(th) + b * np.cos(th)


def media_angular(a):
    a = np.asarray(a)
    return math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a)))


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
    Correção (cada posição z do /fix, que é a do base_link, a (a, c) = braco_base() do eixo traseiro):
        h(X) = [x + a·cosθ - c·sinθ,  y + a·sinθ + c·cosθ]
        inovação = z - h(X)         S = H·P·Hᵀ + R  (R = covariância do /fix)      K = P·Hᵀ·S⁻¹
        X = X + K·inovação          P = (I - K·H)·P
        NIS = inovaçãoᵀ·S⁻¹·inovação; se > EKF_LIMIAR_NIS a posição é rejeitada (outlier / multipath)
    Começa no 1.º GNSS (posição) com o rumo th0. Devolve tempos, estados, desvios-padrão e as inovações."""
    a, c = braco_base()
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


# ================================ ESKF 3D (GNSS/INS, estilo INSPVA) ================================
# Quaternião q = [w, x, y, z], unitário, rotação CORPO -> NAVEGAÇÃO (v_nav = R(q)·v_corpo). Erro de atitude
# global: R_verdadeiro = (I + [δθ]×)·R  -> injeção por multiplicação à esquerda. Convenções validadas
# numericamente contra o INSPVA (roll/pitch/yaw) - ver a janela de atitude.
def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def quat_mult(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_para_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_de_euler(roll, pitch, yaw):             # ZYX (nav = Rz(yaw)·Ry(pitch)·Rx(roll))
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def R_para_euler(R):                             # -> (roll, pitch, yaw) em rad
    yaw = math.atan2(R[1, 0], R[0, 0])
    pitch = math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2]))
    roll = math.atan2(R[2, 1], R[2, 2])
    return roll, pitch, yaw


def quat_de_rotvec(v):                           # vetor de rotação (rad) -> quaternião
    th = float(np.linalg.norm(v))
    if th < 1e-9:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    e = v / th
    return np.array([math.cos(th / 2), *(math.sin(th / 2) * e)])


def filtro_eskf_3d(t_imu, a_imu, g_imu, t_fix, gx, gy, gz, var_fix,
                   t_vel, ve, vn, vu, t_odo, v_odo, th0, delta_odo=None):
    """ESKF 3D loosely-coupled GNSS/INS (estilo INSPVA). Estado nominal: p(3), v(3), q(quaternião), b_a(3),
    b_g(3), k. Erro-estado de 16: [δp, δv, δθ, δb_a, δb_g, δk]. Previsão strapdown com a IMU (compensa a
    gravidade); correções: posição 3D do /fix (no base_link), velocidade GNSS 3D, odómetro (long. k·v_odo +
    não-holonómica lateral e vertical, no centro do eixo traseiro) e auxílio do CAN (taxa de guinada). O estado p
    é a posição do IMU. Devolve dict com tempos, trajetória no base_link (E,N), σ, atitude (roll/pitch/yaw), escala
    do odómetro e inovações do GNSS."""
    L = -np.asarray(POS_IMU, float)                              # IMU -> base_link no corpo (frente, esq., cima)
    # IMU -> centro do eixo traseiro (onde o odómetro mede e não há derrapagem lateral nem vertical); o eixo
    # está meia distância entre eixos atrás do base_link e 10 cm abaixo dele (o base_link está 10 cm acima dos eixos)
    D_EIXO = np.array([-WHEEL_BASE / 2, 0.0, -0.1]) - np.asarray(POS_IMU, float)
    g_nav = np.array([0.0, 0.0, -GRAVIDADE])
    # ---- inicialização ----
    jan0 = t_imu < t_imu[0] + 1.0                                # 1.º segundo (carro ~parado no arranque)
    a0 = a_imu[jan0, :3].mean(0) if jan0.any() else a_imu[0, :3]
    roll0 = math.atan2(a0[1], a0[2])                             # inclinação a partir da gravidade medida
    pitch0 = math.atan2(-a0[0], math.hypot(a0[1], a0[2]))
    q = quat_de_euler(roll0, pitch0, th0)
    R = quat_para_R(q)
    p = np.array([gx[0], gy[0], gz[0]]) - R @ L                  # posição do IMU = base_link - braço (em nav)
    if len(t_vel):
        j = int(np.searchsorted(t_vel, t_fix[0]))
        j = min(max(j, 0), len(t_vel) - 1)
        v = np.array([ve[j], vn[j], vu[j]])
    else:
        v = np.zeros(3)
    b_a = np.zeros(3)
    b_g = np.zeros(3)
    k = 1.0                                                      # escala do odómetro
    NE = 16                                                      # n.º de erro-estados
    P = np.diag(np.square(E3D_P0))
    P[0, 0] = P[1, 1] = var_fix[0] + E3D_P0[0] ** 2
    I_NE = np.eye(NE)
    Qc_a, Qc_g = E3D_SIGMA_ACEL ** 2, E3D_SIGMA_GIRO ** 2
    Qc_ba, Qc_bg, Qc_k = E3D_SIGMA_BIAS_A ** 2, E3D_SIGMA_BIAS_G ** 2, E3D_SIGMA_ESCALA ** 2

    def prever(p, v, q, b_a, b_g, P, a_m, w_m, dt):
        if dt <= 0:
            return p, v, q, P
        R = quat_para_R(q)
        f = a_m - b_a                                            # força específica (corpo)
        a_nav = R @ f + g_nav
        p = p + v * dt + 0.5 * a_nav * dt * dt
        v = v + a_nav * dt
        q = quat_mult(q, quat_de_rotvec((w_m - b_g) * dt))
        q = q / np.linalg.norm(q)
        F = np.zeros((NE, NE))
        F[0:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -skew(R @ f)
        F[3:6, 9:12] = -R
        F[6:9, 12:15] = -R
        Phi = I_NE + F * dt
        Q = np.zeros((NE, NE))
        Q[3:6, 3:6] = np.eye(3) * (Qc_a * dt * dt)
        Q[6:9, 6:9] = np.eye(3) * (Qc_g * dt * dt)
        Q[9:12, 9:12] = np.eye(3) * (Qc_ba * dt)
        Q[12:15, 12:15] = np.eye(3) * (Qc_bg * dt)
        Q[15, 15] = Qc_k * dt
        P = Phi @ P @ Phi.T + Q
        return p, v, q, P

    def aplicar(p, v, q, b_a, b_g, P, H, resid, Rm):
        nonlocal k
        S = H @ P @ H.T + Rm
        K = P @ H.T @ np.linalg.inv(S)
        dx = K @ resid
        p = p + dx[0:3]
        v = v + dx[3:6]
        q = quat_mult(quat_de_rotvec(dx[6:9]), q)               # erro global -> multiplica à esquerda
        q = q / np.linalg.norm(q)
        b_a = b_a + dx[9:12]
        b_g = b_g + dx[12:15]
        k = k + dx[15]
        P = (I_NE - K @ H) @ P
        return p, v, q, b_a, b_g, P, S

    # linha temporal única (0=IMU, 1=GNSS pos, 2=GNSS vel, 3=odómetro)
    blocos = []
    for arr, cod in ((t_imu, 0), (t_fix, 1), (t_vel, 2), (t_odo, 3)):
        if len(arr):
            blocos.append(np.stack([np.asarray(arr, float), np.full(len(arr), cod, float),
                                    np.arange(len(arr), dtype=float)], axis=1))
    ev = np.concatenate(blocos, axis=0)
    ev = ev[np.argsort(ev[:, 0], kind='stable')]

    tempos, pos_ant, sig_xy, att = [], [], [], []
    inov_t, inov_v, inov_s, inov_ok = [], [], [], []
    cur_a, cur_w = a_imu[0, :3].astype(float), g_imu[0, :3].astype(float)
    t_prev, t_rej = t_fix[0], None
    d_sem_gnss, t_odo_ant = 0.0, None                           # distância desde o último fix GNSS aceite
    for t_ev, cod, idx in ev:
        if t_ev < t_fix[0]:
            continue
        idx = int(idx)
        p, v, q, P = prever(p, v, q, b_a, b_g, P, cur_a, cur_w, t_ev - t_prev)
        t_prev = t_ev
        R = quat_para_R(q)
        if cod == 0:
            cur_a, cur_w = a_imu[idx, :3], g_imu[idx, :3]
        elif cod == 1:                                          # posição 3D do /fix (no base_link)
            hx = p + R @ L
            H = np.zeros((3, NE))
            H[:, 0:3] = np.eye(3)
            H[:, 6:9] = -skew(R @ L)
            Rm = np.diag([var_fix[idx], var_fix[idx], E3D_SIGMA_POS_V ** 2])
            resid = np.array([gx[idx], gy[idx], gz[idx]]) - hx
            S = H @ P @ H.T + Rm
            nis = float(resid @ np.linalg.inv(S) @ resid)
            ok = nis <= E3D_LIMIAR_NIS
            if not ok:
                t_rej = t_ev if t_rej is None else t_rej
                ok = t_ev - t_rej > EKF_REJEICAO_MAX_S
                if ok:
                    P[0, 0] = max(P[0, 0], EKF_REABRIR_P_M ** 2)
                    P[1, 1] = max(P[1, 1], EKF_REABRIR_P_M ** 2)
            if ok:
                t_rej, d_sem_gnss = None, 0.0
                p, v, q, b_a, b_g, P, S = aplicar(p, v, q, b_a, b_g, P, H, resid, Rm)
            inov_t.append(t_ev); inov_v.append(resid[:2]); inov_s.append(np.sqrt(np.diag(S)[:2])); inov_ok.append(ok)
        elif cod == 2:                                          # GNSS velocidade 3D (/bestvel)
            H = np.zeros((3, NE)); H[:, 3:6] = np.eye(3)
            resid = np.array([ve[idx], vn[idx], vu[idx]]) - v
            p, v, q, b_a, b_g, P, _ = aplicar(p, v, q, b_a, b_g, P, H, resid, np.eye(3) * E3D_SIGMA_VEL ** 2)
        elif cod == 3:                                          # odómetro (long.) + não-holonómica (lat./vert.)
            # incerteza da posição proporcional à distância sem GNSS: σ_extra = E3D_SIGMA_POS_DIST·d. Soma-se a
            # diferença das variâncias (d_novo² − d²), para o total acumulado ser (rel·d)² e não a soma de passos
            if t_odo_ant is not None:
                d_novo = d_sem_gnss + abs(v_odo[idx]) * (t_ev - t_odo_ant)
                dvar = E3D_SIGMA_POS_DIST ** 2 * (d_novo ** 2 - d_sem_gnss ** 2)
                P[0, 0] += dvar
                P[1, 1] += dvar
                d_sem_gnss = d_novo
            t_odo_ant = t_ev
            # velocidade do centro do eixo traseiro no corpo: v_IMU + ω × (eixo - IMU)
            vb = R.T @ v + np.cross(cur_w - b_g, D_EIXO)
            H = np.zeros((3, NE))
            H[:, 3:6] = R.T
            H[:, 6:9] = R.T @ skew(v)
            H[0, 15] = -v_odo[idx]                              # h_x = vb_x - k·v_odo
            resid = np.array([k * v_odo[idx], 0.0, 0.0]) - vb
            Rm = np.diag([E3D_SIGMA_ODO ** 2, E3D_SIGMA_NOHOLO ** 2, E3D_SIGMA_NOHOLO ** 2])
            p, v, q, b_a, b_g, P, _ = aplicar(p, v, q, b_a, b_g, P, H, resid, Rm)
            if delta_odo is not None:                           # auxílio do CAN: fixa o bias do giroscópio em z
                vb = quat_para_R(q).T @ v + np.cross(cur_w - b_g, D_EIXO)
                w_can = vb[0] * math.tan(delta_odo[idx]) / WHEEL_BASE
                H = np.zeros((1, NE)); H[0, 14] = 1.0
                resid = np.array([cur_w[2] - w_can]) - b_g[2]
                p, v, q, b_a, b_g, P, _ = aplicar(p, v, q, b_a, b_g, P, H, resid, np.array([[E3D_SIGMA_CAN ** 2]]))
            # nivelamento pelo acelerómetro: ao parar, a força específica = gravidade no corpo -> observa roll/pitch.
            # σ grande (E3D_SIGMA_NIVEL) ignora a aceleração dinâmica e só fixa a inclinação a longo prazo.
            Rq = quat_para_R(q)
            u_g = np.array([0.0, 0.0, GRAVIDADE])
            h_lvl = Rq.T @ u_g + b_a
            H = np.zeros((3, NE)); H[:, 6:9] = Rq.T @ skew(u_g); H[:, 9:12] = np.eye(3)
            resid = cur_a - h_lvl
            p, v, q, b_a, b_g, P, _ = aplicar(p, v, q, b_a, b_g, P, H, resid, np.eye(3) * E3D_SIGMA_NIVEL ** 2)
            R = quat_para_R(q)
            ant = p + R @ L                                     # base_link
            tempos.append(t_ev); pos_ant.append(ant[:2]); sig_xy.append(np.sqrt(np.clip(np.diag(P)[:2], 0, None)))
            att.append(R_para_euler(R))
    pos_ant = np.asarray(pos_ant).reshape(-1, 2)
    return {'t': np.asarray(tempos), 'ax': pos_ant[:, 0], 'ay': pos_ant[:, 1],
            'sig': np.asarray(sig_xy).reshape(-1, 2), 'att': np.asarray(att).reshape(-1, 3), 'k': k,
            'inov': (np.asarray(inov_t), np.asarray(inov_v).reshape(-1, 2),
                     np.asarray(inov_s).reshape(-1, 2), np.asarray(inov_ok, dtype=bool))}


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

# ---------------------- referência NovAtel (INSPVAX + INSPVA) no referencial local ----------------------
# INSPVAX: posição do INS -> referencial local (mesma projeção do GNSS). Já está no base_link (SETINSOFFSET), o
# ponto em que estão as nossas trajetórias, por isso não se desloca.
ins_ref_x = ins_ref_y = None
if COMPARAR_COM_NOVATEL and tem_gps and len(tempos_ref):
    ins_ref_x, ins_ref_y = latlon_para_local(ref_lat, ref_lon, lat0, lon0)
# INSPVA (50 Hz, também com o INS livre): referência das janelas 6 e 7, também no base_link. O seu erro
# é o σ horizontal do último INSPVAX (σ Este = σ longitude, σ Norte = σ latitude).
pva_x = pva_y = pva_sig_e = pva_sig_n = None
if COMPARAR_COM_NOVATEL and tem_gps and len(tempos_pva) and len(tempos_pvx):
    k = np.searchsorted(tempos_pvx, tempos_pva, side='right') - 1
    com_sig = k >= 0                                   # antes do 1.º INSPVAX não há σ
    tempos_pva, k = tempos_pva[com_sig], k[com_sig]
    pva_x, pva_y = latlon_para_local(pva_lat[com_sig], pva_lon[com_sig], lat0, lon0)
    pva_sig_e, pva_sig_n = pvx_sig_e[k], pvx_sig_n[k]
# ------------------- odómetro (distância) + rotação relativa (CAN ou giroscópio) -------------------
tem_odo = len(tempos_rodas) > 1
tem_can = tem_odo and len(can_delta) > 1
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


def rumo_absoluto(th_rel):
    """Rumo ABSOLUTO a partir de um rumo relativo ao início (th_rel, nos instantes t_od): o rumo do INS quando fica
    válido (alinhado), comparado com o rumo relativo nesse mesmo intervalo, dá o desvio constante a somar (vale
    para trás e para a frente). Sem INS usa o rumo inicial do GNSS. Devolve (desvio, fonte)."""
    if len(ins_yaw):
        janela = tempos_yaw <= tempos_yaw[0] + T_RUMO_INS
        return (media_angular(ins_yaw[janela] - np.interp(tempos_yaw[janela], t_od, th_rel)),
                f'INS ({TOPICO_INS}), alinhado {tempos_yaw[0] - t_od[0]:.1f} s após o início')
    if tem_gps:
        k_ini = int(np.searchsorted(t_od, tempos_fix[0]))
        return (rumo_inicial(gps_x, gps_y) - th_rel[min(k_ini, len(th_rel) - 1)],
                'GNSS - AVISO: ficheiro sem orientação válida do INS')
    return 0.0, 'nenhuma fonte (rumo inicial = 0, Este)'


def dead_reckoning(ds, dth):
    """Trajeto por dead reckoning do eixo traseiro: distância ds e rotação dth em cada intervalo do odómetro,
    rumo absoluto dado por rumo_absoluto() e posição ancorada no 1.º fix GNSS (sem mais nenhuma correção).
    Devolve (rumo, x, y no base_link, fonte do rumo)."""
    th_rel = np.cumsum(dth)                          # rumo relativo ao início da gravação
    desvio, fonte = rumo_absoluto(th_rel)
    th = th_rel + desvio
    thm = th - dth / 2                               # rumo a meio de cada intervalo
    rx, ry = np.cumsum(ds * np.cos(thm)), np.cumsum(ds * np.sin(thm))
    if tem_gps:
        th_f = np.interp(tempos_fix[0], t_od, th)
        ax0, ay0 = na_base(np.interp(tempos_fix[0], t_od, rx), np.interp(tempos_fix[0], t_od, ry), th_f)
        rx, ry = rx + gps_x[0] - ax0, ry + gps_y[0] - ay0
    x, y = na_base(rx, ry, th)                       # desenhado no base_link
    return th, x, y, fonte


# Trajeto por ODÓMETRO + CAN (ou + giroscópio, se o ficheiro não tiver CAN): dead reckoning, sem GNSS
if tem_odo:
    th_odo, odo_x, odo_y, fonte_rumo = dead_reckoning(ds, dth)
    print(f"Rumo no início da gravação: {math.degrees(math.atan2(math.sin(th_odo[0]), math.cos(th_odo[0]))):.2f}º "
          f"(ENU, 0 = Este), dado pelo {fonte_rumo}")
    print(f"Odómetro: {np.sum(np.abs(ds)):.0f} m percorridos em {t_od[-1] - t_od[0]:.0f} s; "
          f"rotação por {fonte_rot}")

# Trajeto por ODÓMETRO + GIROSCÓPIO (dead reckoning, sem GNSS): o mesmo que o anterior, mas a rotação vem da
# velocidade angular ω_z da IMU em vez do ângulo da roda do CAN - para comparar as duas fontes de rumo.
# O bias do giroscópio (~0,1 º/s) integrado daria ~2 º de rumo a cada 20 s, por isso retira-se o bias medido na
# calibração do arranque: média de ω_z enquanto o carro está parado antes de começar a andar (não usa GNSS).
# A velocidade da roda do encoder passa ao centro do eixo com a curvatura do giro: v = v_roda + Y_ENCODER·ω.
odo_giro = None
if tem_odo and tem_can and len(acel) > 1:
    i_mov = np.nonzero(np.abs(vel_odo_raw) > 0.1)[0]
    t_arranque = t_od[i_mov[0]] if len(i_mov) else t_od[-1]
    parado = tempos_imu < t_arranque - 0.5              # margem antes de arrancar
    if parado.sum() > 100:
        bias_gz = float(gyro[parado, 2].mean())
        txt_bias = f'bias {bias_gz:.5f} rad/s ({math.degrees(bias_gz):.3f} º/s) em {parado.sum()} amostras paradas'
    else:
        bias_gz, txt_bias = 0.0, 'AVISO: o carro não está parado no início - bias do giroscópio não retirado'
    ang_acum = np.concatenate(([0.0], np.cumsum(np.diff(tempos_imu) * (gyro[:-1, 2] - bias_gz))))
    ang_od = np.interp(t_od, tempos_imu, ang_acum)
    dth_g = np.diff(ang_od, prepend=ang_od[0])
    w_od = dth_g / np.where(dt_od > 0, dt_od, 1.0)
    th_g, ogx, ogy, _ = dead_reckoning((vel_odo_raw + Y_ENCODER * w_od) * dt_od, dth_g)
    odo_giro = {'t': t_od, 'ax': ogx, 'ay': ogy, 'th': th_g}
    print(f"Odómetro + giroscópio (dead reckoning): {txt_bias}")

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

# ESKF 3D (GNSS/INS completo, estilo INSPVA): atitude 3D do giroscópio, gravidade compensada.
eskf3d = None
if USAR_ESKF3D and tem_odo and len(acel) > 1 and len(tempos_fix) > 1 and tempos_fix[0] < t_od[-1]:
    th0_3d = float(np.interp(tempos_fix[0], t_od, th_odo))
    d_imu_3d = np.interp(t_od, tempos_dir, can_delta) if tem_can else None   # ângulo da roda aos tempos do odómetro
    eskf3d = filtro_eskf_3d(tempos_imu, acel, gyro, tempos_fix, gps_x, gps_y, gps_z, var_fix,
                            tempos_vel, vel_e, vel_n, vel_u, t_od, vel_odo, th0_3d, delta_odo=d_imu_3d)
    if len(eskf3d['t']):
        r, pt, yw = np.degrees(eskf3d['att'][-1])
        print(f"ESKF 3D (GNSS/INS): previsão strapdown com IMU 3D (gravidade compensada), {len(tempos_fix)} fixes | "
              f"atitude final roll={r:.1f}º pitch={pt:.1f}º yaw={yw:.1f}º | escala do odómetro {eskf3d['k']:.4f} | "
              f"σ final {math.hypot(eskf3d['sig'][-1, 0], eskf3d['sig'][-1, 1]) * 100:.1f} cm")
        ti, vi, si, oki = eskf3d['inov']
        if len(ti):
            sig_rec = np.sqrt(var_fix[np.searchsorted(tempos_fix, ti)])
            boas = oki & (sig_rec < SIGMA_GNSS_RMS)
            rms = np.sqrt(np.mean(np.sum(vi[boas] ** 2, axis=1))) * 100 if boas.any() else float('nan')
            print(f"     inovações GNSS: RMS {rms:.1f} cm ({boas.sum()} de {oki.sum()} aceites); {np.sum(~oki)} rejeitadas")
    else:
        eskf3d = None


# Duas variantes do EKF - a rotação do CAN (ângulo do volante) vs a do giroscópio (IMU) - para comparar as
# fontes de rumo e exportar cada uma para o Foxglove. O EKF acima já é a variante do CAN (quando há CAN);
# aqui corre-se a do giroscópio, com a sua própria velocidade do eixo (correção Y_ENCODER com a curvatura do
# giro) e o rumo absoluto ancorado no INS.
def correr_ekf_giro():
    """Corre o EKF com a rotação dada pelo giroscópio. Devolve um dict com tempos, estados, σ e a trajetória
    no base_link, ou None se não houver IMU."""
    if len(acel) <= 1:
        return None
    ang_acum = np.concatenate(([0.0], np.cumsum(np.diff(tempos_imu) * gyro[:-1, 2])))
    ang_od = np.interp(t_od, tempos_imu, ang_acum)
    u = np.diff(ang_od, prepend=ang_od[0]) / np.where(dt_od > 0, dt_od, 1.0)   # ω (rad/s) por intervalo
    v = vel_odo_raw + Y_ENCODER * u                           # correção roda->centro com a curvatura do giro
    th_rel = np.cumsum(u * dt_od)
    desv, _ = rumo_absoluto(th_rel)                            # rumo absoluto ancorado no INS alinhado
    th0v = float(np.interp(tempos_fix[0], t_od, th_rel + desv))
    t_k, X, sig, _ = filtro_kalman(t_od, v, u, tempos_fix, gps_x, gps_y, var_fix, th0v, 'giro')
    ax, ay = na_base(X[:, 0], X[:, 1], X[:, 2])
    print(f"EKF (giroscópio): bias do giroscópio {X[-1, 3]:.4f} rad/s | escala {X[-1, 4]:.4f} | "
          f"σ final {math.hypot(sig[-1, 0], sig[-1, 1]) * 100:.1f} cm")
    return {'t': t_k, 'ax': ax, 'ay': ay, 'sig': sig}


ekf_can = ekf_giro = None
if ekf is not None:
    primario = {'t': t_ekf, 'ax': ekf_ax, 'ay': ekf_ay, 'sig': sig_ekf}
    if modo_rot == 'can':
        ekf_can, ekf_giro = primario, correr_ekf_giro()
    else:                                    # ficheiro sem CAN: o EKF acima já usa o giroscópio
        ekf_giro = primario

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
                'header': {'stamp': {'sec': ns // 10 ** 9, 'nanosec': ns % 10 ** 9}, 'frame_id': FRAME_BASE},
                'status': {'status': 0, 'service': 0},
                'latitude': float(lat[i]), 'longitude': float(lon[i]),
                'altitude': 0.0,                             # só 2D: a altitude não é estimada
                'position_covariance': cov, 'position_covariance_type': tipo}, log_time=ns, publish_time=ns)
        wr.finish()
    print(f"Exportado: {caminho} ({topico}, {len(t)} posições)")


if EXPORTAR_MCAP and tem_gps:
    if tem_odo:
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_odometro.mcap'), TOPICO_SAIDA_ODO,
                            t_od, odo_x, odo_y)
    if odo_giro is not None:
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_odometro_giro.mcap'), TOPICO_SAIDA_ODO_GIRO,
                            odo_giro['t'], odo_giro['ax'], odo_giro['ay'])
    if ekf_can is not None:                  # EKF com rotação pelo ângulo do volante (CAN)
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_kalman_can.mcap'), TOPICO_SAIDA_EKF_CAN,
                            ekf_can['t'], ekf_can['ax'], ekf_can['ay'], ekf_can['sig'][:, 0], ekf_can['sig'][:, 1])
    if ekf_giro is not None:                  # EKF com rotação pelo giroscópio (IMU)
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_kalman_giro.mcap'), TOPICO_SAIDA_EKF_GIRO,
                            ekf_giro['t'], ekf_giro['ax'], ekf_giro['ay'], ekf_giro['sig'][:, 0], ekf_giro['sig'][:, 1])
    if eskf3d is not None:                # ESKF 3D (GNSS/INS completo, estilo INSPVA)
        exportar_trajetoria(mcap_file.with_name(mcap_file.stem + '_eskf3d.mcap'), TOPICO_SAIDA_ESKF3D,
                            eskf3d['t'], eskf3d['ax'], eskf3d['ay'], eskf3d['sig'][:, 0], eskf3d['sig'][:, 1])
    # A rota do INSPVA (nó /novatel/oem7/inspva) para o Foxglove é gerada à parte: Exportar_inspva.py

NOME_ODO = 'Odómetro + CAN' if tem_can else 'Odómetro + giroscópio'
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


# As soluções comparadas (cada entrada: nome, dados usados, tempos, x, y, cor, largura, estilo), no base_link
solucoes = []
if ekf_giro is not None:
    solucoes.append(('EKF - odómetro + giroscópio', 'odómetro + giroscópio + GNSS',
                     ekf_giro['t'], ekf_giro['ax'], ekf_giro['ay'], 'tab:green', 1.6, '-'))
if ekf_can is not None:
    solucoes.append(('EKF - odómetro + CAN', 'odómetro + CAN/volante + GNSS',
                     ekf_can['t'], ekf_can['ax'], ekf_can['ay'], 'magenta', 1.6, '-'))
if eskf3d is not None:
    solucoes.append(('ESKF 3D (GNSS/INS)', 'IMU 3D + GNSS pos/vel + odómetro + CAN',
                     eskf3d['t'], eskf3d['ax'], eskf3d['ay'], 'tab:purple', 1.6, '-'))
if tem_odo:
    solucoes.append((NOME_ODO, 'dead reckoning, sem GNSS', t_od, odo_x, odo_y, 'tab:blue', 1.3, '-'))
if odo_giro is not None:
    solucoes.append(('Odómetro + giroscópio', 'dead reckoning, sem GNSS',
                     odo_giro['t'], odo_giro['ax'], odo_giro['ay'], 'tab:cyan', 1.3, '-'))
# O /fix (GNSS+INS) não entra na comparação: com o INS alinhado o driver publica nele a posição do INSPVA, ou
# seja, seria a referência comparada consigo própria (erro 0).


def posicao_em(ts, xs, ys, t):
    """Posição de uma solução nos instantes t (para comparar com a referência). Se a solução tiver uma amostra a
    ≤ 2 ms usa-se essa amostra; senão interpola-se. Assim não se interpola através de um salto (ex.: o INS da
    NovAtel a corrigir-se de uma vez à saída da cave), o que daria um ponto a meio caminho, que nunca existiu."""
    ts, xs, ys = np.asarray(ts, float), np.asarray(xs, float), np.asarray(ys, float)
    t = np.atleast_1d(np.asarray(t, float))
    x, y = np.interp(t, ts, xs), np.interp(t, ts, ys)
    if len(ts) > 1:
        k = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)
        k = np.where(np.abs(ts[k - 1] - t) < np.abs(ts[k] - t), k - 1, k)
        perto = np.abs(ts[k] - t) <= 0.002
        x[perto], y[perto] = xs[k[perto]], ys[k[perto]]
    return x, y


def enquadrar_percurso(ax):
    """Mapa com escala igual em x e y, enquadrado no percurso medido pelo GNSS (o dead reckoning pode fugir para
    km de distância)."""
    ax.set_aspect('equal', adjustable='box')
    if tem_gps:
        mx, my = 0.15 * np.ptp(gps_x) + 20, 0.15 * np.ptp(gps_y) + 20
        ax.set_xlim(np.min(gps_x) - mx, np.max(gps_x) + mx)
        ax.set_ylim(np.min(gps_y) - my, np.max(gps_y) + my)


# Janela 1: comparação das 6 trajetórias no mapa (referencial local em metros, no base_link)
fig1, ax1 = nova_janela('Comparação das 6 trajetórias', (10, 9.5))
if solucoes:
    # desenha primeiro o dead reckoning (por baixo) e por último as soluções fundidas (por cima)
    for nome, dados, ts, xs, ys, cor, lw, ls in reversed(solucoes):
        ax1.plot(xs, ys, color=cor, linewidth=lw, linestyle=ls, label=f'{nome}  [{dados}]', zorder=3)
    if pva_x is not None:
        ax1.plot(*com_quebras(tempos_pva, pva_x, pva_y)[1:], color='black', linewidth=1.3, linestyle='--',
                 label=f'INSPVA (NovAtel, INS/SPAN)  [{TOPICO_INS}]', zorder=4)
    if tem_gps:
        marcar_falhas(ax1, gps_x, gps_y)
    ax1.set_xlabel('x - Este (m)')
    ax1.set_ylabel('y - Norte (m)')
    enquadrar_percurso(ax1)
    ax1.grid(True)
    # legenda pela ordem da lista (as soluções foram desenhadas ao contrário, para as fundidas ficarem por cima)
    h, lb = ax1.get_legend_handles_labels()
    n = len(solucoes)
    ax1.legend(h[:n][::-1] + h[n:], lb[:n][::-1] + lb[n:], loc='upper center', bbox_to_anchor=(0.5, -0.07),
               ncol=2, fontsize=8)
else:
    sem_dados(ax1, 'Sem trajetórias para comparar')
ax1.set_title('Comparação das 6 trajetórias (base_link = centro do veículo)')
fig1.tight_layout()

# Janelas 2 e 3: dados do IMU ao longo do tempo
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

# Na consola: erro de cada solução face ao INSPVAX, só com o INS alinhado (sem a cave, onde o INS está livre e
# deriva). Complementa a janela 6, que usa o INSPVA também na cave.
if ins_ref_x is not None and len(tempos_ref) > 2:
    tr = tempos_ref
    print('\nErro horizontal face à referência NovAtel (INSPVAX), na janela em que o INS está alinhado:')
    for nome, dados, ts, xs, ys, *_ in solucoes:
        m = (tr >= ts[0]) & (tr <= ts[-1])                     # só onde a solução cobre o instante da referência
        if m.sum() < 2:
            continue
        px, py = posicao_em(ts, xs, ys, tr[m])
        err = np.hypot(px - ins_ref_x[m], py - ins_ref_y[m])
        print(f'   {nome:28s} RMS {math.sqrt(np.mean(err ** 2)):8.2f} m | média {err.mean():8.2f} m | '
              f'máx {err.max():8.2f} m | mediana {np.median(err):8.2f} m ({m.sum()} pontos)')

# Janela 4: ESKF 3D (a nossa solução) vs INSPVA (NovAtel) no mapa
fig4b, ex = nova_janela('ESKF 3D vs INSPVA', (10, 9.5))
if eskf3d is not None and pva_x is not None:
    ex.plot(*com_quebras(tempos_pva, pva_x, pva_y)[1:], color='black', linewidth=1.5, linestyle='--',
            label=f'INSPVA (NovAtel, INS/SPAN tightly-coupled)  [{TOPICO_INS}]', zorder=3)
    ex.plot(eskf3d['ax'], eskf3d['ay'], color='tab:purple', linewidth=1.8,
            label='ESKF 3D - a nossa solução  [IMU 3D + GNSS pos/vel + odómetro + CAN]', zorder=2)
    ex.plot(eskf3d['ax'][0], eskf3d['ay'][0], 'o', color='green', markersize=8, label='Início', zorder=4)
    ex.plot(eskf3d['ax'][-1], eskf3d['ay'][-1], 's', color='black', markersize=8, label='Fim', zorder=4)
    if tem_gps:
        marcar_falhas(ex, gps_x, gps_y)
    ex.set_xlabel('x - Este (m)')
    ex.set_ylabel('y - Norte (m)')
    enquadrar_percurso(ex)
    ex.grid(True)
    ex.legend(loc='upper center', bbox_to_anchor=(0.5, -0.07), ncol=2, fontsize=8)
else:
    sem_dados(ex, f'É preciso o ESKF 3D e a posição do INSPVA ({TOPICO_INS})')
ex.set_title('ESKF 3D vs INSPVA (base_link = centro do veículo)')
fig4b.tight_layout()

# Janela 5: atitude do ESKF 3D (roll/pitch/yaw) vs INSPVA - mostra que a inclinometria 3D funciona.
if eskf3d is not None:
    fig10, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    try:
        fig10.canvas.manager.set_window_title('ESKF 3D: atitude vs INSPVA')
    except AttributeError:
        pass
    fig10.canvas.mpl_connect('scroll_event', zoom_com_scroll)
    t3 = eskf3d['t'] - t_base
    att3 = np.degrees(eskf3d['att'])
    # Convenção: no nosso corpo (x frente, y esquerda, z cima) o pitch ZYX é positivo com o nariz para BAIXO;
    # a NovAtel usa pitch positivo com o nariz para CIMA -> troca-se o sinal para comparar no mesmo sentido.
    att3[:, 1] = -att3[:, 1]
    nomes_att = ['Roll (º)', 'Pitch (º)', 'Yaw / rumo (º)']
    ins_tt = [tempos_att, tempos_att, tempos_yaw]
    ins_vv = [np.degrees(ins_roll), np.degrees(ins_pitch), np.degrees(ins_yaw)]
    for i, axa in enumerate(axs):
        axa.plot(t3, att3[:, i], color='tab:purple', linewidth=1, label='ESKF 3D (nossa)')
        if len(ins_tt[i]):
            # interrompe a linha onde o INS não tem atitude válida (senão liga os extremos em linha reta)
            t_q, v_q = com_quebras(np.asarray(ins_tt[i]) - t_base, ins_vv[i])
            axa.plot(t_q, v_q, color='tab:gray', linewidth=1.2, linestyle='--', label='INSPVA (NovAtel)')
        axa.set_ylabel(nomes_att[i])
        axa.grid(True, alpha=0.4)
        sombrear_falhas(axa)
    axs[0].legend(loc='upper right', fontsize=8)
    axs[-1].set_xlabel('Tempo desde o início da gravação (s)')
    axs[0].set_title('Atitude estimada pelo ESKF 3D vs INSPVA (roll, pitch, yaw)')
    fig10.tight_layout()

# Janela 6: erro das 6 soluções ao longo do tempo, com o INSPVA (NovAtel, 50 Hz, no base_link) como referência.
#   - INSPVA: o seu próprio erro é o σ horizontal que a NovAtel reporta no INSPVAX, √(σ_Este² + σ_Norte²). Cresce
#     na cave (INS livre, só IMU) e volta a baixar quando o GNSS regressa.
#   - outras 5: erro PESSIMISTA = distância ao INSPVA no mesmo instante + σ do INSPVAX nesse instante. Como a
#     referência também erra, o erro verdadeiro está entre (distância − σ) e (distância + σ); usa-se o limite
#     superior (pior caso: o erro do INSPVA a apontar para o lado contrário ao desvio da solução).
seis = list(solucoes) if pva_x is not None else []     # as 5 soluções comparadas com o INSPVA (a 6.ª)
if seis:
    pva_sig = np.hypot(pva_sig_e, pva_sig_n)

fig11, fx = nova_janela('Erro das 6 soluções face ao INSPVA', (12, 6.5))
estat_erro = []        # (nome, dados, cor, RMS, mediana, máx) de cada solução -> tabela da janela 7
if seis:
    tp = tempos_pva
    print('\nErro pessimista das 6 soluções (desvio ao INSPVA + σ do INSPVAX)')
    for nome, dados, ts, xs, ys, cor, lw, ls in seis:
        m = (tp >= ts[0]) & (tp <= ts[-1])
        px, py = posicao_em(ts, xs, ys, tp[m])
        err = np.hypot(px - pva_x[m], py - pva_y[m]) + pva_sig[m]      # desvio ao INSPVA + σ (pessimista)
        rms = math.sqrt(np.mean(err ** 2))
        fx.plot(*com_quebras(tp[m] - t_base, err), color=cor, linewidth=lw, linestyle=ls, label=f'{nome}  [{dados}]')
        estat_erro.append((nome, dados, cor, rms, float(np.median(err)), float(err.max())))
        print(f'   {nome:28s} RMS {rms:8.2f} m | mediana {np.median(err):8.2f} m | máx {err.max():8.2f} m')
    rms = math.sqrt(np.mean(pva_sig ** 2))
    fx.plot(*com_quebras(tp - t_base, pva_sig), color='black', linewidth=1.8, linestyle='--',
            label='INSPVA (NovAtel)  [erro = σ horizontal do INSPVAX]')
    estat_erro.append(('INSPVA (NovAtel)', 'referência; erro = σ do INSPVAX', 'black', rms,
                       float(np.median(pva_sig)), float(pva_sig.max())))
    print(f'   {"INSPVA (σ do INSPVAX)":28s} RMS {rms:8.2f} m | mediana {np.median(pva_sig):8.2f} m | '
          f'máx {pva_sig.max():8.2f} m')
    sombrear_falhas(fx, texto='Sem GNSS (INSPVA em INS livre)')
    fx.set_xlabel('Tempo desde o início da gravação (s)')
    fx.set_ylabel('Erro horizontal (m)')
    fx.set_yscale('log')            # o dead reckoning chega aos km e esmagaria as soluções com GNSS
    fx.set_ylim(0.05, None)
    fx.grid(True, which='both', alpha=0.4)
    fx.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=7.5,
              title='erro pessimista = distância ao INSPVA + σ do INSPVAX',
              title_fontsize=8)
else:
    sem_dados(fx, f'Sem posição do INSPVA ({TOPICO_INS}) com σ do INSPVAX: não há referência para comparar')
fx.set_title('Erro pessimista de cada solução: desvio ao INSPVA + σ do INSPVAX')
fig11.tight_layout()


def janela_tabela(titulo, tamanho):
    """Janela só com uma tabela (sem eixos)."""
    fig, ax = plt.subplots(figsize=tamanho)
    try:
        fig.canvas.manager.set_window_title(titulo)
    except AttributeError:
        pass
    ax.axis('off')
    return fig, ax


def desenhar_tabela(ax, linhas, cores, colunas, larguras, col_negrito):
    """Tabela com cabeçalho a cinzento, o nome de cada solução na sua cor e a coluna col_negrito a negrito."""
    tab = ax.table(cellText=linhas, colLabels=colunas, colWidths=larguras, loc='center', cellLoc='center')
    tab.auto_set_font_size(False)
    tab.set_fontsize(10)
    tab.scale(1, 1.9)
    for (i, j), cel in tab.get_celld().items():
        if i == 0:
            cel.set_text_props(fontweight='bold')
            cel.set_facecolor('#e6e6e6')
        elif j == 0:
            cel.set_text_props(color=cores[i - 1], fontweight='bold')
        elif j == col_negrito:
            cel.set_text_props(fontweight='bold')
    return tab


# Janela 7: tabela com o RMS, a mediana e o máximo do erro de cada solução ao longo de todo o percurso (os
# valores do gráfico da janela 6: distância ao INSPVA + σ do INSPVAX, ou só o σ para o próprio INSPVA).
fig13, rx = janela_tabela('Erro das 6 soluções: RMS, mediana e máximo', (11, 3.8))
if estat_erro:
    desenhar_tabela(rx, [[n, d, f'{r:.2f}', f'{md:.2f}', f'{mx:.2f}'] for n, d, _, r, md, mx in estat_erro],
                    [c for _, _, c, *_ in estat_erro],
                    ['Solução', 'Dados usados', 'RMS (m)', 'Mediana (m)', 'Máximo (m)'],
                    [0.24, 0.34, 0.14, 0.14, 0.14], col_negrito=2)
    rx.set_title(f'Erro horizontal pessimista de cada solução ao longo do percurso '
                 f'({tempos_pva[0] - t_base:.0f} a {tempos_pva[-1] - t_base:.0f} s, inclui a cave)\n'
                 'Erro = distância ao INSPVA no mesmo instante + σ horizontal do INSPVAX; para o INSPVA, só o σ. '
                 'Tudo no base_link.', fontsize=10)
else:
    sem_dados(rx, f'Sem posição do INSPVA ({TOPICO_INS}) com σ do INSPVAX: não há referência para comparar')
fig13.tight_layout()

# Janela 8: tabela com o erro no PONTO FINAL. Compara-se tudo no mesmo instante, o último em que as 6 soluções
# existem: a posição final de cada solução vs a posição do INSPVA nesse instante (onde o carro devia estar).
# Erro pessimista = desvio ao INSPVA + σ do INSPVAX nesse instante. Para o INSPVA, o erro é só o σ.
fig12, tx = janela_tabela('Erro no ponto final', (13.5, 3.8))
if seis:
    t_fim = min([tempos_pva[-1]] + [ts[-1] for _, _, ts, *_ in seis])
    j_fim = int(np.searchsorted(tempos_pva, t_fim, side='right')) - 1
    xf, yf = np.interp(t_fim, tempos_pva, pva_x), np.interp(t_fim, tempos_pva, pva_y)
    sig_fim = math.hypot(pva_sig_e[j_fim], pva_sig_n[j_fim])     # σ horizontal do INSPVA no ponto final
    linhas, cores = [], []
    print(f'\nErro no ponto final (t = {t_fim - t_base:.1f} s; referência: INSPVA em E={xf:.1f} m, N={yf:.1f} m):')
    for nome, dados, ts, xs, ys, cor, *_ in seis:
        px, py = posicao_em(ts, xs, ys, t_fim)
        de, dn = float(px[0] - xf), float(py[0] - yf)
        d = math.hypot(de, dn)
        linhas.append([nome, dados, f'{de:+.2f}', f'{dn:+.2f}', f'{d:.2f}', f'{sig_fim:.2f}', f'{d + sig_fim:.2f}'])
        cores.append(cor)
        print(f'   {nome:28s} ΔE {de:+9.2f} m | ΔN {dn:+9.2f} m | desvio {d:9.2f} m | '
              f'erro pessimista {d + sig_fim:9.2f} m')
    se, sn = pva_sig_e[j_fim], pva_sig_n[j_fim]
    linhas.append(['INSPVA (NovAtel)', 'referência; erro = σ do INSPVAX', f'±{se:.2f}', f'±{sn:.2f}', '—',
                   f'{sig_fim:.2f}', f'{sig_fim:.2f}'])
    cores.append('black')
    print(f'   {"INSPVA (σ do INSPVAX)":28s} σE {se:9.2f} m | σN {sn:9.2f} m | erro {math.hypot(se, sn):9.2f} m')
    desenhar_tabela(tx, linhas, cores, ['Solução', 'Dados usados', 'ΔE (m)', 'ΔN (m)', 'Desvio ao INSPVA (m)',
                                        'σ INSPVAX (m)', 'Erro pessimista (m)'],
                    [0.19, 0.25, 0.08, 0.08, 0.15, 0.11, 0.14], col_negrito=6)
    tx.set_title(f'Erro no ponto final (t = {t_fim - t_base:.1f} s desde o início da gravação)\n'
                 f'Referência: posição do INSPVA nesse instante (E = {xf:.1f} m, N = {yf:.1f} m, no base_link). '
                 f'Erro pessimista = desvio ao INSPVA + σ do INSPVAX; erro do INSPVA = σ do INSPVAX.',
                 fontsize=10)
else:
    sem_dados(tx, f'Sem posição do INSPVA ({TOPICO_INS}) com σ do INSPVAX: não há referência para comparar')
fig12.tight_layout()

plt.show()
