# Localização do Atlascar2 — GNSS/INS + odómetro + CAN (ROS 2 Jazzy)

Trabalho prático de Veículos Autónomos (grupo 07). Recolhemos dados do Atlascar2 com o recetor **NovAtel SPAN-IGM-A1** (GNSS + IMU), o **odómetro** de roda e o **ângulo do volante** lido no barramento **CAN**, e calculámos a trajetória do carro de várias formas. A melhor foi a nossa fusão **ESKF 3D**:

<p align="center">
  <img src="media/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
  <br><em>ESKF 3D na sessão principal (26/11/2026, 20 min, 5,9 km). A laranja: parque subterrâneo, sem GNSS.</em>
</p>

## Em resumo

- **Sensores a funcionar em conjunto:** GNSS/INS, odómetro e CAN, cada um com o seu nó de ROS 2, tudo gravado num único ficheiro `.mcap`.
- **Percurso:** começa e acaba no DEM e passa por um parque subterrâneo (≈2 min sem satélites), para ver como cada solução se porta sem GNSS.
- **Processamento offline em Python:** o script lê o `.mcap` (não precisa de ROS), calcula 5 trajetórias, compara-as com a solução da própria NovAtel (INSPVA) e exporta cada uma para um `.mcap` que se abre no Foxglove.
- **Resultado:** o ESKF 3D fica, em mediana, a **19 cm** da NovAtel e termina a **1 cm** dela no ponto final. Dentro do parque continua a seguir a estrada, enquanto a solução da NovAtel (só com a IMU) se afasta centenas de metros.

## Nós de ROS 2 usados na recolha

| Nó | Origem | O que faz | Tópicos principais |
|---|---|---|---|
| **Driver NovAtel** (`novatel_oem7_driver`) | Oficial da NovAtel, adaptado pelo grupo (`docker/oem7_overrides.yaml`) para o firmware OEM6 do recetor | Lê o SPAN-IGM-A1 por série (230400 bps) e publica posição, velocidade, atitude e a IMU em bruto | `/novatel/oem7/inspva`, `inspvax`, `fix`, `bestvel`, `rawimusx` |
| **Odómetro** | Desenvolvido pelo grupo | Lê o Arduino ligado ao encoder da roda traseira esquerda e publica a contagem acumulada | `/encoder/posicao` |
| **CAN** (`can_direcao.py`) | Desenvolvido pelo grupo | Lê o barramento CAN (adaptador CANalyze na ficha OBD-II), descodifica o ângulo do volante e converte-o em ângulo das rodas | `/can/steering_angle`, `/can/raw` |
| **Gravador** (`ros2 bag record`) | ROS 2 | Grava todos os tópicos num `.mcap` com a hora de cada mensagem | — |
| **Foxglove bridge** | Foxglove | Permite ver os tópicos em tempo real no Foxglove (opcional) | — |

## As soluções de localização

| Solução | Usa | Ideia |
|---|---|---|
| **INSPVA (NovAtel)** | GNSS + IMU, dentro do recetor | Referência para comparar (não há "verdade absoluta") |
| Odómetro + CAN | encoder + ângulo das rodas | Só sensores do carro, sem GNSS — acumula erro |
| Odómetro + giroscópio | encoder + IMU | Igual, mas a rotação vem do giroscópio |
| EKF (CAN / giroscópio) | odometria + posição GNSS | Filtro de Kalman 2D: a odometria prevê, o GNSS corrige |
| **ESKF 3D** (a nossa) | IMU + GNSS (posição e velocidade) + odómetro + CAN | Fusão GNSS/INS como a da NovAtel, mas reforçada com os sensores do carro |

| Solução | Desvio mediano à NovAtel | Distância no ponto final |
|---|---|---|
| **ESKF 3D** | **0,19 m** | **0,01 m** |
| EKF (CAN ou giroscópio) | ≈0,28 m | 0,10 m |
| Odómetro + giroscópio | 73 m | 119 m |
| Odómetro + CAN | 1335 m | 1994 m |

A odometria com o CAN deriva muito, o que indica um erro na calibração da relação de direção (a corrigir em trabalho futuro).

![As seis trajetórias](Documentação_VA_Prático/Relatorio_Prism/Imagens/trajetorias_completas_v2.png)

## Do MCAP da recolha ao MCAP do ESKF 3D

Funciona em Windows ou Linux, **sem ROS**, só com Python 3.

1. **Instalar as bibliotecas** (uma vez):
   ```bash
   pip install mcap mcap-ros2-support numpy matplotlib pillow
   ```
2. **Pôr o `.mcap` gravado no carro** em `Dados_recolhidos/`, por exemplo
   `g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap`.
3. **Correr o processamento:**
   ```bash
   cd Código
   python Interpretação_dados.py ../Dados_recolhidos/<ficheiro>.mcap
   ```
   Sem argumento usa o `.mcap` mais recente de `Dados_recolhidos/`. O script lista os tópicos, calcula as trajetórias, mostra os erros na consola e abre os gráficos. Ao lado do original ficam os ficheiros:

   | Ficheiro gerado | Tópico | Solução |
   |---|---|---|
   | `<ficheiro>_eskf3d.mcap` | `/localizacao/eskf3d` | **ESKF 3D** |
   | `<ficheiro>_kalman_can.mcap` / `_kalman_giro.mcap` | `/localizacao/kalman_*` | EKF |
   | `<ficheiro>_odometro.mcap` / `_odometro_giro.mcap` | `/localizacao/odometro_*` | Odometria |

4. **(Opcional) Referência da NovAtel no mapa:** `python Exportar_inspva.py ../Dados_recolhidos/<ficheiro>.mcap` → `<ficheiro>_inspva.mcap`.
5. **Ver no Foxglove:** arrastar o `.mcap` original e o `_eskf3d.mcap` (e os outros que quiser) juntos para o [Foxglove](https://app.foxglove.dev), e no painel **Map** escolher o tópico `/localizacao/eskf3d`. Os tempos são os mesmos, por isso fica tudo sincronizado.
6. **(Opcional) Gerar o GIF acima:** `python Animar_eskf3d.py` → `media/eskf3d_animado.gif` (descarrega a imagem de satélite, precisa de internet).

Outros scripts em `Código/`: `Interpretação_dados_ESKF2D.py` (versão 2D do ESKF, só para comparação) e `gerar_dados.py` (simulador que gera um `.mcap` falso para testar o processamento sem ir ao carro).

## Aquisição no carro (Docker)

Pensado para Ubuntu 24.04 com Docker Engine; o ROS 2 Jazzy corre dentro do contentor. A configuração (grupo, percurso, porta série, baud rate, pasta dos bags) está no `.env`.

```bash
docker compose build                                  # uma vez (demora alguns minutos)
docker compose run --rm driver detectar_recetor.py    # só se a deteção automática da porta falhar
docker compose up driver                              # arranca o driver
docker compose exec driver verificar.sh               # (outro terminal) confirma que há dados
docker compose --profile gravar up                    # driver + gravação (Ctrl+C para parar)
docker compose --profile foxglove up                  # driver + Foxglove em tempo real (porta 8765)
sudo chown -R $USER data                              # se precisares de mover/apagar bags
```

**Problemas comuns:** sem porta série → `ls /dev/ttyUSB* /dev/ttyACM*` e confirmar cabo/alimentação; porta ocupada → `docker compose down`; INS não alinha → precisa de GNSS e de o carro andar; acesso ao USB falha → `privileged: true` no serviço `driver` do `compose.yaml`.

## Organização do repositório

| Pasta / ficheiro | Conteúdo |
|---|---|
| `Dockerfile`, `compose.yaml`, `.env` | Ambiente ROS 2 + driver NovAtel + MCAP + Foxglove |
| `docker/` | Scripts do contentor: driver, adaptação ao OEM6, gravação, verificação |
| `Código/` | Processamento offline (odometria, EKF, ESKF 3D, comparação, exportação para Foxglove) |
| `Dados_recolhidos/` | `.mcap` da sessão principal e trajetórias geradas |
| `media/` | GIF do ESKF 3D |
| `Documentação_VA_Prático/` | Relatório, plano, imagens e documentação de apoio |
| `ler_bag.sh` / `ler_bag.py` | Análise rápida de um bag (resumo, trajetória, CSV) |
