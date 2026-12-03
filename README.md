# ESKF 3D — localização do Atlascar2 (Grupo 07)

Trajetória do Atlascar2 estimada pelo nosso filtro **ESKF 3D**, que junta o GNSS/INS NovAtel SPAN-IGM-A1, o odómetro de roda e o ângulo das rodas lido no barramento CAN.

<p align="center">
  <img src="outros/Gifs_Read.me/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
  <br><em>Sessão de 26/11/2026 (20 min, 5,9 km). A laranja: parque subterrâneo, sem GNSS.</em>
</p>

## O que é o ESKF 3D

O ESKF (*Error-State Kalman Filter*) é um filtro de Kalman que segue a posição, a velocidade e a orientação 3D do carro. Funciona em dois passos que se repetem:

- **Previsão:** a IMU (acelerómetro e giroscópio, 200 vezes por segundo) diz como o carro se está a mover, e o filtro avança a posição a partir daí. Sozinha, a IMU acumula erro depressa.
- **Correção:** sempre que chega outra medição, o filtro corrige a previsão:
  - **GNSS** (posição e velocidade): mantém o carro no sítio certo enquanto há satélites;
  - **odómetro**: dá a velocidade real das rodas, e o filtro assume que o carro não anda de lado nem salta;
  - **CAN**: o ângulo das rodas indica quanto o carro está a virar;
  - **gravidade**: mantém a inclinação (roll e pitch) certa.

Pelo caminho, o filtro também calibra os sensores: estima os erros da IMU e descobre que o odómetro mede ~11 % a mais.

A vantagem aparece quando o GNSS falha. No parque subterrâneo (≈2 min sem satélites), a solução da própria NovAtel só tem a IMU e afasta-se centenas de metros. O ESKF 3D continua a seguir a estrada graças ao odómetro.

| | ESKF 3D |
|---|---|
| Desvio mediano à solução da NovAtel (INSPVA) | **0,19 m** |
| Distância à NovAtel no ponto final | **0,01 m** |

## Tópicos extraídos do ficheiro MCAP

O script lê do `.mcap` gravado no carro apenas estes tópicos:

| Tópico | Sensor | Para que serve no ESKF 3D |
|---|---|---|
| `/novatel/oem7/rawimusx` | IMU do SPAN (200 Hz) | Acelerómetro e giroscópio: a **previsão** do movimento |
| `/novatel/oem7/fix` | GNSS (50 Hz) | Posição: **correção** (só quando há satélites) |
| `/novatel/oem7/bestvel` | GNSS (10 Hz) | Velocidade: **correção** |
| `/encoder/posicao` | Odómetro (≈80 Hz) | Velocidade das rodas: **correção**, também sem GNSS |
| `/can/steering_angle` | CAN (100 Hz) | Ângulo das rodas: **correção** da rotação |
| `/novatel/oem7/inspva` | INS da NovAtel (50 Hz) | Orientação inicial e **referência** para comparar |
| `/novatel/oem7/inspvax` | INS da NovAtel (1 Hz) | Incerteza da referência |
| `/tf_static` | Configuração | Posição da IMU e da antena no carro |

E escreve num `.mcap` novo:

| Tópico | Tipo | Conteúdo |
|---|---|---|
| `/localizacao/eskf3d` | `sensor_msgs/NavSatFix` | Posição do carro (centro do veículo) estimada pelo ESKF 3D, com incerteza, nos mesmos instantes da gravação |

## Passo a passo: do MCAP da recolha ao MCAP do ESKF 3D

Funciona em Windows ou Linux, **sem ROS**, só com Python 3.

**1. Instalar as bibliotecas** (uma vez):

```bash
pip install mcap mcap-ros2-support numpy matplotlib
```

**2. Juntar as partes do bag numa só.** No GitHub, a gravação está dividida em 2 ficheiros de < 100 MB (`data/Recolha de dados Final/g07_..._exterior_divido_limite_Mbs_github/`). O script de processamento lê um único ficheiro, por isso junta-se primeiro (as aspas são precisas por causa dos espaços no nome da pasta):

```bash
cd outros/Código
python Juntar_mcap.py "../../data/Recolha de dados Final/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior_divido_limite_Mbs_github"
```

Cria `data/Dados_interpretados_6_soluções/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap` (fica só no teu computador: os bags inteiros não vão para o GitHub). Se já tens o `.mcap` gravado no carro, inteiro, basta copiá-lo para `data/Dados_interpretados_6_soluções/` e saltar este passo.

**3. Correr o processamento:**

```bash
python Interpretação_dados.py ../../data/Dados_interpretados_6_soluções/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap
```

Sem argumento, o script usa o `.mcap` mais recente de `data/Dados_interpretados_6_soluções/` (ignorando as trajetórias que ele próprio gera).

O script lista os tópicos do ficheiro, calcula o ESKF 3D (e as outras soluções, para comparar), mostra os erros na consola e abre os gráficos. Demora poucos minutos. Ao lado do ficheiro lido fica:

```
data/Dados_interpretados_6_soluções/g07_..._exterior2_0_eskf3d.mcap ->  tópico /localizacao/eskf3d
```

**4. Ver no Foxglove:** arrastar o `.mcap` da recolha e o `_eskf3d.mcap` juntos para o [Foxglove](https://app.foxglove.dev). Depois, no painel **Map**, ativar o tópico `/localizacao/eskf3d`. Os tempos são os mesmos nos dois ficheiros, por isso a trajetória fica sincronizada com os sensores.

As trajetórias desta sessão (`_eskf3d.mcap` e as outras soluções) já estão geradas em `data/Dados_interpretados_6_soluções/` e podem abrir-se diretamente no Foxglove.

## Em tempo real (no carro)

O mesmo ESKF 3D também corre **enquanto se conduz**, como nó ROS 2 (`eskf3d_no`) no Docker. O filtro está num só ficheiro, [`src/va_g07/va_g07/eskf3d.py`](src/va_g07/va_g07/eskf3d.py), usado pelo `Interpretação_dados.py` e pelo nó, por isso os dois modos dão o mesmo resultado. Os parâmetros do filtro (`E3D_*`) afinam-se aí; os do carro (encoder, distância entre eixos, …) estão no `Interpretação_dados.py` e, para o nó, em [`src/va_g07/config/params.yaml`](src/va_g07/config/params.yaml).

O nó recebe os mesmos tópicos da tabela acima, à medida que chegam, e publica:

| Tópico | Tipo | Conteúdo |
|---|---|---|
| `/localizacao/eskf3d` | `sensor_msgs/NavSatFix` | O mesmo do `_eskf3d.mcap`: posição do carro + incerteza |
| `/localizacao/eskf3d/odom` | `nav_msgs/Odometry` | Posição local (origem no 1.º fix), atitude roll/pitch/yaw e velocidade |

**No carro** (Linux; instalação do Docker e do Ubuntu nos guias de `outros/Documentação_VA_Prático/Documentação_Técnica/`):

```bash
docker compose build                                                  # depois de cada alteração em src/
docker compose --profile sensor --profile gravar --profile foxglove up
docker compose logs -f localizacao                                    # (outro terminal) estado do filtro
```

- **Foxglove:** *Open connection* → *Foxglove WebSocket* → `ws://localhost:8765` (de outro computador na mesma rede: `ws://<IP do portátil>:8765`). No painel **Map**, ativar `/localizacao/eskf3d`. O mapa de fundo precisa de internet (hotspot do telemóvel).
- O filtro só arranca quando o INS da NovAtel alinha (rumo com σ < 2°), o que pode exigir andar um pouco. Até lá, o log do serviço `localizacao` diz do que está à espera.
- O bag gravado já inclui `/localizacao/*`. Depois da volta, basta abri-lo no Foxglove. O processamento offline (passos 1 a 4) continua a funcionar igual com esse bag.

**Ver o funcionamento sem os sensores** (por exemplo, para preparar o Foxglove antes de ir ao carro): no `.env`, `BAG="Recolha de dados Final/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior_divido_limite_Mbs_github"` (entre aspas, por causa dos espaços), e depois `docker compose --profile reproduzir --profile foxglove up`. O reprodutor está em `--loop`: a cada volta do bag o filtro recomeça. Isto não valida o tempo real: a validação faz-se no carro, com os sensores ligados.

**Validação no carro:** durante a volta, o log do serviço `localizacao` mostra quando o filtro arranca e quantas mensagens chegaram atrasadas. Depois da volta, corre-se o processamento offline (passos 1 a 3) sobre o bag gravado e compara-se a trajetória calculada no carro com a offline:

```bash
cd outros/Código
python Comparar_eskf3d.py ../../data/Dados_interpretados_6_soluções/<volta>_0_eskf3d.mcap "../../data/<pasta da volta>/<volta>_0.mcap"
```

## Organização do repositório

Segue a estrutura do projeto-modelo da cadeira; o que não faz parte dela está em `outros/`.

```
VA_TRABALHO_GNSS_ODOMETRIA/
├── Dockerfile               receita da imagem (ROS 2 Jazzy + driver NovAtel + CAN + Foxglove)
├── compose.yaml             serviços: driver, can, encoder, tf, localizacao (ESKF 3D), rota, planeador, gravador, foxglove, rviz, …
├── compose.windows.yaml     o mesmo, para Windows (Docker Desktop)
├── ler_bag.py               leitura off-line do MCAP, sem ROS
├── .gitattributes           fim de linha LF
├── .devcontainer/           abrir o projeto no contentor com o VS Code
├── data/                    bags gravados (volume /data), organizados por tipo de recolha
│   ├── Recolha de dados Final/                  exterior1 (teste completo) e sessão principal exterior2 (2 partes)
│   ├── Recolha de dados_Teste_Individual_CAN/   gravação do CAN e identificação da direção
│   ├── Recolha de dados_Teste_Individual_Gnss/  teste1: primeira volta, só GNSS/INS
│   └── Dados_interpretados_6_soluções/          bag inteiro (Juntar_mcap.py) + trajetórias exportadas (_eskf3d.mcap, …)
├── src/
│   └── va_g07/              pacote ROS 2 do grupo: ESKF 3D (eskf3d.py, eskf3d_no.py), rota, grelha local + A*, perceção do modelo
└── outros/
    ├── Código/              processamento offline (Interpretação_dados.py, Juntar_mcap.py, Exportar_inspva.py, Comparar_eskf3d.py, …)
    ├── docker/              scripts que correm dentro do contentor (copiados pelo Dockerfile)
    ├── Documentação_VA_Prático/   plano do projeto, guias (Docker, Ubuntu) e teses
    ├── Gifs_Read.me/        GIF do README
    └── ler_bag.sh, ler_can.py, ler_can.sh
```

Na raiz ficam também `.env` (configuração lida pelo compose), `.gitignore`, `.dockerignore` e este README: precisam de estar na raiz para funcionar.
