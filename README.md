# ESKF 3D — localização do Atlascar2 (Grupo 07)

Trajetória do Atlascar2 estimada pelo nosso filtro **ESKF 3D**, que junta o GNSS/INS NovAtel SPAN-IGM-A1, o odómetro de roda e o ângulo das rodas lido no barramento CAN.

<p align="center">
  <img src="outros/media/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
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
pip install mcap mcap-ros2-support numpy matplotlib pillow
```

**2. Juntar as partes do bag numa só.** No GitHub, a gravação está dividida em 2 ficheiros de < 100 MB (`data/g07_..._exterior2/`). O script de processamento lê um único ficheiro, por isso junta-se primeiro:

```bash
cd outros/Código
python Juntar_mcap.py ../../data/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2
```

Cria `data/Dados_recolhidos/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap`. Se já tens o `.mcap` gravado no carro, inteiro, basta copiá-lo para `data/Dados_recolhidos/` e saltar este passo.

**3. Correr o processamento:**

```bash
python Interpretação_dados.py ../../data/Dados_recolhidos/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap
```

O script lista os tópicos do ficheiro, calcula o ESKF 3D (e as outras soluções, para comparar), mostra os erros na consola e abre os gráficos. Demora poucos minutos. Ao lado do ficheiro lido fica:

```
data/Dados_recolhidos/g07_..._exterior2_0_eskf3d.mcap ->  tópico /localizacao/eskf3d
```

**4. Ver no Foxglove:** arrastar o `.mcap` da recolha e o `_eskf3d.mcap` juntos para o [Foxglove](https://app.foxglove.dev). Depois, no painel **Map**, ativar o tópico `/localizacao/eskf3d`. Os tempos são os mesmos nos dois ficheiros, por isso a trajetória fica sincronizada com os sensores.

**5. (Opcional) Gerar o GIF acima:**

```bash
python Animar_eskf3d.py      # -> outros/media/eskf3d_animado.gif (descarrega a imagem de satélite: precisa de internet)
```

O `_eskf3d.mcap` desta sessão já está gerado em `data/Dados_recolhidos/`, e pode abrir-se diretamente no Foxglove.

## Em tempo real (no carro)

O mesmo ESKF 3D também corre **enquanto se conduz**, como nó ROS 2 (`eskf3d_no`) no Docker. O filtro está num só ficheiro, [`src/va_g07/va_g07/eskf3d.py`](src/va_g07/va_g07/eskf3d.py), usado pelo `Interpretação_dados.py` e pelo nó, por isso os dois modos dão o mesmo resultado. Os parâmetros do filtro (`E3D_*`) afinam-se aí; os do carro (encoder, distância entre eixos, …) estão no `Interpretação_dados.py` e, para o nó, em [`src/va_g07/config/params.yaml`](src/va_g07/config/params.yaml).

O nó recebe os mesmos tópicos da tabela acima, à medida que chegam, e publica:

| Tópico | Tipo | Conteúdo |
|---|---|---|
| `/localizacao/eskf3d` | `sensor_msgs/NavSatFix` | O mesmo do `_eskf3d.mcap`: posição do carro + incerteza |
| `/localizacao/eskf3d/odom` | `nav_msgs/Odometry` | Posição local (origem no 1.º fix), atitude roll/pitch/yaw e velocidade |

**No carro** (Linux, ver [outros/docs/aula10.md](outros/docs/aula10.md)):

```bash
docker compose build                                                  # depois de cada alteração em src/
docker compose --profile sensor --profile gravar --profile foxglove up
docker compose logs -f localizacao                                    # (outro terminal) estado do filtro
```

- **Foxglove:** *Open connection* → *Foxglove WebSocket* → `ws://localhost:8765` (de outro computador na mesma rede: `ws://<IP do portátil>:8765`). No painel **Map**, ativar `/localizacao/eskf3d`. O mapa de fundo precisa de internet (hotspot do telemóvel).
- O filtro só arranca quando o INS da NovAtel alinha (rumo com σ < 2°), o que pode exigir andar um pouco. Até lá, o log do serviço `localizacao` diz do que está à espera.
- O bag gravado já inclui `/localizacao/*`. Depois da volta, basta abri-lo no Foxglove. O processamento offline (passos 1 a 4) continua a funcionar igual com esse bag.

**Testar em casa, sem ir ao carro:**

1. **Sem Docker** (Windows ou Linux): o mesmo código do nó, alimentado mensagem a mensagem a partir do MCAP gravado:
   ```bash
   cd outros/Código
   python Simular_tempo_real.py ../../data/Dados_recolhidos/g07_..._exterior2_0.mcap       # -> ..._eskf3d_tempo_real.mcap
   python Comparar_eskf3d.py ../../data/Dados_recolhidos/g07_..._exterior2_0_eskf3d.mcap ../../data/Dados_recolhidos/g07_..._exterior2_0_eskf3d_tempo_real.mcap
   ```
2. **Com Docker, a reproduzir o bag** (como se fosse no carro): no `.env`, `BAG=g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2`, e depois `docker compose --profile reproduzir --profile foxglove up`. O reprodutor está em `--loop`: a cada volta do bag o filtro recomeça.

Na volta de 26/11, simulada com o passo 1:

| | Tempo real |
|---|---|
| Velocidade do Python | **14×** mais rápido que o tempo real (~7 % de um núcleo) |
| Atraso de cada estimativa | **~0,1 s** (espera pelas mensagens atrasadas, para as processar por ordem) |
| Arranque | 40 s após o início da gravação (quando o INS alinhou); o offline começa no 1.º fix |
| Diferença para o ESKF 3D offline | mediana **1,4 mm**; máx. 9 cm a partir do 1.º minuto (antes, até 2,6 m enquanto converge) |

---

Aquisição de dados no carro (Docker, driver NovAtel, CAN, encoder) e exercícios da aula 10: ver [outros/docs/aula10.md](outros/docs/aula10.md).

## Organização do repositório

Segue a estrutura do projeto-modelo da cadeira; o que não faz parte dela está em `outros/`.

```
VA_TPratico/
├── Dockerfile               receita da imagem (ROS 2 Jazzy + driver NovAtel + CAN + Foxglove)
├── compose.yaml             serviços: driver, can, encoder, localizacao (ESKF 3D), gravador, foxglove, rviz, …
├── compose.windows.yaml     o mesmo, para Windows (Docker Desktop)
├── ler_bag.py               leitura off-line do MCAP, sem ROS
├── .gitattributes           fim de linha LF
├── .devcontainer/           abrir o projeto no contentor com o VS Code
├── data/                    bags gravados (volume /data); data/Dados_recolhidos/: bag inteiro + trajetórias exportadas
├── src/
│   ├── va_g07/              pacote ROS 2 do grupo: ESKF 3D (eskf3d.py, eskf3d_no.py), rota, perceção do modelo
│   └── va_planeamento/      pacote comum: grelha local + A*
└── outros/
    ├── Código/              processamento offline (Interpretação_dados.py, Simular_tempo_real.py, …)
    ├── docker/              scripts que correm dentro do contentor (copiados pelo Dockerfile)
    ├── docs/                aula10.md (aquisição no carro e exercícios)
    ├── Documentação_VA_Prático/, documentos/, *.pdf   relatório, guias, datasheets, teses
    ├── media/               GIF do README
    ├── tools/               figura_bag.py, estudo_astar.py, renomear_grupo.sh
    └── ler_bag.sh, ler_can.py, ler_can.sh
```

Na raiz ficam também `.env` (configuração lida pelo compose), `.gitignore`, `.dockerignore`, `.github/` (CI) e este README: precisam de estar na raiz para funcionar.
