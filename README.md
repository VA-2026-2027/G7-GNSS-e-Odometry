# ESKF 3D — localização do Atlascar2 (Grupo 07)

Trajetória do Atlascar2 estimada pelo nosso filtro **ESKF 3D**, que junta o GNSS/INS NovAtel SPAN-IGM-A1, o odómetro de roda e o ângulo das rodas lido no barramento CAN.

<p align="center">
  <img src="media/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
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
cd Código
python Juntar_mcap.py ../data/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2
```

Cria `Dados_recolhidos/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap`. Se já tens o `.mcap` gravado no carro, inteiro, basta copiá-lo para `Dados_recolhidos/` e saltar este passo.

**3. Correr o processamento:**

```bash
python Interpretação_dados.py ../Dados_recolhidos/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap
```

O script lista os tópicos do ficheiro, calcula o ESKF 3D (e as outras soluções, para comparar), mostra os erros na consola e abre os gráficos. Demora poucos minutos. Ao lado do ficheiro lido fica:

```
Dados_recolhidos/g07_..._exterior2_0_eskf3d.mcap      ->  tópico /localizacao/eskf3d
```

**4. Ver no Foxglove:** arrastar o `.mcap` da recolha e o `_eskf3d.mcap` juntos para o [Foxglove](https://app.foxglove.dev). Depois, no painel **Map**, ativar o tópico `/localizacao/eskf3d`. Os tempos são os mesmos nos dois ficheiros, por isso a trajetória fica sincronizada com os sensores.

**5. (Opcional) Gerar o GIF acima:**

```bash
python Animar_eskf3d.py      # -> media/eskf3d_animado.gif (descarrega a imagem de satélite: precisa de internet)
```

O `_eskf3d.mcap` desta sessão já está gerado em `Dados_recolhidos/`, e pode abrir-se diretamente no Foxglove.

---

Aquisição de dados no carro (Docker, driver NovAtel, CAN, encoder) e exercícios da aula 10: ver [docs/aula10.md](docs/aula10.md).
