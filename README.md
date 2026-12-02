# ESKF 3D — localização do Atlascar2 (Grupo 07)

Trajetória do Atlascar2 estimada pelo nosso filtro **ESKF 3D**, que junta o GNSS/INS NovAtel SPAN-IGM-A1, o odómetro de roda e o ângulo das rodas lido no barramento CAN.

<p align="center">
  <img src="docs/img/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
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

Funciona em Windows ou Linux, **sem ROS**, só com Python 3. Os comandos correm na raiz do repositório.

**1. Instalar as bibliotecas** (uma vez):

```bash
pip install mcap mcap-ros2-support numpy matplotlib pillow
```

**2. Pôr o `.mcap` da recolha em `data/`.** O ficheiro da sessão (`g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap`, 533 MB) não está no GitHub, porque passa do limite de 100 MB. Copia-o do SSD da recolha para uma pasta em `data/`, por exemplo `data/Dados_teste3_exterior2/`.

Se em vez do ficheiro inteiro tiveres o bag dividido em partes (`…_zstd_0.mcap`, `…_zstd_1.mcap`), junta-as primeiro:

```bash
python tools/Scripts_Interpretação/Juntar_mcap.py <pasta_com_as_partes>
```

**3. Correr o processamento:**

```bash
python tools/Scripts_Interpretação/Interpretação_dados.py data/Dados_teste3_exterior2/g07_gnss-ins-can-encoder-resultados_20261126_154724_exterior2_0.mcap
```

O script lista os tópicos do ficheiro, calcula o ESKF 3D (e as outras soluções, para comparar), mostra os erros na consola e abre os gráficos. Demora poucos minutos. Ao lado do ficheiro lido fica:

```
data/Dados_teste3_exterior2/g07_..._exterior2_0_eskf3d.mcap      ->  tópico /localizacao/eskf3d
```

**4. Ver no Foxglove:** arrastar o `.mcap` da recolha e o `_eskf3d.mcap` juntos para o [Foxglove](https://app.foxglove.dev). Depois, no painel **Map**, ativar o tópico `/localizacao/eskf3d`. Os tempos são os mesmos nos dois ficheiros, por isso a trajetória fica sincronizada com os sensores.

**5. (Opcional) Gerar o GIF acima:**

```bash
python tools/Scripts_Interpretação/Animar_eskf3d.py   # -> docs/img/eskf3d_animado.gif (precisa de internet)
```

O `_eskf3d.mcap` desta sessão já está gerado em [`data/Resultados_ESKF3D/`](data/Resultados_ESKF3D), e pode abrir-se diretamente no Foxglove.

---

Projeto completo (aquisição no carro com Docker, nós ROS 2, estrutura do repositório e exercícios da aula 10): ver [docs/projeto.md](docs/projeto.md).
