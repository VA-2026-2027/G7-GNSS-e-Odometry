# ESKF 3D — localização do Atlascar2 (Grupo 07)

## Introdução

Este trabalho, da unidade curricular de Veículos Autónomos (Universidade de Aveiro, 2026/2027), trata da **localização global e local** do Atlascar2, o carro autónomo do laboratório. A pergunta é simples: **onde está o carro, a cada instante?** É mais difícil do que parece. O GNSS dá a posição global, mas perde o sinal em túneis e parques subterrâneos. Os sensores do próprio carro funcionam sempre, mas acumulam erro.

O objetivo do trabalho foi:

1. **Pôr os sensores a funcionar em conjunto** no carro: o recetor GNSS/INS NovAtel SPAN-IGM-A1, o odómetro de roda e o ângulo da direção lido no barramento CAN, cada um com o seu nó de ROS 2.
2. **Recolher os dados de um percurso real** num único ficheiro `.mcap`, com troços a céu aberto e um troço sem GNSS (parque subterrâneo).
3. **Estimar a trajetória do carro** a partir desses dados, de várias formas, e comparar todas com a solução da própria NovAtel.
4. **Escolher a melhor solução.** Foi o nosso filtro **ESKF 3D**, que junta o GNSS, a IMU, o odómetro e o CAN e continua a seguir a estrada mesmo sem satélites.

Equipa: João Ferreira (113571) e Carlos Laranjeira (113524).

<p align="center">
  <img src="docs/img/eskf3d_animado.gif" alt="Trajetória do ESKF 3D animada sobre o campus de Santiago" width="480">
  <br><em>Sessão de 26/11/2026 (20 min, 5,9 km). A laranja: parque subterrâneo, sem GNSS. A branco: referência da NovAtel (INSPVA).</em>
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

## Porque escolhemos o ESKF 3D

Calculámos a trajetória de 5 formas diferentes e comparámos todas com a solução da própria NovAtel (INSPVA), que é a melhor referência disponível:

| Solução | Sensores | Desvio mediano à NovAtel | Distância à NovAtel no ponto final |
|---|---|---|---|
| **ESKF 3D** | IMU + GNSS + odómetro + CAN | **0,19 m** | **0,01 m** |
| EKF odómetro + giroscópio | odómetro + giroscópio + GNSS | 0,27 m | 0,10 m |
| EKF odómetro + CAN | odómetro + CAN + GNSS | 0,28 m | 0,10 m |
| Odómetro + giroscópio | só sensores do carro | 73 m | 119 m |
| Odómetro + CAN | só sensores do carro | 1335 m | 1994 m |

O ESKF 3D foi o escolhido por quatro razões:

1. **Tem os erros mais baixos.** Fica, em mediana, a 19 cm da NovAtel e termina a 1 cm dela.
2. **Aguenta-se melhor do que a NovAtel sem GNSS.** No parque subterrâneo (≈2 min sem satélites), a NovAtel só tem a IMU, e os pequenos erros desta, acumulados, fazem a posição fugir centenas de metros: a incerteza dela chegou a 265 m. O ESKF 3D continua a ser corrigido pelo odómetro e pelo CAN, por isso segue a estrada e, quando o GNSS volta, está a poucos metros do sítio certo.
3. **Tem um modelo mais completo do que o EKF.** O EKF é 2D: não sabe se o carro está a subir ou a descer, nem usa a velocidade do GNSS. O ESKF 3D estima a orientação em 3D, desconta a gravidade nas rampas e usa a IMU para prever o movimento, o que o torna mais preciso (as correções do GNSS são em média de 18 cm, contra 43 cm no EKF).
4. **Calibra os sensores enquanto anda.** Estima os erros da IMU e a escala do odómetro, e é isso que o deixa continuar certo quando o GNSS falha.

## As outras soluções

Mesma sessão e mesma linha de tempo. A branco, por trás, está a referência INSPVA.

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/img/inspva_animado.gif" width="360"><br><b>INSPVA (NovAtel), a referência</b><br>GNSS + IMU dentro do recetor. No parque fica só com a IMU e afasta-se, depois salta de volta quando o GNSS regressa.</td>
    <td align="center" width="50%"><img src="docs/img/kalman_can_animado.gif" width="360"><br><b>EKF odómetro + CAN</b><br>Filtro 2D: o odómetro e o ângulo das rodas preveem, o GNSS corrige. Muito perto da referência com GNSS.</td>
  </tr>
  <tr>
    <td align="center"><img src="docs/img/kalman_giro_animado.gif" width="360"><br><b>EKF odómetro + giroscópio</b><br>Igual, mas a rotação vem do giroscópio. Quase igual ao anterior.</td>
    <td align="center"><img src="docs/img/odometro_giro_animado.gif" width="360"><br><b>Odómetro + giroscópio</b><br>Sem GNSS: só soma o que o carro andou e rodou. Mantém a forma do percurso, mas vai rodando e acaba a 119 m.</td>
  </tr>
  <tr>
    <td align="center"><img src="docs/img/odometro_animado.gif" width="360"><br><b>Odómetro + CAN</b><br>Sem GNSS, com a rotação do ângulo das rodas. Um erro na calibração da direção faz cada curva rodar a mais, e acaba a quase 2 km.</td>
    <td></td>
  </tr>
</table>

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
pip install mcap mcap-ros2-support numpy matplotlib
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

O `_eskf3d.mcap` desta sessão já está gerado em [`data/Resultados_ESKF3D/`](data/Resultados_ESKF3D), e pode abrir-se diretamente no Foxglove.

---

Projeto completo (aquisição no carro com Docker, nós ROS 2, estrutura do repositório e exercícios da aula 10): ver [docs/projeto.md](docs/projeto.md).
