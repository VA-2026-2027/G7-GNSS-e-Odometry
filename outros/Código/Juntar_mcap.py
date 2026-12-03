"""Junta as partes de um bag ROS 2 (…_0.mcap, …_1.mcap, …) num único ficheiro .mcap.
pip install mcap

Uso:  python Juntar_mcap.py <pasta_do_bag> [saida.mcap]
      (sem saída: data/Dados_interpretados_6_soluções/<nome_do_bag>_0.mcap, com o nome do bag tirado das partes:
       …_exterior2_zstd_0.mcap -> …_exterior2_0.mcap)

O bag exterior2 está no GitHub dividido em 2 ficheiros < 100 MB (limite do GitHub); o Interpretação_dados.py
lê um só ficheiro, por isso juntam-se primeiro. As mensagens ficam por ordem de log_time, com os mesmos
tópicos, tipos e tempos do original.
"""
import heapq
import re
import sys
from pathlib import Path

from mcap.reader import make_reader
from mcap.writer import Writer

if len(sys.argv) < 2:
    sys.exit(__doc__)
pasta = Path(sys.argv[1])
partes = sorted(pasta.glob('*.mcap'))
if not partes:
    sys.exit(f'Não há ficheiros .mcap em {pasta}')
nome = re.sub(r'(_zstd)?_\d+$', '', partes[0].stem)   # nome do bag (o da pasta pode ter sido mudado)
saida = Path(sys.argv[2]) if len(sys.argv) > 2 else \
    Path(__file__).resolve().parents[2] / 'data' / 'Dados_interpretados_6_soluções' / f'{nome}_0.mcap'
if saida.exists():
    sys.exit(f'{saida} já existe (apagar ou indicar outro nome de saída)')
saida.parent.mkdir(parents=True, exist_ok=True)
print('Partes:', *(p.name for p in partes), sep='\n  ')

ficheiros = [open(p, 'rb') for p in partes]
fluxos = [make_reader(f).iter_messages(log_time_order=True) for f in ficheiros]
with open(saida, 'wb') as out:
    w = Writer(out)
    w.start(profile='ros2', library='Juntar_mcap.py')
    esquemas, canais, n = {}, {}, 0
    for schema, channel, msg in heapq.merge(*fluxos, key=lambda x: x[2].log_time):
        ch = (channel.topic, channel.message_encoding, schema.name if schema else '')
        if ch not in canais:
            sid = 0
            if schema is not None:
                chave = (schema.name, schema.encoding, schema.data)
                if chave not in esquemas:
                    esquemas[chave] = w.register_schema(schema.name, schema.encoding, schema.data)
                sid = esquemas[chave]
            canais[ch] = w.register_channel(channel.topic, channel.message_encoding, sid, channel.metadata)
        w.add_message(canais[ch], msg.log_time, msg.data, msg.publish_time, msg.sequence)
        n += 1
    w.finish()
for f in ficheiros:
    f.close()
print(f'{n} mensagens -> {saida} ({saida.stat().st_size / 1e6:.0f} MB)')
