"""Gera cenarios aleatorios da Prova 04 a partir dos pontos estaticos seguros.

As coordenadas geradas ficam limitadas a pequenos discos ao redor dos pontos
estaticos configurados em stations.json. O HOME permanece fixo para preservar
a referencia de largada do robô.
"""
import copy
import math
import random


def generate_randomized_scenario(static_stations, mission_template, seed, position_jitter_m=0.25):
    """Return (stations, mission, metadata) for a reproducible random scenario.

    The task graph keeps the same evaluation contract (two PICK/DELIVER pairs,
    one INSPECT task, plus one dynamic PICK/DELIVER pair), but rack assignments,
    delivery side, item identifiers and station coordinates are randomized.
    """
    rng = random.Random(int(seed))
    jitter = max(0.0, min(float(position_jitter_m), 0.60))
    stations = copy.deepcopy(static_stations)

    # HOME stays fixed; operational approach points receive bounded 2-D offsets.
    for station_name, point in stations.items():
        if station_name == 'HOME':
            continue
        radius = jitter * math.sqrt(rng.random())
        angle = rng.uniform(-math.pi, math.pi)
        point['x'] = round(float(point['x']) + radius * math.cos(angle), 3)
        point['y'] = round(float(point['y']) + radius * math.sin(angle), 3)

    racks = sorted(name for name, value in stations.items() if value.get('kind') == 'pickup')
    packs = sorted(name for name, value in stations.items() if value.get('kind') == 'delivery')
    audits = sorted(name for name, value in stations.items() if value.get('kind') == 'inspection')
    if len(racks) < 3 or len(packs) != 2 or not audits:
        raise ValueError('Randomizacao requer pelo menos 3 RACKs, exatamente 2 PACKs e uma estacao INSPECT.')

    selected_racks = rng.sample(racks, 3)
    initial_delivery = rng.choice(packs)
    alternate_delivery = next(name for name in packs if name != initial_delivery)
    items = rng.sample(['SKU-A', 'SKU-B', 'SKU-C', 'SKU-D', 'SKU-E', 'SKU-F', 'SKU-G', 'SKU-H'], 3)
    audit_station = rng.choice(audits)

    initial_tasks = [
        {'id': 'T1', 'type': 'PICK', 'item': items[0], 'station': selected_racks[0],
         'depends_on': [], 'description': 'Coletar %s em %s' % (items[0], selected_racks[0])},
        {'id': 'T2', 'type': 'DELIVER', 'item': items[0], 'station': initial_delivery,
         'depends_on': ['T1'], 'description': 'Entregar %s em %s' % (items[0], initial_delivery)},
        {'id': 'T3', 'type': 'PICK', 'item': items[1], 'station': selected_racks[1],
         'depends_on': [], 'description': 'Coletar %s em %s' % (items[1], selected_racks[1])},
        {'id': 'T4', 'type': 'DELIVER', 'item': items[1], 'station': initial_delivery,
         'depends_on': ['T3'], 'description': 'Entregar %s em %s' % (items[1], initial_delivery)},
        {'id': 'T5', 'type': 'INSPECT', 'item': None, 'station': audit_station,
         'depends_on': [], 'description': 'Inspecionar inventario em %s' % audit_station},
    ]
    dynamic_tasks = [
        {'id': 'T6', 'type': 'PICK', 'item': items[2], 'station': selected_racks[2],
         'depends_on': [], 'description': 'Coletar %s em %s apos evento dinamico' % (items[2], selected_racks[2])},
        {'id': 'T7', 'type': 'DELIVER', 'item': items[2], 'station': alternate_delivery,
         'depends_on': ['T6'], 'description': 'Entregar %s em %s' % (items[2], alternate_delivery)},
    ]

    mission = copy.deepcopy(mission_template)
    mission['initial_tasks'] = initial_tasks
    mission['dynamic_tasks'] = dynamic_tasks
    mission['dynamic_event'] = {
        'after_sec': float(mission_template.get('dynamic_event', {}).get('after_sec', 45.0)),
        'blocked_station': initial_delivery,
        'reroute': {'T2': alternate_delivery, 'T4': alternate_delivery},
        'message': '%s interditada; redirecionar entregas pendentes para %s e incluir T6/T7.' %
                   (initial_delivery, alternate_delivery),
    }
    metadata = {
        'mode': 'RANDOMIZED',
        'seed': int(seed),
        'position_jitter_m': jitter,
        'home_fixed': True,
        'rack_assignment': selected_racks,
        'initial_delivery_station': initial_delivery,
        'dynamic_blocked_station': initial_delivery,
        'alternate_delivery_station': alternate_delivery,
        'inspection_station': audit_station,
    }
    return stations, mission, metadata
