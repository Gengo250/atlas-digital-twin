"""Parameterized simulation scenarios (Phase 12), executed in isolation by ops/scenario_runner.py.

A definition is plain data: robots, real-time factor, perception sources and mode, a timeline of steps
(missions, obstacles, faults) on simulation time, a duration bound and the checks evaluated at the end.
``variants`` override fields of the base definition (the A/B/C comparison is one definition with three
variants run under the same seed). Every run records the definition's SHA-256, so results are traceable to
the exact parameters.

Step actions:
    mission           robot, destination                      POST /api/v1/missions (graph strategy)
    wait_mission      robot, statuses, timeout_s              wait for a mission status
    obstacle          kind, x, y, yaw | placement             POST /api/v1/obstacles
                      placement 'route_visible': a point of the robot's current route inside a narrow lane
                      that the given fixed camera sees (atlas_scene.visibility), ahead of the robot
    remove_obstacles                                          DELETE /api/v1/obstacles
    close_connection  connection, reason                      manual restriction (operator)
    fault             kind: perception_stop | perception_start | camera_disconnect | camera_reconnect |
                            engine_pause | engine_resume, (source, duration_s)
    sleep             seconds (simulation time)
"""
import copy
import hashlib
import json

ABC_BASE = {
    'name': 'Bloqueio de corredor: normal / bloqueio / bloqueio + replanejamento por visão',
    'description': 'amr_01 executa uma missão cuja rota passa por um corredor estreito monitorado por uma câmera fixa. '
                   'A: sem bloqueio. B: um palete bloqueia o corredor e o roteamento não recebe a restrição (somente a '
                   'navegação local do Nav2 reage). C: o mesmo bloqueio, detectado pela câmera fixa; a ocupação visual '
                   'fecha a conexão do grafo e a missão é replanejada.',
    'robots': 'amr_01', 'navigation_robots': 'amr_01', 'real_time_factor': 1.0, 'duration_s': 420,
    'perception': {'enabled': False, 'sources': ['fixed:cam_06'], 'mode': 'telemetry'},
    # The run starts at amr_01's spawn pose: its route to pick_south_e1 crosses spine_west under cam_06. (F12.11: a
    # setup leg to charger_02 made the route avoid every corridor cam_06 sees, so B and C never placed their obstacle.)
    'setup': [],
    'steps': [{'action': 'mission', 'robot': 'amr_01', 'destination': '${destination}'},
              {'action': 'wait_route', 'robot': 'amr_01', 'timeout_s': 30}],
    'parameters': {'destination': 'pick_south_e1', 'camera': 'cam_06', 'obstacle': 'pallet'},
    'checks': ['mission_ended', 'no_contact', 'replans_bounded'],
}

DEFINITIONS = {
    'abc_corridor_blockage': {
        **ABC_BASE,
        'variants': {
            'A': {'label': 'A · normal'},
            'B': {'label': 'B · bloqueio sem replanejamento por visão',
                  'perception': {'enabled': False, 'mode': 'visual'},
                  'steps+': [{'action': 'obstacle', 'kind': '${obstacle}', 'placement': 'route_visible', 'camera': '${camera}', 'robot': 'amr_01',
                              'count': 2}],
                  'checks+': ['obstacles_placed']},
            'C': {'label': 'C · bloqueio + replanejamento por percepção',
                  'perception': {'enabled': True, 'mode': 'visual'},
                  'steps+': [{'action': 'obstacle', 'kind': '${obstacle}', 'placement': 'route_visible', 'camera': '${camera}', 'robot': 'amr_01',
                              'count': 2}],
                  'checks+': ['obstacles_placed', 'visual_restriction_created', 'replanned_visual_occupancy', 'replan_latency']},
        },
    },
    # spine_west lies in an open hall (free floor from x=-6 to 8): the blockade above closes the graph lane (the lane
    # rule), but Nav2 can physically drive around it. This variant blocks a 2.3 m rack aisle, where the robot
    # (0.78 m wide) cannot pass beside the pallet (F12.13). The point is fixed: it is the only part of a route
    # aisle that a fixed camera sees (cam_02 sees aisle_n_e39 from y=40.5 to 44.5), 8.2 m ahead of pick_north_e1.
    'abc_aisle_blockage': {
        **ABC_BASE,
        'name': 'Bloqueio de corredor de estantes: normal / bloqueio / bloqueio + replanejamento por visão',
        'description': 'amr_01 sai de pick_north_e1 pelo corredor de estantes aisle_n_e39 (2,3 m), visto pela câmera fixa '
                       'cam_02. A: sem bloqueio. B: um palete fecha fisicamente o corredor e o roteamento não recebe a '
                       'restrição (somente o Nav2 reage). C: o mesmo bloqueio, detectado pela câmera; a ocupação visual '
                       'fecha a conexão do grafo e a missão é replanejada pelo outro extremo do corredor.',
        'duration_s': 600,
        'perception': {'enabled': False, 'sources': ['fixed:cam_02'], 'mode': 'telemetry'},
        'setup': [{'action': 'mission', 'robot': 'amr_01', 'destination': 'pick_north_e1'},
                  {'action': 'wait_mission', 'robot': 'amr_01', 'statuses': ['succeeded'], 'timeout_s': 300}],
        'parameters': {'destination': 'pick_north_w2', 'camera': 'cam_02', 'obstacle': 'pallet'},
        'variants': {
            'A': {'label': 'A · normal'},
            'B': {'label': 'B · bloqueio sem replanejamento por visão',
                  'perception': {'enabled': False, 'mode': 'visual'},
                  # explicit point; 'yaw' is the lane heading (the blockade lies across it)
                  'steps+': [{'action': 'obstacle', 'kind': '${obstacle}', 'x': 39.0, 'y': 44.2, 'yaw': 1.5708, 'count': 2,
                              'camera': '${camera}'}],
                  'checks+': ['obstacles_placed']},
            'C': {'label': 'C · bloqueio + replanejamento por percepção',
                  'perception': {'enabled': True, 'mode': 'visual'},
                  'steps+': [{'action': 'obstacle', 'kind': '${obstacle}', 'x': 39.0, 'y': 44.2, 'yaw': 1.5708, 'count': 2,
                              'camera': '${camera}'}],
                  'checks+': ['obstacles_placed', 'visual_restriction_created', 'replanned_visual_occupancy', 'replan_latency']},
        },
    },
    'three_amr_operations': {
        'name': 'Operação com três AMRs (missões simultâneas)',
        'description': 'Três missões simultâneas com coordenação de frota; mede duração, distância, esperas e conflitos.',
        'robots': 'all', 'navigation_robots': 'all', 'real_time_factor': 1.0, 'duration_s': 600,
        'perception': {'enabled': False, 'sources': [], 'mode': 'combined'},
        'setup': [],
        'steps': [{'action': 'mission', 'robot': 'amr_01', 'destination': 'dock_05'},
                  {'action': 'mission', 'robot': 'amr_02', 'destination': 'pick_south_w2'},
                  {'action': 'mission', 'robot': 'amr_03', 'destination': 'charger_01'}],
        'parameters': {},
        'checks': ['mission_ended', 'no_contact', 'replans_bounded', 'all_succeeded'],
        'variants': {'default': {'label': 'padrão'}},
    },
    'manual_restriction_reroute': {
        'name': 'Restrição manual de corredor',
        'description': 'Um operador fecha uma conexão do grafo na rota de amr_01; a missão é replanejada (motivo manual).',
        'robots': 'amr_01', 'navigation_robots': 'amr_01', 'real_time_factor': 1.0, 'duration_s': 360,
        'perception': {'enabled': False, 'sources': [], 'mode': 'combined'},
        'setup': [],
        'steps': [{'action': 'mission', 'robot': 'amr_01', 'destination': 'pick_south_e1'},
                  {'action': 'wait_route', 'robot': 'amr_01', 'timeout_s': 30},
                  {'action': 'close_connection', 'placement': 'route_ahead', 'robot': 'amr_01', 'reason': 'cenário: manutenção'}],
        'parameters': {},
        'checks': ['mission_ended', 'no_contact', 'replans_bounded', 'replanned_manual'],
        'variants': {'default': {'label': 'padrão'}},
    },
    'perception_failure': {
        'name': 'Falha de câmera e de percepção',
        'description': 'A câmera fixa é desconectada e o serviço de percepção é interrompido durante a operação; '
                       'alertas de câmera/inferência, zonas STALE e nenhuma liberação indevida de restrição.',
        'robots': 'amr_01', 'navigation_robots': 'amr_01', 'real_time_factor': 1.0, 'duration_s': 240,
        'perception': {'enabled': True, 'sources': ['fixed:cam_06'], 'mode': 'combined'},
        'setup': [],
        'steps': [{'action': 'sleep', 'seconds': 20},
                  {'action': 'fault', 'kind': 'camera_disconnect', 'source': 'fixed:cam_06'},
                  {'action': 'sleep', 'seconds': 20},
                  {'action': 'fault', 'kind': 'camera_reconnect', 'source': 'fixed:cam_06'},
                  {'action': 'sleep', 'seconds': 20},
                  {'action': 'fault', 'kind': 'perception_stop'},
                  {'action': 'sleep', 'seconds': 30}],
        'parameters': {},
        'checks': ['camera_alert_raised', 'camera_alert_resolved', 'zones_stale_after_perception_stop'],
        'variants': {'default': {'label': 'padrão'}},
    },
    'engine_pause': {
        'name': 'Pausa do motor de simulação',
        'description': 'O motor é pausado com uma missão em curso; a coordenação para de decidir, a missão continua '
                       'depois da retomada e nada é declarado concluído durante a pausa.',
        'robots': 'amr_01', 'navigation_robots': 'amr_01', 'real_time_factor': 1.0, 'duration_s': 360,
        'perception': {'enabled': False, 'sources': [], 'mode': 'combined'},
        'setup': [],
        'steps': [{'action': 'mission', 'robot': 'amr_01', 'destination': 'dock_05'},
                  {'action': 'sleep', 'seconds': 15},
                  {'action': 'fault', 'kind': 'engine_pause', 'duration_s': 10},
                  {'action': 'fault', 'kind': 'engine_resume'}],
        'parameters': {},
        'checks': ['mission_ended', 'no_contact', 'no_completion_while_paused'],
        'variants': {'default': {'label': 'padrão'}},
    },
}


def substitute(value, parameters):
    if isinstance(value, str):
        for k, v in parameters.items():
            if value == f'${{{k}}}':
                return v
            value = value.replace(f'${{{k}}}', str(v))
        return value
    if isinstance(value, list):
        return [substitute(v, parameters) for v in value]
    if isinstance(value, dict):
        return {k: substitute(v, parameters) for k, v in value.items()}
    return value


def resolve(scenario_id, variant=None, parameters=None):
    """Concrete definition of a scenario variant (KeyError for unknown ids or variants)."""
    if scenario_id not in DEFINITIONS:
        raise KeyError(f'unknown scenario {scenario_id!r}')
    base = copy.deepcopy(DEFINITIONS[scenario_id])
    variants = base.pop('variants', {'default': {}})
    variant = variant or next(iter(variants))
    if variant not in variants:
        raise KeyError(f'unknown variant {variant!r} of {scenario_id} ({", ".join(variants)})')
    override = copy.deepcopy(variants[variant])
    for key in list(override):
        if key.endswith('+'):
            base[key[:-1]] = base.get(key[:-1], [])+override.pop(key)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            base[key] = {**base[key], **value}
        else:
            base[key] = value
    params = {**base.get('parameters', {}), **(parameters or {})}
    unknown = set(parameters or {})-set(base.get('parameters', {}))
    if unknown:
        raise ValueError(f'unknown parameters: {", ".join(sorted(unknown))}')
    out = substitute(base, params)
    out.update(id=scenario_id, variant=variant, parameters=params)
    out['sha256'] = hashlib.sha256(json.dumps(out, sort_keys=True).encode()).hexdigest()
    return out


def catalogue():
    return [{'id': k, 'name': d['name'], 'description': d['description'], 'variants': {v: o.get('label', v) for v, o in d.get('variants', {}).items()},
             'parameters': d.get('parameters', {}), 'duration_s': d['duration_s'], 'robots': d['robots'],
             'perception': d['perception']} for k, d in DEFINITIONS.items()]
