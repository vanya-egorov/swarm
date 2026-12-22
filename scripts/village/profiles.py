"""Village flight profiles, shared by world preparation, acceptance and console."""

import math


def sensor_profile(mission):
    # 0.35 + 0.125*3.0 + 0.125**2/(2*0.5) = 0.740625 m.
    # Fits both 0.9 m clearance and the 0.5 m emergency threshold + 0.3 m.
    mission.setdefault('Navigation', {}).update(SensorMaxAge=3_000_000_000, MaxSpeedMS=0.125)


def _minimum_timeouts(settings, minimums):
    for key, value in minimums.items():
        settings[key] = max(settings.get(key, value), value)


def slow_simulation_profile(mission):
    """Apply idempotent timeout floors, including older prepared templates."""
    sensor_profile(mission)
    _minimum_timeouts(mission, {'FailoverTimeout': 12_000_000_000, 'BarrierTimeout': 240_000_000_000})
    route = mission.setdefault('Route', {})
    _minimum_timeouts(route, {'WaypointTimeout': 180_000_000_000})
    _minimum_timeouts(route.setdefault('Flight', {}), {
        'ReadyTimeout': 60_000_000_000, 'CommandTimeout': 20_000_000_000,
        'ClimbTimeout': 50_000_000_000, 'LandingTimeout': 120_000_000_000,
        'TelemetryMaxAge': 10_000_000_000,
    })
    _minimum_timeouts(mission.setdefault('Network', {}), {
        'LeaseTimeout': 1_000_000_000, 'ElectionMin': 2_000_000_000,
        'ElectionMax': 4_000_000_000, 'PeerTimeout': 6_000_000_000,
    })
    flight = route['Flight']
    flight['MaxAltitudeM'] = max(flight.get('MaxAltitudeM', 9), 9)
    if mission.get('Coverage', {}).get('AltitudeM', 1.5) > 2:
        _minimum_timeouts(flight, {'ClimbTimeout': 180_000_000_000, 'LandingTimeout': 240_000_000_000})
    area = mission.get('Area')
    if area:
        north = area['Max']['NorthM'] - area['Min']['NorthM']
        east = area['Max']['EastM'] - area['Min']['EastM']
        if max(north, east) > 40:
            mission['CellSizeM'] = max(mission.get('CellSizeM', 1), 2)
            mission['MaxLegLengthM'] = 5
            flight['MaxDistanceM'] = max(flight.get('MaxDistanceM', 5), 100)
            _minimum_timeouts(route, {'WaypointTimeout': 300_000_000_000})
            _minimum_timeouts(mission, {'BarrierTimeout': 360_000_000_000})


def mission_timeout_seconds(mission, waypoint_count):
    """Bound the full run using the padded primary and optional recovery stages."""
    stages = waypoint_count + 2
    if mission.get('RecoverLanded'):
        area = mission['Area']
        diagonal = math.hypot(area['Max']['NorthM']-area['Min']['NorthM'],
                              area['Max']['EastM']-area['Min']['EastM'])
        extra = math.ceil(diagonal / mission['MaxLegLengthM']) if mission.get('MaxLegLengthM') else 0
        stages += 2 * (waypoint_count + 2*extra + 2)
    flight = mission.get('Route', {}).get('Flight', {})
    return max(1800, (stages * mission.get('BarrierTimeout', 240_000_000_000)
                      + flight.get('ClimbTimeout', 180_000_000_000)
                      + flight.get('LandingTimeout', 240_000_000_000)) / 1e9 + 300)


def landed_recovery_profile(mission):
    mission['RecoverLanded'] = True
    flight = mission.setdefault('Route', {}).setdefault('Flight', {})
    flight['MaxDistanceM'] = max(flight.get('MaxDistanceM', 20), 20)
    slow_simulation_profile(mission)


def terrain_survey_profile(mission):
    """Два прохода на высоте 8 м с возвратом к площадкам текущего Village."""
    launches = sorted((p['Position'] for p in mission['Launches']), key=lambda p: p['NorthM'])
    area = mission['Area']
    north = area['Min']['NorthM']
    east = launches[0]['EastM']
    if (len(launches) != 3 or abs(area['Max']['NorthM'] - north - 100) > 0.01 or
            any(abs(p['NorthM'] - north - (i + 0.5)*100/3) > 0.02 or
                abs(p['EastM'] - east) > 0.01 for i, p in enumerate(launches)) or
            not area['Min']['EastM'] <= east - 17.4 < east + 32.6 <= area['Max']['EastM']):
        raise ValueError('Terrain survey requires the 100 m Village layout with three centred pads')
    # Крайние пиксели на ровной земле охватывают ~39 м. Оставляем запас
    # для наклона и уклона местности. Плановое пятно не гарантирует видимость под кронами.
    mission['Coverage'].update(Direction=1, AltitudeM=8, SwathWidthM=35.6,
                               BoundaryMarginM=16, LaneSpacingM=4)
    area['Min']['EastM'], area['Max']['EastM'] = east - 17.4, east + 32.6
