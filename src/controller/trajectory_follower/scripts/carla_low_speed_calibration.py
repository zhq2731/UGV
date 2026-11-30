#!/usr/bin/env python3
"""在独立 Cybertruck 上测量滑行、弱制动和低速油门；不修改世界设置。"""

import argparse
import csv
import json
import math
from pathlib import Path

import carla


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--reference-actor', type=int, required=True)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--initial-speed', type=float, default=.95)
    parser.add_argument('--only-coast', action='store_true')
    parser.add_argument('--hold-only', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5)
    world = client.get_world()
    reference = world.get_actor(args.reference_actor)
    if reference is None or reference.type_id != 'vehicle.tesla.cybertruck':
        raise RuntimeError('必须提供当前 Cybertruck 的有效 actor id')
    physics = reference.get_physics_control()
    # 已核对的 Town06 平直空闲路段。测试位姿距用户车辆数百米。
    if not world.get_map().name.endswith('Town06'):
        raise RuntimeError('本标定路段只适用于 Town06')
    spawn = carla.Transform(carla.Location(x=586.90814, y=-24.06284, z=.3),
                            carla.Rotation(yaw=-179.58057))
    original_ids = {a.id for a in world.get_actors().filter('vehicle.*')}
    for actor in world.get_actors().filter('vehicle.*'):
        if actor.get_location().distance(spawn.location) < 30:
            raise RuntimeError('标定路段被其他车辆占用')
    vehicle = None
    sensor = None
    collision_events = []
    trials = []
    metadata = {'reference_actor': reference.id, 'map': world.get_map().name,
                'mass': physics.mass, 'drag_coefficient': physics.drag_coefficient,
                'physics': str(physics), 'world_settings': str(world.get_settings()),
                'spawn': str(spawn), 'original_vehicle_ids': sorted(original_ids)}
    (args.output / 'metadata.json').write_text(json.dumps(metadata, indent=2))
    try:
        vehicle = world.try_spawn_actor(world.get_blueprint_library().find(
            reference.type_id), spawn)
        if vehicle is None:
            raise RuntimeError('无法创建独立标定车辆')
        vehicle.apply_physics_control(physics)
        sensor = world.spawn_actor(world.get_blueprint_library().find(
            'sensor.other.collision'), carla.Transform(), attach_to=vehicle)
        sensor.listen(lambda event: collision_events.append({
            'frame': event.frame, 'other_actor': event.other_actor.id,
            'other_type': event.other_actor.type_id}))

        def command(forward, throttle=0., brake=0., steer=0.):
            vehicle.apply_control(carla.VehicleControl(
                throttle=throttle, brake=brake, steer=steer,
                reverse=not forward, manual_gear_shift=True,
                gear=1 if forward else -1))

        def tick():
            snapshot = world.wait_for_tick(5)
            actor = snapshot.find(vehicle.id)
            if actor is None:
                raise RuntimeError('标定车辆已丢失')
            if collision_events:
                raise RuntimeError('标定车碰撞：' + str(collision_events))
            velocity = actor.get_velocity()
            return snapshot.timestamp.elapsed_seconds, math.hypot(velocity.x, velocity.y), actor

        def prepare(forward, initial_speed):
            command(forward, brake=1.)
            vehicle.set_transform(spawn)
            vehicle.set_target_velocity(carla.Vector3D())
            vehicle.set_target_angular_velocity(carla.Vector3D())
            start, _, _ = tick()
            while tick()[0] - start < .45:
                pass
            command(forward, throttle=.16 if forward else .34)
            start, _, _ = tick()
            while True:
                now, speed, _ = tick()
                if speed >= initial_speed:
                    return
                if now - start > 8:
                    raise RuntimeError('标定车辆无法起步')

        fields = ['trial', 'forward', 'steer', 'kind', 'repeat', 'simulation_time',
                  'elapsed', 'speed', 'requested_throttle', 'requested_brake',
                  'applied_throttle', 'applied_brake', 'gear', 'x', 'y']
        with (args.output / 'samples.csv').open('w') as handle:
            writer = csv.writer(handle)
            writer.writerow(fields)
            for forward in [True, False]:
                for steer in ([0.] if args.hold_only else [0., .4]):
                    throttle_values = [.005, .015, .025, .04] if forward else [.04, .08, .12, .16]
                    cases = [('coast' if b == 0 else 'brake', 0., b, repeat, args.initial_speed)
                             for b in ([0.] if args.only_coast else [0., .0005, .002, .01])
                             for repeat in range(args.repeats)]
                    if not args.only_coast:
                        cases += [('throttle', t, 0., 0, .3) for t in throttle_values]
                    if args.hold_only:
                        cases = [('hold', target, 0., 0, target)
                                 for target in [.15, .3, .5, .7]]
                    for kind, throttle, brake, repeat, initial_speed in cases:
                        prepare(forward, initial_speed)
                        target_speed = throttle if kind == 'hold' else 0.
                        base_throttle = .03 if forward else .13
                        if kind == 'hold':
                            throttle = base_throttle
                        command(forward, throttle, brake, steer)
                        start, _, _ = tick()
                        previous_time = start
                        integral = 0.
                        count = 0
                        while True:
                            now, speed, actor = tick()
                            applied = vehicle.get_control()
                            location = actor.get_transform().location
                            writer.writerow([len(trials), int(forward), steer, kind, repeat,
                                             now, now-start, speed, throttle, brake,
                                             applied.throttle, applied.brake, applied.gear,
                                             location.x, location.y])
                            count += 1
                            if kind == 'hold':
                                error = target_speed - speed
                                integral = max(-.5, min(.5, integral + error*(now-previous_time)))
                                throttle = max(0., min(.45, base_throttle + .2*error + .08*integral))
                                command(forward, throttle, 0., steer)
                            previous_time = now
                            if speed > 1.6 or location.distance(spawn.location) > 18:
                                break
                            # 零刹车滑行较慢，延长窗口以覆盖 0.5 m/s 以下。
                            duration = 6. if kind == 'hold' else (4.5 if kind == 'coast' else 2.5)
                            if now-start > duration or (kind != 'hold' and now-start > .25 and speed < .015):
                                break
                        handle.flush()
                        result = {'trial': len(trials), 'forward': forward, 'steer': steer,
                                  'kind': kind, 'throttle': throttle, 'brake': brake,
                                  'repeat': repeat, 'samples': count, 'final_speed': speed,
                                  'target_speed': target_speed,
                                  'simulation_duration': now-start}
                        trials.append(result)
                        (args.output / 'trials.json').write_text(json.dumps(trials, indent=2))
                        print(json.dumps(result), flush=True)
        metadata['collisions'] = collision_events
    finally:
        if sensor is not None:
            sensor.stop()
            sensor.destroy()
        if vehicle is not None:
            vehicle.destroy()
        remaining_ids = {a.id for a in world.get_actors().filter('vehicle.*')}
        metadata['original_vehicles_preserved'] = original_ids.issubset(remaining_ids)
        (args.output / 'metadata.json').write_text(json.dumps(metadata, indent=2))


if __name__ == '__main__':
    main()
