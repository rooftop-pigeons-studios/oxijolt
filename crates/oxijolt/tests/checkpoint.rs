//! Restore across changes to rigid bodies and constraints, including Jolt's two index orders.

mod common;

use common::{add_cube, add_floor, jobs, record_body, step};
use oxijolt::*;

fn scene(workers: u32) -> PhysicsWorld {
    PhysicsWorld::new(jobs::with_threads(
        WorldSettings::default().checkpoints(true),
        workers,
    ))
    .unwrap()
}

fn snapshot(world: &mut PhysicsWorld) -> Vec<u8> {
    let mut bytes = Vec::new();
    for body in world.body_ids() {
        record_body(world, body, &mut bytes);
        let body = world.body(body).unwrap();
        // Subtracting a shape offset to report the origin can hide a difference here.
        let center: [Real; 3] = body.center_of_mass_position().into();
        for value in center {
            bytes.extend_from_slice(&value.to_bits().to_le_bytes());
        }
        bytes.push(u8::from(body.is_active()));
    }
    bytes
}

fn replay(reference: &mut PhysicsWorld, rebuilt: &mut PhysicsWorld) {
    for tick in 0..=120 {
        if tick > 0 {
            step(reference, 1);
            step(rebuilt, 1);
        }
        assert_eq!(snapshot(reference), snapshot(rebuilt), "tick {tick}");
    }
}

fn grip(z: Real) -> DistanceConstraintSettings {
    DistanceConstraintSettings::new(RVec3::new(0.4, 0.1, z), RVec3::new(-0.4, 0.0, z))
        .space(ConstraintSpace::LocalToBodyCom)
        .range(DistanceRange::Range { min: 0.6, max: 0.6 })
}

type Grip = ConstraintId<DistanceConstraint>;

fn grab(world: &mut PhysicsWorld, [a, b]: [BodyId; 2]) -> [Grip; 2] {
    [-0.3, 0.3].map(|z| world.create_constraint(a, b, &grip(z)).unwrap())
}

fn players(world: &mut PhysicsWorld) -> [BodyId; 2] {
    add_floor(world);
    let ids = [0.0, 1.7].map(|x| add_cube(world, RVec3::new(x, 0.51, 0.0)));
    step(world, 75);
    ids
}

fn walk(world: &mut PhysicsWorld, player: BodyId) {
    world
        .body_mut(player)
        .unwrap()
        .set_linear_velocity(Vec3::new(4.0, 0.0, 1.0))
        .unwrap();
}

#[test]
fn rewind_predicted_grab_and_release() {
    for workers in [1, 4] {
        for held in [false, true] {
            let mut reference = scene(workers);
            let mut live = scene(workers);
            let expected = players(&mut reference);
            let ids = players(&mut live);
            let grips = held.then(|| {
                grab(&mut reference, expected);
                let grips = grab(&mut live, ids);
                step(&mut reference, 5);
                step(&mut live, 5);
                grips
            });
            let saved = live.save_checkpoint().unwrap();
            let ordinary = live.save_state();
            if let Some(grips) = grips {
                for id in grips {
                    live.remove_constraint(id).unwrap();
                }
            } else {
                grab(&mut live, ids);
            }
            step(&mut live, 10);
            assert_eq!(live.restore_state(&ordinary), Err(StateError::WorldChanged));

            let mut build = saved.rebuild().unwrap();
            let [a, b] = ids.map(|id| build.body_id(id).unwrap());
            let new_grips = grips.map(|ids| rebuild_grips(&mut build, ids));
            let mut rebuilt = build.finish().unwrap();
            assert_eq!(
                rebuilt.restore_state(&ordinary),
                Err(StateError::WrongWorld)
            );
            assert!(!rebuilt.contains_body(ids[0]));
            if let Some(grips) = new_grips {
                for id in grips {
                    assert_eq!(rebuilt.constraint(id).unwrap().bodies(), [a, b]);
                }
            }
            walk(&mut reference, expected[1]);
            walk(&mut rebuilt, b);
            replay(&mut reference, &mut rebuilt);
        }
    }
}

#[test]
fn repeated_pickups_preserve_free_order_and_live_sequences() {
    let mut reference = scene(1);
    let mut live = scene(1);
    let spawn = |world: &mut PhysicsWorld, x: Real| add_cube(world, RVec3::new(x, 1.0, 0.0));
    for world in [&mut reference, &mut live] {
        add_floor(world);
        let [a, _, c, d] = [1., 3., 5., 7.].map(|x| spawn(world, x));
        world.remove_bodies(&[c, a, d]).unwrap();
        spawn(world, 9.);
        step(world, 5);
    }
    for round in 0..5 {
        let checkpoint = live.save_checkpoint().unwrap();
        let predicted = spawn(&mut live, 11.);
        live.remove_body(predicted).unwrap();
        let removed = live.body_ids().last().unwrap();
        live.remove_body(removed).unwrap();
        step(&mut live, 5);
        live = checkpoint.rebuild().unwrap().finish().unwrap();
        let mut items = Vec::new();
        for x in [1., 5., 7.] {
            let expected = spawn(&mut reference, x);
            let id = spawn(&mut live, x);
            assert_eq!(id.to_raw(), expected.to_raw(), "round {round}");
            items.push((expected, id));
        }
        replay(&mut reference, &mut live);
        for i in [1, 2, 0] {
            reference.remove_body(items[i].0).unwrap();
            live.remove_body(items[i].1).unwrap();
        }
    }
}

fn rebuild_grips(build: &mut WorldRebuild<'_>, [left, right]: [Grip; 2]) -> [Grip; 2] {
    [
        build.create_constraint(left, &grip(-0.3)).unwrap(),
        build.create_constraint(right, &grip(0.3)).unwrap(),
    ]
}

#[test]
fn bad_reconstructions_leave_the_prediction_untouched() {
    let mut live = scene(1);
    let ids = players(&mut live);
    let [left, right] = grab(&mut live, ids);
    step(&mut live, 5);
    let saved = live.save_checkpoint().unwrap();
    step(&mut live, 10);
    let before = snapshot(&mut live);

    let mut swapped = saved.rebuild().unwrap();
    assert!(matches!(
        swapped.create_constraint(right, &grip(0.3)),
        Err(ConstraintError::InvalidValue(_))
    ));
    let mut foreign = scene(1);
    let players = players(&mut foreign);
    let [other, _] = grab(&mut foreign, players);
    assert_eq!(
        swapped.create_constraint(other, &grip(-0.3)),
        Err(ConstraintError::WrongWorld(other.into()))
    );
    swapped.create_constraint(left, &grip(0.3)).unwrap();
    swapped.create_constraint(right, &grip(-0.3)).unwrap();
    assert!(matches!(swapped.finish(), Err(StateError::WorldChanged)));

    // Jolt stores local anchors as f32 in both precisions. A one-bit mismatch must
    // still fail even when everything else matches.
    let mut shifted = saved.rebuild().unwrap();
    let z = f32::from_bits((-0.3_f32).to_bits() ^ 1);
    shifted.create_constraint(left, &grip(z as Real)).unwrap();
    shifted.create_constraint(right, &grip(0.3)).unwrap();
    assert!(matches!(shifted.finish(), Err(StateError::WorldChanged)));

    let mut missing = saved.rebuild().unwrap();
    missing.create_constraint(left, &grip(-0.3)).unwrap();
    assert!(matches!(missing.finish(), Err(StateError::WorldChanged)));

    let mut changed = saved.rebuild().unwrap();
    let a = changed.body_id(ids[0]).unwrap();
    changed
        .body_mut(a)
        .unwrap()
        .set_is_sensor(true, Activation::Activate)
        .unwrap();
    rebuild_grips(&mut changed, [left, right]);
    assert!(matches!(changed.finish(), Err(StateError::WorldChanged)));
    assert_eq!(snapshot(&mut live), before);
}

#[test]
fn native_swap_removal_preserves_impulses_and_constraint_ids() {
    let mut world = scene(4);
    let [a, b] = players(&mut world);
    let first = world
        .create_constraint(a, b, &PointConstraintSettings::default())
        .unwrap();
    let original = grab(&mut world, [a, b]);
    // Removing the first joint puts the right grip at native index 0, before the left.
    world.remove_constraint(first).unwrap();
    let last = world.create_constraint(a, b, &grip(0.0)).unwrap();
    world.remove_constraint(last).unwrap();
    walk(&mut world, b);
    step(&mut world, 4);
    let impulse = |world: &PhysicsWorld, id: Grip| {
        world
            .constraint(id)
            .unwrap()
            .total_lambda_position()
            .to_bits()
    };
    let impulses = original.map(|id| impulse(&world, id));
    assert_ne!(impulses[0], impulses[1]);

    let saved = world.save_checkpoint().unwrap();
    let mut build = saved.rebuild().unwrap();
    let [x, y] = [a, b].map(|id| build.body_id(id).unwrap());
    let grips = rebuild_grips(&mut build, original);
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(
        grips.map(ConstraintId::to_raw),
        original.map(ConstraintId::to_raw)
    );
    assert_eq!(grips.map(|id| impulse(&rebuilt, id)), impulses);
    replay(&mut world, &mut rebuilt);
    assert_eq!(
        world.create_constraint(a, b, &grip(0.0)).unwrap().to_raw(),
        rebuilt
            .create_constraint(x, y, &grip(0.0))
            .unwrap()
            .to_raw()
    );
}

#[test]
fn detached_slots_and_wrapped_sequences_survive_an_empty_checkpoint() {
    let shape = common::cube_shape();
    let settings = BodySettings::new_dynamic();
    let mut world =
        PhysicsWorld::new(WorldSettings::default().checkpoints(true).max_bodies(1)).unwrap();
    for _ in 0..255 {
        let id = world.create_body_detached(&shape, &settings).unwrap();
        world.destroy_body(id).unwrap();
    }
    let empty = world.save_checkpoint().unwrap();
    let id = world.create_body_detached(&shape, &settings).unwrap();
    assert_eq!(id.sequence(), 0);
    assert!(matches!(
        world.save_checkpoint(),
        Err(StateError::CheckpointUnavailable(_))
    ));
    world.add_body(id, Activation::Activate).unwrap();
    let occupied = world.save_checkpoint().unwrap();
    let mut other = empty.rebuild().unwrap().finish().unwrap();
    let other_id = other.create_body(&shape, &settings).unwrap();
    assert_eq!(other_id.to_raw(), id.to_raw());
    let build = occupied.rebuild().unwrap();
    assert_eq!(
        build.body_id(other_id),
        Err(BodyError::WrongWorld(other_id))
    );
    assert_eq!(
        empty.rebuild().unwrap().body_id(id),
        Err(BodyError::NotFound(id))
    );
    let fresh = build.body_id(id).unwrap();
    drop(world);
    drop(shape);
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(fresh.to_raw(), id.to_raw());
    replay(&mut other, &mut rebuilt);
}

#[test]
fn edited_bodies_block_new_checkpoints_until_removed() {
    let ordinary = PhysicsWorld::new(WorldSettings::default()).unwrap();
    assert!(matches!(
        ordinary.save_checkpoint(),
        Err(StateError::CheckpointUnavailable(_))
    ));
    let mut world = scene(1);
    let id = add_cube(&mut world, RVec3::ZERO);
    let saved = world.save_checkpoint().unwrap();
    world
        .body_mut(id)
        .unwrap()
        .set_motion_type(MotionType::Kinematic, Activation::Activate)
        .unwrap();
    assert!(matches!(
        world.save_checkpoint(),
        Err(StateError::CheckpointUnavailable(_))
    ));
    world.remove_body(id).unwrap();
    world.save_checkpoint().unwrap();
    let build = saved.rebuild().unwrap();
    let new_id = build.body_id(id).unwrap();
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(
        rebuilt.body(new_id).unwrap().motion_type(),
        MotionType::Dynamic
    );
    rebuilt
        .body_mut(new_id)
        .unwrap()
        .set_shape(&Shape::new_sphere(0.5).unwrap(), None, Activation::Activate)
        .unwrap();
    assert!(matches!(
        rebuilt.save_checkpoint(),
        Err(StateError::CheckpointUnavailable(_))
    ));
}

#[test]
fn reapply_friction_and_replay_pending_contact_invalidation() {
    struct Reject;
    impl ContactListener for Reject {
        fn contact_validate(&self, _: &ContactCandidate) -> ValidateResult {
            ValidateResult::RejectAllContactsForThisBodyPair
        }
    }
    let mut world = scene(1);
    add_floor(&mut world);
    let body = world
        .create_body(
            &common::cube_shape(),
            &BodySettings::new_dynamic()
                .position(RVec3::new(0.0, 0.5, 0.0))
                .allow_sleeping(false),
        )
        .unwrap();
    step(&mut world, 60);
    world.body_mut(body).unwrap().set_friction(0.8).unwrap();
    world.body_mut(body).unwrap().invalidate_contact_cache();
    let saved = world.save_checkpoint().unwrap();
    let mut build = saved.rebuild().unwrap();
    let new_id = build.body_id(body).unwrap();
    build.body_mut(new_id).unwrap().set_friction(0.8).unwrap();
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(rebuilt.body(new_id).unwrap().friction(), 0.8);
    for w in [&mut world, &mut rebuilt] {
        w.set_contact_listener(Some(std::sync::Arc::new(Reject)));
    }
    replay(&mut world, &mut rebuilt);
    assert!(rebuilt.body(new_id).unwrap().position().y < 0.0);
}

#[test]
fn every_joint_kind_rebuilds_with_the_same_settings() {
    fn check<S: ConstraintSettings>(settings: S) {
        let mut world = scene(1);
        let [a, b] = [0.0, 1.5].map(|x| add_cube(&mut world, RVec3::new(x, 1.0, 0.0)));
        let id = world.create_constraint(a, b, &settings).unwrap();
        walk(&mut world, b);
        step(&mut world, 4);
        let checkpoint = world.save_checkpoint().unwrap();
        let mut build = checkpoint.rebuild().unwrap();
        let fresh = build.create_constraint(id, &settings).unwrap();
        let mut rebuilt = build.finish().unwrap();
        assert_eq!(
            rebuilt
                .constraint(fresh)
                .unwrap()
                .bodies()
                .map(BodyId::to_raw),
            [a.to_raw(), b.to_raw()]
        );
        replay(&mut world, &mut rebuilt);
    }
    check(FixedConstraintSettings::default());
    check(PointConstraintSettings::default());
    check(grip(0.2));
    check(HingeConstraintSettings::default());
    check(SliderConstraintSettings::default());
    check(ConeConstraintSettings::default());
    check(SwingTwistConstraintSettings::default());
    check(SixDofConstraintSettings::default());
    check(GearConstraintSettings::default());
    check(RackAndPinionConstraintSettings::default());
    check(PulleyConstraintSettings::new(
        RVec3::new(0., 1., 0.),
        RVec3::new(0., 3., 0.),
        RVec3::new(1.5, 1., 0.),
        RVec3::new(1.5, 3., 0.),
    ));
    let points = [0., 1., 2.].map(|x| HermitePathPoint {
        position: Vec3::new(x, 0., 0.),
        tangent: Vec3::new(1., 0., 0.),
    });
    check(PathConstraintSettings::new(
        HermitePath::new(Vec3::new(0., 0., 1.), points.to_vec(), false).unwrap(),
    ));
}

// Both grab buttons stay down. Only the opponent's movement input is corrected.
#[test]
fn the_same_grab_input_misses_after_correcting_the_opponent() {
    fn attempt(world: &mut PhysicsWorld, [a, b]: [BodyId; 2]) {
        if world.body(b).unwrap().position().x - world.body(a).unwrap().position().x < 1.8 {
            grab(world, [a, b]);
        }
    }

    for distance in [1.3, 1.4, 1.5, 1.7] {
        let start = || {
            let mut world = scene(1);
            add_floor(&mut world);
            let ids = [0., distance].map(|x| add_cube(&mut world, RVec3::new(x, 0.51, 0.)));
            step(&mut world, 75);
            (world, ids)
        };
        let (mut reference, expected) = start();
        let (mut live, ids) = start();
        let saved = live.save_checkpoint().unwrap();
        step(&mut live, 9);
        attempt(&mut live, ids);
        step(&mut live, 1);
        assert_eq!(live.constraint_count(), 2);

        let build = saved.rebuild().unwrap();
        let fresh = ids.map(|id| build.body_id(id).unwrap());
        live = build.finish().unwrap();
        walk(&mut reference, expected[1]);
        walk(&mut live, fresh[1]);
        for tick in 1..=120 {
            if tick == 10 {
                attempt(&mut reference, expected);
                attempt(&mut live, fresh);
                assert_eq!(reference.constraint_count(), 0);
                assert_eq!(live.constraint_count(), 0);
            }
            step(&mut reference, 1);
            step(&mut live, 1);
            assert_eq!(
                snapshot(&mut reference),
                snapshot(&mut live),
                "distance {distance}, tick {tick}"
            );
        }
    }
}

#[test]
fn unsupported_objects_do_not_enter_the_checkpoint_stream() {
    fn refused(world: &PhysicsWorld) {
        assert!(matches!(
            world.save_checkpoint(),
            Err(StateError::CheckpointUnavailable(_))
        ));
    }

    let mut world = scene(1);
    let before = world.save_checkpoint().unwrap();
    let capsule = Shape::new_capsule(0.7, 0.4).unwrap();
    let character = world
        .create_character(
            &CharacterSettings::new(&capsule).inner_body(Some(InnerBody {
                shape: &capsule,
                object_layer: ObjectLayer::MOVING,
            })),
            RVec3::ZERO,
            Quat::IDENTITY,
        )
        .unwrap();
    refused(&world);
    world.remove_character(character).unwrap();
    refused(&world);

    let mut world = before.rebuild().unwrap().finish().unwrap();
    let ragdoll = world
        .create_ragdoll(
            &common::ragdoll::humanoid_settings(ObjectLayer::MOVING),
            Some(&common::ragdoll::bind_pose()),
            Activation::Activate,
        )
        .unwrap();
    refused(&world);
    world.remove_ragdoll(ragdoll).unwrap();
    refused(&world);

    let mut world = before.rebuild().unwrap().finish().unwrap();
    let cloth = common::soft_body::Cloth::new(3, 0.2).settings();
    let soft = world
        .create_soft_body(&cloth, &SoftBodySettings::default())
        .unwrap();
    refused(&world);
    world.remove_body(soft).unwrap();
    refused(&world);

    let mut world = before.rebuild().unwrap().finish().unwrap();
    let (_, vehicle) = common::vehicle::add_car_with(
        &mut world,
        &BodySettings::new_dynamic().mass(1500.0),
        VehicleCollisionTester::ray(ObjectLayer::MOVING),
    );
    refused(&world);
    world.remove_vehicle(vehicle).unwrap();
    world.save_checkpoint().unwrap();
}

#[test]
fn world_space_grip_on_an_offset_body_replays_exactly() {
    let mut world = PhysicsWorld::new(
        WorldSettings::default()
            .single_threaded()
            .checkpoints(true)
            .gravity(Vec3::ZERO),
    )
    .unwrap();
    let sphere = Shape::new_sphere(0.25).unwrap();
    let offset = Shape::new_offset_center_of_mass(&sphere, Vec3::new(0.07, 0.0, 0.0)).unwrap();
    let hand = world
        .create_body(
            &offset,
            &BodySettings::new_dynamic()
                .position(RVec3::new(-0.07, 0.0, 0.0))
                .linear_velocity(Vec3::new(1.0, 0.0, 0.0))
                .linear_damping(0.0),
        )
        .unwrap();
    let item = world
        .create_body(
            &sphere,
            &BodySettings::new_static().position(RVec3::new(2.0, 0.0, 0.0)),
        )
        .unwrap();
    step(&mut world, 1);
    let [p, q] = [hand, item].map(|id| world.body(id).unwrap().center_of_mass_position());
    let settings =
        DistanceConstraintSettings::new(p, q).range(DistanceRange::Range { min: 0.0, max: 2.0 });
    let grip = world.create_constraint(hand, item, &settings).unwrap();
    let local = world.constraint(grip).unwrap().local_settings();
    assert_eq!(
        local,
        DistanceConstraintSettings::new(RVec3::ZERO, RVec3::ZERO)
            .space(ConstraintSpace::LocalToBodyCom)
            .range(DistanceRange::Range { min: 0.0, max: 2.0 })
    );
    let checkpoint = world.save_checkpoint().unwrap();
    let initial = snapshot(&mut world);
    // Pull away so that the grip reaches its limit and must apply an impulse.
    let pull = |world: &mut PhysicsWorld, id| {
        world
            .body_mut(id)
            .unwrap()
            .set_linear_velocity(Vec3::new(-2.0, 0.0, 0.0))
            .unwrap();
    };
    pull(&mut world, hand);
    let mut taut = false;
    let expected: Vec<_> = (0..120)
        .map(|_| {
            step(&mut world, 1);
            taut |= world.constraint(grip).unwrap().total_lambda_position() != 0.0;
            snapshot(&mut world)
        })
        .collect();
    assert!(taut);
    world.remove_constraint(grip).unwrap();
    drop(world);

    // Reapplying the origin would change the centre of mass by one bit in f32.
    let mut build = checkpoint.rebuild().unwrap();
    let fresh = build.body_id(hand).unwrap();
    build.create_constraint(grip, &local).unwrap();
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(snapshot(&mut rebuilt), initial);
    pull(&mut rebuilt, fresh);
    for (tick, bits) in expected.into_iter().enumerate() {
        step(&mut rebuilt, 1);
        assert_eq!(snapshot(&mut rebuilt), bits, "tick {}", tick + 1);
    }
}

#[test]
fn local_grip_settings_keep_resolved_length_and_live_tuning() {
    let mut world = scene(1);
    let [a, b] = [0.0, 2.0].map(|x| add_cube(&mut world, RVec3::new(x, 3.0, 0.0)));
    let settings =
        DistanceConstraintSettings::new(RVec3::new(0.25, 3.0, 0.0), RVec3::new(1.875, 3.25, 0.0));
    let id = world.create_constraint(a, b, &settings).unwrap();
    let spring = SpringSettings::StiffnessAndDamping {
        stiffness: 500.0,
        damping: 2.0,
    };
    {
        let mut joint = world.constraint_mut(id).unwrap();
        joint.set_constraint_priority(7);
        joint.set_velocity_steps_override(4).unwrap();
        joint.set_position_steps_override(3).unwrap();
        joint.set_limits_spring(spring).unwrap();
    }
    let length = world.constraint(id).unwrap().min_distance();
    walk(&mut world, b);
    step(&mut world, 10);
    let local = world.constraint(id).unwrap().local_settings();
    assert_eq!(
        local,
        DistanceConstraintSettings::new(RVec3::new(0.25, 0.0, 0.0), RVec3::new(-0.125, 0.25, 0.0))
            .space(ConstraintSpace::LocalToBodyCom)
            .range(DistanceRange::Range {
                min: length,
                max: length
            })
            .limits_spring(spring)
            .constraint_priority(7)
            .velocity_steps_override(4)
            .position_steps_override(3)
    );
    let saved = world.save_checkpoint().unwrap();
    let mut build = saved.rebuild().unwrap();
    let fresh = build.create_constraint(id, &local).unwrap();
    let mut rebuilt = build.finish().unwrap();
    assert_eq!(rebuilt.constraint(fresh).unwrap().local_settings(), local);
    replay(&mut world, &mut rebuilt);
}

#[test]
fn vehicle_ids_continue_after_rebuilding_a_former_chassis() {
    let mut world = scene(1);
    let tester = || VehicleCollisionTester::ray(ObjectLayer::MOVING);
    let (chassis, first) = common::vehicle::add_car_with(
        &mut world,
        &BodySettings::new_dynamic().mass(1500.0),
        tester(),
    );
    world.remove_vehicle(first).unwrap();
    let saved = world.save_checkpoint().unwrap();
    let build = saved.rebuild().unwrap();
    let fresh = build.body_id(chassis).unwrap();
    let mut rebuilt = build.finish().unwrap();
    let settings = common::vehicle::car_settings(tester());
    let expected = world.create_wheeled_vehicle(chassis, &settings).unwrap();
    let actual = rebuilt.create_wheeled_vehicle(fresh, &settings).unwrap();
    assert_eq!(actual.to_raw(), expected.to_raw());
}

#[test]
fn an_optimized_batch_replays_after_reconstruction() {
    for workers in [1, 4] {
        let mut world = scene(workers);
        add_floor(&mut world);
        let cube = common::cube_shape();
        let ids: Vec<_> = common::stacks_scene()
            .into_iter()
            .map(|p| {
                world
                    .create_body_detached(&cube, &BodySettings::new_dynamic().position(p))
                    .unwrap()
            })
            .collect();
        world.add_bodies(&ids, Activation::Activate).unwrap();
        world.optimize_broad_phase();
        step(&mut world, 10);
        let saved = world.save_checkpoint().unwrap();
        let mut rebuilt = saved.rebuild().unwrap().finish().unwrap();
        replay(&mut world, &mut rebuilt);
    }
}
