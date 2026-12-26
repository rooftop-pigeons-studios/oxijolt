//! The part of BodyManager that SaveState omits. Keep one record per live or free slot,
//! independent of how many times each slot has been reused.

use std::collections::BTreeMap;
use std::sync::Arc;

use oxijolt_sys::*;

use crate::body::CreationSettings;
use crate::{Activation, BodyId, BodySettings, PhysicsWorld, Shape, WorldError, WorldSettings};

/// Once used to create a body, these settings are immutable for their remaining lifetime.
struct Recipe(CreationSettings);

// SAFETY: Jolt's BodyCreationSettings owns RefConst references to the shape and group filter.
// Both support atomic reference counting and neither has thread affinity.
unsafe impl Send for Recipe {}
// SAFETY: BodyInterface::CreateBodyWithID takes const settings. CreationSettings::new supplies
// a finished shape, so GetShape reads mShapePtr and never cooks a shape or populates a cache.
// No setter is called on a Recipe.
unsafe impl Sync for Recipe {}

#[derive(Clone)]
pub(crate) struct CheckpointBodies {
    settings: WorldSettings,
    live: BTreeMap<u32, Arc<Recipe>>,
    /// Last raw id in each vacant slot, in destruction order (next allocation pops the last).
    free: Vec<u32>,
}

impl PhysicsWorld {
    pub(crate) fn track_body(&mut self, raw: u32, creation: CreationSettings) {
        if let Some(bodies) = &mut self.checkpoint_bodies {
            let bodies = Arc::make_mut(bodies);
            bodies.free.pop();
            bodies.live.insert(raw, Arc::new(Recipe(creation)));
        }
    }

    pub(crate) fn track_removal(&mut self, raw: u32) {
        if let Some(bodies) = &mut self.checkpoint_bodies {
            let bodies = Arc::make_mut(bodies);
            bodies.live.remove(&raw);
            bodies.free.push(raw);
        }
    }

    /// A structural edit makes the original creation settings unusable until this body goes.
    pub(crate) fn forget_creation_settings(&mut self, id: BodyId) {
        if let Some(bodies) = &mut self.checkpoint_bodies {
            Arc::make_mut(bodies).live.remove(&id.to_raw());
        }
    }
}

impl CheckpointBodies {
    pub(crate) fn new(settings: WorldSettings) -> Self {
        Self {
            settings,
            live: BTreeMap::new(),
            free: Vec::new(),
        }
    }

    pub(super) fn matches(&self, world: &PhysicsWorld) -> bool {
        self.live.len() == world.body_count() as usize
            && self
                .live
                .keys()
                .all(|&raw| world.contains_body(BodyId::new(raw, world.tag)))
    }

    pub(super) fn rebuild(self: &Arc<Self>) -> Result<PhysicsWorld, WorldError> {
        let mut world = PhysicsWorld::new(self.settings.clone())?;
        let interface = world.body_interface.as_ptr();

        // BodyManager::AddBodyWithCustomID sets the slot's sequence, even when it is zero
        // after wraparound. Populate every slot in index order to avoid a linear search of
        // the native free list for each id. Vacant slots need a body only until destruction;
        // none enters the broad phase or the saved state.
        let mut slots: Vec<_> = self
            .live
            .iter()
            .map(|(&raw, recipe)| (raw, &recipe.0))
            .collect();
        let placeholder;
        if !self.free.is_empty() {
            let sphere = Shape::new_sphere(0.5)
                .map_err(|_| WorldError::AllocationFailed("free slot shape"))?;
            placeholder = CreationSettings::new(&sphere, &BodySettings::new_static())
                .map_err(|_| WorldError::AllocationFailed("free slot settings"))?;
            slots.extend(self.free.iter().map(|&raw| (raw, &placeholder)));
        }
        slots.sort_unstable_by_key(|&(raw, _)| BodyId::new(raw, world.tag).index());
        for (raw, settings) in slots {
            // SAFETY: the world is fresh and exclusively borrowed. Each raw id was issued
            // by Jolt with the same capacity and each index occurs once. The immutable
            // settings were checked for these layers and own their shape and group filter.
            let body =
                unsafe { JPH_BodyInterface_CreateBodyWithID(interface, raw, settings.as_ptr()) };
            if body.is_null() {
                return Err(WorldError::AllocationFailed("checkpoint body"));
            }
        }
        for &raw in &self.free {
            // SAFETY: each was created detached above, once, and is never added.
            unsafe { JPH_BodyInterface_DestroyBody(interface, raw) };
        }
        for &raw in self.live.keys() {
            // SAFETY: each remaining id names a distinct detached body in this world. Jolt
            // restores activation from the checkpoint after all joints are in place.
            unsafe { JPH_BodyInterface_AddBody(interface, raw, Activation::DontActivate.to_jph()) };
        }
        world.checkpoint_bodies = Some(Arc::clone(self));
        Ok(world)
    }
}
