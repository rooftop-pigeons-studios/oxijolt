//! Reconstruction is confined to a new world. A caller can configure its bodies and joints
//! but cannot substitute another system, step it or change its body id allocator.

mod bodies;
mod joints;

use std::fmt;
use std::sync::Arc;

pub(crate) use bodies::CheckpointBodies;
use joints::Joint;

use super::WorldState;
use crate::{
    AnyConstraintId, BodyError, BodyId, BodyMut, ConstraintError, ConstraintId, ConstraintKind,
    ConstraintMut, ConstraintSettings, PhysicsWorld, StateError, WorldError,
};

/// An opaque, in-memory rigid body checkpoint from [`PhysicsWorld::save_checkpoint`].
///
/// Holds a full state, the world's original settings, immutable rigid body creation settings
/// (including shape and collision group references), body allocation state and the identities
/// and native order of its constraints. It can outlive the world that saved it.
///
/// The caller keeps the constraint settings and any changes to configuration that [`WorldState`]
/// does not save. See [`Self::rebuild`].
#[derive(Clone)]
pub struct WorldCheckpoint {
    state: WorldState,
    bodies: Arc<CheckpointBodies>,
    joints: Vec<Joint>,
    order: Vec<u32>,
    next_constraint_id: u32,
    next_vehicle_id: u32,
}

impl fmt::Debug for WorldCheckpoint {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("WorldCheckpoint")
            .field("state", &self.state)
            .finish_non_exhaustive()
    }
}

impl PhysicsWorld {
    /// Save the whole rigid body world for rollback across body and constraint creation and
    /// removal. Enable [`WorldSettings::checkpoints`](crate::WorldSettings::checkpoints) at
    /// world creation. Ordinary [`Self::restore_state`] still requires an unchanged world.
    ///
    /// # Errors
    /// [`StateError::CheckpointUnavailable`] if tracking is off, a character, ragdoll or soft
    /// body has been created, a vehicle is present, or a live body is
    /// detached or has changed shape, motion type or sensor flag. These restrictions apply at
    /// save time only. [`StateError::WorldChanged`] if the native constraint list disagrees
    /// with the registry.
    pub fn save_checkpoint(&self) -> Result<WorldCheckpoint, StateError> {
        let unavailable = StateError::CheckpointUnavailable;
        let bodies = self
            .checkpoint_bodies
            .as_ref()
            .ok_or(unavailable("enable checkpoints and use only rigid bodies"))?;
        if !bodies.matches(self) {
            return Err(unavailable(
                "a body is detached or its creation settings no longer apply",
            ));
        }
        if !self.vehicles.is_empty() {
            return Err(unavailable("vehicles cannot be rebuilt"));
        }
        Ok(WorldCheckpoint {
            bodies: Arc::clone(bodies),
            joints: self.joints().collect(),
            order: self.joint_order()?,
            next_constraint_id: self.next_constraint_id,
            next_vehicle_id: self.next_vehicle_id,
            state: self.save_state(),
        })
    }
}

impl WorldCheckpoint {
    /// Start a fresh world with the saved rigid bodies at their creation poses. Use
    /// [`WorldRebuild::body_id`] for fresh handles, recreate the surviving constraints in
    /// original creation order and reapply unsaved configuration before [`WorldRebuild::finish`].
    /// Listeners and events do not carry over. The checkpoint is reusable.
    ///
    /// # Errors
    /// Returns [`WorldError`] if world or body creation fails.
    pub fn rebuild(&self) -> Result<WorldRebuild<'_>, WorldError> {
        Ok(WorldRebuild {
            saved: self,
            world: self.bodies.rebuild()?,
        })
    }
}

/// A candidate world from [`WorldCheckpoint::rebuild`]. Dropping it abandons the attempt.
/// Only [`Self::finish`] can return the world.
#[derive(Debug)]
pub struct WorldRebuild<'a> {
    saved: &'a WorldCheckpoint,
    world: PhysicsWorld,
}

impl WorldRebuild<'_> {
    /// Map an id from the saving world to the new handle for the same index and sequence.
    ///
    /// # Errors
    /// [`BodyError::WrongWorld`] for another world, [`BodyError::NotFound`] if absent at save.
    pub fn body_id(&self, saved: BodyId) -> Result<BodyId, BodyError> {
        if Some(saved.world) != self.saved.state.world {
            return Err(BodyError::WrongWorld(saved));
        }
        let id = BodyId::new(saved.to_raw(), self.world.tag);
        self.world
            .contains_body(id)
            .then_some(id)
            .ok_or(BodyError::NotFound(saved))
    }

    /// Reapply configuration such as friction or a collision group using the rebuilt id.
    /// Changes to shape, motion type or sensor flag make [`Self::finish`] fail.
    ///
    /// # Errors
    /// As for [`PhysicsWorld::body_mut`].
    pub fn body_mut(&mut self, id: BodyId) -> Result<BodyMut<'_>, BodyError> {
        self.world.body_mut(id)
    }

    /// Recreate a saved constraint on its original endpoints. Supply the surviving ids in
    /// ascending creation order. The new typed handle keeps the original raw id. Couplings
    /// must use the rebuilt handles for the constraints they reference.
    ///
    /// For a distance joint use [`ConstraintRef::local_settings`](crate::ConstraintRef::local_settings)
    /// from the saving world. Reapplying a body's origin can round its centre of mass and
    /// change a world-space anchor. Other joints must reproduce the original local frames.
    /// [`Self::finish`] checks the resulting joints.
    ///
    /// # Errors
    /// [`ConstraintError::WrongWorld`] for a foreign id, [`ConstraintError::InvalidValue`]
    /// for an unexpected id or kind. Other errors are as for [`PhysicsWorld::create_constraint`].
    pub fn create_constraint<S: ConstraintSettings>(
        &mut self,
        saved: ConstraintId<S::Kind>,
        settings: &S,
    ) -> Result<ConstraintId<S::Kind>, ConstraintError> {
        let id = AnyConstraintId::from(saved);
        if Some(id.world) != self.saved.state.world {
            return Err(ConstraintError::WrongWorld(id));
        }
        let next = self
            .saved
            .joints
            .get(self.world.constraints.len())
            .filter(|joint| joint.raw == id.to_raw() && joint.kind == id.kind())
            .ok_or(ConstraintError::InvalidValue(
                "expected the next saved constraint in creation order",
            ))?;
        let [a, b] = next.bodies.map(|raw| BodyId::new(raw, self.world.tag));
        self.world.next_constraint_id = next.raw;
        self.world.create_constraint(a, b, settings)
    }

    /// Reapply configuration such as motor settings using a rebuilt constraint id.
    ///
    /// # Errors
    /// As for [`PhysicsWorld::constraint_mut`].
    pub fn constraint_mut<K: ConstraintKind>(
        &mut self,
        id: ConstraintId<K>,
    ) -> Result<ConstraintMut<'_, K>, ConstraintError> {
        self.world.constraint_mut(id)
    }

    /// Check the candidate, restore the simulation and return the new world. Handles obtained
    /// during this rebuild remain valid. Replace the live world and its handles together.
    ///
    /// # Errors
    /// [`StateError::WorldChanged`] before native restore if bodies, joint kinds, endpoints,
    /// references, local frames, path settings, pulley fixed points, distance ranges or order disagree.
    /// [`StateError::RestoreFailed`] if Jolt cannot read the stream. Either discards the candidate.
    pub fn finish(mut self) -> Result<PhysicsWorld, StateError> {
        let world = &mut self.world;
        if !world
            .checkpoint_bodies
            .as_ref()
            .is_some_and(|b| Arc::ptr_eq(b, &self.saved.bodies))
            || !self.saved.bodies.matches(world)
            || !world.joints().eq(self.saved.joints.iter().cloned())
        {
            return Err(StateError::WorldChanged);
        }
        world.restore_joint_order(&self.saved.order)?;
        world.next_constraint_id = self.saved.next_constraint_id;
        world.next_vehicle_id = self.saved.next_vehicle_id;
        let state = &self.saved.state;
        // SAFETY: save_checkpoint wrote a full stream of rigid bodies and registry joints.
        // Only the saved immutable recipes populated this system, with the original raw ids
        // and motion layouts. Structural setters detach the recipe table above. Joint types,
        // endpoints and frames match and restore_joint_order checked the native indices.
        if !unsafe { world.restore_jolt(&state.jolt) } {
            return Err(StateError::RestoreFailed);
        }
        world.pending_cache_invalidations = state.cache_invalidations.iter().copied().collect();
        Ok(self.world)
    }
}
