//! ConstraintManager::Remove fills a hole with the last constraint. Creation order alone
//! cannot tell which solver impulses belong to which constraint.

use std::collections::BTreeMap;
use std::sync::Arc;

use oxijolt_sys::*;

use crate::constraint::{pulley_settings, ConstraintEntry};
use crate::{BodyId, ConstraintType, PathConstraintSettings, PhysicsWorld, RVec3, StateError};

type Frame = [[u32; 3]; 4];

#[derive(Clone, PartialEq)]
pub(super) struct Joint {
    pub(super) raw: u32,
    pub(super) kind: ConstraintType,
    pub(super) bodies: [u32; 2],
    path: Option<Arc<PathConstraintSettings>>,
    references: [Option<u32>; 2],
    frames: [Frame; 2],
    fixed_points: Option<[RVec3; 2]>,
    distance: Option<[u32; 2]>,
}

impl Joint {
    fn read(raw: u32, entry: &ConstraintEntry) -> Self {
        let ptr = entry.constraint.as_ptr();
        // SAFETY: all registry entries are live TwoBodyConstraints. The world borrow excludes
        // writes. Both getters fill a local float matrix, for which zero is valid. The
        // kind-specific getters run only on the corresponding concrete constraint.
        unsafe {
            let mut frames: [JPH_Mat4; 2] = std::mem::zeroed();
            JPH_TwoBodyConstraint_GetConstraintToBody1Matrix(ptr.cast(), &mut frames[0]);
            JPH_TwoBodyConstraint_GetConstraintToBody2Matrix(ptr.cast(), &mut frames[1]);
            let fixed_points = (entry.kind == ConstraintType::Pulley).then(|| {
                let pulley = pulley_settings(ptr.cast());
                [pulley.fixedPoint1, pulley.fixedPoint2].map(RVec3::from_jph)
            });
            let distance = (entry.kind == ConstraintType::Distance).then(|| {
                [
                    JPH_DistanceConstraint_GetMinDistance(ptr.cast()).to_bits(),
                    JPH_DistanceConstraint_GetMaxDistance(ptr.cast()).to_bits(),
                ]
            });
            Self {
                raw,
                kind: entry.kind,
                bodies: entry.bodies.map(BodyId::to_raw),
                references: entry.references,
                path: entry.checkpoint_path.clone(),
                frames: frames.map(|m| m.column.map(|v| [v.x, v.y, v.z].map(f32::to_bits))),
                fixed_points,
                distance,
            }
        }
    }
}

impl PhysicsWorld {
    /// The same vector ConstraintManager::SaveState iterates. Pointer identity is used only
    /// within this borrow to look up a world id, never for ordering the simulation.
    pub(super) fn joint_order(&self) -> Result<Vec<u32>, StateError> {
        let count = self.jolt_constraint_count();
        if count as usize != self.constraints.len() {
            return Err(StateError::WorldChanged);
        }
        let mut ids: BTreeMap<_, _> = self
            .constraints
            .iter()
            .map(|(&raw, entry)| (entry.constraint.as_ptr().cast_const(), raw))
            .collect();
        let mut order = vec![std::ptr::null(); count as usize];
        if count != 0 {
            // SAFETY: the system is live and immutable for this call. GetConstraints copies
            // up to count borrowed pointers under the constraint mutex into count slots.
            unsafe {
                JPH_PhysicsSystem_GetConstraints(self.system.as_ptr(), order.as_mut_ptr(), count)
            };
        }
        order
            .into_iter()
            .map(|ptr| ids.remove(&ptr).ok_or(StateError::WorldChanged))
            .collect()
    }

    pub(super) fn joints(&self) -> impl Iterator<Item = Joint> + '_ {
        self.constraints
            .iter()
            .map(|(&raw, entry)| Joint::read(raw, entry))
    }

    /// Restore native indices after validating the entire registry in creation order.
    pub(super) fn restore_joint_order(&mut self, saved: &[u32]) -> Result<(), StateError> {
        if self.joint_order()? != saved {
            // SAFETY: saved is a permutation of the checked registry. Each live constraint
            // is removed once and added once. Its registry reference keeps it alive throughout.
            // Only the new, exclusively owned world is touched, before it has ever stepped.
            unsafe {
                for entry in self.constraints.values() {
                    JPH_PhysicsSystem_RemoveConstraint(
                        self.system.as_ptr(),
                        entry.constraint.as_ptr(),
                    );
                }
                for raw in saved {
                    JPH_PhysicsSystem_AddConstraint(
                        self.system.as_ptr(),
                        self.constraints[raw].constraint.as_ptr(),
                    );
                }
            }
            if self.joint_order()? != saved {
                return Err(StateError::WorldChanged);
            }
        }
        Ok(())
    }
}
