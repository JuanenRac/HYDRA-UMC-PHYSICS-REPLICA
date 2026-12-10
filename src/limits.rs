// =============================================================================
// HYDRA-UMC-PHYSICS-REPLICA - src/limits.rs
// Copyright (C) 2026 JuanenRac (Electro Hobby 3D) <electrohobby3d@gmail.com>
// GPL-3.0 - see LICENSE
// =============================================================================
//! Real joint-limit validation - the "Kinematic Validation" feature this
//! project's README already advertised before any of it existed in code.
//! A joint with no `<limit>` in the URDF (e.g. `continuous`, or a
//! `revolute`/`prismatic` whose author omitted it) is never flagged: v0
//! only checks limits it was actually given, honestly.

use std::collections::HashMap;

use crate::urdf::{Chain, JointType, Model};

/// The tolerance a position may exceed a limit by: absorbs the noise of
/// converting degrees to radians and back without letting a real overshoot by.
pub const LIMIT_TOLERANCE: f64 = 1e-9;

/// The moving joints whose position limits the URDF does not give. URDF
/// requires `<limit>` for a revolute or prismatic joint; without it nothing
/// can say a position is out of range, so a "checked" result for such a
/// joint would mean nothing.
pub fn joints_without_limits(chain: &Chain) -> Vec<String> {
    chain
        .joints
        .iter()
        .filter(|j| {
            matches!(j.joint_type, JointType::Revolute | JointType::Prismatic) && j.limit.is_none()
        })
        .map(|j| j.name.clone())
        .collect()
}

#[derive(Debug, Clone, PartialEq)]
pub struct LimitViolation {
    pub joint: String,
    pub value: f64,
    pub lower: f64,
    pub upper: f64,
}

pub fn validate_limits(chain: &Chain, positions: &HashMap<String, f64>) -> Vec<LimitViolation> {
    let mut violations = Vec::new();
    for joint in &chain.joints {
        let Some((lower, upper)) = joint.limit else {
            continue;
        };
        let Some(&value) = positions.get(&joint.name) else {
            continue;
        };
        // urdf.rs's own parser now rejects a non-finite or
        // inverted limit at parse time, but Joint's fields are public -
        // any other caller building a Chain directly (a test, a future
        // second source) could still hand this function a NaN/infinite
        // or inverted limit. Every IEEE-754 comparison against NaN is
        // false, so `value < lower || value > upper` alone would
        // silently report NO violation no matter what value is checked
        // against it - a corrupted limit must never look like "no
        // violation"; it fails safe as a violation instead.
        if !lower.is_finite() || !upper.is_finite() || lower > upper {
            violations.push(LimitViolation {
                joint: joint.name.clone(),
                value,
                lower,
                upper,
            });
            continue;
        }
        // a position that is not a number compares false with both limits: it is a violation, never "inside"
        if !value.is_finite() || value < lower - LIMIT_TOLERANCE || value > upper + LIMIT_TOLERANCE
        {
            violations.push(LimitViolation {
                joint: joint.name.clone(),
                value,
                lower,
                upper,
            });
        }
    }
    violations
}

/// Positions outside the soft limits of a `<safety_controller>`: still inside the hard `<limit>`, but where the controller of the robot
/// starts to push back, so a command there is a command the robot will not carry out the way it was given.
pub fn soft_limit_violations(
    model: &Model,
    positions: &HashMap<String, f64>,
) -> Vec<LimitViolation> {
    let mut violations = Vec::new();
    for (index, joint) in model.chain.joints.iter().enumerate() {
        let (Some(soft), Some(&value)) = (model.extras[index].soft, positions.get(&joint.name))
        else {
            continue;
        };
        if !value.is_finite()
            || value < soft.lower - LIMIT_TOLERANCE
            || value > soft.upper + LIMIT_TOLERANCE
        {
            violations.push(LimitViolation {
                joint: joint.name.clone(),
                value,
                lower: soft.lower,
                upper: soft.upper,
            });
        }
    }
    violations
}

/// A speed or an effort above what `<limit velocity>` or `<limit effort>` allows (the magnitude is what counts, not the sign).
#[derive(Debug, Clone, PartialEq)]
pub struct MagnitudeViolation {
    pub joint: String,
    pub value: f64,
    pub limit: f64,
}

fn magnitude_violations(
    model: &Model,
    values: &HashMap<String, f64>,
    limit_of: impl Fn(usize) -> Option<f64>,
) -> Vec<MagnitudeViolation> {
    let mut violations = Vec::new();
    for (index, joint) in model.chain.joints.iter().enumerate() {
        let (Some(limit), Some(&value)) = (limit_of(index), values.get(&joint.name)) else {
            continue;
        };
        // a value that is not a number never passes
        if !value.is_finite() || value.abs() > limit + LIMIT_TOLERANCE {
            violations.push(MagnitudeViolation {
                joint: joint.name.clone(),
                value,
                limit,
            });
        }
    }
    violations
}

/// The joints asked to move faster than their `<limit velocity>`.
pub fn velocity_violations(
    model: &Model,
    velocities: &HashMap<String, f64>,
) -> Vec<MagnitudeViolation> {
    magnitude_violations(model, velocities, |i| model.extras[i].velocity_limit)
}

/// The joints asked for more force or torque than their `<limit effort>`.
pub fn effort_violations(model: &Model, efforts: &HashMap<String, f64>) -> Vec<MagnitudeViolation> {
    magnitude_violations(model, efforts, |i| model.extras[i].effort_limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transform::{Mat4, Vec3};
    use crate::urdf::{Joint, JointType};

    fn joint_with_limit(name: &str, lower: f64, upper: f64) -> Joint {
        Joint {
            name: name.to_string(),
            joint_type: JointType::Revolute,
            origin: Mat4::identity(),
            axis: Vec3::new(0.0, 0.0, 1.0),
            limit: Some((lower, upper)),
        }
    }

    #[test]
    fn within_limits_is_not_a_violation() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 0.5);
        assert!(validate_limits(&chain, &positions).is_empty());
    }

    #[test]
    fn a_position_that_is_not_a_number_is_a_violation() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let positions = HashMap::from([("j1".to_string(), value)]);
            assert_eq!(validate_limits(&chain, &positions).len(), 1, "{value}");
        }
    }

    #[test]
    fn above_upper_is_a_violation() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 1.5);
        let violations = validate_limits(&chain, &positions);
        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].joint, "j1");
    }

    #[test]
    fn below_lower_is_a_violation() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), -1.5);
        assert_eq!(validate_limits(&chain, &positions).len(), 1);
    }

    #[test]
    fn joint_without_limit_is_never_flagged() {
        let chain = Chain {
            joints: vec![Joint {
                name: "j1".to_string(),
                joint_type: JointType::Continuous,
                origin: Mat4::identity(),
                axis: Vec3::new(0.0, 0.0, 1.0),
                limit: None,
            }],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 1000.0);
        assert!(validate_limits(&chain, &positions).is_empty());
    }

    #[test]
    fn boundary_values_are_not_violations() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 1.0);
        assert!(validate_limits(&chain, &positions).is_empty());
    }

    // urdf.rs's own parser now rejects a non-finite limit at parse
    // time, but Joint's fields are public - this defense-in-depth check
    // covers a Chain built directly (bypassing the parser entirely, as
    // this test itself does), the same real gap the review's probe
    // exercised. Every IEEE-754 comparison against NaN is false, so
    // `value < lower || value > upper` alone would otherwise report NO
    // violation no matter what value is checked - it must fail safe.
    #[test]
    fn a_nan_limit_is_always_a_violation_regardless_of_value() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", f64::NAN, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 0.0); // well within [−1, 1] if the limit were real
        let violations = validate_limits(&chain, &positions);
        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].joint, "j1");
    }

    #[test]
    fn an_inverted_limit_is_always_a_violation_regardless_of_value() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", 1.0, -1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 0.0);
        let violations = validate_limits(&chain, &positions);
        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].joint, "j1");
    }

    #[test]
    fn a_position_a_hair_past_the_limit_from_unit_conversion_is_not_a_violation() {
        let chain = Chain {
            joints: vec![joint_with_limit("j1", -1.0, 1.0)],
        };
        let mut positions = HashMap::new();
        positions.insert("j1".to_string(), 1.0 + 1e-12);
        assert!(validate_limits(&chain, &positions).is_empty());
        positions.insert("j1".to_string(), 1.0 + 1e-6);
        assert_eq!(validate_limits(&chain, &positions).len(), 1);
    }

    #[test]
    fn joints_that_need_a_limit_and_have_none_are_listed() {
        let chain = Chain {
            joints: vec![
                Joint {
                    limit: None,
                    ..joint_with_limit("revolute_no_limit", 0.0, 0.0)
                },
                Joint {
                    joint_type: JointType::Continuous,
                    limit: None,
                    ..joint_with_limit("continuous", 0.0, 0.0)
                },
                joint_with_limit("limited", -1.0, 1.0),
            ],
        };
        assert_eq!(
            joints_without_limits(&chain),
            vec!["revolute_no_limit".to_string()]
        );
    }
}
