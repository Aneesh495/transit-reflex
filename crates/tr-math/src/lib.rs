//! Deterministic 3D math, interval arithmetic, swept capsule geometry,
//! occlusion raycasting, and reproducible PRNG primitives for Transit Reflex.

pub mod clock;
pub mod geometry;
pub mod interval;
pub mod ray;
pub mod rng;
pub mod spatial;
pub mod vec;

pub use clock::{TickClock, DT_DEN, DT_NUM, DT_SECS};
pub use geometry::{swept_capsule_vs_aabb, Aabb3, Capsule3, SweptHit};
pub use interval::{Box3Interval, Interval};
pub use ray::{FrustumSensor, OcclusionResult, Ray3};
pub use rng::{derive_seed, Pcg64, SplitMix64};
pub use spatial::{
    capsule_vs_capsule_clearance, cosine_ease_interval, swept_capsule_vs_capsule, FrustumPlanes,
    LongitudinalBucket,
};
pub use vec::{Mat4, Vec2, Vec3};
