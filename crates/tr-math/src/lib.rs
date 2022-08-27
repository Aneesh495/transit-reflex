//! Deterministic 3D math, interval arithmetic, swept capsule geometry,
//! occlusion raycasting, and reproducible PRNG primitives for Transit Reflex.

pub mod bspline_path;
pub mod bvh_broadphase;
pub mod clock;
pub mod geometry;
pub mod hypothesis_test;
pub mod interval;
pub mod kalman_smoother;
pub mod matrix_ops;
pub mod polyhedron;
pub mod polynomial_fit;
pub mod quat_camera;
pub mod ray;
pub mod rng;
pub mod spatial;
pub mod spline_collision;
pub mod stats;
pub mod vec;

pub use bspline_path::{ArcLengthSample, CorridorSpline, FrenetFrame};
pub use bvh_broadphase::{AabbBvh, BvhItem};
pub use clock::{TickClock, DT_DEN, DT_NUM, DT_SECS};
pub use geometry::{swept_capsule_vs_aabb, Aabb3, Capsule3, SweptHit};
pub use hypothesis_test::{
    benjamini_hochberg_fdr, kolmogorov_smirnov_two_sample, mann_whitney_u_test,
    KolmogorovSmirnovReport, MannWhitneyReport,
};
pub use interval::{Box3Interval, Interval};
pub use kalman_smoother::{
    rts_smooth_trajectory_3d, SmoothedKinematicsSample, SmootherTrajectoryReport,
};
pub use matrix_ops::MatrixF64;
pub use polyhedron::{cubic_hermite_vec3, sample_hermite_arc, Fixed32_32, FixedVec3, RampWedge3};
pub use polynomial_fit::{
    chebyshev_nodes, fit_polynomial_ridge, legendre_poly, richardson_derivative,
    simpson_quadrature, PolynomialFit,
};
pub use quat_camera::Quat;
pub use ray::{FrustumSensor, OcclusionResult, Ray3};
pub use rng::{derive_seed, Pcg64, SplitMix64};
pub use spatial::{
    capsule_vs_capsule_clearance, cosine_ease_interval, swept_capsule_vs_capsule, FrustumPlanes,
    LongitudinalBucket,
};
pub use spline_collision::{
    compute_curved_swept_clearance, max_corridor_curvature_rad, FrenetClearanceSample,
    FrenetCorridorEnvelope,
};
pub use stats::{
    paired_bootstrap_diff_ci, summarize_quantiles, BinomialConfidence, QuantileSummary,
    StreamingStats,
};
pub use vec::{Mat4, Vec2, Vec3};
