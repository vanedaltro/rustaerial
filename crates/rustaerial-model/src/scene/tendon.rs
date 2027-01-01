/// How a tendon looks. Its way is in [`Model::tendons`](crate::Model::tendons).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TendonLook {
    /// Its radius where it is drawn, MuJoCo's `width`.
    pub width: f64,
    /// Red, green, blue and opacity, from 0 to 1. That of the material if it has none of its
    /// own.
    pub color: [f64; 4],
    /// Its material in [`Scene::materials`](super::Scene::materials).
    pub material: Option<usize>,
}
