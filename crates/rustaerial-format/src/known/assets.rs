//! `asset`.

use super::{Known, Status, attributes, other, quiet, reason, used};

pub(super) static ASSET: Known = Known::new("asset", Status::Used, &[]).with(&[
    &MESH_WITH_PLUGIN,
    &HFIELD,
    &other::SKIN,
    &TEXTURE,
    &MATERIAL_WITH_LAYERS,
    &MODEL,
]);

pub(super) const MESH: Known = Known::new(
    "mesh",
    Status::Used,
    &[
        used("name class content_type face facetexcoord file material normal refpos refquat texcoord \
             vertex",
        )
        .not_in_defaults(),
        attributes(Status::NotPlanned, "builtin").unless("none").not_in_defaults(),
        quiet("it only matters with `builtin`", "params").not_in_defaults(),
        quiet("edges that are flatter than 37 degrees are always smooth", "smoothnormal").not_in_defaults(),
        used("inertia scale maxhullvert"),
    ],
);
static MESH_WITH_PLUGIN: Known = MESH.with(&[&other::PLUGIN]);

static HFIELD: Known =
    Known::new("hfield", Status::Used, &[used("name content_type file nrow ncol size elevation")]);

pub(super) const TEXTURE: Known = Known::new(
    "texture",
    Status::Used,
    &[
        used("name class file fileback filedown filefront fileleft fileright fileup")
            .not_in_defaults(),
        used("content_type").not_in_defaults(),
        used(
            "builtin colorspace gridlayout gridsize height hflip mark markrgb nchannel random \
             rgb1 rgb2 type vflip width",
        ),
        quiet(reason::MUJOCO, "embed"),
    ],
);

pub(super) const MATERIAL: Known = Known::new(
    "material",
    Status::Used,
    &[
        used("name class").not_in_defaults(),
        used(
            "rgba emission metallic reflectance roughness shininess specular texrepeat texture \
             texuniform",
        ),
    ],
);
pub(super) static MATERIAL_WITH_LAYERS: Known = MATERIAL.with(&[&LAYER]);
pub(super) static LAYER: Known = Known::new("layer", Status::Used, &[used("role texture")]);

static MODEL: Known = Known::new("model", Status::Used, &[used("name file content_type")]);
