//! The `compiler` settings of a model.

use crate::document::{Document, Element};
use crate::report::Report;
use crate::value::Layers;

/// How the numbers and file names of a model are meant. Every `compiler` element
/// counts for the whole model, wherever it stands, and later ones win.
#[allow(clippy::struct_excessive_bools, reason = "each is a setting of its own")]
#[derive(Clone, Debug)]
pub(crate) struct Settings {
    /// Whether angles are in degrees.
    pub degrees: bool,
    /// The axes of `euler`: small letters turn with the body, capitals do not.
    pub euler_axes: [char; 3],
    /// Whether a joint with a range is limited.
    pub automatic_limits: bool,
    /// The smallest mass and moment of inertia of a body.
    pub least_mass: f64,
    pub least_inertia: f64,
    /// Whether moments that no body can have are replaced by their mean.
    pub balance_inertia: bool,
    /// Which bodies get their mass from their shapes.
    pub mass_source: MassSource,
    /// The groups of the shapes that count for the mass, the first and the last.
    pub mass_groups: [i32; 2],
    /// The mass that all bodies together are scaled to, if it is above zero.
    pub total_mass: f64,
    /// Whether the frame of a body that flies freely is moved to its centre of
    /// mass, unless its joint says otherwise.
    pub aligns_free: bool,
    /// Whether shapes are fitted to the bounding box of a mesh, not to its
    /// inertia.
    pub fits_bounding_box: bool,
    /// Whether what is only visual is left out, and whether bodies without joints
    /// become part of the body around them.
    pub discards_visual: bool,
    pub fuses_static: bool,
    /// The folders of `meshdir` and `texturedir`, and whether the folders in the
    /// names of files are ignored.
    pub mesh_folder: String,
    pub texture_folder: String,
    pub ignores_folders: bool,
}

/// The values of `inertiafromgeom`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MassSource {
    /// `auto`: from the shapes, if a body has no `inertial`.
    InertialFirst,
    /// `true`: from the shapes, if they have mass.
    ShapesFirst,
    /// `false`
    InertialOnly,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            degrees: true,
            euler_axes: ['x', 'y', 'z'],
            automatic_limits: true,
            least_mass: 0.0,
            least_inertia: 0.0,
            balance_inertia: false,
            mass_source: MassSource::InertialFirst,
            mass_groups: [0, 5],
            total_mass: -1.0,
            aligns_free: false,
            fits_bounding_box: false,
            discards_visual: false,
            fuses_static: false,
            mesh_folder: String::new(),
            texture_folder: String::new(),
            ignores_folders: false,
        }
    }
}

impl Settings {
    pub(crate) fn read(document: &Document, report: &mut Report) -> Self {
        let mut settings = Self::default();
        for element in document.root().children_named("compiler") {
            settings.apply(element, report);
        }
        settings
    }

    fn apply(&mut self, element: Element<'_>, report: &mut Report) {
        let layers = Layers::only(element);
        let set = |setting: &mut bool, value: Option<bool>| *setting = value.unwrap_or(*setting);
        set(
            &mut self.degrees,
            layers.word("angle", &[("degree", true), ("radian", false)], report),
        );
        set(&mut self.automatic_limits, layers.boolean("autolimits", report));
        set(&mut self.balance_inertia, layers.boolean("balanceinertia", report));
        set(&mut self.ignores_folders, layers.boolean("strippath", report));
        set(&mut self.aligns_free, layers.boolean("alignfree", report));
        set(&mut self.fits_bounding_box, layers.boolean("fitaabb", report));
        set(&mut self.discards_visual, layers.boolean("discardvisual", report));
        set(&mut self.fuses_static, layers.boolean("fusestatic", report));
        let sources = [
            ("auto", MassSource::InertialFirst),
            ("true", MassSource::ShapesFirst),
            ("false", MassSource::InertialOnly),
        ];
        let source = layers.word("inertiafromgeom", &sources, report);
        self.mass_source = source.unwrap_or(self.mass_source);
        let groups = layers.integers("inertiagrouprange", report);
        self.mass_groups = groups.unwrap_or(self.mass_groups);
        self.total_mass = layers.number("settotalmass", report).unwrap_or(self.total_mass);
        self.least_mass = layers.number("boundmass", report).unwrap_or(self.least_mass);
        self.least_inertia = layers.number("boundinertia", report).unwrap_or(self.least_inertia);

        if layers.word("coordinate", &[("local", false), ("global", true)], report) == Some(true) {
            let text = "global coordinates are not supported, neither here nor in MuJoCo";
            report.error_at(element, "coordinate", text);
        }
        if let Some(axes) = element.value("eulerseq") {
            match <[char; 3]>::try_from(axes.chars().collect::<Vec<_>>()) {
                Ok(axes) if axes.iter().all(|axis| "xyzXYZ".contains(*axis)) => {
                    self.euler_axes = axes;
                }
                _ => {
                    let text = "attribute 'eulerseq' must be three of the letters x, y, z, X, Y, Z";
                    report.error_at(element, "eulerseq", text);
                }
            }
        }
        // In one element, `assetdir` is weaker than the other two.
        let both = element.value("assetdir");
        if let Some(folder) = element.value("meshdir").or(both) {
            folder.clone_into(&mut self.mesh_folder);
        }
        if let Some(folder) = element.value("texturedir").or(both) {
            folder.clone_into(&mut self.texture_folder);
        }
    }

    /// An angle of the file in radians.
    pub(crate) fn angle(&self, value: f64) -> f64 {
        if self.degrees { value.to_radians() } else { value }
    }
}
