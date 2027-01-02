//! The profile of the steady wind. Its velocity is `air/wind`, a parameter of the options.

use rustaerial::model::air::ProfileSpec;

use crate::values::When::{Always, Never};
use crate::values::fields::{Field, Place, field};

pub(super) fn fields(profile: &mut ProfileSpec) -> Vec<Field<'_>> {
    let kind = match profile {
        ProfileSpec::Uniform => "uniform",
        ProfileSpec::Logarithmic { .. } => "logarithmic",
        ProfileSpec::Power { .. } => "power",
        ProfileSpec::Table { .. } => "table",
    };
    let mut fields = vec![field(
        "profile",
        "",
        Never,
        Place::Fixed(kind.into()),
        "How the steady wind changes with the height: uniform, logarithmic, power or table",
    )];
    let about_height = "Height above the ground at which the steady wind is `air/wind`";
    let (height, name, unit, number, description) = match profile {
        // The layers are in the file, and the wind at a rotor shows what they do.
        ProfileSpec::Uniform | ProfileSpec::Table { .. } => return fields,
        ProfileSpec::Logarithmic { height, roughness } => {
            let description = "Roughness length of the ground, below which there is no wind";
            (height, "roughness", "m", roughness, description)
        }
        ProfileSpec::Power { height, exponent } => {
            (height, "exponent", "1", exponent, "Exponent of the height in the steady wind")
        }
    };
    fields.push(field("reference_height", "m", Always, Place::Number(height), about_height));
    fields.push(field(name, unit, Always, Place::Number(number), description));
    fields
}
