//! Downbursts, wind fields and weather in the aerial block. `tests/mistakes/air_fields.txt` and
//! `air_weather.txt` have what is refused.

use std::cell::Cell;
use std::io;

use rustaerial_flight::{standard_atmosphere, weather_atmosphere};
use rustaerial_format::{Files, LoadError, Loaded, Loader, Memory};
use rustaerial_math::Vec3;
use rustaerial_model::air::{Axis, DownburstSpec, Weather};

const DRONE: &str = "<worldbody><body name='hull'><freejoint/>\
    <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body></worldbody>";

fn model(block: &str) -> String {
    format!("<mujoco><aerial version='1'>{block}</aerial>{DRONE}</mujoco>")
}

fn load(block: &str, wind: &str) -> Result<Loaded, LoadError> {
    let files = Memory::new().with("models/main.xml", model(block)).with("winds/a.csv", wind);
    Loader::new().with_files(&files).load_file("models/main.xml")
}

fn read(block: &str, wind: &str) -> Loaded {
    let loaded = load(block, wind).unwrap_or_else(|error| panic!("{block}: {error}"));
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    loaded
}

#[test]
fn a_downburst_has_its_values_and_a_usual_height() {
    let block = "<wind><downburst name='storm' position='1 2 3 m' radius='800 m' speed='90 km/h'/>\
        <downburst position='0 0 0' radius='1 m' speed='-2' height='3 m'/></wind>";
    let loaded = read(block, "");
    let first = DownburstSpec {
        name: "storm".into(),
        position: Vec3::new(1.0, 2.0, 3.0),
        radius: 800.0,
        speed: 25.0,
        height: 40.0,
    };
    let second = DownburstSpec { radius: 1.0, speed: -2.0, height: 3.0, ..Default::default() };
    assert_eq!(loaded.builder.air.downbursts, [first, second]);
    assert_eq!(loaded.model.air().downbursts.len(), 2);
}

#[test]
fn a_wind_field_comes_from_a_file_beside_the_model() {
    let wind = "# u grows with x\nx, z, u, w\n0, 0, 1, 0\n5, 0, 2, 0\n0, 10, 1, -1\n5, 10, 2, -1\n";
    let fields = "<wind><field name='gap' file='../winds/a.csv' position='100 0 0 m' factor='2' \
        outside='edge'/><field file='../winds/a.csv'/></wind>";
    let loaded = read(fields, wind);
    let [first, second] = &loaded.builder.air.fields[..] else { panic!("both are there") };
    assert_eq!((first.name.as_str(), first.factor, first.is_extended), ("gap", 2.0, true));
    assert_eq!((first.position, second.position), (Vec3::new(100.0, 0.0, 0.0), Vec3::ZERO));
    assert_eq!((second.factor, second.is_extended), (1.0, false));
    let [x, y, z] = first.grid.axes;
    assert_eq!(x, Axis { first: 0.0, step: 5.0, count: 2 });
    assert_eq!((y, z.count, z.step), (Axis::default(), 2, 10.0));
    assert_eq!(first.grid.velocities[3], Vec3::new(2.0, 0.0, -1.0));
    assert_eq!(loaded.model.air().numbers.len(), 2 * 4 * 3);

    let many = format!("<wind>{}</wind>", "<field file='../winds/a.csv'/>".repeat(17));
    let error = load(&many, wind).unwrap_err().to_string();
    assert!(error.contains("a model can have at most 16 wind fields"), "{error}");
}

/// Counts what is asked for, and refuses more than it has.
struct Small {
    files: Memory,
    left: Cell<u64>,
}

impl Files for Small {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        self.files.read(path)
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        let left = self.left.get().checked_sub(bytes);
        self.left.set(left.ok_or_else(|| io::Error::other("there is no room for it"))?);
        Ok(())
    }
}

#[test]
fn a_wind_field_asks_for_its_memory_first() {
    let rows: Vec<_> = (0..50_000).map(|x| format!("{x} 1")).collect();
    let files = Memory::new()
        .with("main.xml", model("<wind><field file='w.csv'/></wind>"))
        .with("w.csv", format!("x u\n{}", rows.join("\n")));
    let files = Small { files, left: Cell::new(8 << 20) };
    let error = Loader::new().with_files(&files).load_file("main.xml").unwrap_err().to_string();
    assert!(error.contains("main.xml:1:") && error.contains("there is no room for it"), "{error}");
    files.left.set(1 << 30);
    assert!(Loader::new().with_files(&files).load_file("main.xml").is_ok());
}

#[test]
fn a_weather_has_its_values_and_defaults() {
    let weather = |block: &str| read(block, "").builder.air.atmosphere.unwrap().weather;
    assert_eq!(weather("<atmosphere/>"), Weather::default());
    let loaded = read(
        "<atmosphere temperature_offset='20 K' graded_offset='-9 degF' sea_level_pressure='980 hPa' \
         pressure_gradient='1 -2 hPa/km'/>",
        "",
    );
    let spec = loaded.builder.air.atmosphere.unwrap();
    let Weather { temperature_offset, graded_offset, sea_level_pressure, vapor } = spec.weather;
    assert_eq!((temperature_offset, sea_level_pressure, vapor), (20.0, 98_000.0, 0.0));
    assert!((graded_offset + 5.0).abs() < 1e-14);
    let [x, y] = spec.pressure_gradient;
    assert!((x - 0.1).abs() < 1e-15 && (y + 0.2).abs() < 1e-15);
}

/// Half of the saturation by the Magnus formula at the altitude of the place, on a day that is
/// 5 K too warm.
#[test]
fn the_humidity_is_that_at_the_origin() {
    let place = "<place latitude='0' longitude='0' altitude='1000 m'/>";
    let loaded = read(&format!("<atmosphere humidity='0.5' temperature_offset='5 K'/>{place}"), "");
    let found = loaded.builder.air.atmosphere.unwrap().weather;
    let celsius = standard_atmosphere(1000.0_f64).temperature + 5.0 - 273.15;
    let pressure = weather_atmosphere(1000.0, Weather { vapor: 0.0, ..found }).pressure;
    let water = 0.5 * 611.2 * (17.62 * celsius / (243.12 + celsius)).exp();
    let expected = 18.016 / 28.9644 * water / (pressure - water);
    assert!((found.vapor / expected - 1.0).abs() < 1e-12, "{} {expected}", found.vapor);
}
