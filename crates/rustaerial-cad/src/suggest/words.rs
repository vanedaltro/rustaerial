//! What the names of parts say. Drone parts are drawn in many languages, so the words are
//! beginnings of words in several of them.

/// What a name can mean.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Meaning {
    Propeller,
    Motor,
    Battery,
    Camera,
    Gps,
    Imu,
    Barometer,
    Magnetometer,
    Rangefinder,
}

/// Beginnings of words that say what a part is. A word that ends with `!` must be whole.
const WORDS: [(Meaning, &[&str]); 9] = [
    (
        Meaning::Propeller,
        &[
            "propell",
            "prop!",
            "props!",
            "blade",
            "smig",
            "helice",
            "luftschraub",
            "elica!",
            "eliche!",
            "пропеллер",
            "桨",
            "螺旋桨",
            "プロペラ",
        ],
    ),
    (
        Meaning::Motor,
        &["motor", "bldc!", "engine", "moteur", "silnik", "двигател", "мотор", "电机", "モータ"],
    ),
    (
        Meaning::Battery,
        &["batter", "bateri", "akku", "accu!", "lipo", "liion", "аккумулятор", "电池", "バッテリ"],
    ),
    (Meaning::Camera, &["camera", "kamera", "cam!", "камера", "相机", "カメラ"]),
    (Meaning::Gps, &["gps", "gnss"]),
    (Meaning::Imu, &["imu!", "autopilot", "pixhawk", "fc!", "flightcontrol", "飞控"]),
    (Meaning::Barometer, &["baromet", "baro!", "bme!", "bmp!"]),
    (Meaning::Magnetometer, &["magnetomet", "compass", "kompas"]),
    (Meaning::Rangefinder, &["rangefinder", "lidar", "tof!", "sonar", "laserentfern"]),
];

/// Words for what holds, protects or connects something, and is not that thing itself.
const HELPERS: [&str; 58] = [
    "adapter",
    "arm!",
    "base!",
    "bolt",
    "bracket",
    "buchse",
    "cable",
    "cage",
    "case!",
    "clamp",
    "connector",
    "cover",
    "cradle",
    "dichtung",
    "duct",
    "entretoise",
    "frame",
    "guard",
    "halter",
    "holder",
    "horn",
    "housing",
    "hub!",
    "kabel",
    "klamr",
    "koly",
    "lead!",
    "lock",
    "mount",
    "mufk",
    "nakret",
    "nut!",
    "nuts!",
    "ogranicz",
    "oslon",
    "pad!",
    "pasek",
    "plate",
    "podklad",
    "policz",
    "protect",
    "ring!",
    "rzep",
    "schraub",
    "schutz",
    "screw",
    "servo",
    "shaft",
    "sleeve",
    "soporte",
    "spacer",
    "srub",
    "standoff",
    "strap",
    "suport",
    "support",
    "tray",
    "uchwyt",
];

/// Whether a part only holds, protects or connects something.
pub(super) fn helps(name: &str) -> bool {
    has(name, &HELPERS)
}

/// What a name says that the part is, if it says one of the known things.
pub(super) fn meaning(name: &str) -> Option<Meaning> {
    if helps(name) {
        return None;
    }
    let words = words(name);
    let is_known = |known: &&str| {
        // Languages without spaces between words.
        let has_words = known.is_ascii() || known.chars().all(|own| own < '\u{2e80}');
        words.iter().any(|word| begins(word, known) || !has_words && word.contains(*known))
    };
    if words.windows(2).any(|pair| pair[0] == "flight" && pair[1].starts_with("control")) {
        return Some(Meaning::Imu);
    }
    let found = WORDS.iter().find(|(_, known)| known.iter().any(is_known));
    found.map(|(meaning, _)| *meaning)
}

/// Whether one of the words of a name begins with one of these, or is it if that ends with
/// `!`.
pub(super) fn has(name: &str, known: &[&str]) -> bool {
    words(name).iter().any(|word| known.iter().any(|known| begins(word, known)))
}

fn begins(word: &str, known: &str) -> bool {
    match known.strip_suffix('!') {
        Some(whole) => word == whole,
        None => word.starts_with(known),
    }
}

/// Whether a name is that of a screw, a nut or the like.
pub(super) fn holds_others(name: &str) -> bool {
    has(
        name,
        &[
            "bolt",
            "entretoise",
            "locknut",
            "mufk",
            "nakret",
            "nut!",
            "nuts!",
            "plug",
            "rivet",
            "schraube",
            "screw",
            "spacer",
            "srub",
            "standoff",
            "tornillo",
            "vis!",
            "washer",
            "parafuso",
        ],
    )
}

/// A name with only small letters, numbers and `_`.
pub(super) fn plain_name(name: &str) -> String {
    let words = words(name).join("_");
    if words.is_empty() { "hinge".into() } else { words }
}

/// Whether a name is one that programs make up, such as "Body 1".
pub(super) fn says_nothing(name: &str) -> bool {
    let made_up = ["body", "component", "compound", "none", "part", "shape", "solid"];
    words(name).iter().all(|word| {
        made_up.contains(&&**word) || word.len() == 1 || word.chars().all(char::is_numeric)
    })
}

/// The words of a name in small letters without accents. Numbers are words of their own.
fn words(name: &str) -> Vec<String> {
    let mut words = vec![String::new()];
    let mut last = ' ';
    for letter in name.chars() {
        let starts = !letter.is_alphanumeric()
            || letter.is_numeric() != last.is_numeric()
            || letter.is_uppercase() && last.is_lowercase();
        if starts {
            words.push(String::new());
        }
        if let Some(word) = words.last_mut().filter(|_| letter.is_alphanumeric()) {
            word.extend(letter.to_lowercase().map(plain));
        }
        last = letter;
    }
    words.retain(|word| !word.is_empty());
    words
}

fn plain(letter: char) -> char {
    match letter {
        'à' | 'á' | 'â' | 'ã' | 'ä' | 'å' | 'ą' => 'a',
        'ç' | 'ć' | 'č' => 'c',
        'è' | 'é' | 'ê' | 'ë' | 'ę' | 'ě' => 'e',
        'ì' | 'í' | 'î' | 'ï' => 'i',
        'ł' => 'l',
        'ñ' | 'ń' => 'n',
        'ò' | 'ó' | 'ô' | 'õ' | 'ö' => 'o',
        'ś' | 'š' => 's',
        'ù' | 'ú' | 'û' | 'ü' => 'u',
        'ź' | 'ż' | 'ž' => 'z',
        _ => letter,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_in_many_languages() {
        let cases = [
            ("propeller front left", Some(Meaning::Propeller)),
            ("Śmigło 2512#3", Some(Meaning::Propeller)),
            ("Osłona śmigła", None),
            ("PropGuard_v2", None),
            ("Hélice 5x4", Some(Meaning::Propeller)),
            ("Luftschraube", Some(Meaning::Propeller)),
            ("螺旋桨左", Some(Meaning::Propeller)),
            ("proper fit", None),
            ("motor mount", None),
            ("MG90S Servo Motor v1:1", None),
            ("Silnik 1202.5#2", Some(Meaning::Motor)),
            ("Bateria 2S 650 mAh", Some(Meaning::Battery)),
            ("Pasek baterii#2", None),
            ("Kamera DJI O3", Some(Meaning::Camera)),
            ("cam_mount (1)", None),
            ("camshaft", None),
            ("GPS GM10 Mini V3", Some(Meaning::Gps)),
            ("bme280", Some(Meaning::Barometer)),
            ("Flight Controller", Some(Meaning::Imu)),
            ("Stos FC i ESC", Some(Meaning::Imu)),
            ("Part 1", None),
        ];
        for (name, expected) in cases {
            assert_eq!(meaning(name), expected, "{name}");
        }
    }
}
