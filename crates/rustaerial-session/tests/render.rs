//! Pictures of a session. What is in them is tested in `rustaerial-render` and `rustaerial-cli`.

#![cfg(feature = "render")]

use std::fs;
use std::path::Path;

use rustaerial_session::{LoadRequest, RenderRequest, Session, SessionError};

/// Textures have the same ending as pictures.
#[test]
fn a_picture_never_replaces_a_file_of_the_model() {
    let folder = tempfile::tempdir().unwrap();
    let texture = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../rustaerial-render/tests/data/scenes/letter.png");
    let [model, skin] = ["model.xml", "skin.png"].map(|name| folder.path().join(name));
    let before = fs::read(texture).unwrap();
    fs::write(&skin, &before).unwrap();
    let text = "<mujoco><asset><texture name='t' type='2d' file='skin.png'/>
                <material name='m' texture='t'/></asset>
                <worldbody><geom size='1' material='m'/></worldbody></mujoco>";
    fs::write(&model, text).unwrap();
    let session = Session::load(&LoadRequest::file(&model)).unwrap();
    // Also by another way to the same file.
    for path in [skin.clone(), folder.path().join(".").join("skin.png")] {
        let request = RenderRequest { overwrite: true, ..RenderRequest::file(&path) };
        let error = session.render(&request).unwrap_err();
        assert!(matches!(&error, SessionError::File { path: found, .. } if *found == path));
        assert!(error.to_string().contains("belongs to the model"), "{error}");
        assert_eq!(fs::read(&skin).unwrap(), before);
    }
}
