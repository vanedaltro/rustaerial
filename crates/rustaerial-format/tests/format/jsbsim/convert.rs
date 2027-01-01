//! Aircraft of JSBSim in our own format.

use std::fs;

use rustaerial_format::{Form, Loaded, Loader, Memory};
use rustaerial_model::scene::ShapeKind;

use super::{aircraft, folder_of_published, names_in};

/// Converts an aircraft in both forms, and compares the models and how they start.
fn convert(loader: &Loader<'_>, path: &str) -> Result<Loaded, String> {
    let original = loader.load_file(path).map_err(|error| error.to_string())?;
    let mut last = None;
    for form in [Form::Plain, Form::Portable] {
        let converted = loader.convert_aircraft(path, "new.xml", form);
        let (file, warnings) = converted.map_err(|error| error.to_string())?;
        if warnings.messages() != original.warnings.messages() {
            return Err("there are other warnings".into());
        }
        let new = loader.load_text(&file.text, "new.xml").map_err(|error| error.to_string())?;
        if new.model != original.model {
            return Err("the model is another one".into());
        }
        if new.scene.shapes != original.scene.shapes
            || new.scene.keyframes != original.scene.keyframes
        {
            return Err("it looks or starts in another way".into());
        }
        last = Some(new);
    }
    last.ok_or_else(|| "nothing was converted".into())
}

#[test]
fn numbers_and_files_of_all_sections_get_into_one_file() {
    let rest = "<aerodynamics file='air'><property value='0.3'>aero/share</property>
        <axis name='LIFT'><function name='aero/lift'><sum><p>aero/share</p><p>aero/other</p>
        <p>inertia/pointmass-weight-lbs[1]</p></sum></function></axis></aerodynamics>
        <external_reactions file='outside'><property value='7'>own/number</property>
        </external_reactions>";
    let text = aircraft(rest).replace(
        "</mass_balance>",
        "<pointmass name='p'><weight>3</weight><location><x>5</x></location></pointmass>
        <pointmass name='q'><weight>4</weight><location><z>7</z></location></pointmass>
        </mass_balance>",
    );
    let text = text.replace("<ground_reactions/>", "<ground_reactions file='gear'/>");
    let memory = Memory::new()
        .with("a.xml", text)
        .with(
            "air.xml",
            "<aerodynamics><property value='1'>aero/share</property>
            <property value='2'>aero/other</property></aerodynamics>",
        )
        .with(
            "gear.xml",
            "<ground_reactions><contact type='BOGEY' name='w'><location><x>1</x><z>-9</z></location>
            <spring_coeff>100</spring_coeff><damping_coeff>9</damping_coeff><retractable>1</retractable>
            </contact></ground_reactions>",
        )
        .with(
            "outside.xml",
            "<external_reactions><property value='80'>external_reactions/push/magnitude</property>
            <force name='push' frame='BODY'><location><x>2</x></location>
            <direction><x>1</x></direction></force></external_reactions>",
        );
    let new = convert(&Loader::new().with_files(&memory), "a.xml").unwrap();
    assert!(new.warnings.is_empty(), "{:?}", new.warnings.messages());
    let aircraft = &new.builder.aircraft()[0];
    let start = |name: &str| {
        aircraft.properties.stored().iter().find(|stored| stored.name == name).unwrap().start
    };
    assert_eq!((start("aero/share"), start("aero/other"), start("own/number")), (0.3, 2.0, 7.0));
    assert!(matches!(new.scene.shapes[0].kind, ShapeKind::Plane { .. }));
}

/// Two in one model, with the mass and the shapes of a file of MuJoCo.
#[test]
fn an_aircraft_can_be_a_part_of_another_model() {
    let text = "<mujoco><worldbody><replicate count='2' offset='0 9 0'>
        <body name='a' pos='0 0 5'><freejoint/><geom size='1'/></body></replicate></worldbody>
        <aerial version='1'><aircraft name='plane' body='a' origin='1 0 0 m'>
        <metrics><wingarea unit='M2'>1</wingarea></metrics>
        <property value='0.2'>fcs/elevator-pos-rad</property>
        <property value='0.1'>fcs/rudder-angle</property>
        <property value='4' fixed='true'>my/size</property>
        <ground_reactions><contact type='STRUCTURE' name='skid'>
        <location unit='M'><x>1</x><y>0</y><z>-1</z></location></contact></ground_reactions>
        <aerodynamics><axis name='DRAG'><function><product><p>my/size</p><p>aero/qbar-psf</p>
        </product></function></axis></aerodynamics></aircraft></aerial></mujoco>";
    let loaded = Loader::new().load_text(text, "a.xml").unwrap();
    let names: Vec<_> = (0..2).map(|number| loaded.model.aircraft_name(number)).collect();
    assert_eq!(names, ["plane0", "plane1"]);
    for spec in loaded.builder.aircraft() {
        let starts: Vec<_> = spec.properties.stored().iter().map(|stored| stored.start).collect();
        assert!(starts.contains(&0.2) && starts.contains(&0.1), "{starts:?}");
        // Below the centre of the ball, which is where the origin is.
        let contact = spec.ground.contacts[0].place;
        let place = spec.properties.geometry().to_body(contact);
        assert_eq!(place.to_array(), [0.0, 0.0, -1.0]);
    }
}

/// See [`published_aircraft_have_no_mistakes_in_their_files`](super).
#[test]
fn published_aircraft_can_be_converted() {
    let Some(folder) = folder_of_published() else { return };
    let mut failures = Vec::new();
    let names = names_in(&folder);
    let mut count = 0;
    for name in &names {
        let path = folder.join(format!("aircraft/{name}/{name}.xml"));
        let mut starts = vec![None];
        for entry in fs::read_dir(path.parent().unwrap()).unwrap() {
            let start = entry.unwrap().path();
            let is_start =
                fs::read_to_string(&start).is_ok_and(|text| text.contains("<initialize"));
            if is_start && start.extension().is_some_and(|ending| ending == "xml") {
                starts.push(Some(start.file_stem().unwrap().to_str().unwrap().to_owned()));
            }
        }
        for start in starts {
            count += 1;
            let loader = start.iter().fold(Loader::new(), |loader, start| loader.with_start(start));
            if let Err(problem) = convert(&loader, path.to_str().unwrap()) {
                failures.push(format!("{name} from {start:?}: {problem}"));
            }
        }
    }
    println!("{} aircraft, {count} starts", names.len());
    assert!(failures.is_empty(), "{} fail\n{}", failures.len(), failures.join("\n"));
}
