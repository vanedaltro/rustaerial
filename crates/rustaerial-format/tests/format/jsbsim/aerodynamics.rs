//! Functions, tables and the forces of the air. `conformance/references` compares what they
//! give with JSBSim.

use std::fmt::Write as _;

use rustaerial_format::{Loaded, Loader};
use rustaerial_model::aircraft::AeroAxis::{Drag, Lift, Pitch};
use rustaerial_model::aircraft::{AircraftSpec, Operation, View};

use super::aircraft;

fn load(aerodynamics: &str) -> AircraftSpec {
    let text = aircraft(&format!("<aerodynamics>{aerodynamics}</aerodynamics>"));
    let Loaded { builder, warnings, .. } = Loader::new().load_text(&text, "a.xml").unwrap();
    assert!(warnings.is_empty(), "{:?}", warnings.messages());
    builder.aircraft()[0].clone()
}

#[test]
fn a_function_without_an_axis_gives_a_value_but_no_force() {
    let aircraft = load(
        "<property>x</property>
        <function name='aero/own'><sum><p>x</p><value>3</value></sum></function>",
    );
    assert!(aircraft.properties.look_up("aero/own", &[]).is_some());
    assert_eq!(aircraft.aerodynamics.terms, []);
    assert_eq!(aircraft.aerodynamics.program.instructions.len(), 1);
}

#[test]
fn what_is_fixed_or_the_same_is_computed_once() {
    let aircraft = load(
        "<property>x</property>
        <function name='a'><product><v>2</v><cos><v>0</v></cos></product></function>
        <function name='b'><product><p>x</p><p>a</p></product></function>
        <function name='c'><sum><product><p>x</p><v>2</v></product><v>1</v></sum></function>
        <function name='d'><product><v>2</v><p>x</p></product></function>",
    );
    // Once `2 x`, and `+ 1`.
    assert_eq!(aircraft.aerodynamics.program.instructions.len(), 2);
    let value = |name: &str| aircraft.properties.look_up(name, &[]).unwrap();
    let same: [View; 2] = [value("b"), value("d")];
    assert_eq!(same[0].source, same[1].source);
}

#[test]
fn forces_come_before_torques_whatever_the_order_of_the_file() {
    let aircraft = load(
        "<axis name='PITCH'><function><p>aero/alpha-rad</p></function></axis>
        <axis name='LIFT'><function><p>aero/qbar-psf</p></function>
          <function apply_at_cg='true'><p>aero/beta-rad</p></function></axis>
        <axis name='DRAG'><function><p>aero/alpha-deg</p></function></axis>",
    );
    let terms = aircraft.aerodynamics.terms.iter();
    let found: Vec<_> = terms.map(|term| (term.axis, term.is_at_center)).collect();
    assert_eq!(found, [(Drag, false), (Lift, false), (Lift, true), (Pitch, false)]);
    // Drag, lift and lift at the centre each have a factor for the unit.
    assert_eq!(aircraft.aerodynamics.before_torques, 3);
}

/// A table with this many inputs, in which every number is 1.
fn table(inputs: usize) -> String {
    let mut data = "<tableData breakPoint='0'>  0 1\n 0 1 1\n 1 1 1</tableData>
        <tableData breakPoint='1'>  0 1\n 0 1 1\n 1 1 1</tableData>"
        .to_owned();
    for _ in 3..inputs {
        data = format!(
            "<tableData breakPoint='0'>{data}</tableData><tableData breakPoint='1'>{data}</tableData>"
        );
    }
    let mut table = String::from("<function name='t'><table>");
    for axis in 1..=inputs {
        write!(table, "<independentVar lookup='axis{axis}'>aero/alpha-rad</independentVar>")
            .unwrap();
    }
    table + &data + "</table></function>"
}

#[test]
fn tables_can_have_more_than_three_inputs_but_not_any_number() {
    for (inputs, tables) in [(3, 1), (4, 2), (6, 8)] {
        assert_eq!(load(&table(inputs)).tables.tables.len(), tables);
    }
    let text = aircraft(&format!("<aerodynamics>{}</aerodynamics>", table(9)));
    let error = Loader::new().load_text(&text, "a.xml").unwrap_err().to_string();
    assert!(error.contains("'axis9' is not a part of a table"), "{error}");
}

/// Each template uses the next one for two inputs, which would double the work every time.
#[test]
fn templates_cannot_ask_for_endless_work() {
    let count = 60;
    let mut text = "<property>x</property>".to_owned();
    for number in 0..count {
        let next = number + 1;
        write!(
            text,
            "<function name='t{number}' type='template'><sum><p apply='t{next}'>#</p>
            <p apply='t{next}'>#</p></sum></function>"
        )
        .unwrap();
    }
    write!(text, "<function name='t{count}' type='template'><p>#</p></function>").unwrap();
    let aircraft = load(&format!("{text}<function name='a'><p apply='t0'>x</p></function>"));
    assert_eq!(aircraft.aerodynamics.program.instructions.len(), count);

    // A large one for many inputs.
    let products = "<product><p>#</p><p>#</p></product>".repeat(2000);
    assert_too_much(&template_for(2000, &format!("<sum>{products}</sum>")));
    // Values and texts are work too.
    assert_too_much(&template_for(3000, &format!("<sum>{}</sum>", "<p>#</p>".repeat(3000))));
    let long = format!("<sum><p>#</p><v>{}1</v></sum>", "0".repeat(100_000));
    assert_too_much(&template_for(3000, &long));
}

fn assert_too_much(aerodynamics: &str) {
    let text = aircraft(&format!("<aerodynamics>{aerodynamics}</aerodynamics>"));
    let error = Loader::new().load_text(&text, "a.xml").unwrap_err();
    assert_eq!(error.report.messages().len(), 1, "{error}");
    assert!(error.to_string().contains("more than 100000 operations"), "{error}");
}

/// A template that is used for this many properties.
pub(crate) fn template_for(count: usize, content: &str) -> String {
    let mut text = format!("<function name='t' type='template'>{content}</function>");
    for number in 0..count {
        write!(
            text,
            "<property>x{number}</property><function name='f{number}'>
            <p apply='t'>x{number}</p></function>"
        )
        .unwrap();
    }
    text
}

#[test]
fn all_uses_of_a_template_share_its_tables() {
    let content = |table: &str| {
        let start = table.find("<table>").unwrap();
        let table = &table[start..table.len() - "</function>".len()];
        table.replacen("aero/alpha-rad", "#", 1)
    };
    for (inputs, tables) in [(2, 1), (3, 1), (5, 4)] {
        let rows = (0..50).map(|row| format!("{row} 1 2")).collect::<Vec<_>>().join("\n");
        let table = match inputs {
            2 => format!(
                "<function><table><independentVar lookup='row'>aero/alpha-rad</independentVar>
                <independentVar lookup='column'>aero/beta-rad</independentVar>
                <tableData>0 1\n{rows}</tableData></table></function>"
            ),
            _ => table(inputs),
        };
        let aircraft = load(&template_for(40, &content(&table)));
        assert_eq!(aircraft.tables.tables.len(), tables);
        let program = &aircraft.aerodynamics.program;
        let uses = |operation: &Operation| matches!(operation, Operation::Table(_));
        let count = program.instructions.iter().filter(|one| uses(&one.operation)).count();
        assert_eq!(count, 40 * tables);
    }
}

/// Looking at each folder of this name from its start would take hours.
#[test]
fn a_name_can_be_very_long() {
    let name = vec!["a"; 2_000_000].join("/");
    let text = aircraft(&format!(
        "<flight_control><channel name='c'><pure_gain name='g'><output>b/c</output></pure_gain>
        </channel></flight_control>
        <aerodynamics><function name='f'><p>{name}</p></function></aerodynamics>"
    ));
    let error = Loader::new().load_text(&text, "a.xml").unwrap_err().to_string();
    assert!(error.contains("which nothing defines"), "{}", &error[..300]);
}
