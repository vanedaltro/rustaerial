use crate::compare;

#[test]
fn classes_and_includes_are_those_of_mujoco() {
    compare::folder("defaults");
}
