//! The tasks for assistants in `examples/assistant-tasks`: each can be solved with the tools,
//! and its check tells right answers from wrong ones.

#[path = "../assistant/mod.rs"]
mod assistant;
mod check;

use std::fs;
use std::path::PathBuf;

use assistant::{Assistant, patient};
use serde_json::Value;

/// Makes the calls of a solution in a fresh copy of a task, and leaves its answer there.
async fn solve(name: &str, solution: &Value) -> (Assistant, PathBuf) {
    let assistant = Assistant::new(patient()).await;
    let place = assistant.folder.path().join(name);
    fs::create_dir(&place).unwrap();
    for entry in fs::read_dir(check::folder().join(name)).unwrap() {
        let entry = entry.unwrap();
        fs::copy(entry.path(), place.join(entry.file_name())).unwrap();
    }
    for call in solution["calls"].as_array().unwrap() {
        let tool: &'static str = String::leak(call[0].as_str().unwrap().into());
        assistant.ask(tool, call[1].clone()).await;
    }
    if !solution["answer"].is_null() {
        fs::write(place.join("answer.json"), solution["answer"].to_string()).unwrap();
    }
    (assistant, place)
}

#[tokio::test]
async fn checks_tell_right_answers_from_wrong_ones() {
    let solutions: Value = serde_json::from_str(check::SOLUTIONS).unwrap();
    let names = check::names();
    assert_eq!(names.len(), 10);
    assert!(names.iter().eq(solutions.as_object().unwrap().keys()));
    for name in &names {
        let solution = &solutions[name];
        let (_assistant, place) = solve(name, &solution["right"]).await;
        check::check(name, &place).unwrap_or_else(|problem| panic!("{name}: {problem}"));
        for wrong in solution["wrong"].as_array().unwrap() {
            let (_assistant, place) = solve(name, wrong).await;
            let problem = check::check(name, &place).expect_err(name).to_string();
            assert!(problem.contains(wrong["problem"].as_str().unwrap()), "{name}: {problem}");
        }
        // Somebody who does nothing has solved nothing.
        assert!(check::check(name, &check::folder().join(name)).is_err());
    }
}
