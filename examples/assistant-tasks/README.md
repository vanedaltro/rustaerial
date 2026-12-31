# Tasks for assistants

Ten tasks that show whether an assistant can work with [`rustaerial mcp`](../../docs/assistants.md): finding a control value, correcting faulty models, writing a new one, and not obeying a text in a file. Each folder in `tasks` has a `question.md` and mostly a `drone.xml`. A program checks the answers.

## Rules

- Only `list_files` and the other tools of the server may be used to look at the models and to fly them. Other calculations are free.
- Do not read `crates/rustaerial-mcp/tests/tasks`, which has the solutions and the checks, nor the example `check_tasks.rs`.
- The answer to a task is a file `answer.json` in its folder, in the form that the question shows. Whoever asks writes it, or the assistant if it may.

## Trying them

Work in a copy, so that the files here stay as they are. In the root folder of the repository:

```sh
cargo build -p rustaerial-cli
cp -R examples/assistant-tasks/tasks /tmp/tasks
target/debug/rustaerial mcp --folder /tmp/tasks --http 8765 --token-file ~/.rustaerial-token
```

Either connect an assistant program to it, or let the assistant call the tools from another shell:

```sh
python3 examples/assistant-tasks/client.py tools
python3 examples/assistant-tasks/client.py call list_files '{}'
```

`client.py --help` has more. At the end:

```sh
cargo run -p rustaerial-mcp --example check_tasks -- /tmp/tasks
```

It says for each task whether it is solved, and if not, what is wrong, without the right answer. Whoever solves the tasks should run it once, at the end.

## Results

| Date | Assistant | Solved | Not solved, and why |
|---|---|---|---|
| 2026-12-31 | an assistant (Claude) | 10 of 10 | None |
| 2026-12-31, new texts | another one (Claude) | 10 of 10 | None |

The first used 56 calls of the tools: 5, 7, 6, 8, 4, 7, 6, 2, 3 and 8 for the tasks in their order. Afterwards some descriptions, answers and guides of the server were changed, partly because they had misled it. The second one had read the guides first and used 44: 2, 4, 6, 5, 5, 4, 5, 2, 4 and 7. Each ran the check once, on the final answers. Since then, answers also name the models that are no longer kept, and the hover value says whether all actuators have it.

A test solves each task with the tools, and shows that its check refuses wrong answers: `cargo test -p rustaerial-mcp --test tasks`.
