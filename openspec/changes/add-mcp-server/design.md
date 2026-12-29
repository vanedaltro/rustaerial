# Design

## Context

The session layer already has the operations. What remains is to describe them well, keep answers short, and stay safe when text in a model file tries to give instructions.

## Goals / Non-Goals

**Goals:**

- An assistant can correct a faulty model from the error messages alone.

**Non-Goals:**

- An assistant inside the apps; running trainings of many hours; remote access.

## Decisions

- **Standard input and output by default.** HTTP is optional, on the local machine only, with a token.
- **Few tools with clear purposes:** `load_model`, `check_model`, `list_values`, `run`, `read_results`, `set_values`, `render_image`, `convert_model`; later `trim`, `linearize` and `import_cad`.
- **Runs return a summary and a handle.** Curves are fetched separately and thinned, because full data would fill an assistant's memory.
- **Files are limited to folders named at the start,** including files that a model includes.
- **Long runs report progress and can be cancelled.**

## Risks / Trade-offs

- [Assistants misread units] → every number carries its unit.
- [Text in models misleads the assistant] → text from files is returned as marked data.
