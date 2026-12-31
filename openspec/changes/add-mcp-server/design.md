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
- **Few tools with clear purposes:** `check_model`, `load_model`, `list_values`, `set_values`, `run`, `read_result`, `save_result`, `render_image` and `convert_model`. Four more are for files, because an assistant may have no other way to them: `list_files`, `read_model_file`, `edit_model_file` and `write_model_file`. `trim`, `linearize` and `import_cad` come later.
- **Runs return a summary and a handle.** Curves are fetched separately and thinned, because full data would fill an assistant's memory.
- **Files are limited to folders named at the start,** including files that a model includes.
- **Long runs report progress and can be cancelled.**
- **The server is a crate of its own, `rustaerial-mcp`,** and `rustaerial mcp` starts it. The other crates do not get an asynchronous runtime because of it.
- **The protocol comes from `rmcp`,** the official Rust SDK, without its macros: the server answers few requests, and the list of tools is a table that can be read. Only `server`, `transport-io` and, for HTTP, `transport-streamable-http-server` are on. It serves clients of the current protocol and of older ones.
- **Every file goes through one door.** `rustaerial-session` has the trait `Storage`, over the trait `Files` of the loader: models and what they name, results, pictures and converted models. The server cannot read recordings yet. The command line uses `Disk`, which allows what the system allows, so nothing changes there. The server uses `Guarded`, which first compares the path with the folders as a text, then opens it with `cap-std`, name by name from a handle of the folder. A check of the path followed by a normal open would lose against a link that changes in between.
- **A path outside is refused before the disk is asked,** so the answer does not tell whether the file exists. `..` is resolved in the text. Links are followed while they stay inside; links to complete paths are refused, also if they lead inside.
- **Answers are text in two parts:** a sentence of the server, then JSON between `<data_from_files>` and `</data_from_files>`. Inside, `<` and letters that nobody can see are written as numbers, so that no text can end the part early. There is no structured content beside it, because clients show an assistant both, and only one of them could be marked. Together they have at most 32 KiB; pictures come in addition.
- **Mistakes in arguments and models are results with `isError`,** not errors of the protocol, because assistants see only the first. The words are those of the command line.
- **Models are kept in memory under names such as `model-1`,** which the client gives with later calls, as the protocol recommends since it has no sessions. If there are too many, or all together need more than 1 GiB, the one that was not used for longest goes.
- **Work has threads of its own.** At most 2 calls work at once and 16 wait. Work asks at least every 100 ms whether it has to stop: after 60 s, after a cancellation, and when the client is gone. After standard input is closed, answers that are nearly ready have 5 s (a fixed time of `rmcp`), then everything is stopped, and at most 1 s later the program ends.
- **HTTP uses the protocol of `rmcp` over `hyper`,** with a gate of our own before it: the address 127.0.0.1 only, `Host`, no `Origin` at all, then the token, before any of the body is read. `rmcp` checks host and origin once more behind it. `Authorization` is taken away after the check, so nothing later can log it. Connections (32), clients (16), the lines before a request (32 KiB, 10 s) and bodies (1 MiB) are limited, because `rmcp` leaves the first three to the program. A refusal ends its connection, and so does a client that takes nothing of an answer for 10 s, because `hyper` would wait for ever. Otherwise, somebody without the token could keep all connections.
- **Without HTTP, requests are read only while fewer than 16 answers wait to be read.** `rmcp` starts a task for each request and keeps each answer, without a limit. A client that reads nothing for 60 s then counts as gone.
- **The token is in a file, never in an argument, an environment variable or an output.** Other users can see arguments, and output often ends in logs. The file is made with 32 random bytes and the rights 0600; one that others can read, or that is in a folder of the assistant, is refused. On macOS and Linux, folders are compared by their numbers on the disk too, because macOS shows every file a second time below `/System/Volumes/Data`.
- **Clients of older versions of the protocol need sessions** so that they can cancel a call over another connection. `rmcp` keeps them, and forgets one after 5 silent minutes. If such a client only drops its connection, its call goes on until its time limit.
- **Memory is asked for before it is taken.** The trait `Files` of the loader has `reserve(bytes)`, which allows everything unless somebody implements it. The loader calls it with estimates for XML, elements, meshes and their convex hulls, pictures, height fields, tables, keyframes, pairs of shapes and the state of all copies. The server allows 512 MiB for one call. An allocator that counts would be exact, but needs `unsafe`, and could only end the program. The same call is where a loading, a search and a change of values notice that they were cancelled or are out of time.
- **Changes at the start of a model are kept once for each value and copy,** so repeating them needs no more memory. What they need counts for the limit of all kept models. A list of changes is made completely or not at all, also together with the way back to the start.
- **Paths and searches have at most 1000 letters,** because they are compared with every value of the model.
- **Schema and guides are resources and part of the program.** The schema is written from the table that the reader follows. Tests make the calls of the guides, make their mistakes and compare the messages.
- **Ten tasks measure whether an assistant understands the tools.** They are in `examples/assistant-tasks`, with a script that calls the tools from a shell. The checks simulate what is right instead of storing it. They and the solutions are in another folder, so that nobody who solves the tasks meets them by accident.
- **`import_cad` comes later.** `rustaerial-cad` opens and writes its files itself and does not know `Storage` yet.

## Measured

On an Apple computer with macOS, release build, without and with the server, its tools and HTTP. The machine was in use, so the medians have some noise:

| | Without | With |
|---|---|---|
| Size of the program | 23.2 MB | 32.0 MB |
| `rustaerial --version`, median of 80 | 15.5 ms | 15.4 ms |
| `rustaerial check examples/quadrotor.xml`, median of 80 | 16.2 ms | 16.0 ms |

`cargo deny` accepts all new outside packages without a change.

For the memory limit, 28 models were loaded through the server, most of them with very many of one thing, such as 20,000 bodies, a million elements or a picture of 16,000 by 16,000 pixels. None took more than 394 MB. The estimates are high on purpose, so some large models are refused that would fit, for example a mesh with more than about 95,000 vertices if its volume comes from its convex hull. None of the 77 models in this repository is refused.

## Not protected

- A file outside that has a second name inside: a hard link, or a disk that is mounted there.
- What other programs of the same user do with the files, and what the assistant does with its other tools.
- A single step of a simulation, a convex hull and the last stage of building a model are not interrupted. With models made to be slow, calls ended up to 7 s after their limit.
- Memory is estimated and not measured. What drawing needs is not part of it. By the estimates, kept models (1 GiB), two calls (512 MiB each) and 16 full results (16 MiB each) need up to about 2.3 GiB together.
- The clients of one HTTP server share everything and are not protected from each other.
- The marks tell an assistant what is data. They cannot make it obey.

## Risks / Trade-offs

- [Assistants misread units] → every number carries its unit.
- [Text in models misleads the assistant] → text from files is returned as marked data.
