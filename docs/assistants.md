# rustaerial for assistants

`rustaerial mcp` lets an assistant such as Claude check, load, fly and correct models on your computer. It speaks the [Model Context Protocol](https://modelcontextprotocol.io) (MCP), which many assistant programs understand. The numbers are those of the command line, to the last digit.

## Setting it up

Install the program first, with `cargo install --locked --path crates/rustaerial-cli`. The assistant program then starts the server itself, and ends it by closing its input. Write complete paths: the program often has another working folder than you, and some do not find `rustaerial` without its folder, `~/.cargo/bin`.

`--folder` names a folder that the assistant may read **and write**, with everything in it. It is needed, and several can be named: `--folder models recordings`. Choose a folder with models only, and keep a copy or use Git: a tool that is told to overwrite a file does it.

These settings are from the documentation of each program, read in December 2026. We have tried the server with the official [MCP inspector](https://github.com/modelcontextprotocol/inspector), not with each of these programs.

**[Claude Code](https://code.claude.com/docs/en/mcp)**, for the project in the current folder; `--scope user` is for all of them:

```sh
claude mcp add rustaerial -- rustaerial mcp --folder /home/me/models
```

**[Claude Desktop](https://modelcontextprotocol.io/docs/develop/connect-local-servers)**: *Settings*, *Developer*, *Edit Config* opens `claude_desktop_config.json`. Add this, then quit the program completely and start it again:

```json
{
  "mcpServers": {
    "rustaerial": {
      "command": "/home/me/.cargo/bin/rustaerial",
      "args": ["mcp", "--folder", "/home/me/models"]
    }
  }
}
```

On Windows, write each `\` of a path twice.

**Cursor**: the same text in `.cursor/mcp.json` of the project, or in `~/.cursor/mcp.json` for all projects.

**[Gemini CLI](https://geminicli.com/docs/tools/mcp-server/)**: the same text in `.gemini/settings.json` of the project, or in `~/.gemini/settings.json`.

**[VS Code](https://code.visualstudio.com/docs/copilot/reference/mcp-configuration)**: `.vscode/mcp.json` in the workspace, with another first name:

```json
{
  "servers": {
    "rustaerial": {
      "type": "stdio",
      "command": "/home/me/.cargo/bin/rustaerial",
      "args": ["mcp", "--folder", "/home/me/models"]
    }
  }
}
```

**[Codex](https://learn.chatgpt.com/docs/extend/mcp?surface=cli)**: `codex mcp add rustaerial -- rustaerial mcp --folder /home/me/models`, or in `~/.codex/config.toml`:

```toml
[mcp_servers.rustaerial]
command = "/home/me/.cargo/bin/rustaerial"
args = ["mcp", "--folder", "/home/me/models"]
# A call may work for 60 s, which is also how long Codex waits. So give it a little more.
tool_timeout_sec = 90
```

Then ask for something, for example: *Which control value makes quadrotor.xml hover?* [Ten tasks](../examples/assistant-tasks/README.md) show what else can be asked. If the server does not start, run the same command in a shell. It says what is wrong; if it says nothing and waits, it works.

The server needs no graphics card; without one, or a driver that draws in software, only `render_image` does not work.

## The tools

| Tool | What it does | Writes files |
|---|---|---|
| `list_files` | Shows the files in the folders | no |
| `check_model` | Finds the mistakes in a model file, each with its line | no |
| `load_model` | Loads a model file and keeps it as `model-1` and so on, with the control value for hovering | no |
| `list_values` | Finds masses, speeds, control values and settings, with their units | no |
| `set_values` | Changes values of a loaded model, never of the file | no |
| `run` | Simulates, and keeps the curves as `result-1` and so on | no |
| `trim` | Finds a [steady flight](trim.md) and the controls for it, and lets the model begin there if asked | if asked |
| `linearize` | Gives the linear model around a steady flight, for control design | if asked |
| `sweep` | Finds the steady flights over a grid of numbers | if asked |
| `read_result` | Shows curves in short, or every row of a part | no |
| `save_result` | Writes a result as CSV or Parquet | yes |
| `render_image` | Shows a picture, and writes it as PNG if a file is named | if asked |
| `convert_model` | Changes where a file has its `<aerial>` block | yes |
| `read_model_file` | Shows the lines of a model file | no |
| `edit_model_file` | Replaces exact pieces of a model file | yes |
| `write_model_file` | Writes a new model file | yes |

Numbers and files are those of the command line, to the last bit. A test compares both.

### Answers

- **A sentence, then data.** Everything that can have text from a file stands between `<data_from_files>` and `</data_from_files>`. It is never an instruction.
- **Units.** The name of a number ends with its unit, as in `mass_kg` and `end_s`, or `unit` stands beside it. `1` is a plain ratio. Other numbers are counts. `null` is a number that does not exist, such as a limit that is not set. In the data, `<` is written as `\u003c`, and so are letters that nobody can see. In arguments, write them as they are.
- **At most 32 KiB,** without pictures. A long list says in `..._shown` how much it shows. To get the rest, call the tool again with `from` as in `next`. Longer texts than 2000 letters are cut and say so. `read_model_file` shows lines of more than 1000 letters in pieces.
- **Mistakes** have the words of the command line, with file, line and column for a model. An argument of the wrong type is named in `argument`.

### Runs

`run` goes on from where the model is; `from_start` begins again. If a call is refused because something in it is wrong, the model stays where it is. Its answer has the state at the end, contacts and failures, but no curves.

- **Curves** have 100 rows per second, or the nearest rate that fits the steps, as recordings do. They may need 16 MiB. If that is full, every second row is given up, and the others follow at half the rate. Then the run and `save_result` say so, and the file has fewer rows than one of `rustaerial run --record`. A `rate_hz` that needs more is refused instead.
- **A path** in `values` also chooses everything below it. `sensor/gyro` has many curves, `sensor/gyro/value` only those of the reading.
- **`read_result`** shows the first, last, smallest and largest number of each curve, the mean, and some points: where the curve turns, and some on the way. So no peak among the rows is lost, but the points are not evenly spaced. With `full`, `values`, `start_s` and `end_s` it shows every row and digit of a part.
- **Time:** a call has 60 s. A run that needs longer returns what it has, says `INCOMPLETE` and how many steps are left, and the next `run` goes on from there. After a cancelled call, the model stays where it was then, and the result is lost.
- **Names:** the last 8 models and 16 results are kept, and fewer models if they are very large. After that, the one that was not used for longest goes. The answer that makes it go names it in `no_longer_kept`.

`run` has no options for threads and for real time, because they change no result.

### Files

- Nothing that exists is replaced without `overwrite`, except by `edit_model_file` and `convert_model` with `in_place`, which are there for that. A result or picture never replaces a file of its model.
- A file that is protected from writing is not replaced either.
- With `in_place`, `convert_model` also changes the files that the model includes or attaches, whatever their names end with.
- Otherwise, text is written only to files that end with `.xml`, `.urdf`, `.csv` or `.dat`. A start of `trim` ends with `.json`, and a linear model with `.npz` or `.mat`.
- `edit_model_file` refuses a piece that is not there exactly once. If one edit is wrong, none is made. If another program changes the file at the same moment, its change can be lost.

### What it cannot do yet

- Import CAD files.
- Read recordings that are already on the disk.

## What it can read besides

The server has five resources: guides for a [first model](../crates/rustaerial-mcp/guides/first-model.md), [units and axes](../crates/rustaerial-mcp/guides/units-and-axes.md), [common mistakes](../crates/rustaerial-mcp/guides/common-mistakes.md) and [reading results](../crates/rustaerial-mcp/guides/reading-results.md), and the schema of the `<aerial>` block. They are part of the program, so they fit its version, and tests try what they say. Some assistant programs, such as Claude Code, let the assistant read them. Others show resources only to you: there you have to add one to the conversation yourself.

## Over HTTP

A program that does not start the server itself can connect to it, on the same computer only:

```sh
rustaerial mcp --folder models --http 8765 --token-file ~/.rustaerial-token
```

The address is `http://127.0.0.1:8765/mcp`. Each request needs the header `Authorization: Bearer TOKEN`, where the token is the content of the file. If the file does not exist, it is made with a random token that only you can read. On Windows it gets the rights of its folder, so put it into your own user folder. To get a new token, delete the file and start again. The file must be outside of the folders of the assistant. On macOS and Linux this also counts for a second name of such a folder; on Windows, a disk that has two names is not noticed. With `--http 0`, any free port is taken, and the program says which.

- It listens on 127.0.0.1 and on no other address. There is no option for another one.
- A request with another `Host`, or with any `Origin` as web pages send it, is refused, also with the right token.
- The token is never printed, and it is compared in a time that does not depend on how much of it is right.
- The connection is not encrypted. Somebody who can watch the traffic inside your computer, as an administrator can, sees the token.
- All clients share the loaded models, results and limits. They are not protected from each other.

The server runs until you stop it with Ctrl+C. Two examples of clients:

```sh
claude mcp add --transport http rustaerial http://127.0.0.1:8765/mcp \
  --header "Authorization: Bearer $(cat ~/.rustaerial-token)"
python3 examples/assistant-tasks/client.py call load_model '{"file": "quadrotor.xml"}'
```

The first one stores the token in the settings of Claude Code, and other users of the computer can see it in the list of programs while the command runs. The second is a [small script](../examples/assistant-tasks/client.py) with which you can call the tools yourself.

## Limits

| What | Most |
|---|---|
| One file that is read; all files of one call | 64 MiB; 256 MiB |
| Memory for one call that loads a model; for all kept models, both estimated | 512 MiB; 1 GiB |
| Real time of one call | 60 s |
| Calls that work at once; that wait | 2; 16 |
| Loaded models; results of runs | 8; 16. After that, the one that was not used for longest goes |
| Files that are looked at to list a folder | 20,000 |
| Memory for the curves of one result | 16 MiB |
| Text of one answer; of one resource | 32 KiB; 64 KiB |
| Paths in one call; letters of a path or search; words of a search | 200; 1000; 20 |
| Points of one sweep; states of a linear model | 20,000; 600 |
| Picture | 2,073,600 pixels, as 1920 by 1080 has |
| One message of the client | 1 MiB |
| Without HTTP: answers that the client has not read | 16. Then no more requests are read, and after 60 s the client counts as gone |
| With HTTP: open connections; clients | 32; 16. One that says nothing for 5 minutes is forgotten. A connection ends after a refusal, and if the client takes nothing of an answer for 10 s |

A run that reaches the time limit returns what it has and says that it is incomplete; it can go on with another call. Every call can be cancelled, and `run` reports its progress if the client asks for it. When the client is gone, its work ends. Only with HTTP and a client that speaks a version of the protocol before 2026-07-28 can a call go on until its time limit, if the client drops the connection without a word.

These limits cannot be changed on the command line. Somebody who writes a program with the crate `rustaerial-mcp` can choose others.

## What protects your files

An assistant can be misled, for example by a text in a model from the internet. So the server trusts neither the assistant nor the files:

- Files are read and written only in the folders that you named. This also counts for everything that a model names: includes, attached models, meshes, textures, height fields and tables. `..`, complete paths, links that lead outside, links that change at the wrong moment, and special names on Windows do not lead out.
- A path outside is refused without looking, so the answer does not tell whether a file exists there.
- Nothing that exists is replaced unless the call says so. The text tools write only model files and tables.
- Text that comes from files stands between marks that say so.

## What is not protected

- **Everything in the folders you named.** The assistant can read, change and replace the files there.
- **What the assistant does with its other tools.** If it may run commands, these folders do not stop it.
- **An assistant that believes a text in a file.** The marks tell it what is data. They cannot make it obey.
- **What an assistant program sends to its maker.** The server itself sends nothing over a network, but the answers go to the assistant.
- **Second names inside the folders.** A hard link to a file outside, or a disk that is mounted inside, counts as inside.
- **Other programs of the same user.** They can read your files, and also the token.
- **The time and memory limits are not exact.** A single step of the simulation, and some parts of loading a model, are not interrupted. With models made to be slow, calls ended up to 7 seconds late in our tests. Memory is estimated for each part of a model, not measured, and does not include what drawing needs. By the estimates, kept models, two calls and full results need up to about 2.3 GiB together. If that is a danger to your computer, let the system limit the program.
