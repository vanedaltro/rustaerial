#!/usr/bin/env python3
"""Calls the tools of a running `rustaerial mcp --http` from a shell.

It needs only the standard library of Python 3.9 or later. Start the server first:

    rustaerial mcp --folder models --http 8765 --token-file ~/.rustaerial-token

Then, in another shell:

    python3 client.py tools
    python3 client.py tools run
    python3 client.py call load_model '{"file": "drone.xml"}'
    python3 client.py call write_model_file - < arguments.json
    python3 client.py call render_image '{"model": "model-1"}' --picture drone.png
    python3 client.py resources
    python3 client.py read rustaerial://guides/first-model

It ends with 0, with 1 if a tool has refused the call, and with 2 if it could not be called.
Each call is on its own, but the server keeps loaded models and results between them.
"""

import argparse
import base64
import http.client
import json
import sys
import urllib.parse
from pathlib import Path

PROTOCOL = "2026-07-28"


class Problem(Exception):
    """The server cannot be used, or does not know what it was asked for."""


def ask(options, method, parameters, name=None):
    """Sends one request and returns its result. This protocol needs no greeting."""
    parameters["_meta"] = {
        "io.modelcontextprotocol/protocolVersion": PROTOCOL,
        "io.modelcontextprotocol/clientInfo": {"name": "rustaerial-client.py", "version": "1"},
        "io.modelcontextprotocol/clientCapabilities": {},
    }
    body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": parameters})
    try:
        token = Path(options.token_file).expanduser().read_text().strip()
    except OSError as error:
        raise Problem(f"the file with the token cannot be read: {error}") from None
    headers = {
        "Authorization": f"Bearer {token}",
        "Content-Type": "application/json",
        "Accept": "application/json, text/event-stream",
        "MCP-Protocol-Version": PROTOCOL,
        "Mcp-Method": method,
    }
    if name is not None:
        headers["Mcp-Name"] = name
    url = urllib.parse.urlsplit(options.url)
    if url.scheme != "http" or url.hostname not in ("127.0.0.1", "localhost"):
        raise Problem("the token is only sent to this computer: http://127.0.0.1:PORT/mcp")
    connection = http.client.HTTPConnection(url.hostname, url.port, timeout=300)
    try:
        connection.request("POST", url.path, body.encode(), headers)
        reply = connection.getresponse()
        text = reply.read().decode()
    except OSError as error:
        raise Problem(f"no server answers at {options.url}: {error}") from None
    finally:
        connection.close()
    # Either one message, or a stream of events, of which the last is the answer.
    if reply.getheader("Content-Type", "").startswith("text/event-stream"):
        lines = [line[5:].strip() for line in text.splitlines() if line.startswith("data:")]
        text = next((line for line in reversed(lines) if line), "")
    try:
        message = json.loads(text)
    except ValueError:
        raise Problem(f"the server says {reply.status}: {text}") from None
    if "error" in message:
        raise Problem(message["error"]["message"])
    return message["result"]


def show_tools(options):
    tools = ask(options, "tools/list", {})["tools"]
    if options.name is None:
        for tool in tools:
            print(f"{tool['name']}: {tool['description']}\n")
        print("`tools NAME` shows the arguments of one.")
        return
    tool = next((tool for tool in tools if tool["name"] == options.name), None)
    if tool is None:
        raise Problem(f"there is no tool '{options.name}'; `tools` shows all")
    print(tool["description"])
    print(json.dumps(tool["inputSchema"], indent=2, ensure_ascii=False))


def call(options):
    text = sys.stdin.read() if options.arguments == "-" else options.arguments
    try:
        arguments = json.loads(text)
    except ValueError as error:
        raise Problem(f"the arguments are no JSON: {error}") from None
    parameters = {"name": options.name, "arguments": arguments}
    result = ask(options, "tools/call", parameters, options.name)
    for part in result["content"]:
        if part["type"] == "text":
            print(part["text"])
        elif options.picture is not None:
            Path(options.picture).write_bytes(base64.b64decode(part["data"]))
            print(f"The picture is in {options.picture}.")
        else:
            print("There is a picture too: --picture FILE keeps it.")
    return 1 if result.get("isError") else 0


def show_resources(options):
    for resource in ask(options, "resources/list", {})["resources"]:
        print(f"{resource['uri']}: {resource['description']}")


def read(options):
    for part in ask(options, "resources/read", {"uri": options.uri}, options.uri)["contents"]:
        print(part["text"])


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--url", default="http://127.0.0.1:8765/mcp")
    parser.add_argument("--token-file", default="~/.rustaerial-token", metavar="PATH")
    commands = parser.add_subparsers(required=True, metavar="COMMAND")
    command = commands.add_parser("tools", help="show all tools, or the arguments of one")
    command.add_argument("name", nargs="?")
    command.set_defaults(run=show_tools)
    command = commands.add_parser("call", help="call a tool")
    command.add_argument("name")
    command.add_argument("arguments", nargs="?", default="{}", help="JSON, or - for the input")
    command.add_argument("--picture", metavar="FILE", help="where to write a picture")
    command.set_defaults(run=call)
    command = commands.add_parser("resources", help="show what can be read")
    command.set_defaults(run=show_resources)
    command = commands.add_parser("read", help="read a guide or the schema")
    command.add_argument("uri")
    command.set_defaults(run=read)
    options = parser.parse_args()
    # Windows would use an old alphabet when the output is not a terminal.
    sys.stdout.reconfigure(encoding="utf-8")
    try:
        return options.run(options) or 0
    except Problem as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
