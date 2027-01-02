"""Checks the website: python3 website/check.py [folder with the Rust documentation]

- The pages in `public` are those that build_pages.py makes.
- Every link to a place on the site, and every picture, script and style, exists.
- Every command that names its guide (`data-doc`) stands there word for word. Tests run the
  commands of those guides, so what the site shows is what was tried.
- Links into the repository lead to files that exist.
"""
import json
import re
import sys
from html.parser import HTMLParser
from pathlib import Path

import build_pages

HERE = Path(__file__).parent
PUBLIC, ROOT = HERE / "public", HERE.parent
BLOB = re.compile(re.escape(build_pages.REPOSITORY) + r"/(?:blob|tree)/main/([^#]*)")


class Page(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.links: list[str] = []
        self.ids: list[str] = []
        self.quotes: list[tuple[str, str]] = []
        self.doc: str | None = None

    def handle_starttag(self, tag, attributes):
        given = dict(attributes)
        self.links += [given[k] for k in ("href", "src") if given.get(k)]
        if "id" in given:
            self.ids.append(given["id"])
        if tag == "img" and "alt" not in given:
            raise SystemExit(f"a picture without a description: {given}")
        if tag == "pre" and "data-doc" in given:
            self.doc = given["data-doc"]
            self.quotes.append((self.doc, ""))

    def handle_endtag(self, tag):
        if tag == "pre":
            self.doc = None

    def handle_data(self, data):
        if self.doc:
            doc, text = self.quotes[-1]
            self.quotes[-1] = (doc, text + data)


def main() -> int:
    wrong: list[str] = []
    rust = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    pages = {}
    for name in build_pages.PAGES:
        text = (PUBLIC / name).read_text()
        if text != build_pages.page(name):
            wrong.append(f"{name} is old: run python3 website/build_pages.py")
        pages[name] = Page()
        pages[name].feed(text)
    for name, page in pages.items():
        for twice in {i for i in page.ids if page.ids.count(i) > 1}:
            wrong.append(f"{name}: two elements have the id '{twice}'")
        for link in page.links:
            if inside := BLOB.match(link):
                if not (ROOT / inside[1]).exists():
                    wrong.append(f"{name}: the repository has no '{inside[1]}'")
            elif not link.startswith("https://"):
                file, _, place = link.partition("#")
                file = file or name
                if file.startswith("rust/"):
                    if rust and not (rust / file.removeprefix("rust/")).exists():
                        wrong.append(f"{name}: the Rust documentation has no '{file}'")
                elif not (PUBLIC / file).exists():
                    wrong.append(f"{name}: there is no '{file}'")
                elif place and place not in pages[file].ids:
                    wrong.append(f"{name}: '{file}' has no place '{place}'")
        for doc, text in page.quotes:
            for part in text.strip("\n").split("\n...\n"):
                if part not in (ROOT / doc).read_text():
                    wrong.append(f"{name}: not in {doc}: {part[:90]!r}")
    for file in sorted((PUBLIC / "data").glob("*.json")):
        data = json.loads(file.read_text())
        if "position_mm" in data:
            numbers = data["steps"] * data["vehicles"]
            if len(data["position_mm"]) != 3 * numbers or len(data["attitude_1e4"]) != 4 * numbers:
                wrong.append(f"{file.name} has a wrong number of places")
        if "positions_1e4" in data and len(data["positions_1e4"]) != data["steps"] * data["numbers"]:
            wrong.append(f"{file.name} has a wrong number of positions")
    print("\n".join(wrong) or f"{len(pages)} pages are right")
    return bool(wrong)


if __name__ == "__main__":
    sys.exit(main())
