# The website

<https://vanedaltro.github.io/rustaerial/>. `.github/workflows/website.yml` publishes it from `main`, together with the documentation of the Rust crates.

| Folder or file | What it has |
|---|---|
| `pages` | The text of each page |
| `public` | What is published. `build_pages.py` writes the HTML files there; the rest is made by hand or recorded |
| `record` | What records the flights, the terminal app and the numbers of the page about the engine. `tour.py` records four flights of the 3D tour; the others are those of the front page |
| `check.py` | Looks for broken links, and for commands that differ from the guides in `docs`, which tests run |

After a change to `pages`:

```sh
python3 website/build_pages.py
python3 website/check.py
python3 -m http.server --directory website/public
```

Numbers on the pages come from `docs/benchmarks.md` and `docs/learning.md`. When these change, or the roadmap does, change the pages too.
