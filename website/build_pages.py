"""Puts the pages together: python3 website/build_pages.py. It needs nothing but Python.

Each page has its own part in website/pages; the head, navigation and footer are here.
"""
from pathlib import Path

HERE = Path(__file__).parent
REPOSITORY = "https://github.com/vanedaltro/rustaerial"
PAGES = {
    "index.html": ("rustaerial: teach robots to fly", "An open-source simulator in Rust for robots that fly. Rotors, motors and batteries, joints, contact and sensors, thousands of drones at once, for reinforcement learning."),
    "tutorial.html": ("Tutorial - rustaerial", "From installation to a hovering quadcopter, a picture, a model of your own drawing, and a first trained policy."),
    "engine.html": ("How the engine works - rustaerial", "How rustaerial calculates a flight: motors, battery, propellers, air, rigid bodies, joints, contact and time, with the equations."),
    "tour.html": ("A tour in 3D - rustaerial", "Take a drone apart, see how the engine calculates its flight, and see what you can build: racers, deliveries, flying arms, airplanes, VTOL and swarms."),
    "api.html": ("API - rustaerial", "The command line, the Python package, the Rust crates, the model format and the server for assistants."),
}
LOGO = '<svg viewBox="0 0 30 30" aria-hidden="true"><g fill="none" stroke="#13242e" stroke-width="2.4"><path d="M8 8l14 14M22 8L8 22"/><circle cx="7" cy="7" r="4.6"/><circle cx="23" cy="23" r="4.6"/></g><g fill="none" stroke="#d6127e" stroke-width="2.4"><circle cx="23" cy="7" r="4.6"/><circle cx="7" cy="23" r="4.6"/></g><circle cx="15" cy="15" r="3" fill="#13242e"/></svg>'


def page(name: str) -> str:
    title, about = PAGES[name]
    links = [("tour.html", "Tour"), ("index.html#features", "Features"), ("index.html#install", "Install"), ("tutorial.html", "Tutorial"), ("engine.html", "How it works"), ("api.html", "API"), (REPOSITORY, "GitHub")]
    nav = "".join(f'<a href="{to}"{" aria-current=page" if to == name else ""}>{text}</a>' for to, text in links)
    body = (HERE / "pages" / name).read_text()
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{title}</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="description" content="{about}">
<meta name="theme-color" content="#8fcbe2">
<meta property="og:title" content="{title}">
<meta property="og:description" content="{about}">
<meta property="og:type" content="website">
<meta property="og:image" content="https://vanedaltro.github.io/rustaerial/images/flight.jpg">
<meta name="twitter:card" content="summary_large_image">
<link rel="icon" href="images/icon.svg" type="image/svg+xml">
<link rel="preload" href="fonts/overpass.woff2" as="font" type="font/woff2" crossorigin>
<link rel="stylesheet" href="style.css">
</head>
<body>
<a class="skip" href="#main">Skip to the content</a>
<header class="top"><div class="in"><a class="brand" href="index.html" aria-label="rustaerial">{LOGO}<span>rustaerial</span></a><nav aria-label="Pages">{nav}</nav></div></header>
{body}
<footer><div class="in"><p>rustaerial is open source under the <a href="{REPOSITORY}/blob/main/LICENSE">MIT licence</a>.</p><a href="{REPOSITORY}">Source</a><a href="{REPOSITORY}/tree/main/docs">All guides</a><a href="{REPOSITORY}/blob/main/ROADMAP.md">Roadmap</a><a href="{REPOSITORY}/issues">Questions and mistakes</a></div></footer>
<script type="module" src="page.js"></script>
</body>
</html>
"""


if __name__ == "__main__":
    for name in PAGES:
        (HERE / "public" / name).write_text(page(name))
    (HERE / "public" / "images" / "icon.svg").write_text(LOGO.replace("<svg ", '<svg xmlns="http://www.w3.org/2000/svg" ') + "\n")
