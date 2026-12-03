"""Validate the assembled FixedMathSharp GitHub Pages artifact before upload.

From the repository root, run this command after assembling the DocFX site
and coverage report.

    python3 .assets/scripts/check-pages.py artifacts/pages docs/site/guides

Pass the assembled site root first and the Markdown guide directory second.
The checker verifies required files, local link targets, and HTML anchors
without making network requests. It reports failures with a nonzero exit code.
"""

from html.parser import HTMLParser
from pathlib import Path
from sys import argv
from urllib.parse import unquote, urljoin, urlsplit


PUBLIC_ROOT = "https://mrdav30.github.io/FixedMathSharp/"
PUBLIC_SITE = urlsplit(PUBLIC_ROOT)


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.ids = set()
        self.links = set()
        self.feed(path.read_text(encoding="utf-8"))
        self.close()

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if attrs.get("id"):
            self.ids.add(attrs["id"])
        # Older HTML can define an anchor with a name instead of an id.
        if tag == "a" and attrs.get("name"):
            self.ids.add(attrs["name"])
        link = attrs.get("href") if tag in {"a", "link"} else attrs.get("src")
        if link:
            self.links.add(link)


def check_site(site, guides):
    guide_sources = list(guides.rglob("*.md"))
    if not guide_sources:
        raise SystemExit(f"No guide sources found in {guides}")

    required = {
        "index.html",
        "api/FixedMathSharp.html",
        "api/FixedMathSharp.Chronicler.html",
        "api/FixedMathSharp.Assertions.html",
        "assets/icon_128x128.png",
        "coverage/index.html",
        "coverage/Summary.json",
        "coverage/badge_branchcoverage.svg",
    }
    # Derive guide routes from their sources so new guides are checked automatically.
    required.update(
        (Path("guides") / source.relative_to(guides).with_suffix(".html")).as_posix()
        for source in guide_sources
    )
    problems = [
        f"Missing Pages file: {path}"
        for path in sorted(required)
        if not (site / path).is_file()
    ]

    pages = {path: Page(path) for path in site.rglob("*.html")}
    for path, page in pages.items():
        route = path.relative_to(site).as_posix()
        for link in sorted(page.links):
            authored = urlsplit(link)
            # Resolve links under the published project path as a browser would.
            url = urlsplit(urljoin(PUBLIC_ROOT + route, link))
            if url.netloc != PUBLIC_SITE.netloc or url.scheme not in {"http", "https"}:
                continue
            # Explicit URLs can target other sites on this host. Relative paths must stay here.
            if not url.path.startswith(PUBLIC_SITE.path):
                if not (authored.scheme or authored.netloc):
                    problems.append(f"{route} -> {link} (outside the Pages site)")
                continue

            target = (site / unquote(url.path[len(PUBLIC_SITE.path) :])).resolve()
            # Pages serves index.html for directory URLs such as coverage/.
            if target.is_dir():
                target /= "index.html"
            if not target.is_relative_to(site) or not target.is_file():
                problems.append(f"{route} -> {link} (missing file)")
            elif url.fragment and target in pages and unquote(url.fragment) not in pages[target].ids:
                problems.append(f"{route} -> {link} (missing anchor)")

    if problems:
        raise SystemExit("\n".join(sorted(problems)))
    print(f"Checked {len(pages)} rendered pages and {len(required)} required files.")


if __name__ == "__main__":
    check_site(Path(argv[1]).resolve(), Path(argv[2]))
