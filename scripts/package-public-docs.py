"""Validate and bundle public Markdown for an installed release wheel."""

from __future__ import annotations

import argparse
import gzip
import io
import json
import re
import subprocess
import tarfile
from email.parser import BytesParser
from importlib.metadata import distribution
from pathlib import Path, PurePosixPath
from urllib.parse import unquote, urlsplit
from zipfile import ZipFile

from release_doc_content import COMPONENT, validate_and_generate

ROOT = Path(__file__).resolve().parents[1]
DIST = f"ringfour-{COMPONENT}"
SOURCE = ROOT / "public-docs" / COMPONENT
LINK = re.compile(r'(!?)\[[^\]\n]*\]\(([^\s)]+)(?: "[^"]*")?\)')


def wheel_version(wheel: Path) -> str:
    with ZipFile(wheel) as archive:
        metadata, = (name for name in archive.namelist() if name.endswith(".dist-info/METADATA"))
        headers = BytesParser().parsebytes(archive.read(metadata), headersonly=True)
    installed = distribution(DIST)
    if headers["Name"] != DIST or installed.version != headers["Version"]:
        raise ValueError(f"Expected the installed {DIST} release wheel")
    if Path(installed.locate_file("")).resolve().is_relative_to(ROOT):
        raise ValueError("Install the wheel in a virtual environment outside the checkout")
    return installed.version


def check_pages(pages: list[str], files: dict[str, bytes]) -> None:
    if not pages or pages[0] != "index" or len(set(pages)) != len(pages):
        raise ValueError("List each page once in meta.json, starting with index")
    if any(not re.fullmatch(r"[a-z][a-z-]*", page) for page in pages):
        raise ValueError("Invalid public docs page name")
    expected = {"meta.json", *(f"{name}.md" for name in pages)}
    if expected - files.keys() or any(name not in expected and not name.startswith("assets/") for name in files):
        raise ValueError("Public docs files do not match meta.json")
    for name in pages:
        body = files[f"{name}.md"].decode()
        frontmatter = re.match(r"\A---\n(.*?)\n---\n", body, re.DOTALL)
        if not frontmatter or any(not re.search(rf"^{key}:\s*\S", frontmatter[1], re.MULTILINE)
                                  for key in ("title", "description")):
            raise ValueError(f"{name}.md needs title and description frontmatter")
        for image, href in LINK.findall(body):
            target = urlsplit(href)
            if not image and target.scheme in {"https", "http", "mailto"}:
                continue
            path = PurePosixPath(unquote(target.path))
            if target.scheme or target.netloc or path.is_absolute() or ".." in path.parts:
                raise ValueError(f"Invalid public link in {name}.md: {href}")
            if target.path and (str(path) not in files or (image and not str(path).startswith("assets/"))):
                raise ValueError(f"Missing bundled link target in {name}.md: {href}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wheel", type=Path, required=True)
    parser.add_argument("--release-tag", required=True)
    parser.add_argument("--source-commit", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-clean-docs", action="store_true")
    args = parser.parse_args()
    version = wheel_version(args.wheel)
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    if args.release_tag != f"v{version}" or args.source_commit != head:
        raise ValueError("Release tag and source commit must match the installed wheel and checkout")
    if args.require_clean_docs:
        changes = subprocess.check_output(
            ["git", "status", "--porcelain", "--untracked-files=all", "--", "public-docs", "scripts"],
            cwd=ROOT, text=True,
        )
        if changes:
            raise ValueError(f"Documentation sources or packaging scripts have local changes:\n{changes}")
    paths = list(SOURCE.rglob("*"))
    if any(path.is_symlink() for path in paths):
        raise ValueError("Public docs cannot contain symlinks")
    files = {path.relative_to(SOURCE).as_posix(): path.read_bytes() for path in paths if path.is_file()}
    pages = json.loads(files["meta.json"])["pages"]
    generated = validate_and_generate(files)
    if files.keys() & generated.keys():
        raise ValueError("Generated pages must not overwrite authored files")
    files.update(generated)
    check_pages(pages, files)
    files["manifest.json"] = (json.dumps({
        "component": COMPONENT, "version": version,
        "release_tag": args.release_tag, "source_commit": head,
    }, indent=2) + "\n").encode()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("wb") as raw, gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as zipped:
        with tarfile.open(fileobj=zipped, mode="w") as archive:
            for name, body in sorted(files.items()):
                entry = tarfile.TarInfo(f"{DIST}-docs/{name}")
                entry.size = len(body)
                entry.mode = 0o644
                archive.addfile(entry, io.BytesIO(body))
    print(f"Packaged {len(pages)} {DIST} docs pages for {version} into {args.output.name}")


if __name__ == "__main__":
    main()
