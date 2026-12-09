#!/usr/bin/env python3
"""Automatic Semantic Versioning based on git tags.

The latest `vMAJOR.MINOR.PATCH` tag is the source of truth. Every commit is
auto-tagged by the post-commit hook. `VERSION` is generated for convenience
and is intentionally not tracked.

Usage:
    python3 tools/version.py current [--tag]
    python3 tools/version.py next [--bump auto|major|minor|patch] [--message-file FILE]
    python3 tools/version.py autotag
"""
import argparse
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VERSION_FILE = ROOT / "VERSION"
TAG_RE = re.compile(r"^v?(\d+)\.(\d+)\.(\d+)$")


def _git(*args):
    return subprocess.check_output(["git", "-C", str(ROOT)] + list(args),
                                   text=True, stderr=subprocess.DEVNULL).strip()


def parse_tag(text):
    match = TAG_RE.match(text.strip())
    return tuple(int(part) for part in match.groups()) if match else None


def latest_tag():
    try:
        tags = _git("tag", "--list", "v*", "--sort=-v:refname").splitlines()
    except Exception:
        return None
    for tag in tags:
        version = parse_tag(tag)
        if version:
            return version
    return None


def current_version():
    return latest_tag() or (0, 1, 0)


def fmt(version):
    return "%d.%d.%d" % version


def bump(version, part):
    major, minor, patch = version
    if part == "major":
        return major + 1, 0, 0
    if part == "minor":
        return major, minor + 1, 0
    return major, minor, patch + 1


def auto_part(message):
    if re.search(r"BREAKING[ -]CHANGE|^[A-Za-z]+(?:\([^)]+\))?!:", message,
                 re.MULTILINE | re.IGNORECASE):
        return "major"
    if re.match(r"^\s*(?:feat|feature)(?:\([^)]+\))?\s*:", message,
                re.IGNORECASE):
        return "minor"
    return "patch"


def read_message(path):
    if not path:
        return ""
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return ""


def tag_exists(tag):
    try:
        _git("rev-parse", "--verify", "refs/tags/" + tag)
        return True
    except Exception:
        return False


def autotag():
    try:
        head = _git("rev-parse", "HEAD")
    except Exception:
        return
    try:
        exact = _git("describe", "--tags", "--exact-match", head)
        if parse_tag(exact):
            VERSION_FILE.write_text(fmt(parse_tag(exact)) + "\n")
            print(exact)
            return
    except Exception:
        pass

    base = latest_tag()
    if base is None:
        nxt = (0, 1, 0)
    else:
        try:
            message = _git("log", "-1", "--format=%B", head)
        except Exception:
            message = ""
        part = os.environ.get("VERSION_BUMP", "auto")
        if part not in ("major", "minor", "patch"):
            part = auto_part(message)
        nxt = bump(base, part)

    tag = "v" + fmt(nxt)
    if not tag_exists(tag):
        try:
            subject = _git("log", "-1", "--format=%s", head)
        except Exception:
            subject = "Release " + fmt(nxt)
        _git("tag", "-a", tag, "-m", subject, head)
    VERSION_FILE.write_text(fmt(nxt) + "\n")
    print(tag)


def main():
    parser = argparse.ArgumentParser(description="Semantic version helper")
    sub = parser.add_subparsers(dest="command", required=True)

    p_current = sub.add_parser("current")
    p_current.add_argument("--tag", action="store_true")

    p_next = sub.add_parser("next")
    p_next.add_argument("--bump", choices=("auto", "major", "minor", "patch"),
                        default="auto")
    p_next.add_argument("--message-file", default="")

    sub.add_parser("autotag")

    args = parser.parse_args()

    if args.command == "current":
        version = fmt(current_version())
        print(("v" + version) if args.tag else version)
        return

    if args.command == "next":
        if args.bump == "auto":
            part = auto_part(read_message(args.message_file))
        else:
            part = args.bump
        print(fmt(bump(current_version(), part)))
        return

    if args.command == "autotag":
        autotag()
        return


if __name__ == "__main__":
    main()
