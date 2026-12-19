#!/usr/bin/env python3
"""Checks commit subjects and branch names against the conventions in CONTRIBUTING.md.

Runs as a local git hook through pre-commit, see .pre-commit-config.yaml. The
allowed types, scopes, and branch prefixes are read from the tables in
CONTRIBUTING.md, so that document stays the single source of truth. The
patterns mirror the ones in check-conventions.js, which checks PR and issue
titles on GitHub. Keep both in sync.
"""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import NamedTuple

TITLE_PATTERN = re.compile(r"^(?P<type>[a-z]+)(?:\((?P<scope>[^()]*)\))?(?P<breaking>!)?: (?P<description>\S.*)$")
BRANCH_PATTERN = re.compile(r"^(?P<type>[a-z]+)/[a-z0-9]+(?:-[a-z0-9]+)*$")

# Subjects that git generates itself or that are squashed away before merging.
GENERATED_SUBJECT_PREFIXES = ("Merge ", 'Revert "', "fixup! ", "squash! ", "amend! ")

# Branches that are not feature branches and therefore have no type prefix.
UNCHECKED_BRANCHES = ("main",)

# Placeholders in suggested branch names. They are uppercase, so a name that
# still contains one fails the check again, and unlike <type> they do not
# break the shell when pasted unchanged.
TYPE_PLACEHOLDER = "TYPE"
DESCRIPTION_PLACEHOLDER = "DESCRIPTION"

GUIDE_HINT = "See CONTRIBUTING.md, section 'Titles and commit messages', for the conventions."


def git(*args: str) -> str:
    return subprocess.run(["git", *args], check=True, capture_output=True, text=True).stdout.strip()


def table_keys(doc: str, heading: str) -> list[str]:
    """Returns the backticked first-column values of the table below `### <heading>`."""
    start = re.search(rf"^### {heading}\s*$", doc, re.MULTILINE)
    if start is None:
        raise ValueError(f'CONTRIBUTING.md has no "### {heading}" section')
    rest = doc[start.end() :]
    end = re.search(r"^#{1,3} ", rest, re.MULTILINE)
    section = rest if end is None else rest[: end.start()]
    keys = re.findall(r"^\|\s*`([^`]+)`", section, re.MULTILINE)
    if not keys:
        raise ValueError(f'The "### {heading}" section in CONTRIBUTING.md has no table entries')
    return keys


class Conventions(NamedTuple):
    types: list[str]
    # The named scopes from the table. Package names are valid scopes as well.
    scopes: list[str]
    packages: list[str]
    # The commit types plus the extra branch prefixes.
    branch_prefixes: list[str]


def load_conventions(repo_root: Path) -> Conventions:
    doc = (repo_root / "CONTRIBUTING.md").read_text(encoding="utf8")
    files = git("-C", str(repo_root), "ls-tree", "-r", "--name-only", "HEAD").splitlines()
    packages = [Path(file).parent.name for file in files if Path(file).name == "package.xml"]
    types = table_keys(doc, "Types")
    return Conventions(
        types=types,
        scopes=table_keys(doc, "Scopes"),
        packages=packages,
        branch_prefixes=[*types, *table_keys(doc, "Branch prefixes")],
    )


def subject_of(message: str) -> str | None:
    """Returns the first line git would keep as the subject, or None for an empty message."""
    for line in message.splitlines():
        if line.strip() and not line.startswith("#"):
            return line.strip()
    return None


def check_subject(subject: str, types: list[str], scopes: list[str]) -> list[str]:
    match = TITLE_PATTERN.match(subject)
    if match is None:
        return [f"'{subject}' does not match '<type>(<scope>): <description>'."]
    problems = []
    if match["type"] not in types:
        problems.append(f"'{match['type']}' is not a known type.")
    if match["scope"] is not None and match["scope"] not in scopes:
        problems.append(
            f"'{match['scope']}' is not a known scope. Use a scope from CONTRIBUTING.md or a package name, "
            "or omit the scope for repository-wide changes."
        )
    return problems


def check_branch(branch: str, prefixes: list[str]) -> list[str]:
    match = BRANCH_PATTERN.match(branch)
    if match is None:
        return [f"'{branch}' does not match '<type>/<short-description>' in lowercase kebab-case."]
    if match["type"] not in prefixes:
        return [f"The branch prefix '{match['type']}/' is not a known prefix."]
    return []


def suggest_branch(branch: str, prefixes: list[str]) -> str:
    """Turns a branch name into a kebab-case name, keeping a recognizable type prefix."""
    prefix, _, rest = branch.partition("/")
    if rest and prefix.lower() in prefixes:
        prefix, branch = prefix.lower(), rest
    else:
        prefix = TYPE_PLACEHOLDER
    slug = re.sub(r"[^a-z0-9]+", "-", branch.lower()).strip("-")
    return f"{prefix}/{slug or DESCRIPTION_PLACEHOLDER}"


def report(title: str, problems: list[str], help_lines: list[str]) -> int:
    lines = [title, *(f"  - {problem}" for problem in problems), "", *help_lines, "", GUIDE_HINT]
    print("\n".join(lines), file=sys.stderr)
    return 1


def run_commit_msg(message_file: Path, conventions: Conventions) -> int:
    subject = subject_of(message_file.read_text(encoding="utf8"))
    if subject is None or subject.startswith(GENERATED_SUBJECT_PREFIXES):
        return 0
    problems = check_subject(subject, conventions.types, conventions.scopes + conventions.packages)
    if not problems:
        return 0
    return report(
        "The commit subject does not follow our conventions:",
        problems,
        [
            "Use '<type>(<scope>): <description>', for example:",
            "  fix(motion): stop head mover from assuming an offset camera",
            f"Types: {', '.join(conventions.types)}",
            f"Scopes: {', '.join(conventions.scopes)}, or a package name",
            "",
            "Your message was kept. Edit it and commit again with:",
            f"  git commit -e -F {message_file}",
        ],
    )


def run_branch(conventions: Conventions) -> int:
    prefixes = conventions.branch_prefixes
    # pre-commit sets the checkout type for post-checkout. 0 means files were
    # checked out instead of a branch, so the branch did not change.
    if os.environ.get("PRE_COMMIT_CHECKOUT_TYPE") == "0":
        return 0
    try:
        branch = git("symbolic-ref", "--short", "--quiet", "HEAD")
    except subprocess.CalledProcessError:
        return 0  # Detached HEAD, for example during a rebase.
    if branch in UNCHECKED_BRANCHES:
        return 0
    problems = check_branch(branch, prefixes)
    if not problems:
        return 0
    return report(
        f"The branch name '{branch}' does not follow our conventions:",
        problems,
        [
            "Name branches '<type>/<short-description>', for example 'fix/head-mover-camera-offset'.",
            f"Prefixes: {', '.join(prefixes)}",
            "",
            *rename_help(branch, suggest_branch(branch, prefixes), prefixes),
        ],
    )


def pushed_remote(branch: str) -> str | None:
    """Returns the remote the branch is pushed to under the same name, if any.

    A branch created from another remote branch, such as origin/main, tracks
    that branch, which does not mean that the branch itself was pushed.
    """
    try:
        remote = git("config", "--get", f"branch.{branch}.remote")
        merge = git("config", "--get", f"branch.{branch}.merge")
    except subprocess.CalledProcessError:
        return None
    return remote if merge == f"refs/heads/{branch}" else None


def branches_page(remote: str) -> str:
    """Returns the URL of the GitHub branches page of the remote, or a description of it."""
    try:
        url = git("remote", "get-url", remote)
    except subprocess.CalledProcessError:
        url = ""
    match = re.search(r"github\.com[:/](?P<repo>[^/]+/[^/]+?)(?:\.git)?/?$", url)
    return f"https://github.com/{match['repo']}/branches" if match else "the Branches page of the repository on GitHub"


def placeholder_help(new_name: str, prefixes: list[str]) -> list[str]:
    """Explains the placeholders left in a suggested branch name."""
    prefix, _, description = new_name.partition("/")
    example_description = "head-mover-offset"
    lines = []
    if description == DESCRIPTION_PLACEHOLDER:
        lines.append(
            f"Replace {DESCRIPTION_PLACEHOLDER} with a short kebab-case description, such as {example_description}."
        )
    else:
        example_description = description
    if prefix == TYPE_PLACEHOLDER:
        lines.append(
            f"Replace {TYPE_PLACEHOLDER} with one of the prefixes above, "
            f"for example {prefixes[0]}/{example_description}."
        )
    return lines


def rename_help(branch: str, new_name: str, prefixes: list[str]) -> list[str]:
    remote = pushed_remote(branch)
    if remote is None:
        return [
            "Rename the branch with:",
            f"  git branch -m {new_name}",
            *placeholder_help(new_name, prefixes),
            "If you already pushed it, rename it on GitHub's Branches page instead, so open pull requests follow it.",
        ]
    # Deleting the old branch on GitHub would close its pull request, while
    # renaming it there moves open pull requests to the new name.
    return [
        f"The branch is already pushed to '{remote}'. Rename it on GitHub, so open pull requests follow it:",
        f"  1. Open {branches_page(remote)}",
        f"  2. Find '{branch}', open its ... menu, and choose 'Rename branch'.",
        f"  3. Enter '{new_name}' and confirm.",
        *(f"     {line}" for line in placeholder_help(new_name, prefixes)),
        "Then update your local branch:",
        f"  git branch -m {new_name}",
        f"  git fetch {remote}",
        f"  git branch -u {remote}/{new_name}",
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    subcommands = parser.add_subparsers(dest="command", required=True)
    commit_msg = subcommands.add_parser("commit-msg", help="Check the subject of a commit message file.")
    commit_msg.add_argument("message_file", type=Path)
    branch = subcommands.add_parser("branch", help="Check the name of the current branch.")
    branch.add_argument("--warn-only", action="store_true", help="Report problems, but exit successfully.")
    args = parser.parse_args()

    conventions = load_conventions(Path(git("rev-parse", "--show-toplevel")))
    if args.command == "commit-msg":
        return run_commit_msg(args.message_file, conventions)
    status = run_branch(conventions)
    return 0 if args.warn_only else status


if __name__ == "__main__":
    sys.exit(main())
