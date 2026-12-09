"""Collects every TODO/FIXME comment in the repository and writes them,
grouped by file and linked to the exact line, into a single tracking issue.

The issue is found by its label. It is created if missing, reopened if
someone closed it, and its body is replaced on every run.

Environment: GH_TOKEN, GITHUB_REPOSITORY, GITHUB_SHA (all set by Actions).
"""

import json
import os
import re
import subprocess
from collections import defaultdict

LABEL = "todo-tracker"
TITLE = "📝 TODO tracker"
# Matches the keyword as a whole word, then captures the rest of the line.
PATTERN = re.compile(r"\b(TODO|FIXME)\b[:\s-]*(.*)")
# Files that mention the keyword without being TODOs themselves.
EXCLUDED = (".github/todo-tracker/", ".github/workflows/todo-tracker.yml")
MAX_BODY = 65_000  # GitHub caps issue bodies at 65,536 characters.

REPO = os.environ["GITHUB_REPOSITORY"]
SHA = os.environ["GITHUB_SHA"]


def gh(*args, input=None):
    return subprocess.run(
        ["gh", *args], check=True, text=True, capture_output=True, input=input
    ).stdout


def find_todos():
    files = subprocess.run(
        ["git", "ls-files", "-z"], check=True, capture_output=True, text=True
    ).stdout.split("\0")
    todos = defaultdict(list)
    for path in filter(None, files):
        if path.startswith(EXCLUDED) or not os.path.isfile(path):
            continue
        try:
            with open(path, encoding="utf-8") as f:
                lines = f.readlines()
        except (UnicodeDecodeError, OSError):
            continue  # binary or unreadable
        for number, line in enumerate(lines, start=1):
            match = PATTERN.search(line)
            if match:
                text = match.group(2).strip().rstrip("*/").strip()
                todos[path].append((number, match.group(1), text))
    return todos


def escape(text):
    return text.replace("|", "\\|").replace("`", "'") or "_(no description)_"


def build_body(todos):
    total = sum(len(v) for v in todos.values())
    short_sha = SHA[:7]
    header = [
        "<!-- Generated automatically by .github/workflows/todo-tracker.yml. "
        "Manual edits will be overwritten. -->",
        f"**{total}** TODO/FIXME comment(s) in **{len(todos)}** file(s) "
        f"as of [`{short_sha}`](https://github.com/{REPO}/commit/{SHA}).",
        "",
        "> This issue is updated on every push to the default branch and is "
        "reopened automatically if closed. Fix the TODOs in code to shrink it.",
        "",
    ]
    if not todos:
        return "\n".join(header + ["🎉 No TODOs found!"])

    sections = []
    for path in sorted(todos):
        rows = [f"### [`{path}`](https://github.com/{REPO}/blob/{SHA}/{path})", ""]
        rows += ["| Line | Type | Comment |", "| ---: | :---: | --- |"]
        for number, kind, text in todos[path]:
            link = f"https://github.com/{REPO}/blob/{SHA}/{path}#L{number}"
            rows.append(f"| [{number}]({link}) | {kind} | {escape(text)} |")
        sections.append("\n".join(rows) + "\n")

    body = "\n".join(header)
    for i, section in enumerate(sections):
        if len(body) + len(section) > MAX_BODY - 200:
            body += f"\n⚠️ Truncated: {len(sections) - i} more file(s) not shown.\n"
            break
        body += "\n" + section
    return body


def main():
    body = build_body(find_todos())

    # Make sure the label exists (no-op if it already does).
    subprocess.run(
        ["gh", "label", "create", LABEL, "--repo", REPO, "--color", "FBCA04",
         "--description", "Auto-generated list of TODO comments"],
        capture_output=True,
    )

    issues = json.loads(gh(
        "issue", "list", "--repo", REPO, "--label", LABEL, "--state", "all",
        "--limit", "1", "--json", "number,state",
    ))

    if not issues:
        url = gh("issue", "create", "--repo", REPO, "--title", TITLE,
                 "--label", LABEL, "--body-file", "-", input=body).strip()
        print(f"Created {url}")
        return

    number, state = str(issues[0]["number"]), issues[0]["state"]
    if state != "OPEN":
        gh("issue", "reopen", number, "--repo", REPO)
        print(f"Reopened #{number}")
    gh("issue", "edit", number, "--repo", REPO, "--title", TITLE,
       "--body-file", "-", input=body)
    print(f"Updated #{number}")


if __name__ == "__main__":
    main()
