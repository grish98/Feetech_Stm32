"""Fails when a host test function is defined but never run, or run but never defined.

Unity runs only the functions a runner names in RUN_TEST, so a test left out of
its runner compiles, never executes and never fails.
"""
import pathlib
import re
import sys

# A string or character literal, or a comment. Literals come first, so comment markers inside them are left alone.
LITERAL_OR_COMMENT = r'"(?:\\.|[^"\\\n])*"' r"|'(?:\\.|[^'\\\n])*'" r"|//(?:\\\n|[^\n])*|/\*.*?\*/"
# A function definition named test_*, whatever its return type or specifiers.
DEFINITION = r"^[ \t]*(?:[A-Za-z_]\w*[\s*]+)+(test_\w+)\s*\([^;{}()]*\)\s*\{"
REGISTRATION = r"^\s*RUN_TEST\(\s*(test_\w+)\s*\)\s*;"


def without_comments(text: str) -> str:
    """Replaces each comment with a space, as the compiler does, keeping its line breaks."""
    def blank(found: re.Match[str]) -> str:
        token = found.group(0)
        return " " + "\n" * token.count("\n") if token.startswith("/") else token

    return re.sub(LITERAL_OR_COMMENT, blank, text, flags=re.DOTALL)


def main() -> int:
    tests_dir = pathlib.Path(__file__).resolve().parents[1] / "Tests"
    if not tests_dir.is_dir():
        print(f"ERROR: {tests_dir} is not a folder")
        return 1

    defined = {}
    registered = {}
    problems = []

    for path in sorted(tests_dir.glob("*.c")):
        text = without_comments(path.read_text(encoding="utf-8"))
        for name in re.findall(DEFINITION, text, re.MULTILINE):
            if name in defined:
                problems.append(f"{name} is defined in {defined[name]} and in {path.name}")
            defined[name] = path.name
        seen_here = set()
        for name in re.findall(REGISTRATION, text, re.MULTILINE):
            if name in seen_here:
                problems.append(f"{name} is registered twice in {path.name}")
            seen_here.add(name)
            registered.setdefault(name, path.name)

    for name in sorted(set(defined) - set(registered)):
        problems.append(f"{name} ({defined[name]}) is defined but no runner calls it")
    for name in sorted(set(registered) - set(defined)):
        problems.append(f"{name} ({registered[name]}) is registered but not defined")

    for line in problems:
        print(f"ERROR: {line}")
    print(f"{len(defined)} test functions defined, {len(registered)} registered, {len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
