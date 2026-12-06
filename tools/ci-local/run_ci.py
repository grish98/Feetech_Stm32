"""Runs the jobs of .github/workflows/ci.yml in the container built from the Dockerfile beside this file.

The tree under test is a clone of the mounted repository at HEAD with the working tree's
uncommitted changes applied: what CI would check out if they were committed. Steps that only
prepare GitHub's runner are not run; the image must already hold what they install.
One more job, local-python-checks, is not in the workflow: Ruff and Pyright over the Python files.

Usage: docker run --rm -v <repository>:/repo:ro [-v <folder>:/out] feetech-ci-local [job ...]
"""
import itertools
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import textwrap
from typing import Any

import yaml

REPO = "/repo"
WORK = "/work"
LOGS = "/out"
WORKFLOW = ".github/workflows/ci.yml"
PYTHON_CHECKS = "local-python-checks"
EXPRESSION = r"(?s)\$\{\{.*?\}\}"  # (?s): an expression may run over several lines
MATRIX_VALUE = r"\$\{\{\s*matrix\.([\w-]+)\s*\}\}"


def clone_tree_under_test() -> pathlib.Path:
    tree = pathlib.Path(WORK, "tree")
    subprocess.run(["git", "clone", "--quiet", REPO, str(tree)], check=True)
    # autocrlf compares a CRLF working tree as the LF content a commit would hold.
    host = ["git", "-C", REPO, "-c", "core.autocrlf=true"]
    changes = subprocess.run([*host, "diff", "HEAD", "--binary"], check=True, capture_output=True).stdout
    if changes:
        subprocess.run(["git", "apply", "--whitespace=nowarn"], cwd=tree, input=changes, check=True)
    head = subprocess.run([*host, "log", "--oneline", "-1"], check=True, capture_output=True, encoding="utf-8")
    print(f"Tree under test: {head.stdout.strip()}, {'with' if changes else 'no'} uncommitted changes")
    status = subprocess.run([*host, "status", "--porcelain"], check=True, capture_output=True, encoding="utf-8")
    for line in status.stdout.splitlines():
        if line.startswith("??"):
            print(f"WARNING: untracked, so not in the tree under test: {line[3:]}")
    return tree


def new_workspace(tree: pathlib.Path, label: str) -> pathlib.Path:
    """Copies the tree under test: each job starts from its own checkout, as in CI."""
    workspace = pathlib.Path(WORK, re.sub(r"[^\w-]+", "-", label).strip("-"))
    shutil.copytree(tree, workspace, ignore=shutil.ignore_patterns(".git"))
    return workspace


def run_logged(command: list[str], *, title: str, cwd: pathlib.Path, env: dict[str, str], log_name: str) -> bool:
    """Runs one command, keeps its output as a log file and prints the outcome."""
    result = subprocess.run(command, check=False, cwd=cwd, env=env, encoding="utf-8", errors="replace",
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    log = pathlib.Path(LOGS, f"{log_name}.log")
    log.write_text(result.stdout, encoding="utf-8")
    if result.returncode != 0:
        print(f"   FAIL  {title} (exit {result.returncode}, {log.name})")
        print(textwrap.indent("\n".join(result.stdout.splitlines()[-30:]), "      "))
        return False
    print(f"   pass  {title}")
    return True


def default_jobs(workflow: dict[str, Any]) -> list[str]:
    """The jobs every push runs: those without an `if:` condition."""
    return [name for name, job in workflow["jobs"].items() if "if" not in job]


def matrix_rows(job: dict[str, Any]) -> list[dict[str, Any]]:
    axes = (job.get("strategy") or {}).get("matrix") or {}
    return [dict(zip(axes, values, strict=True)) for values in itertools.product(*axes.values())]


def runner_setup(step: dict[str, Any]) -> str | None:
    """Why a step only prepares GitHub's runner, or None for a step to execute."""
    if "run" not in step:
        return "an action"
    if "if" in step:
        return "depends on the hosted runner's state"
    if "apt-get" in step["run"]:
        return "installs packages"
    if "RUNNER_TEMP" in step["run"] or "GITHUB_PATH" in step["run"]:
        return "installs into the hosted runner"
    return None


def apt_packages(job: dict[str, Any]) -> list[str]:
    """The packages the job's steps install with apt-get."""
    packages = []
    for step in job["steps"]:
        for line in step.get("run", "").splitlines():
            words = line.split()
            if "apt-get" in words and "install" in words:
                arguments = itertools.takewhile(lambda word: word != "&&", words[words.index("install") + 1:])
                packages.extend(word for word in arguments if not word.startswith("-"))
    return packages


def is_installed(package: str) -> bool:
    query = subprocess.run(["dpkg-query", "-W", "-f=${Status}", package], check=False, capture_output=True,
                           encoding="utf-8")
    return query.stdout.startswith("install ok installed")


def image_gaps(job: dict[str, Any]) -> list[str]:
    """What the job's setup steps provide that the image does not."""
    gaps = [f"the package {package}" for package in apt_packages(job) if not is_installed(package)]
    pinned = (job.get("env") or {}).get("TOOLCHAIN_SHA256")
    if pinned is not None and pinned != os.environ.get("CI_LOCAL_TOOLCHAIN_SHA256"):
        gaps.append("the toolchain the workflow pins")
    return gaps


def unsupported_expressions(script: str, matrix: dict[str, Any]) -> list[str]:
    """The ${{ }} expressions that cannot be evaluated here: all but ${{ matrix.<key> }} for a key of this row."""
    supported = {found.group(0) for found in re.finditer(MATRIX_VALUE, script) if found.group(1) in matrix}
    return [" ".join(expression.split()) for expression in re.findall(EXPRESSION, script)
            if expression not in supported]


def expand(script: str, matrix: dict[str, Any]) -> str:
    """Fills in each ${{ matrix.<key> }}. The caller has checked that the row has every key."""
    return re.sub(MATRIX_VALUE, lambda found: str(matrix[found.group(1)]), script)


def environment(*sections: dict[str, Any] | None) -> dict[str, str]:
    return {key: str(value) for section in sections for key, value in (section or {}).items()}


def env_expressions(variables: dict[str, str]) -> list[str]:
    """The ${{ }} expressions in env values, each with its variable. None of them can be evaluated here."""
    return [f"{' '.join(expression.split())} in env {name}" for name, value in variables.items()
            for expression in re.findall(EXPRESSION, value)]


def run_job(tree: pathlib.Path, *, label: str, job: dict[str, Any], matrix: dict[str, Any],
            workflow_env: dict[str, Any] | None) -> bool:
    print(f"\n== {label}")
    gaps = image_gaps(job)
    if gaps:
        print(f"   FAIL  the image lacks {', '.join(gaps)}: update the Dockerfile and rebuild the image")
        return False

    workspace = new_workspace(tree, label)
    executed = 0
    for number, step in enumerate(job["steps"], 1):
        title = step.get("name") or step.get("uses") or f"step {number}"
        reason = runner_setup(step)
        if reason is not None:
            print(f"   skip  {title} ({reason})")
            continue
        variables = environment(workflow_env, job.get("env"), step.get("env"))
        unsupported = [*unsupported_expressions(step["run"], matrix), *env_expressions(variables)]
        if unsupported:
            print(f"   FAIL  {title}: cannot evaluate {', '.join(unsupported)}")
            return False

        # GitHub runs a step without a `shell:` key as `bash -e`.
        if not run_logged(["bash", "-e", "-c", expand(step["run"], matrix)], title=title, cwd=workspace,
                          env={**os.environ, **variables}, log_name=f"{workspace.name}-{number:02d}"):
            return False
        executed += 1

    if executed == 0:
        print("   FAIL  no step of this job can run here")
    return executed > 0


def pyright_passes(workspace: pathlib.Path, python_files: list[str]) -> bool:
    """Runs Pyright and requires it to have analysed every Python file: it exits 0 when it finds none."""
    result = subprocess.run(["pyright", "--outputjson"], check=False, cwd=workspace, capture_output=True,
                            encoding="utf-8")
    pathlib.Path(LOGS, f"{PYTHON_CHECKS}-pyright.log").write_text(result.stdout + result.stderr, encoding="utf-8")
    if result.returncode not in (0, 1):
        print(f"   FAIL  Pyright could not run (exit {result.returncode})")
        print(textwrap.indent(result.stderr, "      "))
        return False

    report = json.loads(result.stdout)
    for found in report["generalDiagnostics"]:
        line = found["range"]["start"]["line"] + 1
        print(f"      {found['file']}:{line}: {found['severity']}: {found['message']}")
    if report["summary"]["errorCount"] != 0:
        print(f"   FAIL  Pyright ({report['summary']['errorCount']} errors)")
        return False

    analysed = report["summary"]["filesAnalyzed"]
    if analysed != len(python_files):
        print(f"   FAIL  Pyright analysed {analysed} of the {len(python_files)} Python files: "
              "its configuration must include all")
        return False
    print(f"   pass  Pyright ({analysed} files)")
    return True


def run_python_checks(tree: pathlib.Path) -> bool:
    print(f"\n== {PYTHON_CHECKS} (not a CI job)")
    workspace = new_workspace(tree, PYTHON_CHECKS)
    python_files = sorted(str(path.relative_to(workspace)) for path in workspace.rglob("*.py"))
    # Named one by one: when Ruff scans a folder it skips subfolders with names such as dist and venv.
    if not run_logged(["ruff", "check", *python_files], title=f"Ruff ({len(python_files)} files)", cwd=workspace,
                      env=dict(os.environ), log_name=f"{PYTHON_CHECKS}-ruff"):
        return False
    return pyright_passes(workspace, python_files)


def main() -> int:
    pathlib.Path(LOGS).mkdir(exist_ok=True)
    tree = clone_tree_under_test()
    workflow = yaml.safe_load(pathlib.Path(tree, WORKFLOW).read_text(encoding="utf-8"))
    names = sys.argv[1:] or [*default_jobs(workflow), PYTHON_CHECKS]
    unknown = [name for name in names if name != PYTHON_CHECKS and name not in workflow["jobs"]]
    if unknown:
        print(f"ERROR: not a job in {WORKFLOW}: {', '.join(unknown)}")
        return 2

    results: dict[str, bool] = {}
    for name in names:
        if name == PYTHON_CHECKS:
            results[name] = run_python_checks(tree)
            continue
        job = workflow["jobs"][name]
        for matrix in matrix_rows(job):
            label = name + "".join(f" [{value}]" for value in matrix.values())
            results[label] = run_job(tree, label=label, job=job, matrix=matrix, workflow_env=workflow.get("env"))

    print("\n== Summary")
    for label, passed in results.items():
        print(f"   {'pass' if passed else 'FAIL'}  {label}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
